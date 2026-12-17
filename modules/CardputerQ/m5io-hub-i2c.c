/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * M5Stack M5IO-HUB I2C bridge driver
 *
 * FUNC=2 TOKENs (configuration/reset) and the DATA channels (0xAA write,
 * 0xAB read/combined write-read, 0xAC Quick) are all encapsulated in core: the
 * driver only supplies the Linux i2c_msg array and bus number; it does not
 * build payloads, pick a DATA channel, or verify responses.
 *
 * The protocol supports SMBus Quick, and the adapter advertises
 * I2C_FUNC_SMBUS_QUICK: i2cdetect's default address probing uses 0xAC; regular
 * SMBus operations are emulated by the i2c core over master_xfer.
 *
 * The bus rate is configured once at probe via m5io_hub_i2c_config() and is not
 * re-sent at runtime. After an MCU reset (boot frame READY=0), core's session
 * rebuild calls this driver's resync to re-send each configured bus's rate
 * setting; failure recovery follows spec §5.4 with I2C_RESET -> re-CONFIG, and
 * does not automatically replay transfers that may already have had side
 * effects.
 */

#include <linux/atomic.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "m5io-hub.h"

#define M5IO_I2C_BUS_COUNT 2U

/*
 * The adapter-level timeout is only an upper-bound hint: master_xfer's real
 * wait budget is computed by core from the message length (200 ms + 18/100 ms
 * per byte, 1 s lower bound, 30 s upper bound). Use the spec's 30 s DATA
 * message timeout here so the i2c core's recovery criterion is not tighter
 * than the actual budget.
 */
#define M5IO_I2C_ADAPTER_TIMEOUT_MS 30000U

/*
 * CONFIG only writes the timing registers and causes no bus activity; when the
 * bus is busy the MCU replies status=4 (-EBUSY), so retrying once the bus is
 * idle is fine (Profile CQ-05 §5.1).
 * One initial attempt plus up to 6 retries (7 attempts total), about 20 ms
 * apart; no further wait after the last failure, and -EBUSY is returned to the
 * caller to decide whether to warn and continue.
 */
#define M5IO_I2C_CFG_BUSY_RETRIES 6U
#define M5IO_I2C_CFG_BUSY_DELAY_US 20000U

/* =====================================================================
 * Read-only diagnostic counters: FUNC2 frame-loss evidence
 * (/sys/kernel/debug/m5io-hub-i2c/i2c_stats)
 *
 * core records protocol-level counters (DATA frames/ACKs/window timeouts);
 * this adds the adapter view: the outcome of each transfer attempt and the
 * bus/addr/op/len/attempt of the last timeout, so scripts can poll for timeout
 * events and correlate timestamps.
 * ===================================================================== */
struct m5io_i2c_dbg_last {
  u64 ns;
  u8 bus;
  u8 addr;
  u8 op;      /* 0=wr 1=rd 2=wr+rd 3=quick */
  u8 attempt;
  u16 len;
};

static atomic64_t m5io_i2c_dbg_ok;
static atomic64_t m5io_i2c_dbg_timeout;      /* per-attempt timeout count */
static atomic64_t m5io_i2c_dbg_fail;         /* final failures (including pure write timeouts) */
static atomic64_t m5io_i2c_dbg_quick_timeout;
static atomic64_t m5io_i2c_dbg_reset;
static DEFINE_SPINLOCK(m5io_i2c_dbg_lock);
static struct m5io_i2c_dbg_last m5io_i2c_dbg_last;
static struct dentry *m5io_i2c_dbg_dir;

static void m5io_i2c_dbg_note_timeout(u8 bus, u8 addr, u8 op, u16 len,
                                       unsigned int attempt)
{
  unsigned long flags;

  spin_lock_irqsave(&m5io_i2c_dbg_lock, flags);
  m5io_i2c_dbg_last.ns = ktime_get_ns();
  m5io_i2c_dbg_last.bus = bus;
  m5io_i2c_dbg_last.addr = addr;
  m5io_i2c_dbg_last.op = op;
  m5io_i2c_dbg_last.len = len;
  m5io_i2c_dbg_last.attempt = (u8)attempt;
  spin_unlock_irqrestore(&m5io_i2c_dbg_lock, flags);
}

static int m5io_i2c_dbg_show(struct seq_file *s, void *unused)
{
  unsigned long flags;
  struct m5io_i2c_dbg_last last;

  seq_printf(s, "ok=%lld timeout=%lld fail=%lld\n",
             (long long)atomic64_read(&m5io_i2c_dbg_ok),
             (long long)atomic64_read(&m5io_i2c_dbg_timeout),
             (long long)atomic64_read(&m5io_i2c_dbg_fail));
  seq_printf(s, "quick_timeout=%lld channel_reset=%lld\n",
             (long long)atomic64_read(&m5io_i2c_dbg_quick_timeout),
             (long long)atomic64_read(&m5io_i2c_dbg_reset));

  spin_lock_irqsave(&m5io_i2c_dbg_lock, flags);
  last = m5io_i2c_dbg_last;
  spin_unlock_irqrestore(&m5io_i2c_dbg_lock, flags);

  if (!last.ns) {
    seq_printf(s, "last_timeout=none\n");
    return 0;
  }
  seq_printf(s,
             "last_timeout: age_ms=%llu ns=%llu bus=%u addr=0x%02x op=%u len=%u attempt=%u\n",
             (unsigned long long)((ktime_get_ns() - last.ns) / 1000000ULL),
             (unsigned long long)last.ns, last.bus, last.addr, last.op,
             last.len, last.attempt);
  return 0;
}
DEFINE_SHOW_ATTRIBUTE(m5io_i2c_dbg);

static void m5io_i2c_dbg_remove(void *data)
{
  debugfs_remove_recursive(m5io_i2c_dbg_dir);
  m5io_i2c_dbg_dir = NULL;
}

static void m5io_i2c_dbg_init(struct device *dev)
{
  if (m5io_i2c_dbg_dir)
    return;
  m5io_i2c_dbg_dir = debugfs_create_dir("m5io-hub-i2c", NULL);
  if (IS_ERR_OR_NULL(m5io_i2c_dbg_dir)) {
    m5io_i2c_dbg_dir = NULL;
    return;
  }
  debugfs_create_file("i2c_stats", 0400, m5io_i2c_dbg_dir, NULL,
                      &m5io_i2c_dbg_fops);
  if (devm_add_action_or_reset(dev, m5io_i2c_dbg_remove, NULL))
    m5io_i2c_dbg_remove(NULL);
}

struct m5io_hub_i2c_bus {
  struct m5io_hub *hub;
  struct i2c_adapter adap;
  u8 bus;
  /* For session rebuild replay: rate setting of the last successful CONFIG
   * (0=100k, 1=400k). */
  u8 clk;
  bool configured;
};

struct m5io_hub_i2c {
  struct m5io_hub *hub;
  struct m5io_hub_i2c_bus buses[M5IO_I2C_BUS_COUNT];
};

/* Transfer type, for logging only. */
static const char *m5io_hub_i2c_op_name(struct i2c_msg *msgs, int num)
{
  if (num == 2)
    return "wr+rd";
  return (msgs[0].flags & I2C_M_RD) ? "rd" : "wr";
}

/* Transfer type in numeric form, for diagnostic counters/scripts
 * (0=wr 1=rd 2=wr+rd 3=quick). */
static u8 m5io_hub_i2c_op_code(struct i2c_msg *msgs, int num)
{
  if (num == 2)
    return 2;
  return (msgs[0].flags & I2C_M_RD) ? 1 : 0;
}

/*
 * Bounded retry for CONFIG on BUSY: status=4 only means the bus is busy right
 * now and retrying later is fine (Profile CQ-05 §5.1); it is not a
 * configuration error. Non-BUSY errors are returned immediately.
 */
static int m5io_hub_i2c_config_retry(struct m5io_hub_i2c_bus *bus, u8 clk)
{
  unsigned int attempt;
  int ret;

  for (attempt = 0;; attempt++) {
    ret = m5io_hub_i2c_config(bus->hub, bus->bus, clk);
    if (ret != -EBUSY || attempt >= M5IO_I2C_CFG_BUSY_RETRIES)
      break;
    usleep_range(M5IO_I2C_CFG_BUSY_DELAY_US,
                 M5IO_I2C_CFG_BUSY_DELAY_US + 2000);
  }
  return ret;
}

/*
 * Channel recovery after failure (spec §5.4): when transfer returns an error,
 * core has already dropped the channel's in-flight window and frame sequence
 * state; the driver then sends I2C_RESET so the MCU rebuilds the controller and
 * performs bus recovery, followed by a fresh I2C_CONFIG after confirmation.
 * Failures only warn; transfers that may have had side effects are not replayed.
 */
static void m5io_hub_i2c_channel_recover(struct m5io_hub_i2c_bus *bus)
{
  int ret;

  atomic64_inc(&m5io_i2c_dbg_reset);
  ret = m5io_hub_i2c_reset(bus->hub, bus->bus);
  if (ret)
    dev_warn_ratelimited(&bus->adap.dev, "I2C%u channel reset failed: %d\n",
                         bus->bus, ret);
  else {
    ret = m5io_hub_i2c_config_retry(bus, bus->clk);
    if (ret)
      dev_warn_ratelimited(&bus->adap.dev,
                           "I2C%u re-config after reset failed: %d\n",
                           bus->bus, ret);
  }
}

/* SMBus Quick: the i2c core emulates it as a zero-length message to master_xfer. */
static int m5io_hub_i2c_quick_msg(struct m5io_hub_i2c_bus *bus,
                                  struct i2c_msg *msg)
{
  bool read = !!(msg->flags & I2C_M_RD);
  int ret;

  if (msg->flags & ~(I2C_M_RD | I2C_M_DMA_SAFE))
    return -EOPNOTSUPP;
  if (msg->addr < 0x08 || msg->addr > 0x77)
    return -EINVAL;

  /*
   * 0 = slave ACK; -ENXIO = NAK/no response (the normal semantics i2cdetect
   * needs). Other failures (timeout/EIO) indicate a protocol or link problem:
   * recover the channel per §5.4 and return the error as-is to the caller;
   * Quick has no data phase, so whether to probe again is up to the caller.
   */
  ret = m5io_hub_i2c_quick(bus->hub, bus->bus, msg->addr, read);
  if (!ret)
    return 1;
  if (ret == -ENXIO)
    return ret;

  if (ret == -ETIMEDOUT) {
    atomic64_inc(&m5io_i2c_dbg_timeout);
    atomic64_inc(&m5io_i2c_dbg_quick_timeout);
  }
  m5io_i2c_dbg_note_timeout(bus->bus, msg->addr, 3, 0, 1);
  dev_warn_ratelimited(&bus->adap.dev,
                       "I2C%u QUICK addr 0x%02x %s failed: %d\n", bus->bus,
                       msg->addr, read ? "rd" : "wr", ret);
  atomic64_inc(&m5io_i2c_dbg_fail);
  m5io_hub_i2c_channel_recover(bus);
  return ret;
}

/*
 * The protocol only supports plain 7-bit address writes/reads. 10-bit
 * addresses, NOSTART, RECV_LEN and similar features have no corresponding
 * fields in the protocol, so reject them up front instead of passing
 * meaningless flags to core.
 */
static int m5io_hub_i2c_validate(struct i2c_msg *msgs, int num)
{
  const u16 supported = I2C_M_RD | I2C_M_DMA_SAFE;
  int i;

  for (i = 0; i < num; i++) {
    if (msgs[i].flags & ~supported)
      return -EOPNOTSUPP;
    if (msgs[i].addr < 0x08 || msgs[i].addr > 0x77)
      return -EINVAL;
    if (msgs[i].len && !msgs[i].buf)
      return -EINVAL;
  }
  return 0;
}

static int m5io_hub_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs,
                             int num)
{
  struct m5io_hub_i2c_bus *bus = i2c_get_adapdata(adap);
  int ret;

  might_sleep();

  if (!bus || !bus->hub)
    return -ENODEV;
  if (!msgs || num < 1 || num > 2)
    return -EOPNOTSUPP;

  /*
   * A zero-length message is SMBus Quick: the Profile defines it as a separate
   * Quick subcommand (0xAC, payload {addr,rw}, response carries acked, NAK is
   * expressed as -ENXIO), with only START + addr+R/W + STOP on the bus. A
   * normal write is a 0xAA message (payload contains addr and u16 wrlen,
   * minimum 4 bytes) and has no acked reply, so it cannot be used for Quick.
   */
  if (num == 1 && !msgs[0].len)
    return m5io_hub_i2c_quick_msg(bus, &msgs[0]);

  ret = m5io_hub_i2c_validate(msgs, num);
  if (ret)
    return ret;

  ret = m5io_hub_i2c_transfer(bus->hub, bus->bus, msgs, num);
  if (ret >= 0) {
    atomic64_inc(&m5io_i2c_dbg_ok);
    return num;
  }

  /*
   * Failure handling per spec §5.4: core has already dropped the channel
   * window/SEQ, so the driver only has to restore the bus to a usable state
   * (RESET -> CONFIG). Do not replay automatically: the write phase of a
   * write-then-read may already have reached the bus, and replaying would
   * repeat side effects; whether to retry is up to the caller (the i2c client
   * driver). -ECONNRESET/-ENODEV during session rebuild are not treated as bus
   * faults: core invokes resync to re-send CONFIG.
   */
  if (ret == -ECONNRESET || ret == -ENODEV || ret == -EINVAL ||
      ret == -EOPNOTSUPP) {
    atomic64_inc(&m5io_i2c_dbg_fail);
    return ret;
  }

  if (ret == -ETIMEDOUT)
    atomic64_inc(&m5io_i2c_dbg_timeout);
  m5io_i2c_dbg_note_timeout(bus->bus, msgs[0].addr,
                            m5io_hub_i2c_op_code(msgs, num),
                            (num == 2) ? msgs[1].len : msgs[0].len, 1);
  dev_warn_ratelimited(&bus->adap.dev, "I2C%u addr 0x%02x %s len %u failed: %d\n",
                       bus->bus, msgs[0].addr, m5io_hub_i2c_op_name(msgs, num),
                       (num == 2) ? msgs[1].len : msgs[0].len, ret);
  atomic64_inc(&m5io_i2c_dbg_fail);
  m5io_hub_i2c_channel_recover(bus);
  return ret;
}

static u32 m5io_hub_i2c_functionality(struct i2c_adapter *adap)
{
  /*
   * Quick is implemented by this driver; other SMBus operations are emulated
   * by the i2c core over master_xfer, so only emulatable types are listed here.
   * Block reads need I2C_M_RECV_LEN, which has no protocol field, so it is not
   * advertised.
   */
  return I2C_FUNC_I2C | I2C_FUNC_SMBUS_QUICK | I2C_FUNC_SMBUS_BYTE |
         I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_WORD_DATA |
         I2C_FUNC_SMBUS_PROC_CALL | I2C_FUNC_SMBUS_WRITE_BLOCK_DATA |
         I2C_FUNC_SMBUS_I2C_BLOCK;
}

static const struct i2c_adapter_quirks m5io_hub_i2c_quirks = {
    /* Combined reads support write-then-read only; zero-length messages are
     * left to Quick (I2C_AQ_NO_ZERO_LEN is not set). */
    .flags = I2C_AQ_COMB_WRITE_THEN_READ,
    .max_num_msgs = 2,
    /*
     * The protocol payload's wrlen/rdlen are u16 (up to 65535 B each way);
     * messages are streamed in DATA frames by core, and the driver sets no
     * length limit (0 in quirks = unlimited).
     */
};

/*
 * In atomic mode (late shutdown with preemption/IRQs disabled,
 * i2c_in_atomic_xfer_mode), the i2c core prefers xfer_atomic; without that
 * callback it falls back to the sleeping master_xfer and WARNs. All transfers
 * in this driver go through core commands (mutex/kzalloc/wait all sleep), which
 * cannot run in atomic context, so provide xfer_atomic explicitly to reject
 * them instead of letting the core call the sleeping path as atomic.
 */
static int m5io_hub_i2c_xfer_atomic(struct i2c_adapter *adap,
                                    struct i2c_msg *msgs, int num)
{
  return -EOPNOTSUPP;
}

static const struct i2c_algorithm m5io_hub_i2c_algo = {
    .master_xfer = m5io_hub_i2c_xfer,
    .xfer_atomic = m5io_hub_i2c_xfer_atomic,
    .functionality = m5io_hub_i2c_functionality,
};

static int m5io_hub_i2c_bus_setup(struct platform_device *pdev,
                                  struct m5io_hub_i2c_bus *bus,
                                  unsigned int id, struct device_node *node)
{
  struct device *dev = &pdev->dev;
  u32 frequency = I2C_MAX_STANDARD_MODE_FREQ;
  u8 speed = 0;
  int ret;

  bus->hub = dev_get_drvdata(dev->parent);
  if (!bus->hub)
    return -EPROBE_DEFER;
  bus->bus = (u8)id;

  if (node && of_find_property(node, "clock-frequency", NULL)) {
    ret = of_property_read_u32(node, "clock-frequency", &frequency);
    if (ret)
      return dev_err_probe(dev, ret,
                           "I2C%u clock-frequency read failed\n", id);
  }
  if (frequency == I2C_MAX_FAST_MODE_FREQ)
    speed = 1;
  else if (frequency != I2C_MAX_STANDARD_MODE_FREQ)
    return dev_err_probe(dev, -EINVAL,
                         "I2C%u supports only 100/400 kHz, got %u Hz\n", id,
                         frequency);
  ret = m5io_hub_i2c_config_retry(bus, speed);
  if (ret)
    return dev_err_probe(dev, ret, "I2C%u configuration failed\n", id);
  /* Remember the last successful CONFIG rate setting for replay on session
   * rebuild. */
  bus->clk = speed;
  bus->configured = true;

  bus->adap.owner = THIS_MODULE;
  bus->adap.algo = &m5io_hub_i2c_algo;
  bus->adap.quirks = &m5io_hub_i2c_quirks;
  bus->adap.dev.parent = dev;
  bus->adap.timeout = msecs_to_jiffies(M5IO_I2C_ADAPTER_TIMEOUT_MS);
  bus->adap.retries = 0;
  if (node) {
    /*
     * The adapter needs of_node to instantiate clients under i2c@1/2 (TCA8418
     * etc.). The parent platform_device's DT lifetime owns this reference and
     * the adapter is destroyed before the parent device, so a direct reference
     * suffices without an extra of_node_get().
     */
    bus->adap.dev.of_node = node;
  }
  snprintf(bus->adap.name, sizeof(bus->adap.name), "m5io-hub-i2c%u", id);
  i2c_set_adapdata(&bus->adap, bus);

  ret = devm_i2c_add_adapter(dev, &bus->adap);
  if (ret)
    return ret;

  dev_info(dev, "I2C%u registered as i2c-%d at %s\n", id, bus->adap.nr,
           speed ? "400 kHz" : "100 kHz");
  return 0;
}

/*
 * Session rebuild: after an MCU reset the I2C controller timing registers
 * return to power-on defaults; re-send the last successful CONFIG rate setting
 * for each registered bus.
 */
static int m5io_hub_i2c_resync(struct device *dev)
{
  struct m5io_hub_i2c *mi = dev_get_drvdata(dev);
  unsigned int i;
  int ret, first_err = 0;

  if (!mi)
    return 0;

  for (i = 0; i < M5IO_I2C_BUS_COUNT; i++) {
    struct m5io_hub_i2c_bus *bus = &mi->buses[i];

    if (!bus->configured)
      continue;
    ret = m5io_hub_i2c_config_retry(bus, bus->clk);
    if (ret) {
      dev_err(dev, "resync: failed to restore I2C%u config: %d\n", bus->bus,
              ret);
      if (!first_err)
        first_err = ret;
    }
  }
  return first_err;
}

static const struct m5io_hub_resync_ops m5io_hub_i2c_resync_ops = {
    .resync = m5io_hub_i2c_resync,
};

/*
 * This MCU I2C bus is temporarily unavailable: a board may wire only one of
 * the two, and the other bus declared in DT may time out, get no response, hit
 * a bus error, or exhaust BUSY retries on the MCU. In those cases log a warning
 * and continue registering the other bus; the whole platform driver probe must
 * not fail (the TCA8418 keyboard bus lives in the same driver). Invalid DT or
 * driver-class errors still fail hard.
 */
static bool m5io_hub_i2c_bus_unavailable(int ret)
{
  return ret == -ETIMEDOUT || ret == -ENXIO || ret == -EIO || ret == -EBUSY;
}

static int m5io_hub_i2c_probe(struct platform_device *pdev)
{
  struct device *dev = &pdev->dev;
  struct m5io_hub *hub;
  struct m5io_hub_i2c *mi;
  unsigned long enabled = 0;
  unsigned long registered = 0;
  unsigned int id;
  int ret;

  hub = dev_get_drvdata(dev->parent);
  if (!hub)
    return -EPROBE_DEFER;

  mi = devm_kzalloc(dev, sizeof(*mi), GFP_KERNEL);
  if (!mi)
    return -ENOMEM;
  mi->hub = hub;
  platform_set_drvdata(pdev, mi);

  /*
   * Register the session rebuild callback first, then do the initial
   * configuration (CONFIG per bus); confirm at the end of probe so core sends
   * SYS_M5HUB_READY in the probe session.
   */
  ret = m5io_hub_register_resync(hub, dev, &m5io_hub_i2c_resync_ops);
  if (ret)
    return dev_err_probe(dev, ret, "failed to register session resync\n");

  if (of_get_child_count(dev->of_node)) {
    for_each_available_child_of_node_scoped(dev->of_node, node) {
      ret = of_property_read_u32(node, "reg", &id);
      if (ret || id < 1 || id > M5IO_I2C_BUS_COUNT ||
          test_and_set_bit(id - 1, &enabled)) {
        dev_err_probe(dev, -EINVAL, "invalid I2C child node\n");
        goto err_unregister;
      }

      ret = m5io_hub_i2c_bus_setup(pdev, &mi->buses[id - 1], id, node);
      if (m5io_hub_i2c_bus_unavailable(ret)) {
        dev_warn(dev, "I2C%u unavailable (%d); continuing\n", id, ret);
        continue;
      }
      if (ret)
        goto err_unregister;
      set_bit(id - 1, &registered);
    }
  } else {
    /*
     * When the node has no bus child nodes (flat form), register both buses at
     * 100 kHz; an unavailable bus is handled the same as with child nodes: warn
     * and continue with the other bus.
     */
    for (id = 1; id <= M5IO_I2C_BUS_COUNT; id++) {
      ret = m5io_hub_i2c_bus_setup(pdev, &mi->buses[id - 1], id, NULL);
      if (m5io_hub_i2c_bus_unavailable(ret)) {
        dev_warn(dev, "I2C%u unavailable (%d); continuing\n", id, ret);
        continue;
      }
      if (ret)
        goto err_unregister;
      set_bit(id - 1, &registered);
    }
  }
  /* Do not pretend probe succeeded when no bus registered (both buses
   * unavailable). */
  if (!registered) {
    ret = -ENODEV;
    goto err_unregister;
  }

  m5io_i2c_dbg_init(dev);

  ret = m5io_hub_session_confirm(hub, dev);
  if (ret)
    dev_dbg(dev, "session confirm skipped: %d\n", ret);
  return 0;

err_unregister:
  m5io_hub_unregister_resync(hub, dev);
  return ret;
}

static void m5io_hub_i2c_remove(struct platform_device *pdev)
{
  struct m5io_hub_i2c *mi = platform_get_drvdata(pdev);

  if (!mi)
    return;
  m5io_hub_unregister_resync(mi->hub, &pdev->dev);
}

static const struct of_device_id m5io_hub_i2c_of_match[] = {
    {.compatible = "m5stack,m5io-hub-i2c"},
    {},
};
MODULE_DEVICE_TABLE(of, m5io_hub_i2c_of_match);

static struct platform_driver m5io_hub_i2c_driver = {
    .driver =
        {
            .name = "m5io-hub-i2c",
            .of_match_table = m5io_hub_i2c_of_match,
        },
    .probe = m5io_hub_i2c_probe,
    .remove = m5io_hub_i2c_remove,
};
module_platform_driver(m5io_hub_i2c_driver);

MODULE_DESCRIPTION("M5Stack M5IO-HUB I2C bridge driver");
MODULE_LICENSE("GPL");
