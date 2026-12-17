/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * M5Stack M5IO-HUB infrared transceiver driver (rc-core / LIRC bridge)
 *
 * Per Profile CQ-05 chapter 9, the IR channel uses a "raw pulse sequence" model
 * and is not bound to any encoding:
 *   - TOKEN: IR_CONFIG{u16 carrier_hz, u8 duty%}, IR_RECEIVE{enable}, IR_RESET;
 *   - DATA CH9: a sequence of u16 little-endian durations (µs) alternating
 *     MARK, SPACE, MARK..., with item0 always MARK; each frame holds at most
 *     127 items and core splits/reassembles multi-frame transfers;
 *   - RX: the MCU reports each measured MARK/SPACE duration as-is; the driver
 *     converts it directly into rc-core raw events (µs duration, MARK=pulse)
 *     for the kernel software decoders; the trailing long SPACE comes from the
 *     receiver's measurement and is not synthesized;
 *   - TX: the µs array from lirc pulse mode is encoded as-is into a u16 LE
 *     sequence and sent; durations are not clipped, and durations above u16 are
 *     split into 65535 + 1 µs reverse polarity + remainder (total unchanged).
 *
 * IR_TX and IR_RX are mutually exclusive on the MCU: send IR_RECEIVE{0} before
 * transmitting and IR_RECEIVE{1} after (spec 9.4). m5io_hub_ir_send_data()
 * returns only after the whole sequence has been sent (the MCU acknowledges
 * late), matching rc-core's timing requirements for tx_ir.
 *
 * Session rebuild: after an MCU reset (boot frame READY=0), core invokes this
 * driver's resync, which re-sends the carrier/duty and re-enables RX reporting
 * if reception was on.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include <media/rc-core.h>

#include "m5io-hub.h"

#define M5IO_IR_DRIVER_NAME "m5io-hub-ir"
#define M5IO_IR_DEVICE_NAME "M5IO-HUB IR"

/*
 * Maximum pulse items in one logical IR message. The spec requires at least
 * 256 items; the MCU's USER_IR_PULSE_MAX is also 256 items (512 B), so the host
 * uses the same limit.
 */
#define M5IO_IR_MCU_MAX_ITEMS 256U
/*
 * Upper bound on extra items produced when splitting durations above 65535 µs:
 * an rc-core txbuf is limited to IR_MAX_DURATION (500 ms) in total, so a
 * sequence can split into at most 7 65536 µs fragments.
 */
#define M5IO_IR_SPLIT_SLACK 16U

struct m5io_hub_ir {
  struct m5io_hub *hub;
  struct rc_dev *rc;
  /* Serialize the three operations that share hardware state: reprogram
   * carrier, toggle RX, and transmit. */
  struct mutex lock;
  u16 carrier_hz;
  u8 duty_percent;
  /* For session rebuild replay: whether the MCU currently has this driver's
   * IR_CONFIG / whether RX is on. */
  bool configured;
  bool rx_running;
  bool rx_registered;
  /* Drop late RX frames during TX so the TX tail is not decoded as RX data. */
  bool tx_active;
};

/* ---------------------------------------------------------------------
 * RX: u16 LE µs sequence -> rc-core raw events
 * Called from core's frame-receive path in a workqueue (process context); it
 * must only call ir_raw_event_store()/ir_raw_event_handle(), not sleeping APIs.
 * ------------------------------------------------------------------- */

static void m5io_hub_ir_rx(void *data, const u8 *buf, unsigned int len) {
  struct m5io_hub_ir *ir = data;
  unsigned int count, index;

  if (!ir || !buf || !len)
    return;
  if (READ_ONCE(ir->tx_active))
    return;

  if (len & 1U) {
    dev_warn_ratelimited(&ir->rc->dev,
                         "IR RX message length %u is not a multiple of 2\n",
                         len);
    len &= ~1U;
  }
  count = len / 2U;
  if (!count)
    return;

  for (index = 0; index < count; index++) {
    u16 duration = get_unaligned_le16(buf + index * 2U);
    struct ir_raw_event ev = {
        .duration = duration,
        .pulse = !(index & 1U), /* item0 = MARK = pulse */
    };

    /* The spec requires 1..65535 µs per item; 0 means the whole message is
     * unusable, so drop the rest. */
    if (!duration) {
      dev_warn_ratelimited(&ir->rc->dev,
                           "IR RX message contains zero duration at item %u\n",
                           index);
      break;
    }
    if (ir_raw_event_store(ir->rc, &ev)) {
      dev_warn_ratelimited(&ir->rc->dev, "IR raw event FIFO full\n");
      break;
    }
  }
  ir_raw_event_handle(ir->rc);
}

/* ---------------------------------------------------------------------
 * TX: lirc pulse µs array -> u16 LE µs sequence
 * ------------------------------------------------------------------- */

/*
 * Encode one txbuf into a protocol payload. Durations above 0xffff are split
 * in a loop as [65535 same polarity][1 µs opposite polarity], followed by the
 * remainder (also alternating polarity), so the total duration and waveform
 * polarity are preserved; only 1 µs narrow pulses/gaps are inserted.
 * Returns the encoded byte count (even) or a negative error.
 */
static int m5io_hub_ir_encode_tx(const unsigned int *txbuf, unsigned int count,
                                 u8 *out, size_t out_size) {
  unsigned int index;
  size_t pos = 0;

  for (index = 0; index < count; index++) {
    unsigned int duration = txbuf[index];

    if (!duration)
      return -EINVAL;
    while (duration > 0xffffU) {
      if (pos + 4 > out_size)
        return -E2BIG;
      put_unaligned_le16(0xffffU, out + pos);
      pos += 2;
      put_unaligned_le16(1U, out + pos);
      pos += 2;
      duration -= 0x10000U;
    }
    if (duration) {
      if (pos + 2 > out_size)
        return -E2BIG;
      put_unaligned_le16((u16)duration, out + pos);
      pos += 2;
    }
  }
  if (!pos)
    return -EINVAL;
  if (pos / 2U > M5IO_IR_MCU_MAX_ITEMS)
    return -E2BIG;
  return (int)pos;
}

static int m5io_hub_ir_tx(struct rc_dev *rc, unsigned int *txbuf,
                          unsigned int count) {
  struct m5io_hub_ir *ir = rc->priv;
  size_t out_size;
  u8 *out;
  int len, ret = 0;

  might_sleep();

  /* lirc pulse mode supplies at most 1024 items; reject obviously oversized
   * input up front. */
  if (!count || count > 1024U)
    return -EINVAL;

  out_size = (size_t)(2U * count + M5IO_IR_SPLIT_SLACK) * 2U;
  out = kmalloc(out_size, GFP_KERNEL);
  if (!out)
    return -ENOMEM;

  len = m5io_hub_ir_encode_tx(txbuf, count, out, out_size);
  if (len < 0) {
    if (len == -E2BIG)
      dev_dbg(&rc->dev, "IR TX sequence too long (%u items)\n", count);
    kfree(out);
    return len;
  }

  mutex_lock(&ir->lock);
  WRITE_ONCE(ir->tx_active, true);

  /*
   * The MCU may reject transmission while RX is enabled (status=4). rc-core
   * keeps RX on while the device is open, so turn it off temporarily and
   * restore it after TX (spec 9.4).
   */
  if (ir->rx_running) {
    ret = m5io_hub_ir_receive(ir->hub, false);
    if (!ret)
      ir->rx_running = false;
  }
  if (!ret)
    ret = m5io_hub_ir_send_data(ir->hub, out, (unsigned int)len);

  /*
   * Session rebuild (-ECONNRESET)/OTA (-ECANCELED)/unload (-ENODEV) aborted the
   * in-flight transmit: the MCU may be resetting or the bus being taken over,
   * so immediately sending IR_RECEIVE makes no sense and would interleave with
   * the rebuild; keep rx_running=false and let the subsequent resync replay
   * CONFIG and re-enable RX.
   */
  if (!ir->rx_running && ir->rx_registered && ret != -ECONNRESET &&
      ret != -ECANCELED && ret != -ENODEV) {
    int restart = m5io_hub_ir_receive(ir->hub, true);

    if (restart) {
      dev_warn_ratelimited(&rc->dev, "failed to restart IR receiver: %d\n",
                           restart);
      if (!ret)
        ret = restart;
    } else {
      ir->rx_running = true;
    }
  }

  WRITE_ONCE(ir->tx_active, false);
  mutex_unlock(&ir->lock);
  kfree(out);

  /* rc-core requires returning the number of pulse durations actually sent. */
  return ret ? ret : (int)count;
}

/*
 * Re-send IR_CONFIG. The caller must hold ir->lock and have ir->configured set.
 * On success, write the hardware's actual values back into the cache for
 * session rebuild use.
 */
static int m5io_hub_ir_program_locked(struct m5io_hub_ir *ir) {
  u16 actual_hz = 0;
  u8 actual_duty = 0;
  int ret;

  ret = m5io_hub_ir_config(ir->hub, ir->carrier_hz, ir->duty_percent,
                           &actual_hz, &actual_duty);
  if (ret)
    return ret;
  if (actual_hz)
    ir->carrier_hz = actual_hz;
  if (actual_duty)
    ir->duty_percent = actual_duty;
  ir->configured = true;
  return 0;
}

/* Also called with the dev->lock mutex held by lirc ioctl/write. */
static int m5io_hub_ir_set_carrier(struct rc_dev *rc, u32 carrier) {
  struct m5io_hub_ir *ir = rc->priv;
  int ret = 0;

  might_sleep();
  if (carrier < M5IO_HUB_IR_CARRIER_MIN_HZ ||
      carrier > M5IO_HUB_IR_CARRIER_MAX_HZ)
    return -EINVAL;

  mutex_lock(&ir->lock);
  ir->carrier_hz = (u16)carrier;
  /* While the device is closed, only remember the carrier; it is sent with
   * CONFIG on the next open. */
  if (ir->configured)
    ret = m5io_hub_ir_program_locked(ir);
  mutex_unlock(&ir->lock);
  return ret;
}

/* LIRC_SET_SEND_DUTY_CYCLE: the MCU accepts only 10..50%. */
static int m5io_hub_ir_set_duty_cycle(struct rc_dev *rc, u32 duty_cycle) {
  struct m5io_hub_ir *ir = rc->priv;
  int ret = 0;

  might_sleep();
  if (duty_cycle < M5IO_HUB_IR_DUTY_MIN ||
      duty_cycle > M5IO_HUB_IR_DUTY_MAX)
    return -EINVAL;

  mutex_lock(&ir->lock);
  ir->duty_percent = (u8)duty_cycle;
  if (ir->configured)
    ret = m5io_hub_ir_program_locked(ir);
  mutex_unlock(&ir->lock);
  return ret;
}

/* rc_open()/rc_close() call these two callbacks under the rdev->lock mutex; they
 * may sleep. */
static int m5io_hub_ir_open(struct rc_dev *rc) {
  struct m5io_hub_ir *ir = rc->priv;
  int ret;

  might_sleep();
  mutex_lock(&ir->lock);

  /* Reconfigure once with the current carrier/duty; the previous close already
   * reset the hardware. */
  ir->configured = false;
  ret = m5io_hub_ir_program_locked(ir);
  if (ret == -EBUSY) {
    /*
     * The MCU accepts IR_CONFIG only when RX is off and no TX is in flight. If
     * a previous host session (host reboot, module reload) left RX enabled and
     * the MCU firmware does not reset itself on session loss, IR_CONFIG stays
     * BUSY until the MCU loses power. The driver does not own the IR hardware
     * yet, so the leftover state must belong to the previous session: disable
     * RX, RESET, then retry once.
     */
    dev_info(&rc->dev, "IR busy on open, clearing stale MCU IR state\n");
    m5io_hub_ir_receive(ir->hub, false);
    m5io_hub_ir_reset(ir->hub);
    ret = m5io_hub_ir_program_locked(ir);
  }
  if (ret)
    goto out_unlock;

  if (!ir->rx_registered) {
    ret = m5io_hub_ir_register_rx(ir->hub, m5io_hub_ir_rx, ir);
    if (ret)
      goto out_unlock;
    ir->rx_registered = true;
  }

  ret = m5io_hub_ir_receive(ir->hub, true);
  if (ret) {
    m5io_hub_ir_unregister_rx(ir->hub);
    ir->rx_registered = false;
    goto out_unlock;
  }
  ir->rx_running = true;
  dev_dbg(&rc->dev, "receiver enabled, carrier %u Hz duty %u%%\n",
          ir->carrier_hz, ir->duty_percent);

out_unlock:
  mutex_unlock(&ir->lock);
  return ret;
}

static void m5io_hub_ir_close(struct rc_dev *rc) {
  struct m5io_hub_ir *ir = rc->priv;

  might_sleep();
  mutex_lock(&ir->lock);
  if (ir->rx_running) {
    m5io_hub_ir_receive(ir->hub, false);
    ir->rx_running = false;
  }
  if (ir->rx_registered) {
    m5io_hub_ir_unregister_rx(ir->hub);
    ir->rx_registered = false;
  }
  /* Disable TX/RX and clear the configuration so a departing userspace process
   * does not leave a TX channel open. */
  m5io_hub_ir_reset(ir->hub);
  ir->configured = false;
  mutex_unlock(&ir->lock);
}

/*
 * Session rebuild: after an MCU reset the carrier configuration and RX enable
 * are lost; replay from the cache.
 * As long as the rc device is still open (rx_registered), re-enable RX even if
 * rx_running is temporarily false because an in-flight TX was aborted; resync
 * and TX are serialized by ir->lock, so RX will not be enabled mid-transmit.
 */
static int m5io_hub_ir_resync(struct device *dev) {
  struct m5io_hub_ir *ir = dev_get_drvdata(dev);
  int ret = 0;

  if (!ir)
    return 0;

  mutex_lock(&ir->lock);
  if (!ir->configured)
    goto out_unlock;

  ret = m5io_hub_ir_program_locked(ir);
  if (ret) {
    dev_err(dev, "resync: failed to restore IR carrier config: %d\n", ret);
    goto out_unlock;
  }
  if (ir->rx_registered) {
    ret = m5io_hub_ir_receive(ir->hub, true);
    if (ret) {
      dev_err(dev, "resync: failed to re-enable IR receiver: %d\n", ret);
    } else {
      ir->rx_running = true;
    }
  }

out_unlock:
  mutex_unlock(&ir->lock);
  return ret;
}

static const struct m5io_hub_resync_ops m5io_hub_ir_resync_ops = {
    .resync = m5io_hub_ir_resync,
};

static int m5io_hub_ir_probe(struct platform_device *pdev) {
  struct device *dev = &pdev->dev;
  struct device_node *np = dev->of_node;
  struct m5io_hub_ir *ir;
  struct m5io_hub *hub;
  struct rc_dev *rc;
  u32 carrier = M5IO_HUB_IR_DEFAULT_CARRIER_HZ;
  int ret;

  hub = dev_get_drvdata(dev->parent);
  if (!hub)
    return -EPROBE_DEFER;

  ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
  if (!ir)
    return -ENOMEM;
  mutex_init(&ir->lock);
  ir->hub = hub;
  ir->duty_percent = M5IO_HUB_IR_DEFAULT_DUTY;
  platform_set_drvdata(pdev, ir);

  if (np) {
    ret = of_property_read_u32(np, "carrier-frequency-hz", &carrier);
    if (!ret) {
      if (carrier < M5IO_HUB_IR_CARRIER_MIN_HZ ||
          carrier > M5IO_HUB_IR_CARRIER_MAX_HZ)
        return dev_err_probe(dev, -EINVAL,
                             "carrier-frequency-hz %u out of range\n",
                             carrier);
    } else if (ret != -EINVAL && ret != -ENODATA) {
      return dev_err_probe(dev, ret, "failed to read carrier frequency\n");
    }
  }
  ir->carrier_hz = (u16)carrier;

  /* Register the session rebuild callback first; probe has no IR configuration
   * to send, so confirm directly. */
  ret = m5io_hub_register_resync(hub, dev, &m5io_hub_ir_resync_ops);
  if (ret)
    return dev_err_probe(dev, ret, "failed to register session resync\n");

  rc = devm_rc_allocate_device(dev, RC_DRIVER_IR_RAW);
  if (!rc) {
    ret = -ENOMEM;
    goto err_unregister;
  }
  rc->priv = ir;
  rc->driver_name = M5IO_IR_DRIVER_NAME;
  rc->device_name = M5IO_IR_DEVICE_NAME;
  /*
   * Both ends use raw pulses, so all kernel software decoders apply; not bound
   * to the NEC family. Raw waveform replay (LIRC raw) is not restricted by
   * allowed_protocols.
   */
  rc->allowed_protocols = RC_PROTO_BIT_ALL_IR_DECODER;
  rc->map_name = np ? of_get_property(np, "linux,rc-map-name", NULL) : NULL;
  if (!rc->map_name)
    rc->map_name = RC_MAP_EMPTY;
  /* Durations reported by the driver are in 1 µs units, with no hardware
   * timeout. */
  rc->rx_resolution = 1;
  rc->min_timeout = 1;
  rc->timeout = IR_DEFAULT_TIMEOUT;
  rc->max_timeout = 10 * IR_DEFAULT_TIMEOUT;
  rc->open = m5io_hub_ir_open;
  rc->close = m5io_hub_ir_close;
  rc->s_tx_carrier = m5io_hub_ir_set_carrier;
  rc->s_tx_duty_cycle = m5io_hub_ir_set_duty_cycle;
  rc->tx_ir = m5io_hub_ir_tx;
  ir->rc = rc;

  ret = devm_rc_register_device(dev, rc);
  if (ret) {
    dev_err_probe(dev, ret, "failed to register rc device\n");
    goto err_unregister;
  }

  ret = m5io_hub_session_confirm(hub, dev);
  if (ret)
    dev_dbg(dev, "session confirm skipped: %d\n", ret);

  dev_info(dev, "M5IO-HUB IR registered, carrier %u Hz duty %u%%, max %u items\n",
           ir->carrier_hz, ir->duty_percent, M5IO_IR_MCU_MAX_ITEMS);
  return 0;

err_unregister:
  m5io_hub_unregister_resync(hub, dev);
  return ret;
}

static void m5io_hub_ir_remove(struct platform_device *pdev) {
  struct m5io_hub_ir *ir = platform_get_drvdata(pdev);

  if (!ir)
    return;
  /* Unregister the session rebuild callback first (waits for a running resync),
   * then shut down hardware state. */
  m5io_hub_unregister_resync(ir->hub, &pdev->dev);

  mutex_lock(&ir->lock);
  if (ir->rx_running) {
    m5io_hub_ir_receive(ir->hub, false);
    ir->rx_running = false;
  }
  if (ir->rx_registered) {
    m5io_hub_ir_unregister_rx(ir->hub);
    ir->rx_registered = false;
  }
  m5io_hub_ir_reset(ir->hub);
  ir->configured = false;
  mutex_unlock(&ir->lock);
}

static const struct of_device_id m5io_hub_ir_of_match[] = {
    {.compatible = "m5stack,m5io-hub-ir"},
    {},
};
MODULE_DEVICE_TABLE(of, m5io_hub_ir_of_match);

static struct platform_driver m5io_hub_ir_driver = {
    .probe = m5io_hub_ir_probe,
    .remove = m5io_hub_ir_remove,
    .driver =
        {
            .name = M5IO_IR_DRIVER_NAME,
            .of_match_table = m5io_hub_ir_of_match,
        },
};
module_platform_driver(m5io_hub_ir_driver);

MODULE_DESCRIPTION("M5Stack M5IO-HUB infrared rc-core bridge");
MODULE_LICENSE("GPL");
