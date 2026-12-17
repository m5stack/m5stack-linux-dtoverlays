/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * M5Stack M5IO-HUB virtual UART driver
 *
 * The UART pins live on the M5IO-HUB MCU; the Linux side has neither registers
 * nor interrupt lines:
 *   - Configuration/teardown goes through FUNC=4 TOKENs (m5io_hub_uart_config /
 *     _reset);
 *   - Byte transmit/receive uses the DATA channel (m5io_hub_uart_send_data /
 *     register_rx); protocol details, DATA windows, and ACKs are handled by core;
 *   - Whether the TX window is empty is queried with m5io_hub_uart_tx_empty()
 *     (the MCU-side FIFO may still be draining, so the driver's own counters
 *     cannot tell);
 *   - TX stop/resume uses m5io_hub_uart_stop_tx()/_start_tx(). The uart_ops
 *     stop_tx/start_tx callbacks hold port->lock and cannot sleep, so the
 *     driver only records and coalesces requests and lets tx_work forward them
 *     in process context; START is only sent if TX was actually stopped, so the
 *     normal write path sends no extra TOKEN;
 *   - RX stop uses m5io_hub_uart_stop_rx(), also forwarded by tx_work in process
 *     context (uart_ops.stop_rx runs in atomic context under port->lock too);
 *   - The tx_empty callback contract is "cannot sleep", so it cannot query core
 *     directly (core may sleep throughout); tx_empty_work queries the MCU
 *     asynchronously and caches the result, and the callback only reads the
 *     cache.
 * TX runs in a work item because configuration and transmission may sleep and
 * must not hold the uart_port spinlock; the RX callback feeds the tty flip
 * buffer directly in core's workqueue context.
 * The API bus number is USART1/2 (1/2). The RX "configured/enabled" gating
 * lives in core (register_rx opens the RX gate); the driver only drops locally
 * when CREAD=0 or the tty is not open.
 * The API does not read back the effective baud rate; the tty side computes its
 * timeout from the requested value.
 *
 * Session rebuild: after an MCU reset (boot frame READY=0), core invokes this
 * driver's resync, which re-CONFIGs every open port and re-applies any
 * STOP_TX/STOP_RX flow control requested by userspace (CONFIG reopens both
 * directions). core keeps the callback registered via register_rx, so no
 * re-registration is needed.
 */

#include <linux/atomic.h>
#include <linux/kfifo.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/serial_core.h>
#include <linux/slab.h>
#include <linux/tty.h>
#include <linux/tty_flip.h>
#include <linux/workqueue.h>

#include "m5io-hub.h"

#define M5IO_HUB_UART_NAME  "m5io-hub-uart"
#define M5IO_HUB_TTY_NAME   "ttyM5HUB"
#define M5IO_HUB_UART_NR    3
#define M5IO_HUB_UART_MAX_TX 1024
/* Protocol DATA single-message limit is 255 bytes; longer data is split into
 * frames and submitted chunk by chunk by the driver. */
#define M5IO_HUB_UART_CHUNK 255U
#define M5IO_HUB_UART_MIN_BAUD 1200U
#define M5IO_HUB_UART_MAX_BAUD 1000000U
/*
 * The MCU rejects CONFIG with BUSY while RX data is still queued; retrying
 * later is fine (Profile CQ-05 §7.2: host retries 6 times at 20 ms intervals).
 * One initial attempt plus up to 6 retries (7 attempts total); no further wait
 * after the last failure.
 */
#define M5IO_HUB_UART_CFG_BUSY_RETRIES 6U
#define M5IO_HUB_UART_CFG_BUSY_DELAY_US 20000U
/* tx_empty cache: the refresh window after a query, and the poll interval
 * within it. */
#define M5IO_HUB_UART_TX_EMPTY_WINDOW_MS 2000U
#define M5IO_HUB_UART_TX_EMPTY_POLL_MS 10U

struct m5io_hub_uart;

enum m5io_hub_uart_tx_cmd {
  M5IO_HUB_UART_TX_CMD_NONE = 0,
  M5IO_HUB_UART_TX_CMD_STOP,
  M5IO_HUB_UART_TX_CMD_START,
};

struct m5io_hub_uart_port {
  struct uart_port port;
  struct m5io_hub_uart *mu;
  struct delayed_work tx_work;
  struct mutex config_lock;
  atomic_t tx_enabled;
  atomic_t tx_inflight;
  atomic_t tx_pending;
  /* uart_ops.stop_tx/start_tx run in atomic context; tx_work forwards the
   * downstream commands. */
  atomic_t tx_cmd_pending;  /* enum m5io_hub_uart_tx_cmd; later overrides earlier */
  atomic_t tx_hold;         /* 1 = tty requested TX stop (for START on resume) */
  atomic_t mcu_tx_stopped;  /* 1 = MCU has received STOP and not yet START */
  /* uart_ops.stop_rx also runs in atomic context; tx_work forwards the RX stop
   * commands it receives. */
  atomic_t rx_stop_pending;
  atomic_t mcu_rx_stopped;  /* 1 = MCU has received the RX stop command */
  atomic_t rx_enabled;
  /* Asynchronous tx_empty cache: the callback runs in atomic context and
   * cannot sleep to query the MCU. */
  struct delayed_work tx_empty_work;
  atomic_t tx_empty_valid; /* 1 = cache is valid */
  atomic_t tx_empty;       /* 1 = MCU TX window is empty */
  unsigned long tx_empty_deadline; /* window deadline until which queries are still active */
  /* Generation for uart_flush_buffer() (TCFLSH): tx_work uses it to detect that
   * peeked data is stale. */
  unsigned int xmit_gen;
  u8 bus; /* API port: 1=USART1, 2=USART2 (port 3 is hubdev, not a tty) */
  u8 tx_buf[M5IO_HUB_UART_CHUNK];
  bool registered;    /* uart_add_one_port() succeeded */
  bool rx_registered; /* m5io_hub_uart_register_rx() is in effect */
  bool opened;        /* open state: from successful tty startup until shutdown */
  bool configured;
  bool io_failed;
  tcflag_t confirmed_cflag;
  unsigned int confirmed_baud;
  /* Raw parameters of the last successful CONFIG, replayed on session rebuild. */
  u32 cfg_baud;
  u8 cfg_dbit;
  u8 cfg_parity;
  u8 cfg_sbit;
};

struct m5io_hub_uart {
  struct m5io_hub *hub;
  struct m5io_hub_uart_port ports[M5IO_HUB_UART_NR];
};

static struct uart_driver m5io_hub_uart_driver = {
    .owner = THIS_MODULE,
    .driver_name = M5IO_HUB_UART_NAME,
    .dev_name = M5IO_HUB_TTY_NAME,
    .major = 0,
    .minor = 0,
    .nr = M5IO_HUB_UART_NR,
};

static struct m5io_hub_uart_port *m5io_hub_uart_from_port(struct uart_port *port)
{
  return container_of(port, struct m5io_hub_uart_port, port);
}

/*
 * The uart_ops.tx_empty contract is "cannot sleep" (callers may hold
 * port->lock), while every core API may sleep (mutex/kzalloc/
 * wait_for_completion), so the MCU can only be queried from work and the
 * callback itself only reads the cache.
 */
static void m5io_hub_uart_tx_empty_work(struct work_struct *work)
{
  struct m5io_hub_uart_port *up = container_of(
      to_delayed_work(work), struct m5io_hub_uart_port, tx_empty_work);
  int ret;

  if (!READ_ONCE(up->configured) || READ_ONCE(up->io_failed))
    return;

  ret = m5io_hub_uart_tx_empty(up->mu->hub, up->bus);
  if (ret < 0) {
    atomic_set(&up->tx_empty_valid, 0);
    dev_dbg_ratelimited(up->port.dev, "UART%u tx_empty query failed: %d\n",
                        up->bus, ret);
  } else {
    atomic_set(&up->tx_empty, ret ? 1 : 0);
    atomic_set(&up->tx_empty_valid, 1);
  }

  /* Keep refreshing only while someone is still polling tx_empty, to avoid
   * background polling after the port is closed. */
  if ((ret < 0 || !atomic_read(&up->tx_empty)) &&
      time_before(jiffies, READ_ONCE(up->tx_empty_deadline)))
    mod_delayed_work(system_wq, &up->tx_empty_work,
                     msecs_to_jiffies(M5IO_HUB_UART_TX_EMPTY_POLL_MS));
}

static unsigned int m5io_hub_uart_op_tx_empty(struct uart_port *port)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);

  /* The driver still has chunks unsubmitted or in flight: definitely not empty,
   * no need to ask the MCU. */
  if (atomic_read(&up->tx_inflight) || atomic_read(&up->tx_pending))
    return 0;
  /* With unknown configuration we must not claim TX completion; unconfigured
   * ports have no pending data anyway. */
  if (READ_ONCE(up->io_failed))
    return 0;
  if (!READ_ONCE(up->configured))
    return TIOCSER_TEMT;

  if (atomic_read(&up->tx_empty_valid) && atomic_read(&up->tx_empty))
    return TIOCSER_TEMT;

  /*
   * Atomic context cannot sleep: extend the refresh window and kick one
   * asynchronous query, conservatively returning 0 (TX not complete) this time.
   * Callers such as uart_wait_until_sent poll repeatedly, so the cache updates
   * right away.
   */
  WRITE_ONCE(up->tx_empty_deadline,
             jiffies + msecs_to_jiffies(M5IO_HUB_UART_TX_EMPTY_WINDOW_MS));
  mod_delayed_work(system_wq, &up->tx_empty_work, 0);
  return 0;
}

static unsigned int m5io_hub_uart_get_mctrl(struct uart_port *port)
{
  /*
   * The three-wire link (TX/RX/GND) has no real RTS/CTS/DSR/DCD signals, so
   * report a fixed "online" state:
   *   - DSR/CAR: when userspace opens the tty without CLOCAL, serial_core
   *     relies on CAR to detect carrier; a virtual link must report online;
   *   - CTS: CRTSCTS is forcibly cleared in set_termios, so this bit is only
   *     reported as a fixed state and takes no part in flow control; set_mctrl
   *     ignores RTS/DTR (the protocol has no modem control lines).
   */
  return TIOCM_CTS | TIOCM_DSR | TIOCM_CAR;
}

static void m5io_hub_uart_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
  /* RTS/DTR are outside the scope of FUNC=4. */
}

static void m5io_hub_uart_op_stop_tx(struct uart_port *port)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);

  atomic_set(&up->tx_enabled, 0);
  atomic_set(&up->tx_pending, 0);

  /*
   * port->lock is held here and sleeping is not allowed, so only record the
   * state and coalesce the request into tx_work; do not send STOP again if
   * already held.
   */
  if (!READ_ONCE(up->configured) || atomic_xchg(&up->tx_hold, 1))
    return;
  atomic_xchg(&up->tx_cmd_pending, M5IO_HUB_UART_TX_CMD_STOP);
  mod_delayed_work(system_wq, &up->tx_work, 0);
}

static void m5io_hub_uart_rx_data(void *data, const u8 *buf, unsigned int len)
{
  struct m5io_hub_uart_port *up = data;
  struct tty_port *tty_port;
  unsigned int copied;

  if (!up || !buf || !len)
    return;

  /* core already gates on configured/rx_enabled; here just drop when there is
   * no tty or CREAD=0. */
  if (!up->port.state || !atomic_read(&up->rx_enabled)) {
    dev_dbg_ratelimited(up->port.dev,
                        "UART%u: dropping %u RX bytes (tty=%d rx_enabled=%d)\n",
                        up->bus, len, up->port.state ? 1 : 0,
                        atomic_read(&up->rx_enabled));
    return;
  }

  tty_port = &up->port.state->port;
  copied = tty_insert_flip_string(tty_port, buf, len);
  up->port.icount.rx += copied;
  if (copied != len)
    up->port.icount.buf_overrun++;
  if (copied)
    tty_flip_buffer_push(tty_port);
}

/* When the configuration result is uncertain, close the DATA gate: a timeout
 * cannot prove which frame format the MCU is using. */
static void m5io_hub_uart_mark_unknown(struct m5io_hub_uart_port *up)
{
  WRITE_ONCE(up->configured, false);
  WRITE_ONCE(up->io_failed, true);
  atomic_set(&up->tx_enabled, 0);
  atomic_set(&up->rx_enabled, 0);
  atomic_set(&up->tx_cmd_pending, M5IO_HUB_UART_TX_CMD_NONE);
  atomic_set(&up->tx_hold, 0);
  atomic_set(&up->mcu_tx_stopped, 0);
  atomic_set(&up->rx_stop_pending, 0);
  atomic_set(&up->mcu_rx_stopped, 0);
  atomic_set(&up->tx_empty_valid, 0);
}

static void m5io_hub_uart_tx_work(struct work_struct *work)
{
  struct m5io_hub_uart_port *up =
      container_of(to_delayed_work(work), struct m5io_hub_uart_port, tx_work);
  struct uart_port *port = &up->port;

  /* Serialize configuration and submission and preserve the precondition that
   * the MCU's current frame format is known. */
  mutex_lock(&up->config_lock);
  for (;;) {
    struct tty_port *tty_port;
    unsigned long flags;
    unsigned int count, pending, gen;
    int ret;

    /* In process context, forward the downlink commands that
     * uart_ops.stop_tx/start_tx cannot issue in atomic context. */
    switch (atomic_xchg(&up->tx_cmd_pending, M5IO_HUB_UART_TX_CMD_NONE)) {
    case M5IO_HUB_UART_TX_CMD_STOP:
      /* Set the "MCU stopped" flag first: a concurrent start_tx sees it and
       * sends START. */
      atomic_set(&up->mcu_tx_stopped, 1);
      ret = m5io_hub_uart_stop_tx(up->mu->hub, up->bus);
      if (ret)
        dev_dbg_ratelimited(port->dev, "UART%u stop_tx failed: %d\n",
                            up->bus, ret);
      break;
    case M5IO_HUB_UART_TX_CMD_START:
      /* STOP may be overridden by START before reaching the MCU; nothing to
       * send in that case. */
      if (!atomic_read(&up->mcu_tx_stopped))
        break;
      ret = m5io_hub_uart_start_tx(up->mu->hub, up->bus);
      if (ret) {
        /*
         * START failed: re-raise hold so the next uart_ops.start_tx tries
         * again; otherwise the driver would think TX resumed while the MCU is
         * still stopped, and traffic would stall forever.
         */
        atomic_set(&up->tx_hold, 1);
        dev_dbg_ratelimited(port->dev, "UART%u start_tx failed: %d\n",
                            up->bus, ret);
      } else {
        atomic_set(&up->mcu_tx_stopped, 0);
      }
      break;
    default:
      break;
    }

    /* In process context, forward the downlink command that uart_ops.stop_rx
     * cannot issue in atomic context. */
    if (atomic_xchg(&up->rx_stop_pending, 0) &&
        atomic_read(&up->mcu_rx_stopped)) {
      ret = m5io_hub_uart_stop_rx(up->mu->hub, up->bus);
      if (ret) {
        /* On failure clear the flag so the next stop_rx retries. */
        atomic_set(&up->mcu_rx_stopped, 0);
        dev_dbg_ratelimited(port->dev, "UART%u stop_rx failed: %d\n",
                            up->bus, ret);
      }
    }

    if (!READ_ONCE(up->configured) || !atomic_read(&up->tx_enabled) ||
        !port->state || atomic_read(&up->mcu_tx_stopped))
      break;

    spin_lock_irqsave(&port->lock, flags);
    tty_port = &port->state->port;
    if (uart_tx_stopped(port) || !kfifo_len(&tty_port->xmit_fifo)) {
      atomic_set(&up->tx_pending, 0);
      spin_unlock_irqrestore(&port->lock, flags);
      break;
    }

    gen = up->xmit_gen;
    count = min_t(unsigned int, kfifo_len(&tty_port->xmit_fifo),
                  M5IO_HUB_UART_CHUNK);
    if (kfifo_out_peek(&tty_port->xmit_fifo, up->tx_buf, count) != count) {
      spin_unlock_irqrestore(&port->lock, flags);
      mod_delayed_work(system_wq, &up->tx_work, msecs_to_jiffies(20));
      break;
    }
    atomic_set(&up->tx_inflight, 1);
    spin_unlock_irqrestore(&port->lock, flags);

    /* New bytes enter the MCU FIFO, so the cached "drained" state is no longer
     * valid. */
    atomic_set(&up->tx_empty_valid, 0);
    ret = m5io_hub_uart_send_data(up->mu->hub, up->bus, up->tx_buf, count);

    atomic_set(&up->tx_inflight, 0);
    if (ret) {
      /*
       * -EAGAIN/-ENOSPC means DATA did not enter the transport layer (window
       * full) and can be retried; other errors mean an unknown result, so
       * close the gate and wait for the next successful CONFIG.
       */
      if (ret == -EAGAIN || ret == -ENOSPC) {
        mod_delayed_work(system_wq, &up->tx_work, msecs_to_jiffies(20));
      } else {
        m5io_hub_uart_mark_unknown(up);
        dev_warn_ratelimited(port->dev,
                             "UART%u TX stopped: %d; reconfigure required\n",
                             up->bus, ret);
      }
      break;
    }

    spin_lock_irqsave(&port->lock, flags);
    if (unlikely(up->xmit_gen != gen)) {
      /*
       * TCFLSH occurred during transmission: the peeked bytes were flushed and
       * the tail must not advance. The already-sent portion cannot be recalled
       * (matching other UART drivers at a flush boundary); subsequent data is
       * sent from the new FIFO head.
       */
      atomic_set(&up->tx_pending, 0);
      spin_unlock_irqrestore(&port->lock, flags);
      break;
    }
    tty_port = &port->state->port;
    uart_xmit_advance(port, count);
    pending = kfifo_len(&tty_port->xmit_fifo);
    if (pending < WAKEUP_CHARS)
      uart_write_wakeup(port);
    if (!pending || uart_tx_stopped(port))
      atomic_set(&up->tx_pending, 0);
    spin_unlock_irqrestore(&port->lock, flags);

    if (!pending)
      break;
  }
  mutex_unlock(&up->config_lock);
}

static void m5io_hub_uart_op_start_tx(struct uart_port *port)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);

  atomic_set(&up->tx_pending, 1);
  if (!READ_ONCE(up->configured))
    return;
  atomic_set(&up->tx_enabled, 1);

  /*
   * A START is only needed when actually resuming from a stopped state (for
   * example after XOFF/XON); on the normal write path hold is already 0, so no
   * extra TOKEN is sent. A later START overrides a STOP that tx_work has not
   * consumed yet.
   */
  if (atomic_xchg(&up->tx_hold, 0))
    atomic_xchg(&up->tx_cmd_pending, M5IO_HUB_UART_TX_CMD_START);

  mod_delayed_work(system_wq, &up->tx_work, 0);
}

static void m5io_hub_uart_op_stop_rx(struct uart_port *port)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);

  atomic_set(&up->rx_enabled, 0);

  /*
   * In atomic context just record and coalesce the request; do not send it
   * again if already stopped. With unknown configuration, send no command;
   * once reconfiguration succeeds, configure clears mcu_rx_stopped.
   */
  if (!READ_ONCE(up->configured) || atomic_xchg(&up->mcu_rx_stopped, 1))
    return;
  atomic_set(&up->rx_stop_pending, 1);
  mod_delayed_work(system_wq, &up->tx_work, 0);
}

static void m5io_hub_uart_flush_buffer(struct uart_port *port)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);

  /*
   * The uart core already holds port->lock and has called kfifo_reset() on
   * xmit_fifo before calling this. Bumping the generation tells a tx_work that
   * is executing a core command that its peeked bytes were discarded by
   * TCFLSH and it must not call uart_xmit_advance(), or the tail would pass the
   * head, underflow kfifo length, and send garbage.
   */
  up->xmit_gen++;
  atomic_set(&up->tx_pending, 0);
  /* The MCU may still be sending bytes received before TCFLSH; force the next
   * tx_empty to query again. */
  atomic_set(&up->tx_empty_valid, 0);
}

static void m5io_hub_uart_enable_ms(struct uart_port *port) {}

static void m5io_hub_uart_break_ctl(struct uart_port *port, int break_state) {}

static int m5io_hub_uart_startup(struct uart_port *port)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);
  int ret;

  /*
   * register_rx is the RX gate on the core side: register it only while the
   * tty is open and unregister it on close; core's configured gate continues
   * to block data while the port is unconfigured.
   */
  if (!up->rx_registered) {
    ret = m5io_hub_uart_register_rx(up->mu->hub, up->bus,
                                    m5io_hub_uart_rx_data, up);
    if (ret)
      return ret;
    up->rx_registered = true;
  }
  WRITE_ONCE(up->opened, true);

  atomic_set(&up->tx_enabled, READ_ONCE(up->configured) ? 1 : 0);
  atomic_set(&up->rx_enabled,
             READ_ONCE(up->configured) &&
                     (READ_ONCE(up->confirmed_cflag) & CREAD) ?
                 1 :
                 0);
  return 0;
}

static void m5io_hub_uart_shutdown(struct uart_port *port)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);
  int ret;

  WRITE_ONCE(up->opened, false);
  atomic_set(&up->rx_enabled, 0);
  atomic_set(&up->tx_enabled, 0);
  atomic_set(&up->tx_pending, 0);
  atomic_set(&up->tx_cmd_pending, M5IO_HUB_UART_TX_CMD_NONE);
  atomic_set(&up->tx_hold, 0);
  atomic_set(&up->mcu_tx_stopped, 0);
  atomic_set(&up->tx_empty_valid, 0);
  cancel_delayed_work_sync(&up->tx_work);
  cancel_delayed_work_sync(&up->tx_empty_work);

  mutex_lock(&up->config_lock);
  /*
   * uart_ops.stop_rx runs in atomic context and its request may not have been
   * forwarded before tx_work was cancelled. shutdown runs in process context,
   * so forward it synchronously here: if work already consumed the pending
   * flag, it is not repeated, ensuring each stop_rx request is sent exactly once.
   */
  if (atomic_xchg(&up->rx_stop_pending, 0) &&
      atomic_read(&up->mcu_rx_stopped) && READ_ONCE(up->configured)) {
    ret = m5io_hub_uart_stop_rx(up->mu->hub, up->bus);
    if (ret)
      dev_dbg_ratelimited(port->dev, "UART%u stop_rx failed: %d\n",
                          up->bus, ret);
  }
  atomic_set(&up->mcu_rx_stopped, 0);

  if (up->rx_registered) {
    m5io_hub_uart_unregister_rx(up->mu->hub, up->bus);
    up->rx_registered = false;
  }
  if (up->configured) {
    /* Close this port and release the MCU-side configuration. */
    ret = m5io_hub_uart_reset(up->mu->hub, up->bus);
    if (!ret)
      WRITE_ONCE(up->configured, false);
    else if (ret != -EBUSY && ret != -EINVAL)
      m5io_hub_uart_mark_unknown(up);
  }
  mutex_unlock(&up->config_lock);
}

/*
 * CONFIG BUSY retry: one initial attempt plus up to
 * M5IO_HUB_UART_CFG_BUSY_RETRIES retries (7 attempts total), about 20 ms apart,
 * with no further wait after the last failure.
 * Shared by set_termios and resync replay to avoid duplicating the loop.
 */
static int m5io_hub_uart_config_retry(struct m5io_hub_uart_port *up,
                                      unsigned int baud, u8 dbit, u8 parity,
                                      u8 sbit)
{
  unsigned int attempt;
  int ret;

  for (attempt = 0;; attempt++) {
    ret = m5io_hub_uart_config(up->mu->hub, up->bus, baud, dbit, parity,
                               sbit);
    if (ret != -EBUSY || attempt >= M5IO_HUB_UART_CFG_BUSY_RETRIES)
      break;
    usleep_range(M5IO_HUB_UART_CFG_BUSY_DELAY_US,
                 M5IO_HUB_UART_CFG_BUSY_DELAY_US + 2000);
  }
  return ret;
}

static int m5io_hub_uart_configure(struct m5io_hub_uart_port *up,
                                   struct ktermios *termios, unsigned int baud)
{
  u8 dbit, parity, sbit;
  int ret;

  dbit = (termios->c_cflag & CSIZE) == CS7 ? 7 : 8;
  parity = (termios->c_cflag & PARENB) ?
               ((termios->c_cflag & PARODD) ? 2 : 1) : 0;
  sbit = (termios->c_cflag & CSTOPB) ? 2 : 1;

  ret = m5io_hub_uart_config_retry(up, baud, dbit, parity, sbit);

  if (ret) {
    /*
     * -EINVAL is an explicit MCU rejection (invalid frame format); the
     * previous configuration remains in effect. Other errors (BUSY retries
     * exhausted, timeout) cannot prove what configuration the MCU is using.
     */
    if (ret != -EINVAL)
      m5io_hub_uart_mark_unknown(up);
    return ret;
  }

  /*
   * The API only returns success/failure and does not read back the actual
   * divider; update the tty timeout from the requested value.
   */
  uart_update_timeout(&up->port, termios->c_cflag, baud);
  /* Hardware flow control is outside the protocol (cleared by set_termios), so
   * the confirmed state keeps CRTSCTS clear too. */
  up->confirmed_cflag = termios->c_cflag & ~CRTSCTS;
  up->confirmed_baud = baud;
  up->cfg_baud = baud;
  up->cfg_dbit = dbit;
  up->cfg_parity = parity;
  up->cfg_sbit = sbit;
  WRITE_ONCE(up->io_failed, false);
  WRITE_ONCE(up->configured, true);
  /* CONFIG reopens the port, so the MCU state left by an earlier stop_rx is
   * stale. */
  atomic_set(&up->mcu_rx_stopped, 0);
  atomic_set(&up->rx_stop_pending, 0);
  atomic_set(&up->tx_empty_valid, 0);
  atomic_set(&up->rx_enabled,
             up->rx_registered && (termios->c_cflag & CREAD) != 0);
  atomic_set(&up->tx_enabled, 1);
  return 0;
}

/*
 * Session rebuild: after an MCU reset the port's configuration, flow control,
 * and TX queue state are all lost. CONFIG reopens the port and restores RX
 * reporting (spec 7.2), so replay CONFIG with the cached parameters and then
 * re-apply any STOP_TX / STOP_RX flow control requested by userspace. core
 * keeps the callback registered via register_rx, so no re-registration is
 * needed.
 *
 * Only ports still open as a tty are handled. If in-flight TX was aborted by
 * session rebuild/OTA queues_abort, tx_work calls mark_unknown, clearing
 * configured and the local TX/RX gates; as long as the tty is still open and
 * the cfg_* from the last successful CONFIG are valid, CONFIG is replayed here
 * and the local gates are restored, so the port does not stay stuck in "unknown
 * configuration" with all subsequent reads/writes failing.
 */
static int m5io_hub_uart_resync_port(struct m5io_hub_uart_port *up)
{
  struct device *dev = up->port.dev;
  bool was_unknown, tx_stopped, rx_stopped;
  int ret;

  if (!READ_ONCE(up->opened))
    return 0;

  mutex_lock(&up->config_lock);
  was_unknown = !READ_ONCE(up->configured);
  if (was_unknown && !READ_ONCE(up->cfg_baud)) {
    /* tty is open but no CONFIG has ever succeeded: nothing to replay. */
    mutex_unlock(&up->config_lock);
    return 0;
  }
  tx_stopped = atomic_read(&up->tx_hold) ||
               atomic_read(&up->mcu_tx_stopped);
  rx_stopped = atomic_read(&up->mcu_rx_stopped);

  ret = m5io_hub_uart_config_retry(up, up->cfg_baud, up->cfg_dbit,
                                   up->cfg_parity, up->cfg_sbit);
  if (ret) {
    /*
     * Replay failed: the result is uncertain, so leave configured unchanged
     * (configured ports stay true, unknown ones stay false) so the driver gets
     * another chance to replay when core retries the whole session.
     */
    mutex_unlock(&up->config_lock);
    dev_err(dev, "UART%u resync CONFIG failed: %d\n", up->bus, ret);
    return ret;
  }

  /* CONFIG reopened both directions; mark the MCU-side flow-control state
   * known, then replay as needed. */
  atomic_set(&up->mcu_tx_stopped, 0);
  atomic_set(&up->mcu_rx_stopped, 0);
  atomic_set(&up->tx_cmd_pending, M5IO_HUB_UART_TX_CMD_NONE);
  atomic_set(&up->rx_stop_pending, 0);
  atomic_set(&up->tx_empty_valid, 0);

  if (was_unknown) {
    /* CONFIG restored the hardware; reopen the local TX/RX gates using the last
     * confirmed termios. */
    WRITE_ONCE(up->configured, true);
    WRITE_ONCE(up->io_failed, false);
    atomic_set(&up->tx_enabled, 1);
    atomic_set(&up->rx_enabled,
               up->rx_registered && (up->confirmed_cflag & CREAD) != 0);
  }

  if (tx_stopped) {
    ret = m5io_hub_uart_stop_tx(up->mu->hub, up->bus);
    if (ret)
      dev_warn(dev, "UART%u resync STOP_TX failed: %d\n", up->bus, ret);
    else
      atomic_set(&up->mcu_tx_stopped, 1);
  }
  if (!ret && rx_stopped) {
    ret = m5io_hub_uart_stop_rx(up->mu->hub, up->bus);
    if (ret)
      dev_warn(dev, "UART%u resync STOP_RX failed: %d\n", up->bus, ret);
    else
      atomic_set(&up->mcu_rx_stopped, 1);
  }
  mutex_unlock(&up->config_lock);

  /* Pending data accumulated during the rebuild can now make progress. */
  if (atomic_read(&up->tx_pending))
    mod_delayed_work(system_wq, &up->tx_work, 0);
  return ret;
}

static int m5io_hub_uart_resync(struct device *dev)
{
  struct m5io_hub_uart *mu = dev_get_drvdata(dev);
  unsigned int index;
  int ret, first_err = 0;

  if (!mu)
    return 0;

  for (index = 0; index < M5IO_HUB_UART_NR; index++) {
    ret = m5io_hub_uart_resync_port(&mu->ports[index]);
    if (ret && !first_err)
      first_err = ret;
  }
  return first_err;
}

static const struct m5io_hub_resync_ops m5io_hub_uart_resync_ops = {
    .resync = m5io_hub_uart_resync,
};

static void m5io_hub_uart_set_termios(struct uart_port *port,
                                      struct ktermios *new_termios,
                                      const struct ktermios *old)
{
  struct m5io_hub_uart_port *up = m5io_hub_uart_from_port(port);
  unsigned int baud;
  int ret;

  baud = uart_get_baud_rate(port, new_termios, old, M5IO_HUB_UART_MIN_BAUD,
                            M5IO_HUB_UART_MAX_BAUD);
  mutex_lock(&up->config_lock);
  /*
   * The protocol is three-wire only (TX/RX/GND) and does not support RTS/CTS
   * hardware flow control (Profile CQ-05 §7.1); set_termios has no way to
   * return an errno, so clear CRTSCTS and warn, letting tcgetattr report flow
   * control as disabled while all other parameters are applied as usual.
   * IXON/IXOFF is software flow control implemented by the tty line discipline
   * and is unrelated to this.
   */
  if (new_termios->c_cflag & CRTSCTS) {
    dev_warn_ratelimited(port->dev,
                         "UART%u does not support RTS/CTS hardware flow control; disabling CRTSCTS\n",
                         up->bus);
    new_termios->c_cflag &= ~CRTSCTS;
  }
  if ((new_termios->c_cflag & CSIZE) != CS7 &&
      (new_termios->c_cflag & CSIZE) != CS8) {
    dev_warn(port->dev, "UART%u supports only CS7 and CS8\n", up->bus);
    ret = -EINVAL;
    goto restore;
  }
  if (new_termios->c_cflag & CMSPAR) {
    dev_warn(port->dev, "UART%u does not support mark/space parity\n",
             up->bus);
    ret = -EINVAL;
    goto restore;
  }

  ret = m5io_hub_uart_configure(up, new_termios, baud);
restore:
  if (ret) {
    /*
     * set_termios cannot return an errno: do not publish a rejected frame
     * format as the actual hardware state; restore the last confirmed
     * configuration (an unknown state stays closed).
     */
    const tcflag_t mask = CSIZE | PARENB | PARODD | CSTOPB | CMSPAR | CREAD;
    tcflag_t confirmed =
        up->confirmed_baud ? up->confirmed_cflag :
                             (old ? old->c_cflag : (CS8 | CREAD));
    unsigned int previous_baud = up->confirmed_baud ?
                                     up->confirmed_baud :
                                     (old ? tty_termios_baud_rate(old) :
                                            9600);

    new_termios->c_cflag = (new_termios->c_cflag & ~mask) |
                           (confirmed & mask);
    /* Hardware flow control is outside the protocol: the restore path must not
     * bring CRTSCTS back either. */
    new_termios->c_cflag &= ~CRTSCTS;
    tty_termios_encode_baud_rate(new_termios, previous_baud, previous_baud);
    uart_update_timeout(port, new_termios->c_cflag, previous_baud);
  }
  if (READ_ONCE(up->configured) && atomic_read(&up->tx_pending))
    mod_delayed_work(system_wq, &up->tx_work, 0);
  mutex_unlock(&up->config_lock);
  if (ret)
    dev_warn(port->dev, "UART%u configuration failed: %d\n", up->bus, ret);
}

static const char *m5io_hub_uart_type(struct uart_port *port)
{
  return M5IO_HUB_UART_NAME;
}

static void m5io_hub_uart_release_port(struct uart_port *port) {}

static int m5io_hub_uart_request_port(struct uart_port *port)
{
  return 0;
}

static void m5io_hub_uart_config_port(struct uart_port *port, int flags)
{
  if (flags & UART_CONFIG_TYPE)
    port->type = PORT_16550A;
}

static int m5io_hub_uart_verify_port(struct uart_port *port,
                                     struct serial_struct *ser)
{
  if (ser->type != PORT_UNKNOWN && ser->type != PORT_16550A)
    return -EINVAL;
  if (ser->baud_base && ser->baud_base < M5IO_HUB_UART_MIN_BAUD)
    return -EINVAL;
  return 0;
}

/*
 * No rs485_config / ioctl is provided: the Profile does not support RS-485
 * direction control, port->rs485_supported.flags has SER_RS485_ENABLED clear,
 * and serial_core's TIOCSRS485 returns -ENOTTY directly; without callbacks
 * there is no other way to enable it either.
 */
static const struct uart_ops m5io_hub_uart_ops = {
    .tx_empty = m5io_hub_uart_op_tx_empty,
    .set_mctrl = m5io_hub_uart_set_mctrl,
    .get_mctrl = m5io_hub_uart_get_mctrl,
    .stop_tx = m5io_hub_uart_op_stop_tx,
    .start_tx = m5io_hub_uart_op_start_tx,
    .stop_rx = m5io_hub_uart_op_stop_rx,
    .flush_buffer = m5io_hub_uart_flush_buffer,
    .enable_ms = m5io_hub_uart_enable_ms,
    .break_ctl = m5io_hub_uart_break_ctl,
    .startup = m5io_hub_uart_startup,
    .shutdown = m5io_hub_uart_shutdown,
    .set_termios = m5io_hub_uart_set_termios,
    .type = m5io_hub_uart_type,
    .release_port = m5io_hub_uart_release_port,
    .request_port = m5io_hub_uart_request_port,
    .config_port = m5io_hub_uart_config_port,
    .verify_port = m5io_hub_uart_verify_port,
};

static int m5io_hub_uart_register_port(struct platform_device *pdev,
                                       struct m5io_hub_uart *mu,
                                       unsigned int index)
{
  struct m5io_hub_uart_port *up = &mu->ports[index];
  struct uart_port *port = &up->port;
  int ret;

  port->dev = &pdev->dev;
  port->line = index;
  port->type = PORT_16550A;
  port->iotype = UPIO_MEM;
  port->fifosize = M5IO_HUB_UART_MAX_TX;
  port->flags = UPF_BOOT_AUTOCONF;
  port->ops = &m5io_hub_uart_ops;
  port->uartclk = M5IO_HUB_UART_MAX_BAUD * 16;
  spin_lock_init(&port->lock);
  mutex_init(&up->config_lock);
  INIT_DELAYED_WORK(&up->tx_work, m5io_hub_uart_tx_work);
  INIT_DELAYED_WORK(&up->tx_empty_work, m5io_hub_uart_tx_empty_work);
  atomic_set(&up->tx_empty_valid, 0);
  atomic_set(&up->tx_empty, 0);
  WRITE_ONCE(up->tx_empty_deadline, 0);
  atomic_set(&up->tx_enabled, 0);
  atomic_set(&up->tx_inflight, 0);
  atomic_set(&up->tx_pending, 0);
  atomic_set(&up->tx_cmd_pending, M5IO_HUB_UART_TX_CMD_NONE);
  atomic_set(&up->tx_hold, 0);
  atomic_set(&up->mcu_tx_stopped, 0);
  atomic_set(&up->rx_stop_pending, 0);
  atomic_set(&up->mcu_rx_stopped, 0);
  atomic_set(&up->rx_enabled, 0);
  up->mu = mu;
  /* DT reg=0/1 maps to API ports 1/2 (USART1/USART2); port 3 is driven
   * directly by hubdev. */
  up->bus = (u8)(index + 1);

  ret = uart_add_one_port(&m5io_hub_uart_driver, port);
  if (ret)
    return ret;
  up->registered = true;
  return 0;
}

static int m5io_hub_uart_probe(struct platform_device *pdev)
{
  struct device *dev = &pdev->dev;
  struct device_node *child;
  struct m5io_hub_uart *mu;
  struct m5io_hub *hub;
  bool seen[M5IO_HUB_UART_NR] = {false, false, false};
  unsigned int index;
  unsigned int registered = 0;
  u32 reg;
  int ret;

  hub = dev_get_drvdata(dev->parent);
  if (!hub)
    return -EPROBE_DEFER;

  mu = devm_kzalloc(dev, sizeof(*mu), GFP_KERNEL);
  if (!mu)
    return -ENOMEM;
  mu->hub = hub;
  platform_set_drvdata(pdev, mu);

  /* Register the session rebuild callback first, then register/init ports;
   * confirm at the end. */
  ret = m5io_hub_register_resync(hub, dev, &m5io_hub_uart_resync_ops);
  if (ret)
    return dev_err_probe(dev, ret, "failed to register session resync\n");

  if (of_get_child_count(dev->of_node)) {
    /*
     * Children present: only register serial@N nodes with status="okay"; if the
     * DT disables every child, do not fabricate a port from the parent's reg.
     */
    for_each_available_child_of_node(dev->of_node, child) {
      if (of_property_read_u32(child, "reg", &reg) ||
          reg >= M5IO_HUB_UART_NR) {
        dev_warn(dev, "ignoring UART child without valid reg\n");
        continue;
      }
      seen[reg] = true;
    }
  } else {
    /* Flat node (no bus child nodes): register one port from the node's reg
     * (default 0). */
    if (!of_property_read_u32(dev->of_node, "reg", &reg) &&
        reg < M5IO_HUB_UART_NR)
      seen[reg] = true;
    else
      seen[0] = true;
  }

  for (index = 0; index < M5IO_HUB_UART_NR; index++) {
    if (!seen[index])
      continue;
    ret = m5io_hub_uart_register_port(pdev, mu, index);
    if (ret)
      goto err_unregister;
    registered++;
  }
  if (!registered) {
    ret = -ENODEV;
    goto err_unregister;
  }

  ret = m5io_hub_session_confirm(hub, dev);
  if (ret)
    dev_dbg(dev, "session confirm skipped: %d\n", ret);

  dev_info(dev, "registered %u M5IO-HUB UART port(s)\n", registered);
  return 0;

err_unregister:
  while (index--) {
    struct m5io_hub_uart_port *up = &mu->ports[index];

    if (!up->registered)
      continue;
    cancel_delayed_work_sync(&up->tx_work);
    cancel_delayed_work_sync(&up->tx_empty_work);
    uart_remove_one_port(&m5io_hub_uart_driver, &up->port);
  }
  m5io_hub_unregister_resync(hub, dev);
  return ret;
}

static void m5io_hub_uart_remove(struct platform_device *pdev)
{
  struct m5io_hub_uart *mu = platform_get_drvdata(pdev);
  unsigned int index;

  if (!mu)
    return;
  /* Unregister the session rebuild callback first (waits for a running resync),
   * then tear down ports. */
  m5io_hub_unregister_resync(mu->hub, &pdev->dev);
  for (index = 0; index < M5IO_HUB_UART_NR; index++) {
    struct m5io_hub_uart_port *up = &mu->ports[index];

    if (!up->registered)
      continue;
    cancel_delayed_work_sync(&up->tx_work);
    cancel_delayed_work_sync(&up->tx_empty_work);
    uart_remove_one_port(&m5io_hub_uart_driver, &up->port);
    if (up->rx_registered) {
      m5io_hub_uart_unregister_rx(mu->hub, up->bus);
      up->rx_registered = false;
    }
    up->registered = false;
  }
}

static const struct of_device_id m5io_hub_uart_of_match[] = {
    {.compatible = "m5stack,m5io-hub-uart"},
    {},
};
MODULE_DEVICE_TABLE(of, m5io_hub_uart_of_match);

static struct platform_driver m5io_hub_uart_platform_driver = {
    .probe = m5io_hub_uart_probe,
    .remove = m5io_hub_uart_remove,
    .driver =
        {
            .name = M5IO_HUB_UART_NAME,
            .of_match_table = m5io_hub_uart_of_match,
        },
};

static int __init m5io_hub_uart_init(void)
{
  int ret;

  ret = uart_register_driver(&m5io_hub_uart_driver);
  if (ret)
    return ret;
  ret = platform_driver_register(&m5io_hub_uart_platform_driver);
  if (ret)
    uart_unregister_driver(&m5io_hub_uart_driver);
  return ret;
}
module_init(m5io_hub_uart_init);

static void __exit m5io_hub_uart_exit(void)
{
  platform_driver_unregister(&m5io_hub_uart_platform_driver);
  uart_unregister_driver(&m5io_hub_uart_driver);
}
module_exit(m5io_hub_uart_exit);

MODULE_DESCRIPTION("M5Stack M5IO-HUB virtual UART driver");
MODULE_LICENSE("GPL");
