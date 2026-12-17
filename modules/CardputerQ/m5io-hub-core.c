/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * M5Stack M5IO-HUB core driver
 *
 * Protocol references: DRAFT-M5STACK-M5IO-HUB-26 (v2 draft rev 26) and
 * DRAFT-M5STACK-M5IO-HUB-PROFILE-CQ-05 (Profile CQ-05 v1.32).
 * Frame formats, windows, ACK/qfree, guide frames, batches, READY and
 * FUNC/CH assignments are described at the top of m5io-hub-api.h; this file
 * implements only the state machine.
 *
 * Layering:
 *   1) Framework layer: spi_driver registration, struct m5io_hub handle, DT
 *      child device registration, hubdev misc.
 *   2) Serialization layer: TOKEN frames (3+LEN, request payload[0]=SUB /
 *      reply payload[0]=status), DATA frames (normal 4+LEN, guide/reply
 *      frames fixed at 5 B), CRC-8/ATM.
 *   3) Operation queue layer: two FIFOs, token_queue and data_queue. Each
 *      exported API call is serialized here as one TOKEN request or one DATA
 *      message, enqueued, and then blocks until completion (with timeout).
 *      DATA message frames are serialized at execution time at the window
 *      pace.
 *   4) TX/RX state machine layer: io_work and the HOST_READY thread dequeue
 *      operations and handle TOKEN TID allocation and reply matching, the
 *      DATA downlink window (one in-flight window per channel, per-frame
 *      ACK, status=5 resend, 30 s abandon notification, qfree backpressure),
 *      the DATA uplink window (two open + one pending-resume per channel,
 *      reassembly by (CH,PID), 1 s resend request), guide frame batch
 *      parsing and READY session rebuild; reads are driven by HOST_READY
 *      when an IRQ is available, otherwise polled by poll_work.
 *
 * Calling convention: all m5io_hub_* APIs exported by this file may sleep
 * (mutex, kvmalloc(GFP_KERNEL), wait_for_completion) and must be called from
 * sleepable process context. Callbacks such as uart_ops.stop_tx/start_tx/
 * tx_empty that may hold port->lock or run in atomic context must not call
 * these APIs directly; sub-drivers should bounce them through a workqueue.
 *
 * Receive callbacks (GPIO events, channel data) run in the process context
 * of io_work or the threaded IRQ while holding hub->spi_lock: they must be
 * short, must not block, and must not call m5io_hub_* APIs that wait for
 * receive completion.
 */

#include <linux/atomic.h>
#include <linux/build_bug.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/kfifo.h>
#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#include "m5io-hub.h"
#include "m5io-hub-uapi.h"

/* =====================================================================
 * Protocol internal constants (wire format documented in m5io-hub-api.h)
 * ===================================================================== */

/* Scratch buffers for one SPI exchange: sized to the protocol per-exchange limit (2048 B). */
#define M5IO_HUB_IO_BUF_SIZE      M5IO_HUB_XFER_MAX
/* Minimum bytes per CS exchange: covers the 9 B window used to detect a guide frame. */
#define M5IO_HUB_IO_READ_MIN      M5IO_HUB_XFER_MIN
#define M5IO_HUB_IO_MAX_XFERS     512U
#define M5IO_HUB_IO_MAX_BYTES     (64U * 1024U)

/* MISO uplink stream parser buffer: one read transaction is at most
 * M5IO_HUB_IO_BUF_SIZE bytes, and a residual partial frame must still fit. */
#define M5IO_HUB_RX_STREAM_MAX    4096U

/* One CS transaction carries at most 4 TOKEN requests (TID 0..3) and one DATA frame per channel. */
#define M5IO_HUB_TX_TOKEN_MAX     4U
#define M5IO_HUB_TX_DATA_MAX      4U

/* ACK / TOKEN reply queue depth: ACKs must always be able to queue and must never be blocked by DATA. */
#define M5IO_HUB_ACK_QUEUE_MAX    64U
#define M5IO_HUB_CTRL_QUEUE_MAX   16U

/* Per-message cap for uplink reassembly (protocol parameter table: 4096 B). */
#define M5IO_HUB_RX_MSG_CAP       M5IO_HUB_RX_MSG_MAX
/* Uplink window is dropped after 30 s without progress (same as the DATA message timeout). */
#define M5IO_HUB_RX_WIN_TIMEOUT_MS M5IO_HUB_DATA_TIMEOUT_MS

/* Session rebuild: SYS_VERSION polling budget and retry intervals. */
#define M5IO_HUB_SESSION_VERSION_TRIES   3U
#define M5IO_HUB_SESSION_VERSION_DELAY_MS 100U
#define M5IO_HUB_SESSION_CONFIRM_WAIT_MS 3000U
#define M5IO_HUB_SESSION_RETRY_MS        5000U
#define M5IO_HUB_SESSION_TIMEOUT_MS      15000U
/* Maximum registered sub-drivers snapshotted per session rebuild (currently 6 sub-drivers, with headroom). */
#define M5IO_HUB_RESYNC_SNAP_MAX         16U

/* Per-frame cap for CH10 log messages (Profile CQ-05 §12). */
#define M5IO_HUB_LOG_MAX_LEN M5IO_HUB_DATA_MAX_PAYLOAD

/* Profile §4.2: muxed pins at logical indices 17..26 default to native
 * peripheral mode on power-on/reset (the host exposes only 0..20, i.e.
 * 17..20). Transport rebuild also preserves the mode of these pins. */
#define M5IO_HUB_GPIO_MUX_NATIVE_FIRST 17U

/* Fixed length of simple FUNC=8 SYS replies. */
#define M5IO_HUB_SYS_SIMPLE_REPLY_LEN 1U

static_assert(M5IO_HUB_IO_BUF_SIZE >=
              (M5IO_HUB_TX_TOKEN_MAX * M5IO_HUB_TOKEN_MAX_FRAME_LEN),
          "IO buffer must hold four TOKEN requests");
static_assert(M5IO_HUB_RX_STREAM_MAX >=
              M5IO_HUB_IO_BUF_SIZE + M5IO_HUB_DATA_MAX_FRAME_LEN,
          "rx_stream must hold one full read transaction plus a partial frame");

/* =====================================================================
 * Data structures
 * ===================================================================== */

/* A queued TOKEN request: only the request is stored at enqueue time; the TID is allocated before transmission. */
struct m5io_hub_token_op {
    struct list_head node;
    u8 func;
    u8 sub; /* payload[0] */
    u8 payload[M5IO_HUB_TOKEN_MAX_PAYLOAD];
    u8 payload_len;
    u8 reply[M5IO_HUB_TOKEN_MAX_PAYLOAD];
    u8 reply_len;
    unsigned int timeout_ms;
    unsigned long deadline; /* enqueue time + timeout; queued ops can time out too */
    int status;             /* written by state machine: 0 on success, negative errno */
    struct completion done;
};

/* Pre-built small TX frame (DATA ACK / TOKEN reply). */
struct m5io_hub_tx_frame {
    struct list_head node;
    u16 len;
    u8 frame[M5IO_HUB_TOKEN_MAX_FRAME_LEN];
};

/* One downlink DATA message (one logical message = 1..N DATA frames). */
struct m5io_hub_data_op {
    struct list_head node;
    u8 chn;
    u8 chunk;        /* max payload bytes per frame */
    u16 frame_count; /* total frame count (0 means idle) */
    u16 base_seq;    /* channel SEQ of the first frame (6 bit) */
    unsigned int total_len;
    u8 *tx; /* raw payload from kvmalloc(total_len); frames are serialized at send time */
    /* Uplink reply data (reuses this window's PID): the message header
     * (e.g. I2C's {0xAB,addr,u16 rdlen}, ≤4 B) is staged in the core, while
     * message data streams directly into the caller's buffer, avoiding a
     * full reassembly buffer allocation for large messages. */
#define M5IO_HUB_DATA_RX_HDR_MAX 4U
    u8 rx_hdr[M5IO_HUB_DATA_RX_HDR_MAX];
    u8 rx_hdr_want;
    u8 rx_hdr_len;
    u8 *rx_data;
    unsigned int rx_data_cap;
    unsigned int rx_data_len;
    unsigned int rx_total; /* total uplink payload bytes received */
    bool rx_done;
    bool tx_ack_ok;
    /* SEQ dedup and resend-request state for uplink reply data */
    u8 rx_last_seq;
    bool rx_seq_valid;
    u8 rx_last_ack_kind;
    u8 rx_last_ack_status;
    u8 rx_last_qfree;
    u8 rx_resend_count;
    unsigned long rx_last_progress;
    unsigned long rx_last_resend;
    unsigned int timeout_ms;
    unsigned long deadline; /* enqueue time + timeout */
    int status;             /* written by state machine: 0 on success, negative errno */
    struct completion done;
};

/* Downlink DATA window (at most one in-flight window per channel at any time). */
struct m5io_hub_data_window {
    struct m5io_hub_data_op *op;
    u8 pid;
    u16 next_frame;     /* index of the next frame to send */
    u16 inflight_frame; /* index of the latest sent frame awaiting ACK */
    u8 inflight_sta;
    u8 inflight_seq;
    u16 inflight_payload_len;
    bool awaiting_ack;
    bool qfree_paused;
    u8 qfree;
    bool resend_pending; /* status=5 received: close old window -> allocate new PID -> resend unchanged */
    unsigned long progress_deadline; /* abandon after 30 s without progress */
};

/* Uplink message reassembly buffer. */
struct m5io_hub_rx_msg {
    u8 *buf;
    unsigned int len;
    unsigned int cap;
};

/* Uplink DATA windows: two open plus one pending-resume per channel. */
struct m5io_hub_rx_window {
    bool used;
    u8 pid;
    u8 last_seq;
    bool seq_valid;
    u8 last_ack_kind;
    u8 last_ack_status;
    u8 last_qfree;
    unsigned long last_progress;
    unsigned long last_resend;
    u8 resend_count;
    struct m5io_hub_rx_msg msg;
};

struct m5io_hub_rx_chan {
    struct m5io_hub_rx_window win[M5IO_HUB_DATA_NR_CHN_WINDOWS];
    struct m5io_hub_rx_window pending;
};

/* Session rebuild (READY=0) registry entry. */
struct m5io_hub_resync_member {
    struct list_head node;
    struct device *dev;
    const struct m5io_hub_resync_ops *ops;
    bool confirmed;
};

/* Read-only diagnostic counters (debugfs), zero extra cost by default. */
struct m5io_hub_dbg {
    atomic64_t token_tx;
    atomic64_t token_rx;
    atomic64_t token_timeout;
    atomic64_t data_frame_tx;
    atomic64_t data_frame_rx;
    atomic64_t ack_tx;
    atomic64_t ack_rx;
    atomic64_t ack_resend_req;
    atomic64_t ack_abandon;
    atomic64_t win_timeout;
    atomic64_t uplink_timeout;
    atomic64_t crc_resync;
    atomic64_t guide_rejected;
    atomic64_t guide_restart; /* a duplicate/invalid guide frame drops the whole batch */
    atomic64_t frame_discard;
    atomic64_t batch_overrun;
    atomic64_t event_rx;
    atomic64_t event_dropped; /* duplicate events not delivered again after dedup */
    atomic64_t session_resync;
    atomic64_t session_ready;
    atomic64_t ready0_rx;       /* READY=0 guide frame count (including duplicate/bad) */
    atomic64_t ready0_triggers; /* number of session rebuilds triggered by READY=0 */
    atomic64_t ready0_dup;      /* number of READY=0 frames with duplicate SEQ that still triggered a rebuild */
    atomic64_t log_rx;
};

struct m5io_hub {
    struct device *dev;
    struct spi_device *spi;
    int irq;
    bool irq_from_of;

    /* TOKEN operation queue */
    struct mutex token_lock;
    struct list_head token_queue;

    /* DATA operation queue; the two queues are separate and the state machine advances each at its own window pace */
    struct mutex data_lock;
    struct list_head data_queue;
    u8 data_seq[M5IO_HUB_CHN_MAX + 1]; /* per-channel 6 bit SEQ allocator */

    /* TOKEN TID pool: 0..3 */
    struct mutex tid_lock;
    unsigned long tid_busy;
    unsigned long tid_quarantine_until[M5IO_HUB_TOKEN_NR_TIDS];

    /* Channel uplink message callbacks (UART/IR etc.) */
    struct mutex chn_lock;
    m5io_hub_chn_data_handler_t chn_handler[M5IO_HUB_CHN_MAX + 1];
    void *chn_handler_data[M5IO_HUB_CHN_MAX + 1];

    /* GPIO interrupt event callbacks: registered per logical pin */
    struct mutex gpio_irq_lock;
    m5io_hub_gpio_irq_handler_t gpio_irq_handler[M5IO_HUB_NGPIO];
    void *gpio_irq_data[M5IO_HUB_NGPIO];
    u16 event_last_seq;
    bool event_seq_valid;

    /* SPI TX/RX state machine */
    struct mutex spi_lock; /* serializes all SPI transactions (shared by state machine and OTA) */
    struct work_struct io_work;
    struct delayed_work timeout_work;
    struct delayed_work poll_work;
    bool poll_enabled;
    bool sm_ready;
    bool removing;
    atomic_t host_ready;
    u8 *io_tx_buf;
    u8 *io_rx_buf;
    unsigned int io_last_bytes;

    /* Pending small frames: ACKs first, then TOKEN replies/requests */
    struct list_head ack_queue;
    unsigned int ack_queue_len;
    struct list_head ctrl_queue;
    unsigned int ctrl_queue_len;

    /* Downlink windows and PID pool */
    struct m5io_hub_data_window data_win[M5IO_HUB_CHN_MAX + 1];
    /* PID of the most recently timed-out/abandoned window; receiving status=5 for that PID sends one more abandon notification. */
    u8 abandoned_pid[M5IO_HUB_CHN_MAX + 1];
    unsigned long abandoned_at[M5IO_HUB_CHN_MAX + 1];
    u8 pid_used;  /* bit n = PID n allocated */
    u8 pid_next;  /* round-robin allocation cursor */
    struct {
        struct m5io_hub_token_op *op;
        unsigned long deadline;
    } token_slot[M5IO_HUB_TOKEN_NR_TIDS];

    /*
     * FUNC=3 SPI_CONFIG cache (one per bus): the last configuration
     * acknowledged by the MCU. m5io_hub_spi_transfer() sends SPI_CONFIG only
     * when the desired configuration differs from the cache. Any event that
     * may make the MCU lose its configuration invalidates the cache: session
     * rebuild/OTA/unload (queues_abort), SPI_RESET, SPI_CONFIG failure. The
     * cache does not depend on the READY bit; after an MCU reset, queues_abort
     * always runs first. Read and written only in caller context, serialized
     * by spi_cfg_lock.
     */
    struct mutex spi_cfg_lock;
    struct {
        bool valid;
        u8 mode;
        u8 datasize;
        u16 clk_khz;
    } spi_cfg[4];

    /* Uplink window state (two open + one pending per channel) */
    struct m5io_hub_rx_chan rx_chan[M5IO_HUB_CHN_MAX + 1];

    /* MISO uplink stream parser: frames may span transactions; rx_stream holds at most one read transaction plus a partial frame */
    u8 rx_stream[M5IO_HUB_RX_STREAM_MAX];
    u16 rx_stream_len;
    /* Current parse position relative to the start of this CS transaction (for guide frame 9 B window detection). */
    int txn_pos;
    /* Global guide frame SEQ (4 bit) and the remaining batch bytes it declares. */
    u8 guide_seq;
    bool guide_seq_valid;
    u16 batch_bytes_left;
    bool batch_active;
    bool batch_end_pending; /* batch just finished; recheck for leftovers after the current frame is consumed from rx_stream */
    bool rx_discard;

    /* Session rebuild (READY) state */
    struct mutex session_lock;
    /* serializes running sub-driver resync callbacks against unregister_resync (which frees members). */
    struct mutex resync_lock;
    struct list_head session_members;
    unsigned int session_member_count;
    unsigned int session_confirmed_count;
    struct workqueue_struct *session_wq;
    struct delayed_work session_work;
    wait_queue_head_t session_wait;
    unsigned int session_gen; /* incremented after each session rebuild so waiters can detect progress */
    bool session_running;
    bool session_started;
    bool session_ready;   /* set true after SYS_M5HUB_READY succeeds */
    bool session_first;   /* first probe session: waits for sub-driver confirm */
    bool needs_resync;    /* pending-rebuild flag detected from READY=0 */
    bool session_again;   /* forced rebuild requested while one is running: run another round afterwards */
    unsigned long session_last_try;
    /*
     * Timestamp (ktime, 0=none) of the last READY=0-triggered rebuild and the
     * duration of the last rebuild / readiness detection, for debugfs acceptance
     * statistics only; writers use WRITE_ONCE, readers use READ_ONCE.
     */
    ktime_t ready0_at;
    u64 last_resync_ms;
    u64 last_detect_ms;

    /* Last successful SYS_VERSION result (for debugfs acceptance, protected by session_lock). */
    struct m5io_hub_sys_info sys_info;
    bool sys_info_valid;

    /*
     * Last successfully applied hubdev funMode state: replayed from here on
     * session rebuild before the gpio sub-driver's resync skips pins owned by
     * native peripherals.
     */
    struct mutex gpio_fun_mode_lock;
    unsigned long gpio_fun_mode_set;
    u8 gpio_fun_mode[M5IO_HUB_NGPIO];

    /* OTA / maintenance mode: all other APIs return -EBUSY while held */
    struct mutex ota_lock;
    bool ota_active;
    struct task_struct *bus_owner;
    atomic_t active_apis;
    wait_queue_head_t api_wait;
    struct completion ota_ready; /* HOST_READY interrupt wakes IAP command waiters */

    /* hubdev: generic userspace entry point (OTA / GPIO funMode / UART3), /dev/m5io-hubdev */
    struct miscdevice hubdev_misc;
    char hubdev_misc_name[32];
    bool hubdev_open;             /* single-instance open flag (mutual exclusion) */
    struct mutex hubdev_lock;     /* protects the open flag and UART3 file state */

    /* UART3 userspace bridge (port 3 / DATA CH11, bypasses the tty sub-driver) */
    struct kfifo uart3_fifo;      /* 4 KiB, power of two */
    spinlock_t uart3_fifo_lock;   /* protects concurrency between RX callback and RECV/STATUS */
    wait_queue_head_t uart3_wait; /* RECV blocking wait */
    bool uart3_rx_registered;
    bool uart3_configured;        /* set after a successful CONFIG, cleared on RESET/release */
    atomic_t uart3_rx_overflow;   /* cumulative bytes dropped on overflow */

    /* Read-only diagnostics (debugfs), zero cost by default */
    struct m5io_hub_dbg dbg;
    struct dentry *dbg_dir;
};

static_assert(M5IO_HUB_CHN_MAX <= 30, "channel mask assumptions");
static_assert(M5IO_HUB_NGPIO <= 32, "gpio irq table");

/* GPIO logical index table: defined and exported here; sub-drivers use it without redefining it. */
const char *const m5io_hub_gpio_names[M5IO_HUB_NGPIO] = {
    "GPIO1", "GPIO2", "GPIO3", "LED1", "LED2", "LED3", "SD_DET",
    "MIC_EN", "CAMERA_EN", "GROVE1_EN", "SD_EN", "AMP_EN", "QWIIC_EN",
    "HAT_EN", "GROVE2_EN", "MIC_SW", "LCD_KEY_RST", "UART1TX-GPIO",
    "UART1RX-GPIO", "I2C2SCL-GPIO", "I2C2SDA-GPIO",
};
EXPORT_SYMBOL_GPL(m5io_hub_gpio_names);

static void m5io_hub_kick_io(struct m5io_hub *hub);
static void m5io_hub_rx_win_clear(struct m5io_hub_rx_window *win);
static void m5io_hub_session_trigger(struct m5io_hub *hub, bool force);
static void m5io_hub_sm_abort(struct m5io_hub *hub, int error);
static void m5io_hub_queues_abort(struct m5io_hub *hub, int error);
static int m5io_hub_gpio_fun_mode_replay(struct m5io_hub *hub);

/* =====================================================================
 * CRC-8/ATM and frame serialization
 * ===================================================================== */

static u8 m5io_hub_crc8(const u8 *data, unsigned int len)
{
    u8 crc = 0x00;
    unsigned int i;
    unsigned int bit;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (bit = 0; bit < 8; bit++)
            crc = (crc & 0x80U) ? (u8)((crc << 1) ^ 0x07U) :
                          (u8)(crc << 1);
    }
    return crc;
}

/* TOKEN frame: byte0=TYPE|TID|FUNC<<3, byte1=LEN, payload, CRC. */
static unsigned int m5io_hub_token_frame_build(u8 *frame, u8 tid, u8 func,
                           const u8 *payload, u8 len)
{
    frame[0] = (u8)(M5IO_HUB_FRAME_TYPE_TOKEN |
            ((tid & M5IO_HUB_TOKEN_TID_MASK)
             << M5IO_HUB_TOKEN_TID_SHIFT) |
            ((func & M5IO_HUB_TOKEN_FUNC_MASK)
             << M5IO_HUB_TOKEN_FUNC_SHIFT));
    frame[1] = len;
    if (len && payload)
        memcpy(&frame[2], payload, len);
    frame[2 + len] = m5io_hub_crc8(frame, 2U + len);
    return 3U + len;
}

/* Normal DATA frame: byte0=CHN|PID|TYPE, byte1=STA|SEQ, byte2=LEN. */
static unsigned int m5io_hub_data_frame_build(u8 *frame, u8 chn, u8 pid,
                          u8 seq, u8 sta,
                          const u8 *payload, u8 len)
{
    frame[0] = (u8)(M5IO_HUB_FRAME_TYPE_DATA |
            ((pid & M5IO_HUB_DATA_PID_MASK)
             << M5IO_HUB_DATA_PID_SHIFT) |
            ((chn & M5IO_HUB_DATA_CHN_MASK)
             << M5IO_HUB_DATA_CHN_SHIFT));
    frame[1] = (u8)(((sta & 0x3U) << M5IO_HUB_DATA_STA_SHIFT) |
            (seq & M5IO_HUB_DATA_SEQ_MASK));
    frame[2] = len;
    if (len && payload)
        memcpy(&frame[3], payload, len);
    frame[3 + len] = m5io_hub_crc8(frame, 3U + len);
    return 4U + len;
}

/*
 * DATA reply frame (STA=3): fixed 5 B, byte2=kind|status, byte3=qfree, CRC
 * covers byte0..3.
 *
 * Note: the vector "09 C0 00 FF / 0x62" in DRAFT-26 appendix A/B.1 is a
 * document typo: recomputing with the CRC-8/ATM algorithm in spec 6.5
 * (poly 0x07, init 0x00) gives 0xD8. The other vectors in the same table
 * (09 C0 80 FF -> 0x6E, 39 47 09 00 -> 0x22, 09 50 12 00 -> 0xFF, etc.)
 * all match. This implementation follows the 6.5 algorithm.
 */
static unsigned int m5io_hub_ack_frame_build(u8 *frame, u8 chn, u8 pid,
                         u8 seq, u8 kind, u8 status,
                         u8 qfree)
{
    frame[0] = (u8)(M5IO_HUB_FRAME_TYPE_DATA |
            ((pid & M5IO_HUB_DATA_PID_MASK)
             << M5IO_HUB_DATA_PID_SHIFT) |
            ((chn & M5IO_HUB_DATA_CHN_MASK)
             << M5IO_HUB_DATA_CHN_SHIFT));
    frame[1] = (u8)((M5IO_HUB_DATA_STA_ACK << M5IO_HUB_DATA_STA_SHIFT) |
            (seq & M5IO_HUB_DATA_SEQ_MASK));
    frame[2] = (u8)((kind ? M5IO_HUB_ACK_KIND_BIT : 0) |
            (status & M5IO_HUB_ACK_STATUS_MASK));
    frame[3] = qfree;
    frame[4] = m5io_hub_crc8(frame, 4);
    return M5IO_HUB_ACK_FRAME_LEN;
}

/* Map protocol status to errno. */
static int m5io_hub_status_to_errno(u8 status)
{
    switch (status) {
    case M5IO_HUB_STATUS_OK:
        return 0;
    case M5IO_HUB_STATUS_INPROGRESS:
        return -EINPROGRESS;
    case M5IO_HUB_STATUS_EOPNOTSUPP:
        return -EOPNOTSUPP;
    case M5IO_HUB_STATUS_EINVAL:
        return -EINVAL;
    case M5IO_HUB_STATUS_BUSY:
        return -EBUSY;
    case M5IO_HUB_STATUS_EIO:
        return -EIO;
    default:
        return -EPROTO;
    }
}

/* =====================================================================
 * TOKEN windows (TID pool)
 * ===================================================================== */

static int m5io_hub_tid_alloc(struct m5io_hub *hub)
{
    int tid;

    mutex_lock(&hub->tid_lock);
    for (tid = 0; tid < (int)M5IO_HUB_TOKEN_NR_TIDS; tid++) {
        if (!test_bit(tid, &hub->tid_busy)) {
            set_bit(tid, &hub->tid_busy);
            hub->tid_quarantine_until[tid] = 0;
            mutex_unlock(&hub->tid_lock);
            return tid;
        }
    }
    mutex_unlock(&hub->tid_lock);
    return -EBUSY;
}

static void m5io_hub_tid_release(struct m5io_hub *hub, int tid)
{
    if (tid < 0 || tid >= (int)M5IO_HUB_TOKEN_NR_TIDS)
        return;
    mutex_lock(&hub->tid_lock);
    hub->token_slot[tid].op = NULL;
    hub->token_slot[tid].deadline = 0;
    clear_bit(tid, &hub->tid_busy);
    hub->tid_quarantine_until[tid] = 0;
    mutex_unlock(&hub->tid_lock);
}

static void m5io_hub_tid_quarantine(struct m5io_hub *hub, int tid)
{
    if (tid < 0 || tid >= (int)M5IO_HUB_TOKEN_NR_TIDS)
        return;
    mutex_lock(&hub->tid_lock);
    hub->token_slot[tid].op = NULL;
    hub->token_slot[tid].deadline = 0;
    hub->tid_quarantine_until[tid] =
        jiffies + msecs_to_jiffies(M5IO_HUB_TID_QUARANTINE_MS);
    mutex_unlock(&hub->tid_lock);
}

/* =====================================================================
 * DATA windows and PID pool (downlink)
 * ===================================================================== */

static int m5io_hub_pid_alloc(struct m5io_hub *hub)
{
    unsigned int i;
    unsigned int pid;

    for (i = 0; i < M5IO_HUB_DATA_NR_WINDOWS; i++) {
        pid = (hub->pid_next + i) % M5IO_HUB_DATA_NR_WINDOWS;
        if (!(hub->pid_used & BIT(pid))) {
            hub->pid_used |= BIT(pid);
            hub->pid_next = (u8)((pid + 1) % M5IO_HUB_DATA_NR_WINDOWS);
            return (int)pid;
        }
    }
    return -EBUSY;
}

static void m5io_hub_pid_free(struct m5io_hub *hub, u8 pid)
{
    if (pid >= M5IO_HUB_DATA_NR_WINDOWS)
        return;
    hub->pid_used &= (u8)~BIT(pid);
}

/*
 * Used only by the resend request path: release the old PID and allocate a
 * different new PID (protocol 8.3 requires a resend frame to change only the
 * PID, and the receiver resumes the pending window on the first frame with the
 * new PID). In the extreme case where all 4 windows are busy, fall back to the
 * old PID (the receiver can still deduplicate by SEQ).
 */
static int m5io_hub_pid_alloc_other(struct m5io_hub *hub, u8 old)
{
    unsigned int i;

    m5io_hub_pid_free(hub, old);
    for (i = 1; i < M5IO_HUB_DATA_NR_WINDOWS; i++) {
        u8 pid = (u8)((old + i) % M5IO_HUB_DATA_NR_WINDOWS);

        if (!(hub->pid_used & BIT(pid))) {
            hub->pid_used |= BIT(pid);
            hub->pid_next = (u8)((pid + 1U) % M5IO_HUB_DATA_NR_WINDOWS);
            return (int)pid;
        }
    }
    hub->pid_used |= BIT(old);
    return (int)old;
}

static void m5io_hub_data_win_clear(struct m5io_hub_data_window *win)
{
    memset(win, 0, sizeof(*win));
    win->qfree = 255;
}

static void m5io_hub_data_op_complete(struct m5io_hub_data_op *op, int status)
{
    if (!op)
        return;
    op->status = status;
    complete(&op->done);
}

/* Release a downlink window (without completing the op; the caller decides status). */
static void m5io_hub_data_win_release(struct m5io_hub *hub,
                      struct m5io_hub_data_window *win)
{
    struct m5io_hub_data_op *op = win->op;

    if (win->pid < M5IO_HUB_DATA_NR_WINDOWS)
        m5io_hub_pid_free(hub, win->pid);
    m5io_hub_data_win_clear(win);
    if (op)
        op->frame_count = 0;
}

/* Complete the op and release the window. */
static void m5io_hub_data_win_complete(struct m5io_hub *hub,
                       struct m5io_hub_data_window *win,
                       int status)
{
    struct m5io_hub_data_op *op = win->op;

    if (!op)
        return;
    m5io_hub_data_win_release(hub, win);
    m5io_hub_data_op_complete(op, status);
}

/* Completion check for a downlink window: TX side received COMPLETE, and (if needed) all uplink data has been received. */
static void m5io_hub_data_win_try_complete(struct m5io_hub *hub,
                       struct m5io_hub_data_window *win)
{
    struct m5io_hub_data_op *op = win->op;

    if (!op)
        return;
    if (!op->tx_ack_ok)
        return;
    if ((op->rx_hdr_want || op->rx_data_cap) && !op->rx_done)
        return;
    m5io_hub_data_win_complete(hub, win, 0);
}

/* =====================================================================
 * Operation queue layer
 * ===================================================================== */

static bool m5io_hub_token_op_cancel(struct m5io_hub *hub,
                     struct m5io_hub_token_op *op)
{
    bool removed = false;

    mutex_lock(&hub->token_lock);
    if (!list_empty(&op->node)) {
        list_del_init(&op->node);
        removed = true;
    }
    mutex_unlock(&hub->token_lock);
    return removed;
}

static bool m5io_hub_data_op_cancel(struct m5io_hub *hub,
                    struct m5io_hub_data_op *op)
{
    bool removed = false;

    mutex_lock(&hub->data_lock);
    if (!list_empty(&op->node)) {
        list_del_init(&op->node);
        removed = true;
    }
    mutex_unlock(&hub->data_lock);
    return removed;
}

/* Submit one TOKEN request and wait for completion.
 * @sub is payload[0] (partition sub-command code); @params/@params_len are the parameters after it. */
static int m5io_hub_token_submit(struct m5io_hub *hub, u8 func, u8 sub,
                 const u8 *params, u8 params_len, u8 *reply,
                 u8 reply_cap, u8 *reply_len)
{
    struct m5io_hub_token_op *op;
    unsigned long wait;
    int ret;

    if (!hub || !hub->spi)
        return -ENODEV;
    if (params_len > M5IO_HUB_TOKEN_MAX_PAYLOAD - 1U ||
        (params_len && !params))
        return -EINVAL;
    if (reply_len)
        *reply_len = 0;

    op = kzalloc(sizeof(*op), GFP_KERNEL);
    if (!op)
        return -ENOMEM;
    init_completion(&op->done);
    INIT_LIST_HEAD(&op->node);
    op->func = func;
    op->sub = sub;
    op->payload[0] = sub;
    if (params_len)
        memcpy(&op->payload[1], params, params_len);
    op->payload_len = (u8)(params_len + 1U);
    op->timeout_ms = M5IO_HUB_TOKEN_TIMEOUT_MS;
    op->deadline = jiffies + msecs_to_jiffies(op->timeout_ms);

    mutex_lock(&hub->token_lock);
    list_add_tail(&op->node, &hub->token_queue);
    mutex_unlock(&hub->token_lock);
    m5io_hub_kick_io(hub);

    wait = wait_for_completion_timeout(&op->done,
                       msecs_to_jiffies(op->timeout_ms));
    if (!wait) {
        if (m5io_hub_token_op_cancel(hub, op)) {
            /* State machine has not picked it up yet: reclaim it directly. */
            kfree(op);
            return -ETIMEDOUT;
        }
        /* State machine already took it; by contract it must eventually complete the op. */
        wait_for_completion(&op->done);
    }

    ret = op->status;
    if (!ret && reply) {
        u8 copy_len = min_t(u8, op->reply_len, reply_cap);

        if (copy_len)
            memcpy(reply, op->reply, copy_len);
        if (reply_len)
            *reply_len = copy_len;
    }
    kfree(op);
    return ret;
}

/* Submit one downlink DATA message and wait for completion.
 *
 * The 1..N DATA frames of the message are serialized at send time at the
 * window pace. If the channel's reply data reuses this window's PID
 * (CH1..CH6), @rx_hdr/@rx_hdr_want receive the message header (staged in the
 * core, up to 4 B), and @rx_data/@rx_data_cap receive the message data
 * (written directly into the caller's buffer as a stream, not reassembled as a
 * whole, so an I2C 64 KiB read does not allocate another reassembly buffer).
 * Completion condition: the TX side received the COMPLETE ACK, and when needed
 * the last uplink data frame has been received. */
static int m5io_hub_data_submit(struct m5io_hub *hub, u8 chn,
                const void *tx, unsigned int len,
                unsigned int chunk, u8 *rx_hdr, u8 rx_hdr_want,
                u8 *rx_data, unsigned int rx_data_cap,
                unsigned int *rx_total, unsigned int timeout_ms)
{
    struct m5io_hub_data_op *op;
    unsigned long wait;
    int ret;

    if (!hub || !hub->spi)
        return -ENODEV;
    if (chn < 1 || chn > M5IO_HUB_CHN_MAX || !len || !tx)
        return -EINVAL;
    if (!chunk || chunk > M5IO_HUB_DATA_MAX_PAYLOAD)
        return -EINVAL;
    if (rx_hdr_want > M5IO_HUB_DATA_RX_HDR_MAX || (rx_hdr_want && !rx_hdr))
        return -EINVAL;
    if (rx_data_cap && !rx_data)
        return -EINVAL;
    if (rx_total)
        *rx_total = 0;

    op = kzalloc(sizeof(*op), GFP_KERNEL);
    if (!op)
        return -ENOMEM;
    init_completion(&op->done);
    INIT_LIST_HEAD(&op->node);
    op->chn = chn;
    op->chunk = (u8)chunk;
    op->total_len = len;
    op->frame_count = (u16)DIV_ROUND_UP(len, chunk);
    op->timeout_ms = timeout_ms;
    op->deadline = jiffies + msecs_to_jiffies(timeout_ms);
    op->rx_hdr_want = rx_hdr_want;
    op->rx_data = rx_data;
    op->rx_data_cap = rx_data_cap;
    op->base_seq = hub->data_seq[chn];

    op->tx = kvmalloc(len, GFP_KERNEL);
    if (!op->tx) {
        kfree(op);
        return -ENOMEM;
    }
    memcpy(op->tx, tx, len);

    /* Per-channel SEQ is maintained by the sender: +1 per normal DATA frame sent, wrapping at 6 bit. */
    hub->data_seq[chn] = (u8)((op->base_seq + op->frame_count) &
                   M5IO_HUB_DATA_SEQ_MASK);

    mutex_lock(&hub->data_lock);
    list_add_tail(&op->node, &hub->data_queue);
    mutex_unlock(&hub->data_lock);
    m5io_hub_kick_io(hub);

    wait = wait_for_completion_timeout(&op->done,
                       msecs_to_jiffies(timeout_ms));
    if (!wait) {
        if (m5io_hub_data_op_cancel(hub, op)) {
            kvfree(op->tx);
            kfree(op);
            return -ETIMEDOUT;
        }
        wait_for_completion(&op->done);
    }

    ret = op->status;
    if (!ret && rx_total)
        *rx_total = op->rx_total;
    if (!ret && rx_hdr_want)
        memcpy(rx_hdr, op->rx_hdr, rx_hdr_want);

    kvfree(op->tx);
    kfree(op);
    return ret;
}

/* =====================================================================
 * Queue abort (OTA takeover / unload / session rebuild)
 * ===================================================================== */

static void m5io_hub_queues_abort(struct m5io_hub *hub, int error)
{
    struct m5io_hub_token_op *top;
    struct m5io_hub_token_op *tmp_t;
    struct m5io_hub_data_op *dop;
    struct m5io_hub_data_op *tmp_d;
    LIST_HEAD(tokens);
    LIST_HEAD(datas);

    /* MCU may have reset or is about to be taken over: delivered SPI configuration is no longer trusted. */
    mutex_lock(&hub->spi_cfg_lock);
    memset(hub->spi_cfg, 0, sizeof(hub->spi_cfg));
    mutex_unlock(&hub->spi_cfg_lock);

    mutex_lock(&hub->token_lock);
    list_splice_init(&hub->token_queue, &tokens);
    mutex_unlock(&hub->token_lock);

    mutex_lock(&hub->data_lock);
    list_splice_init(&hub->data_queue, &datas);
    mutex_unlock(&hub->data_lock);

    list_for_each_entry_safe(top, tmp_t, &tokens, node) {
        list_del_init(&top->node);
        top->status = error;
        complete(&top->done);
    }
    list_for_each_entry_safe(dop, tmp_d, &datas, node) {
        list_del_init(&dop->node);
        m5io_hub_data_op_complete(dop, error);
    }

    /* Operations already popped by the state machine must also be finished, otherwise callers never complete. */
    m5io_hub_sm_abort(hub, error);
}

/* =====================================================================
 * Pending small frame queues (DATA ACK / TOKEN reply)
 *
 * Rule: ack_queue / ctrl_queue are accessed only while holding hub->spi_lock;
 * ACKs have the highest priority and must never be starved by DATA/TOKEN
 * requests.
 * ===================================================================== */

static void m5io_hub_tx_frame_list_free(struct list_head *list)
{
    struct m5io_hub_tx_frame *frame;
    struct m5io_hub_tx_frame *tmp;

    list_for_each_entry_safe(frame, tmp, list, node) {
        list_del(&frame->node);
        kfree(frame);
    }
}

static void m5io_hub_tx_queue_flush(struct m5io_hub *hub)
{
    m5io_hub_tx_frame_list_free(&hub->ack_queue);
    m5io_hub_tx_frame_list_free(&hub->ctrl_queue);
    hub->ack_queue_len = 0;
    hub->ctrl_queue_len = 0;
}

/* Enqueue a DATA reply frame (STA=3, fixed 5 B). Caller holds spi_lock. */
static void m5io_hub_ack_enqueue(struct m5io_hub *hub, u8 chn, u8 pid,
                 u8 seq, u8 kind, u8 status, u8 qfree)
{
    struct m5io_hub_tx_frame *frame;

    if (hub->ack_queue_len >= M5IO_HUB_ACK_QUEUE_MAX) {
        dev_warn_ratelimited(hub->dev, "ACK queue full, dropping ACK\n");
        return;
    }
    frame = kmalloc(sizeof(*frame), GFP_ATOMIC);
    if (!frame) {
        dev_warn_ratelimited(hub->dev, "no memory for DATA ACK\n");
        return;
    }
    frame->len = (u16)m5io_hub_ack_frame_build(frame->frame, chn, pid, seq,
                           kind, status, qfree);
    list_add_tail(&frame->node, &hub->ack_queue);
    hub->ack_queue_len++;
    atomic64_inc(&hub->dbg.ack_tx);
}

/* Enqueue a pre-built TOKEN frame (event reply etc.). Caller holds spi_lock. */
static void m5io_hub_ctrl_enqueue(struct m5io_hub *hub, const u8 *frame,
                  u16 len)
{
    struct m5io_hub_tx_frame *item;

    if (hub->ctrl_queue_len >= M5IO_HUB_CTRL_QUEUE_MAX) {
        dev_warn_ratelimited(hub->dev, "TOKEN ctrl queue full, dropping\n");
        return;
    }
    item = kmalloc(sizeof(*item), GFP_ATOMIC);
    if (!item) {
        dev_warn_ratelimited(hub->dev, "no memory for TOKEN response\n");
        return;
    }
    item->len = len;
    memcpy(item->frame, frame, len);
    list_add_tail(&item->node, &hub->ctrl_queue);
    hub->ctrl_queue_len++;
}

/* Saturate a byte count to 8 bit (qfree field). */
static u8 m5io_hub_qfree_sat(unsigned int bytes)
{
    return bytes > 255U ? 255U : (u8)bytes;
}

/* =====================================================================
 * RX: TOKEN frames (replies / events)
 * ===================================================================== */

struct m5io_hub_token_expect {
    u8 func;
    u8 sub;
    u8 reply_len; /* LEN of a successful reply (including payload[0]=status) */
};

/*
 * Successful reply length table (Profile CQ-05 §13 command summary). Failure
 * replies contain only the status byte per spec (LEN=1), so the length is
 * validated only when status==0.
 *
 * Every command in the table has a **fixed-length** reply (the "success reply
 * LEN" column in Profile §13): GPIO digitalRead/funMode, SPI_FLUSH,
 * UART_CONFIG/IS_TX_EMPTY, PWM_CONFIG, IR_CONFIG and SYS_VERSION are all
 * fixed-length; bulk data for I2C/UART/SPI/IR uses the DATA channel and does
 * not go through TOKEN replies, so no command here has a variable-length
 * reply. A table hit requires the exact LEN; a mismatch is treated as -EPROTO.
 *
 * Commands not listed here (pinMode/digitalWrite/.../SYS_M5HUB_READY etc.)
 * also report LEN=1 on success per Profile §13, but accept any reply with
 * LEN >= 1 so an unregistered future command is not misclassified as a
 * protocol error.
 */
static const struct m5io_hub_token_expect m5io_hub_token_expects[] = {
    {M5IO_HUB_FUNC_GPIO, M5IO_HUB_GPIO_SUB_DIGITAL_READ, 2},
    {M5IO_HUB_FUNC_GPIO, M5IO_HUB_GPIO_SUB_FUN_MODE, 3},
    {M5IO_HUB_FUNC_SPI, M5IO_HUB_SPI_SUB_FLUSH, 4},
    {M5IO_HUB_FUNC_UART, M5IO_HUB_UART_SUB_CONFIG, 9},
    {M5IO_HUB_FUNC_UART, M5IO_HUB_UART_SUB_IS_TX_EMPTY, 2},
    {M5IO_HUB_FUNC_PWM, M5IO_HUB_PWM_SUB_CONFIG, 3},
    {M5IO_HUB_FUNC_IR, M5IO_HUB_IR_SUB_CONFIG, 4},
    {M5IO_HUB_FUNC_SYS, M5IO_HUB_SYS_SUB_VERSION,
     M5IO_HUB_SYS_VERSION_REPLY_LEN},
};

/* Return true and write expect on a successful-reply length table hit; return false if unregistered. */
static bool m5io_hub_token_expect_len(u8 func, u8 sub, u8 *expect)
{
    unsigned int i;

    for (i = 0; i < ARRAY_SIZE(m5io_hub_token_expects); i++) {
        if (m5io_hub_token_expects[i].func == func &&
            m5io_hub_token_expects[i].sub == sub) {
            *expect = m5io_hub_token_expects[i].reply_len;
            return true;
        }
    }
    return false;
}

/*
 * FUNC=7 spontaneous events (MCU->SoC). Payload {u8 pin, u16 seq} (LEN=3,
 * TID=0). Dedup: only the latest u16 seq is kept; a duplicate seq is no longer
 * delivered to the application, but a TOKEN reply is still required (otherwise
 * the MCU resends up to its limit and then drops the event). Reply contents:
 * FUNC=7, TID=0, LEN=1, payload={0}.
 * Order: deliver the callback first, then queue the reply; both run in the same
 * receive context, so queueing the reply does not block.
 */
static void m5io_hub_rx_event(struct m5io_hub *hub, const u8 *payload, u8 len)
{
    u8 reply_payload[1] = {M5IO_HUB_STATUS_OK};
    u8 frame[M5IO_HUB_TOKEN_MAX_FRAME_LEN];
    u8 pin;
    u16 seq;
    bool duplicate;

    if (len != M5IO_HUB_EVENT_PAYLOAD_LEN)
        return; /* invalid event frame: silently drop (no reply) */

    pin = payload[0];
    seq = (u16)(payload[1] | ((u16)payload[2] << 8));
    atomic64_inc(&hub->dbg.event_rx);

    duplicate = hub->event_seq_valid && hub->event_last_seq == seq;
    if (duplicate) {
        atomic64_inc(&hub->dbg.event_dropped);
    } else {
        m5io_hub_gpio_irq_handler_t handler = NULL;
        void *data = NULL;

        if (hub->event_seq_valid && seq != (u16)(hub->event_last_seq + 1U))
            dev_dbg_ratelimited(hub->dev,
                        "event seq gap: last %u, got %u\n",
                        hub->event_last_seq, seq);
        hub->event_last_seq = seq;
        hub->event_seq_valid = true;

        if (pin < M5IO_HUB_NGPIO) {
            mutex_lock(&hub->gpio_irq_lock);
            handler = hub->gpio_irq_handler[pin];
            data = hub->gpio_irq_data[pin];
            mutex_unlock(&hub->gpio_irq_lock);
        }
        if (handler)
            handler(data, pin);
    }

    /* Duplicate sequence numbers still get a reply; event replies do not use the TID pool (TID=0). */
    m5io_hub_token_frame_build(frame, 0, M5IO_HUB_FUNC_EVENT, reply_payload,
                   sizeof(reply_payload));
    m5io_hub_ctrl_enqueue(hub, frame,
                  M5IO_HUB_TOKEN_HEADER_LEN + sizeof(reply_payload) + 1U);
}

static void m5io_hub_rx_token_reply(struct m5io_hub *hub, const u8 *frame,
                    u16 frame_len)
{
    u8 tid = (u8)((frame[0] >> M5IO_HUB_TOKEN_TID_SHIFT) &
              M5IO_HUB_TOKEN_TID_MASK);
    u8 func = (u8)((frame[0] >> M5IO_HUB_TOKEN_FUNC_SHIFT) &
               M5IO_HUB_TOKEN_FUNC_MASK);
    u8 len = frame[1];
    const u8 *payload = &frame[2];
    struct m5io_hub_token_op *op;
    u8 status;
    u8 expect = 0;
    bool fixed_len;

    if (frame_len != (u16)(M5IO_HUB_TOKEN_HEADER_LEN + len + 1U))
        return;

    if (!test_bit(tid, &hub->tid_busy))
        return; /* no in-flight request: late/orphan reply, silently drop */

    op = hub->token_slot[tid].op;
    if (!op) {
        /*
         * Late reply during quarantine: release only the TID, discard the reply
         * contents (protocol 7.6). This lets the TID be reused immediately by a
         * new request without mismatching it.
         */
        m5io_hub_tid_release(hub, tid);
        return;
    }

    if (func != op->func || !len) {
        op->status = -EPROTO;
        op->reply_len = 0;
    } else {
        status = payload[0];
        if (status) {
            op->status = m5io_hub_status_to_errno(status);
            op->reply_len = 0;
        } else {
            fixed_len = m5io_hub_token_expect_len(op->func, op->sub,
                                  &expect);
            if (fixed_len && len != expect) {
                /* Table commands have fixed-length replies: both too long and too short are protocol errors (Profile §13). */
                op->status = -EPROTO;
                op->reply_len = 0;
            } else {
                op->status = 0;
                op->reply_len =
                    min_t(u8, len, M5IO_HUB_TOKEN_MAX_PAYLOAD);
                memcpy(op->reply, payload, op->reply_len);
            }
        }
    }

    atomic64_inc(&hub->dbg.token_rx);
    m5io_hub_tid_release(hub, tid);
    complete(&op->done);
}

static void m5io_hub_rx_token_frame(struct m5io_hub *hub, const u8 *frame,
                    u16 frame_len)
{
    u8 func = (u8)((frame[0] >> M5IO_HUB_TOKEN_FUNC_SHIFT) &
               M5IO_HUB_TOKEN_FUNC_MASK);

    if (frame_len != (u16)(M5IO_HUB_TOKEN_HEADER_LEN + frame[1] + 1U))
        return;

    if (func == M5IO_HUB_FUNC_RESERVED)
        return; /* FUNC=0 is reserved: silently drop without replying (protocol 7.8) */

    if (func == M5IO_HUB_FUNC_EVENT) {
        m5io_hub_rx_event(hub, &frame[2], frame[1]);
        return;
    }

    m5io_hub_rx_token_reply(hub, frame, frame_len);
}

/* =====================================================================
 * RX: DATA reply frames (STA=3) -- downlink window acknowledgement
 * ===================================================================== */

/*
 * Receiver-side consumption of an abandon notification (ACK kind=1/status=7).
 *
 * When a sender abandons a window on timeout it sends a kind=1/status=7 ACK
 * whose SEQ is the last SEQ sent in the abandoned window. On receipt, as the
 * receiver, match (CH, PID, SEQ) against local open windows and the
 * pending-resume window: on a hit, drop that window state (failure semantics,
 * no callback, no further 1 s resend request). Reply-data windows for CH1~CH6
 * reuse the downlink PID and are cleaned up the same way, marking the
 * corresponding message failed.
 *
 * Match rule: PID must match; SEQ may equal the window's last received SEQ or
 * "last SEQ+1" (the sender sent the next frame but we did not receive it, ACK
 * lost case); if the window never received a frame, SEQ is not checked. Returns
 * true when this was an abandon notification and has been consumed, so it is no
 * longer handled as a sender-side ACK.
 */
static bool m5io_hub_rx_abandon_notify(struct m5io_hub *hub, u8 chn, u8 pid,
                       u8 seq)
{
    struct m5io_hub_rx_chan *chan;
    unsigned int i;
    bool matched = false;

    if (chn < 1 || chn > M5IO_HUB_CHN_MAX)
        return false;
    chan = &hub->rx_chan[chn];

    for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++) {
        struct m5io_hub_rx_window *win = &chan->win[i];

        if (!win->used || win->pid != pid)
            continue;
        if (win->seq_valid && seq != win->last_seq &&
            seq != (u8)((win->last_seq + 1U) & M5IO_HUB_DATA_SEQ_MASK))
            continue;
        /* Hit: message failed; discard reassembly state, no channel callback. */
        m5io_hub_rx_win_clear(win);
        matched = true;
    }
    if (chan->pending.used && chan->pending.pid == pid) {
        bool seq_match = !chan->pending.seq_valid ||
                 seq == chan->pending.last_seq ||
                 seq == (u8)((chan->pending.last_seq + 1U) &
                     M5IO_HUB_DATA_SEQ_MASK);

        if (seq_match) {
            m5io_hub_rx_win_clear(&chan->pending);
            matched = true;
        }
    }

    /* CH1~CH6: reply-data windows (rx direction of the downlink data op) are also finished with failure semantics. */
    if (!matched && hub->data_win[chn].op &&
        hub->data_win[chn].pid == pid) {
        struct m5io_hub_data_op *op = hub->data_win[chn].op;

        if ((op->rx_hdr_want || op->rx_data_cap) && !op->rx_done &&
            (!op->rx_seq_valid || seq == op->rx_last_seq ||
             seq == (u8)((op->rx_last_seq + 1U) &
                 M5IO_HUB_DATA_SEQ_MASK))) {
            m5io_hub_data_win_complete(hub, &hub->data_win[chn], -EIO);
            matched = true;
        }
    }

    if (matched)
        atomic64_inc(&hub->dbg.ack_abandon);
    return matched;
}

static void m5io_hub_rx_ack(struct m5io_hub *hub, const u8 *frame)
{
    u8 chn = (u8)((frame[0] >> M5IO_HUB_DATA_CHN_SHIFT) &
              M5IO_HUB_DATA_CHN_MASK);
    u8 pid = (u8)((frame[0] >> M5IO_HUB_DATA_PID_SHIFT) &
              M5IO_HUB_DATA_PID_MASK);
    u8 seq = (u8)(frame[1] & M5IO_HUB_DATA_SEQ_MASK);
    u8 kind = (frame[2] & M5IO_HUB_ACK_KIND_BIT) ?
          M5IO_HUB_ACK_KIND_COMPLETE : M5IO_HUB_ACK_KIND_WINDOW;
    u8 status = (u8)(frame[2] & M5IO_HUB_ACK_STATUS_MASK);
    u8 qfree = frame[3];
    struct m5io_hub_data_window *win;
    struct m5io_hub_data_op *op;

    atomic64_inc(&hub->dbg.ack_rx);
    if (chn < 1 || chn > M5IO_HUB_CHN_MAX)
        return;

    /*
     * Invalid ACK combinations are dropped as protocol errors (kind=1 is only
     * valid for COMPLETE; status=5 resend requests require kind=0; v2 does not
     * use status=1).
     */
    if (kind == M5IO_HUB_ACK_KIND_COMPLETE &&
        (status == M5IO_HUB_STATUS_RESEND ||
         status == M5IO_HUB_STATUS_INPROGRESS))
        return;
    if (status == M5IO_HUB_STATUS_RESEND &&
        kind != M5IO_HUB_ACK_KIND_WINDOW)
        return;

    /*
     * kind=1/status=7 is an abandon notification: consume it as a receiver-side
     * window first; only if it matches nothing is it a failure ACK for our
     * downlink window (sender-side semantics).
     */
    if (kind == M5IO_HUB_ACK_KIND_COMPLETE &&
        status == M5IO_HUB_STATUS_EIO &&
        m5io_hub_rx_abandon_notify(hub, chn, pid, seq))
        return;

    win = &hub->data_win[chn];
    if (!win->op || win->pid != pid) {
        /*
         * When a resend request arrives for an already abandoned window (30 s
         * timeout), send one more abandon notification on the old PID (last
         * item of "sender handling" in protocol 8.3).
         */
        if (status == M5IO_HUB_STATUS_RESEND &&
            hub->abandoned_pid[chn] == pid &&
            time_before(jiffies, hub->abandoned_at[chn] +
                    msecs_to_jiffies(M5IO_HUB_DATA_TIMEOUT_MS))) {
            atomic64_inc(&hub->dbg.ack_abandon);
            m5io_hub_ack_enqueue(hub, chn, pid, seq,
                         M5IO_HUB_ACK_KIND_COMPLETE,
                         M5IO_HUB_STATUS_EIO, 255);
        }
        return; /* unowned/late ACK: silently drop */
    }
    op = win->op;

    switch (status) {
    case M5IO_HUB_STATUS_OK:
        win->qfree = qfree;
        win->qfree_paused = (qfree == 0);
        win->progress_deadline =
            jiffies + msecs_to_jiffies(M5IO_HUB_DATA_TIMEOUT_MS);
        if (kind == M5IO_HUB_ACK_KIND_COMPLETE) {
            if (win->inflight_sta != M5IO_HUB_DATA_STA_END) {
                /* Frames remain unsent yet the MCU claims the window is complete: protocol error. */
                m5io_hub_data_win_complete(hub, win, -EPROTO);
                return;
            }
            win->awaiting_ack = false;
            op->tx_ack_ok = true;
            m5io_hub_data_win_try_complete(hub, win);
            return;
        }
        /* kind=0: intermediate frame acknowledged, or receiver qfree headroom notification. */
        if (!win->awaiting_ack)
            return; /* headroom notification: only refresh qfree/progress, do not change window state */
        if (win->inflight_sta == M5IO_HUB_DATA_STA_END) {
            /* The last frame must be answered with kind=1 (protocol 8.3). */
            m5io_hub_data_win_complete(hub, win, -EPROTO);
            return;
        }
        win->awaiting_ack = false;
        return;
    case M5IO_HUB_STATUS_RESEND:
        /*
         * Resend request: close the old window, release the old PID, allocate a
         * new PID, and resend the latest unacknowledged frame unchanged (only the
         * PID changes). SEQ is the last sequence number received by the receiver,
         * used for logging.
         * If there is currently no unacknowledged frame (just temporarily no
         * data), ignore the request (protocol 8.3).
         */
        atomic64_inc(&hub->dbg.ack_resend_req);
        if (win->awaiting_ack)
            win->resend_pending = true;
        else
            dev_dbg_ratelimited(hub->dev,
                        "resend request on idle window chn %u pid %u seq %u\n",
                        chn, pid, seq);
        return;
    case M5IO_HUB_STATUS_EIO:
        if (kind == M5IO_HUB_ACK_KIND_COMPLETE)
            atomic64_inc(&hub->dbg.ack_abandon);
        m5io_hub_data_win_complete(hub, win, -EIO);
        return;
    default:
        m5io_hub_data_win_complete(hub, win,
                       m5io_hub_status_to_errno(status));
        return;
    }
}

/* =====================================================================
 * RX: uplink reply data for the downlink DATA window (CH1~CH6 reuse the downlink PID)
 * ===================================================================== */

/* Append an uplink payload segment to the op's receive buffer as header + data. Returns false on overflow. */
static bool m5io_hub_rx_op_append(struct m5io_hub_data_op *op,
                  const u8 *payload, u8 len)
{
    unsigned int off = 0;

    if (op->rx_hdr_len < op->rx_hdr_want) {
        unsigned int n = min_t(unsigned int,
                       (unsigned int)op->rx_hdr_want -
                           op->rx_hdr_len,
                       len);

        memcpy(&op->rx_hdr[op->rx_hdr_len], payload, n);
        op->rx_hdr_len = (u8)(op->rx_hdr_len + n);
        off = n;
    }
    if (off < len) {
        unsigned int n = len - off;

        if (op->rx_data_len + n > op->rx_data_cap)
            return false;
        if (n)
            memcpy(&op->rx_data[op->rx_data_len], &payload[off], n);
        op->rx_data_len += n;
    }
    op->rx_total += len;
    return true;
}

/* Current receive headroom of this window (bytes, saturated to 255). */
static u8 m5io_hub_rx_op_qfree(const struct m5io_hub_data_op *op)
{
    unsigned int room = 0;

    if (op->rx_hdr_len < op->rx_hdr_want)
        room += (unsigned int)op->rx_hdr_want - op->rx_hdr_len;
    room += op->rx_data_cap - op->rx_data_len;
    return m5io_hub_qfree_sat(room);
}

static void m5io_hub_rx_response_frame(struct m5io_hub *hub,
                       struct m5io_hub_data_window *win,
                       u8 sta, u8 seq, const u8 *payload, u8 len)
{
    struct m5io_hub_data_op *op = win->op;
    u8 chn = op->chn;
    u8 pid = win->pid;
    u8 kind = (sta == M5IO_HUB_DATA_STA_END) ?
          M5IO_HUB_ACK_KIND_COMPLETE : M5IO_HUB_ACK_KIND_WINDOW;
    u8 qfree;

    if (!op->rx_hdr_want && !op->rx_data_cap) {
        /* This message expects no returned data: acknowledge frames as usual, discard data. */
        m5io_hub_ack_enqueue(hub, chn, pid, seq, kind, 0, 255);
        return;
    }

    if (op->rx_seq_valid && op->rx_last_seq == seq) {
        /* Duplicate frame (original reply lost): do not deliver again; resend the original ACK on the new/original PID. */
        m5io_hub_ack_enqueue(hub, chn, pid, seq, op->rx_last_ack_kind,
                     op->rx_last_ack_status, op->rx_last_qfree);
        return;
    }

    if (!m5io_hub_rx_op_append(op, payload, len)) {
        /*
         * The caller-supplied receive buffer cannot hold the data: reply
         * status=4 (FULL) to terminate the message. Protocol 8.1/10.1 allows the
         * receiver to terminate a message with FULL when it cannot receive more.
         */
        m5io_hub_ack_enqueue(hub, chn, pid, seq, kind,
                     M5IO_HUB_STATUS_BUSY, 0);
        m5io_hub_data_win_complete(hub, win, -EMSGSIZE);
        return;
    }

    op->rx_last_seq = seq;
    op->rx_seq_valid = true;
    op->rx_last_progress = jiffies;
    op->rx_resend_count = 0;
    if (sta == M5IO_HUB_DATA_STA_END)
        op->rx_done = true;

    qfree = m5io_hub_rx_op_qfree(op);
    if (op->rx_done)
        qfree = 255; /* message complete, window about to be released */
    op->rx_last_ack_kind = kind;
    op->rx_last_ack_status = M5IO_HUB_STATUS_OK;
    op->rx_last_qfree = qfree;
    m5io_hub_ack_enqueue(hub, chn, pid, seq, kind, 0, qfree);
    m5io_hub_data_win_try_complete(hub, win);
}

/* =====================================================================
 * RX: uplink window reassembly for spontaneous DATA channels (CH7~CH10)
 * ===================================================================== */

static void m5io_hub_rx_win_clear(struct m5io_hub_rx_window *win)
{
    kvfree(win->msg.buf);
    memset(win, 0, sizeof(*win));
    win->last_ack_status = M5IO_HUB_STATUS_OK;
    win->last_qfree = 255;
}

static void m5io_hub_rx_channel_reset(struct m5io_hub *hub, u8 chn)
{
    struct m5io_hub_rx_chan *chan;
    unsigned int i;

    if (chn < 1 || chn > M5IO_HUB_CHN_MAX)
        return;
    chan = &hub->rx_chan[chn];
    for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++)
        m5io_hub_rx_win_clear(&chan->win[i]);
    m5io_hub_rx_win_clear(&chan->pending);
}

static void m5io_hub_rx_channels_reset(struct m5io_hub *hub)
{
    u8 chn;

    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++)
        m5io_hub_rx_channel_reset(hub, chn);
}

static struct m5io_hub_rx_window *
m5io_hub_rx_win_find(struct m5io_hub_rx_chan *chan, u8 pid)
{
    unsigned int i;

    for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++) {
        if (chan->win[i].used && chan->win[i].pid == pid)
            return &chan->win[i];
    }
    return NULL;
}

static unsigned int m5io_hub_rx_win_count(struct m5io_hub_rx_chan *chan)
{
    unsigned int i;
    unsigned int count = 0;

    for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++)
        if (chan->win[i].used)
            count++;
    return count;
}

static struct m5io_hub_rx_window *
m5io_hub_rx_win_free_slot(struct m5io_hub_rx_chan *chan)
{
    unsigned int i;

    for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++)
        if (!chan->win[i].used)
            return &chan->win[i];
    return NULL;
}

/* Open window with the oldest progress (used to move it to pending-resume when a third PID arrives). */
static struct m5io_hub_rx_window *
m5io_hub_rx_win_oldest(struct m5io_hub_rx_chan *chan)
{
    struct m5io_hub_rx_window *oldest = NULL;
    unsigned int i;

    for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++) {
        struct m5io_hub_rx_window *win = &chan->win[i];

        if (!win->used)
            continue;
        if (!oldest || time_before(win->last_progress, oldest->last_progress))
            oldest = win;
    }
    return oldest;
}

/* Reassembly buffer grows on demand (cap M5IO_HUB_RX_MSG_CAP). Caller holds
 * spi_lock (mutex, process context, sleeping allocation allowed); returns
 * false when the cap is reached. */
static bool m5io_hub_rx_msg_append(struct m5io_hub_rx_msg *msg,
                   const u8 *data, unsigned int len)
{
    unsigned int need = msg->len + len;

    if (need > M5IO_HUB_RX_MSG_CAP)
        return false;
    if (need > msg->cap) {
        unsigned int cap = msg->cap ? msg->cap : 256U;
        u8 *buf;

        while (cap < need)
            cap *= 2U;
        if (cap > M5IO_HUB_RX_MSG_CAP)
            cap = M5IO_HUB_RX_MSG_CAP;
        buf = kvmalloc(cap, GFP_KERNEL);
        if (!buf)
            return false;
        if (msg->len)
            memcpy(buf, msg->buf, msg->len);
        kvfree(msg->buf);
        msg->buf = buf;
        msg->cap = cap;
    }
    if (len)
        memcpy(&msg->buf[msg->len], data, len);
    msg->len = need;
    return true;
}

/*
 * qfree semantics (contract §3.5 / protocol 8.3): the host has no shared
 * cross-channel receive ring buffer, so headroom is "how many more bytes the
 * current reassembly window can hold" (cap M5IO_HUB_RX_MSG_CAP). The
 * reassembly buffer is freed immediately after the ending packet is delivered,
 * and the qfree carried in that same ACK is already computed from the
 * post-release headroom (kind=1 + qfree=255), so no separate "full to
 * non-full" ACK is needed; when the reassembly buffer truly cannot hold more,
 * reply status=4 (FULL) per protocol to terminate the message, without a
 * callback.
 */
static u8 m5io_hub_rx_msg_qfree(const struct m5io_hub_rx_msg *msg)
{
    return m5io_hub_qfree_sat(M5IO_HUB_RX_MSG_CAP - msg->len);
}

/* Deliver one complete uplink message (called once when the final frame arrives; failed messages are not delivered). */
static void m5io_hub_rx_chn_deliver(struct m5io_hub *hub, u8 chn,
                    const u8 *buf, unsigned int len)
{
    m5io_hub_chn_data_handler_t handler;
    void *data;

    mutex_lock(&hub->chn_lock);
    handler = hub->chn_handler[chn];
    data = hub->chn_handler_data[chn];
    mutex_unlock(&hub->chn_lock);
    if (handler)
        handler(data, buf, len);
}

/* Send one resend request (ACK kind=0,status=5,SEQ=last received SEQ). */
static void m5io_hub_rx_win_send_resend(struct m5io_hub *hub, u8 chn,
                    struct m5io_hub_rx_window *win)
{
    m5io_hub_ack_enqueue(hub, chn, win->pid,
                 win->seq_valid ? win->last_seq : 0,
                 M5IO_HUB_ACK_KIND_WINDOW,
                 M5IO_HUB_STATUS_RESEND,
                 m5io_hub_rx_msg_qfree(&win->msg));
    win->last_resend = jiffies;
    win->resend_count++;
}

/*
 * Handle one spontaneous uplink DATA frame (CH7~CH10, or CH1~CH6 frames that
 * did not match a downlink window).
 *
 * Receiver state machine (protocol 8.2/8.3):
 *   - 2 open windows + 1 pending-resume per channel (pending does not consume
 *     one of the 2 open slots);
 *   - hit an open window: normal reassembly; SEQ equal to the previous one is a
 *     duplicate frame, not delivered again but the original ACK is resent;
 *   - miss and a pending-resume window exists: migrate and resume only when the
 *     new frame's SEQ equals the pending window's last SEQ (resend/duplicate
 *     frame) or last SEQ+1 (next resumed frame); any other SEQ means the sender
 *     may have opened a new message first, so treat it as a normal new window
 *     and leave pending untouched;
 *   - miss and not resuming pending: if an open window actually sent a resend
 *     request (resend_count>0) and SEQ equals the last SEQ it received, this is
 *     a resend frame after the sender switched to a new PID (the sender has not
 *     received the request yet): migrate the PID, replay the original ACK, do
 *     not deliver;
 *   - miss and open windows <2 -> open a new window;
 *   - miss and 2 open windows already -> move the window with the oldest
 *     progress to pending-resume, send it one more resend request, and handle
 *     the new frame as a new window;
 *   - on the final frame (STA=2), deliver the channel callback once and release
 *     the window; failures are not delivered.
 */
static void m5io_hub_rx_uplink_frame(struct m5io_hub *hub, u8 chn, u8 pid,
                     u8 sta, u8 seq, const u8 *payload,
                     u8 len)
{
    struct m5io_hub_rx_chan *chan = &hub->rx_chan[chn];
    struct m5io_hub_rx_window *win;
    u8 kind = (sta == M5IO_HUB_DATA_STA_END) ?
          M5IO_HUB_ACK_KIND_COMPLETE : M5IO_HUB_ACK_KIND_WINDOW;
    u8 qfree;

    win = m5io_hub_rx_win_find(chan, pid);

    if (!win && chan->pending.used) {
        struct m5io_hub_rx_window *pending = &chan->pending;
        bool resume = pending->seq_valid &&
                  (seq == pending->last_seq ||
                   seq == (u8)((pending->last_seq + 1U) &
                           M5IO_HUB_DATA_SEQ_MASK));

        /*
         * Pending-window resume (protocol 8.3): the first frame arriving on this
         * channel with a new PID is treated as its continuation; reassembly state
         * migrates to the new PID, the old PID becomes invalid, and all later
         * replies use the new PID. Resumption must happen even when both open
         * slots are full: evict the open window with the oldest progress (failure
         * semantics, no callback) to free a slot; a resumed frame must never be
         * opened as a new message, otherwise the same frame would be delivered
         * twice.
         *
         * Resume misclassification guard: the sender may already have started a
         * new message on this channel whose first frame arrives before the resend
         * frame. Only a SEQ matching "resend frame (resent unchanged = last SEQ)"
         * or "next resumed frame (last SEQ+1, wrapping at 6 bit)" counts as a
         * resume; anything else is treated as a new window without consuming
         * pending. A pending window without seq_valid should not occur; if it
         * does, treat it as a new window as well.
         */
        if (resume) {
            struct m5io_hub_rx_window *slot;

            slot = m5io_hub_rx_win_free_slot(chan);
            if (!slot) {
                struct m5io_hub_rx_window *old =
                    m5io_hub_rx_win_oldest(chan);

                if (old) {
                    m5io_hub_rx_win_clear(old);
                    slot = old;
                }
            }
            if (slot) {
                *slot = chan->pending;
                /* Buffer ownership has transferred; clear only the pending struct, do not free. */
                memset(&chan->pending, 0, sizeof(chan->pending));
                slot->used = true;
                slot->pid = pid;
                /* A successful resume is progress: refresh the resend-request/timeout timers. */
                slot->last_progress = jiffies;
                slot->resend_count = 0;
                win = slot;
                if (win->seq_valid && win->last_seq == seq) {
                    /*
                     * The resumed frame is the last frame received by the pending
                     * window: duplicate frame, do not deliver, resend the original
                     * ACK on the new PID.
                     */
                    m5io_hub_ack_enqueue(hub, chn, pid, seq,
                                 M5IO_HUB_ACK_KIND_WINDOW,
                                 M5IO_HUB_STATUS_OK,
                                 win->last_qfree);
                    return;
                }
            }
        }
    }

    /*
     * The host has sent a resend request, but the sender's frame resent with a
     * new PID arrives while the old window is still open (the sender has not
     * received the request yet). This can only be a resend when that window
     * actually sent a resend request (resend_count>0); otherwise a frame with an
     * unknown PID is a new window, even if its SEQ happens to equal another
     * window's last SEQ. On a hit, migrate the PID, refresh progress, clear the
     * resend count, replay the original ACK on the new PID, and do not deliver.
     */
    if (!win) {
        unsigned int i;

        for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++) {
            struct m5io_hub_rx_window *old = &chan->win[i];

            if (!old->used || !old->resend_count || !old->seq_valid ||
                old->last_seq != seq)
                continue;
            old->pid = pid;
            old->last_progress = jiffies;
            old->resend_count = 0;
            m5io_hub_ack_enqueue(hub, chn, pid, seq,
                         old->last_ack_kind,
                         old->last_ack_status,
                         old->last_qfree);
            return;
        }
    }

    if (!win) {
        if (m5io_hub_rx_win_count(chan) <
            M5IO_HUB_DATA_NR_CHN_WINDOWS) {
            win = m5io_hub_rx_win_free_slot(chan);
            m5io_hub_rx_win_clear(win);
            win->used = true;
            win->pid = pid;
            win->last_progress = jiffies;
        } else {
            /*
             * 2 unfinished windows already exist and a third PID arrives: the
             * sender has closed one of them. Move the window with the oldest
             * progress to pending-resume, send it one resend request, then handle
             * the new frame as a new window.
             */
            struct m5io_hub_rx_window *old =
                m5io_hub_rx_win_oldest(chan);

            if (!old)
                return;
            m5io_hub_rx_win_send_resend(hub, chn, old);
            if (!chan->pending.used) {
                chan->pending = *old;
                memset(old, 0, sizeof(*old));
            } else {
                m5io_hub_rx_win_clear(old);
            }
            win = m5io_hub_rx_win_free_slot(chan);
            m5io_hub_rx_win_clear(win);
            win->used = true;
            win->pid = pid;
            win->last_progress = jiffies;
        }
    }

    if (!win)
        return;

    if (win->seq_valid && win->last_seq == seq) {
        /* Duplicate frame: do not deliver again; resend the original ACK. */
        m5io_hub_ack_enqueue(hub, chn, pid, seq, win->last_ack_kind,
                     win->last_ack_status, win->last_qfree);
        win->last_progress = jiffies;
        return;
    }

    if (!m5io_hub_rx_msg_append(&win->msg, payload, len)) {
        /*
         * Reassembly buffer reached its cap: per protocol 8.1 reply status=4
         * (FULL) to terminate the message immediately. Failed messages do not
         * trigger the channel callback.
         */
        m5io_hub_ack_enqueue(hub, chn, pid, seq, kind,
                     M5IO_HUB_STATUS_BUSY, 0);
        m5io_hub_rx_win_clear(win);
        return;
    }

    win->last_seq = seq;
    win->seq_valid = true;
    win->last_progress = jiffies;
    win->resend_count = 0;
    win->last_ack_kind = kind;
    win->last_ack_status = M5IO_HUB_STATUS_OK;

    if (sta == M5IO_HUB_DATA_STA_END) {
        /* Ending packet: deliver once, then release the window; the ACK's qfree uses the post-release headroom. */
        m5io_hub_rx_chn_deliver(hub, chn, win->msg.buf, win->msg.len);
        win->last_qfree = 255;
        m5io_hub_ack_enqueue(hub, chn, pid, seq, kind, 0, 255);
        m5io_hub_rx_win_clear(win);
        return;
    }

    qfree = m5io_hub_rx_msg_qfree(&win->msg);
    win->last_qfree = qfree;
    m5io_hub_ack_enqueue(hub, chn, pid, seq, kind, 0, qfree);
}

/* =====================================================================
 * RX: guide frames, batch accounting and frame dispatch
 * ===================================================================== */

/*
 * READY=0 while the host still considers the session ready: the MCU powered
 * up/reset or the link was rebuilt, so mark a pending rebuild. Returns true
 * when this actually triggered a rebuild (session_ready was true before).
 */
static bool m5io_hub_ready0_detect(struct m5io_hub *hub)
{
    if (!READ_ONCE(hub->session_ready))
        return false;
    WRITE_ONCE(hub->session_ready, false);
    WRITE_ONCE(hub->needs_resync, true);
    WRITE_ONCE(hub->ready0_at, ktime_get());
    atomic64_inc(&hub->dbg.ready0_triggers);
    return true;
}

static void m5io_hub_rx_guide(struct m5io_hub *hub, const u8 *frame)
{
    u8 b1 = frame[1];
    u8 seq = (u8)(b1 & M5IO_HUB_GUIDE_SEQ_MASK);
    bool ready = (b1 & M5IO_HUB_GUIDE_READY) != 0;
    u16 size = (u16)(frame[2] | ((u16)frame[3] << 8));
    bool duplicate = hub->guide_seq_valid && hub->guide_seq == seq;
    bool bad = size < M5IO_HUB_GUIDE_MIN_SIZE;

    if (!ready)
        atomic64_inc(&hub->dbg.ready0_rx);

    if (duplicate || bad) {
        /*
         * Duplicate SEQ = the MCU's ring TX area wrapped around and emitted an
         * old batch header again; size too small means the header itself is not
         * trustworthy. Both drop the whole batch: do not update size, discard
         * this guide frame and all following frames until the next new valid
         * guide frame (protocol 9.5).
         *
         * With duplicate SEQ and READY=0, when the host was previously ready, the
         * state bit itself says the MCU reset or the link was rebuilt:
         * in a normal session the host has sent SYS_M5HUB_READY and later guide
         * frames have READY=1. An MCU hardware reset clears guide_seq to 0; if the
         * last seq accepted by the host happened to be 0, the only boot batch
         * (e.g. CH10 boot logs from new firmware) falls into this branch. The fact
         * that the MCU has reset must not be lost just because of a SEQ conflict,
         * otherwise session rebuild would never be triggered. Only set the rebuild
         * flag here; this batch is still dropped per 9.5 (size is untrusted), and
         * queues_abort at the start of rebuild resets the guide sequence and
         * receive state so the next valid guide frame resumes parsing immediately.
         * A duplicate with READY=1 is still only dropped and does not trigger a
         * rebuild.
         */
        atomic64_inc(&hub->dbg.guide_restart);
        if (!ready && duplicate && m5io_hub_ready0_detect(hub))
            atomic64_inc(&hub->dbg.ready0_dup);
        dev_dbg_ratelimited(hub->dev,
                    "drop guide seq %u size %u (%s)\n", seq, size,
                    duplicate ? "duplicate SEQ" : "invalid size");
        hub->rx_discard = true;
        hub->batch_active = false;
        hub->batch_bytes_left = 0;
        hub->batch_end_pending = false;
        return;
    }

    /* A new guide frame arrived before the previous batch finished (declared size too large or frame truncated): record a batch error. */
    if (hub->batch_active && hub->batch_bytes_left) {
        atomic64_inc(&hub->dbg.batch_overrun);
        dev_dbg_ratelimited(hub->dev,
                    "batch error: new guide before batch end (%u byte(s) left)\n",
                    hub->batch_bytes_left);
    }

    hub->rx_discard = false;
    hub->guide_seq = seq;
    hub->guide_seq_valid = true;
    hub->batch_bytes_left = size;
    hub->batch_active = true;
    hub->batch_end_pending = false;

    /*
     * READY=0 while previously ready -> the MCU has restarted: mark a pending
     * rebuild, which the session workqueue runs as SYS_VERSION verification ->
     * sub-driver resync -> SYS_M5HUB_READY. EVT is a reserved bit in this
     * version; reading 1 is treated as 0 (no flow change).
     */
    if (!ready) {
        (void)m5io_hub_ready0_detect(hub);
        /*
         * Note: hub->spi_lock is held here, so session_lock must not be taken
         * synchronously (session rebuild may be waiting for io_work to complete a
         * TOKEN, which would be an ABBA deadlock). The actual trigger runs in
         * io_run()/irq_thread() after spi_lock is released, or via timeout_work as
         * a fallback.
         */
    }
}

/*
 * Batch-end residual check (protocol 9.6: unconsumed partial frames after the
 * whole batch is read are a batch error). After a batch ends, only these may
 * remain in the buffer: 0xFF padding at frame boundaries, or the next batch's
 * guide frame (possibly only partially received). Anything else is a batch
 * error: set rx_discard and drop until the next valid guide frame.
 */
static void m5io_hub_batch_end_check(struct m5io_hub *hub)
{
    unsigned int pos = 0;

    while (pos < hub->rx_stream_len && hub->rx_stream[pos] == 0xffU)
        pos++;
    if (pos >= hub->rx_stream_len)
        return; /* only padding or empty remains */

    /* Fewer than 2 bytes: cannot judge the header yet; wait for the next transaction instead of misjudging. */
    if (hub->rx_stream_len - pos < 2)
        return;

    /* The next batch always starts with a guide frame (TYPE=1, STA=1, fixed 5 B). */
    if ((hub->rx_stream[pos] & M5IO_HUB_FRAME_TYPE_MASK) &&
        (((hub->rx_stream[pos + 1] >> M5IO_HUB_DATA_STA_SHIFT) & 0x3U) ==
         M5IO_HUB_DATA_STA_GUIDE))
        return;

    atomic64_inc(&hub->dbg.batch_overrun);
    dev_dbg_ratelimited(hub->dev,
                "batch error: %u byte(s) left over after batch end\n",
                hub->rx_stream_len - pos);
    hub->rx_discard = true;
    hub->batch_active = false;
    hub->batch_bytes_left = 0;
}

static void m5io_hub_batch_account(struct m5io_hub *hub, u16 frame_len)
{
    if (!hub->batch_active)
        return;
    if (frame_len > hub->batch_bytes_left) {
        /*
         * Frame length exceeds the remaining batch bytes: treat as a batch error
         * and drop the rest of this batch (until the next valid guide frame).
         * Out-of-bounds bytes must not continue to be dispatched/ACKed as frames
         * of this batch (protocol 9.6).
         */
        atomic64_inc(&hub->dbg.batch_overrun);
        dev_dbg_ratelimited(hub->dev,
                    "batch overrun: frame %u B > %u byte(s) left\n",
                    frame_len, hub->batch_bytes_left);
        hub->batch_bytes_left = 0;
        hub->batch_active = false;
        hub->rx_discard = true;
        return;
    }
    hub->batch_bytes_left -= frame_len;
    if (!hub->batch_bytes_left) {
        hub->batch_active = false;
        /*
         * The residual check cannot run now: the current frame's bytes are still at
         * the head of rx_stream, so wait until m5io_hub_rx_try_parse() drops this
         * frame and then check.
         */
        hub->batch_end_pending = true;
    }
}

static void m5io_hub_rx_frame_handle(struct m5io_hub *hub, const u8 *frame,
                     u16 frame_len, bool guide_ok)
{
    bool is_data = (frame[0] & M5IO_HUB_FRAME_TYPE_MASK) != 0;
    u8 sta = (u8)((frame[1] >> M5IO_HUB_DATA_STA_SHIFT) & 0x3U);
    bool guide = is_data && sta == M5IO_HUB_DATA_STA_GUIDE;

    /*
     * A guide frame can only appear within the first 9 B of a CS transaction; a
     * STA=1 elsewhere in the stream is just a byte coincidence and the whole
     * frame is dropped; it must not be treated as a batch header.
     */
    if (guide && !guide_ok) {
        atomic64_inc(&hub->dbg.guide_rejected);
        return;
    }

    /* While a whole batch is being discarded, silently drop everything except guide frames (no ACK, no dispatch, no accounting). */
    if (hub->rx_discard && !guide) {
        atomic64_inc(&hub->dbg.frame_discard);
        return;
    }

    /* Guide frame CHN is only a hint (may be 0), but CHN=31 is reserved and dropped as an invalid frame. */
    if (guide && ((frame[0] >> M5IO_HUB_DATA_CHN_SHIFT) &
              M5IO_HUB_DATA_CHN_MASK) == M5IO_HUB_DATA_CHN_MASK) {
        atomic64_inc(&hub->dbg.guide_rejected);
        return;
    }

    /* The guide frame's own 5 B is not counted in the batch bytes it declares. */
    if (!guide)
        m5io_hub_batch_account(hub, frame_len);

    if (!is_data) {
        m5io_hub_rx_token_frame(hub, frame, frame_len);
        return;
    }

    switch (sta) {
    case M5IO_HUB_DATA_STA_GUIDE:
        m5io_hub_rx_guide(hub, frame);
        return;
    case M5IO_HUB_DATA_STA_ACK:
        m5io_hub_rx_ack(hub, frame);
        return;
    case M5IO_HUB_DATA_STA_MID:
    case M5IO_HUB_DATA_STA_END: {
        u8 chn = (u8)((frame[0] >> M5IO_HUB_DATA_CHN_SHIFT) &
                  M5IO_HUB_DATA_CHN_MASK);
        u8 pid = (u8)((frame[0] >> M5IO_HUB_DATA_PID_SHIFT) &
                  M5IO_HUB_DATA_PID_MASK);
        u8 seq = (u8)(frame[1] & M5IO_HUB_DATA_SEQ_MASK);
        u8 len = frame[2];
        const u8 *payload = &frame[3];

        /* DATA frames with CHN=0/31 are dropped as invalid frames and produce no ACK (protocol 6.6). */
        if (chn < 1 || chn > M5IO_HUB_CHN_MAX)
            return;
        atomic64_inc(&hub->dbg.data_frame_rx);

        /* Uplink data on CH1~CH6 that hits an in-flight downlink window is reply data for that request. */
        if (M5IO_HUB_CHN_IS_RESPONSE(chn) &&
            hub->data_win[chn].op && hub->data_win[chn].pid == pid) {
            m5io_hub_rx_response_frame(hub, &hub->data_win[chn], sta,
                           seq, payload, len);
            return;
        }

        if (chn == M5IO_HUB_LOG_CHN) {
            /*
             * CH10: MCU logs; only dev_dbg and ACK as usual, no cross-frame
             * reassembly and no delivery to sub-drivers. Logs may be lost; use
             * ratelimited to avoid flooding dmesg.
             */
            atomic64_inc(&hub->dbg.log_rx);
            dev_dbg_ratelimited(hub->dev, "MCU log: %.*s\n",
                        (int)min_t(u8, len,
                               (u8)M5IO_HUB_LOG_MAX_LEN),
                        payload);
            m5io_hub_ack_enqueue(hub, chn, pid, seq,
                         (sta == M5IO_HUB_DATA_STA_END) ?
                         M5IO_HUB_ACK_KIND_COMPLETE :
                         M5IO_HUB_ACK_KIND_WINDOW,
                         M5IO_HUB_STATUS_OK, 255);
            return;
        }

        m5io_hub_rx_uplink_frame(hub, chn, pid, sta, seq, payload,
                     len);
        return;
    }
    default:
        return;
    }
}

/* =====================================================================
 * MISO byte stream parser
 * ===================================================================== */

static void m5io_hub_rx_drop(struct m5io_hub *hub, unsigned int n)
{
    if (!n)
        return;
    if (n >= hub->rx_stream_len) {
        n = hub->rx_stream_len;
        hub->rx_stream_len = 0;
    } else {
        memmove(hub->rx_stream, hub->rx_stream + n,
            hub->rx_stream_len - n);
        hub->rx_stream_len -= n;
    }
    /* The queue head advances; record its position within this transaction (negative means it has not entered this transaction yet). */
    hub->txn_pos += (int)n;
}

/*
 * Return the total on-wire length of the frame at the head of rx_stream; 0
 * means the header is not complete yet.
 * TOKEN: 3 + LEN; normal DATA frame: 4 + LEN; STA=1/3 fixed 5 B.
 */
static u16 m5io_hub_rx_frame_total(const struct m5io_hub *hub)
{
    u8 b0;
    u8 b1;
    u8 sta;

    if (hub->rx_stream_len < 2)
        return 0;
    b0 = hub->rx_stream[0];
    b1 = hub->rx_stream[1];

    if (b0 & M5IO_HUB_FRAME_TYPE_MASK) {
        sta = (u8)((b1 >> M5IO_HUB_DATA_STA_SHIFT) & 0x3U);
        if (sta == M5IO_HUB_DATA_STA_GUIDE ||
            sta == M5IO_HUB_DATA_STA_ACK)
            return M5IO_HUB_GUIDE_FRAME_LEN; /* both are fixed 5 B */
        if (hub->rx_stream_len < 3)
            return 0;
        return (u16)(M5IO_HUB_DATA_HEADER_LEN + hub->rx_stream[2] + 1U);
    }
    return (u16)(M5IO_HUB_TOKEN_HEADER_LEN + b1 + 1U);
}

static unsigned int m5io_hub_rx_need(struct m5io_hub *hub)
{
    u16 total;

    if (!hub->rx_stream_len)
        return 0;
    total = m5io_hub_rx_frame_total(hub);
    if (!total)
        return M5IO_HUB_IO_READ_MIN;
    if (total <= hub->rx_stream_len)
        return M5IO_HUB_IO_READ_MIN;
    return (unsigned int)(total - hub->rx_stream_len);
}

/* Slice complete frames from rx_stream as far as possible; on CRC error drop 1 byte and resync. */
static void m5io_hub_rx_try_parse(struct m5io_hub *hub, unsigned int *frames)
{
    for (;;) {
        u16 total;
        bool guide_ok;

        if (!hub->rx_stream_len)
            return;
        if (hub->rx_stream[0] == 0xffU) { /* frame-boundary padding */
            m5io_hub_rx_drop(hub, 1);
            continue;
        }
        total = m5io_hub_rx_frame_total(hub);
        if (!total)
            return;
        if (total > sizeof(hub->rx_stream)) {
            m5io_hub_rx_drop(hub, 1);
            continue;
        }
        if (hub->rx_stream_len < total)
            return;
        if (m5io_hub_crc8(hub->rx_stream, (unsigned int)(total - 1)) ==
            hub->rx_stream[total - 1]) {
            /*
             * A 5 B guide frame must fall completely within the first 9 B window
             * of the transaction, i.e. the frame start can only be at transaction
             * offset 0..4; a later STA=1 is a byte coincidence.
             */
            guide_ok = (hub->txn_pos >= 0) &&
                   ((unsigned int)hub->txn_pos +
                        M5IO_HUB_GUIDE_FRAME_LEN <=
                    M5IO_HUB_GUIDE_WINDOW);
            m5io_hub_rx_frame_handle(hub, hub->rx_stream, total,
                         guide_ok);
            (*frames)++;
            m5io_hub_rx_drop(hub, total);
            if (hub->batch_end_pending) {
                hub->batch_end_pending = false;
                m5io_hub_batch_end_check(hub);
            }
        } else {
            atomic64_inc(&hub->dbg.crc_resync);
            m5io_hub_rx_drop(hub, 1);
        }
    }
}

static void m5io_hub_rx_feed(struct m5io_hub *hub, const u8 *buf,
                 unsigned int len, unsigned int *frames)
{
    unsigned int i;

    *frames = 0;
    /*
     * The first byte of this transaction lands at rx_stream_len, so the queue
     * head's offset relative to the transaction start is its negation (negative =
     * the queue head is still on a residual partial frame from the previous
     * transaction). Leading 0xff padding is not stored in the stream but still
     * counts toward the in-transaction offset.
     */
    hub->txn_pos = -(int)hub->rx_stream_len;
    for (i = 0; i < len; i++) {
        if (!hub->rx_stream_len && buf[i] == 0xffU) {
            hub->txn_pos++;
            continue; /* leading padding */
        }
        if (hub->rx_stream_len >= sizeof(hub->rx_stream))
            m5io_hub_rx_drop(hub, 1);
        hub->rx_stream[hub->rx_stream_len++] = buf[i];
    }
    m5io_hub_rx_try_parse(hub, frames);
}

/* =====================================================================
 * TX: MOSI batch for one CS transaction
 *
 * Priority (protocol 2.6): DATA ACK (STA=3) > TOKEN replies/requests > DATA
 * frames. One batch carries at most 4 TOKEN requests (TID 0..3) and one DATA
 * frame per channel (4 windows).
 * ===================================================================== */

struct m5io_hub_tx_batch {
    unsigned int len;      /* bytes already assembled into io_tx_buf */
    unsigned int data_frames;
    u16 data_mask;         /* bit chn: this batch took the DATA frame of that channel */
    u8 token_mask;         /* bit tid: this batch took the TOKEN request of that TID */
};

/* Move one frame from a pre-built frame queue into the batch; returns false if the queue is empty or does not fit. */
static bool m5io_hub_tx_batch_from_list(struct m5io_hub *hub,
                    struct m5io_hub_tx_batch *batch,
                    struct list_head *list,
                    unsigned int *queue_len)
{
    struct m5io_hub_tx_frame *item;

    if (list_empty(list))
        return false;
    item = list_first_entry(list, struct m5io_hub_tx_frame, node);
    if (batch->len + item->len > M5IO_HUB_IO_BUF_SIZE)
        return false;
    list_del(&item->node);
    (*queue_len)--;
    memcpy(&hub->io_tx_buf[batch->len], item->frame, item->len);
    batch->len += item->len;
    kfree(item);
    return true;
}

static bool m5io_hub_tx_batch_ack(struct m5io_hub *hub,
                  struct m5io_hub_tx_batch *batch)
{
    return m5io_hub_tx_batch_from_list(hub, batch, &hub->ack_queue,
                       &hub->ack_queue_len);
}

static bool m5io_hub_tx_batch_ctrl(struct m5io_hub *hub,
                   struct m5io_hub_tx_batch *batch)
{
    return m5io_hub_tx_batch_from_list(hub, batch, &hub->ctrl_queue,
                       &hub->ctrl_queue_len);
}

/* Pick a queued data op whose target channel is idle and for which a PID is available; expired ops are cleaned up along the way. */
static struct m5io_hub_data_op *m5io_hub_data_queue_pick(struct m5io_hub *hub)
{
    struct m5io_hub_data_op *op;
    struct m5io_hub_data_op *tmp;
    struct m5io_hub_data_op *pick = NULL;

    mutex_lock(&hub->data_lock);
    list_for_each_entry_safe(op, tmp, &hub->data_queue, node) {
        if (hub->data_win[op->chn].op)
            continue;
        if (time_after(jiffies, op->deadline)) {
            list_del_init(&op->node);
            m5io_hub_data_op_complete(op, -ETIMEDOUT);
            continue;
        }
        if (hub->pid_used == (BIT(M5IO_HUB_DATA_NR_WINDOWS) - 1U))
            break; /* all 4 PIDs are in use: wait for a window to be released */
        pick = op;
        list_del_init(&op->node);
        break;
    }
    mutex_unlock(&hub->data_lock);
    return pick;
}

/* Open a downlink window for a data op (allocate a PID, start the 30 s progress timer). */
static int m5io_hub_data_win_start(struct m5io_hub *hub,
                   struct m5io_hub_data_op *op)
{
    struct m5io_hub_data_window *win = &hub->data_win[op->chn];
    int pid;

    pid = m5io_hub_pid_alloc(hub);
    if (pid < 0)
        return -EBUSY;
    m5io_hub_data_win_clear(win);
    win->op = op;
    win->pid = (u8)pid;
    win->qfree = 255;
    win->progress_deadline = jiffies + msecs_to_jiffies(op->timeout_ms);
    op->rx_last_progress = jiffies;
    op->rx_last_resend = 0;
    return 0;
}

/* Assemble the frame the window should send now into the batch.
 * When a resend is pending: release the old PID -> allocate a new PID -> resend the cached unacknowledged frame unchanged. */
static bool m5io_hub_tx_batch_data_frame(struct m5io_hub *hub,
                     struct m5io_hub_tx_batch *batch,
                     unsigned int chn)
{
    struct m5io_hub_data_window *win = &hub->data_win[chn];
    struct m5io_hub_data_op *op = win->op;
    u8 frame[M5IO_HUB_DATA_MAX_FRAME_LEN];
    u8 seq;
    u8 sta;
    unsigned int off;
    unsigned int plen;
    unsigned int flen;
    u16 idx;

    if (!op)
        return false;
    if (batch->len + M5IO_HUB_DATA_MAX_FRAME_LEN > M5IO_HUB_IO_BUF_SIZE)
        return false;

    if (win->resend_pending) {
        int pid;

        if (!win->awaiting_ack) {
            /* No unacknowledged frame: ignore the request and leave the window unchanged. */
            win->resend_pending = false;
            return false;
        }
        /* Close old window -> release old PID -> allocate new PID -> resend the latest unacknowledged frame unchanged. */
        pid = m5io_hub_pid_alloc_other(hub, win->pid);
        if (pid < 0) {
            m5io_hub_data_win_complete(hub, win, -EBUSY);
            return false;
        }
        win->pid = (u8)pid;
        win->resend_pending = false;
        idx = win->inflight_frame;
        off = (unsigned int)idx * op->chunk;
        plen = win->inflight_payload_len;
        sta = win->inflight_sta;
        seq = win->inflight_seq;
        flen = m5io_hub_data_frame_build(frame, (u8)chn, win->pid, seq,
                         sta, &op->tx[off],
                         (u8)plen);
        memcpy(&hub->io_tx_buf[batch->len], frame, flen);
        batch->len += flen;
        batch->data_mask |= (u16)BIT(chn);
        batch->data_frames++;
        atomic64_inc(&hub->dbg.data_frame_tx);
        dev_dbg_ratelimited(hub->dev,
                    "resend chn %u pid %u seq %u len %u on new pid %u\n",
                    chn, (unsigned int)win->pid, seq, plen,
                    (unsigned int)win->pid);
        return true;
    }

    if (win->awaiting_ack || win->qfree_paused)
        return false;
    if (win->next_frame >= op->frame_count)
        return false;

    idx = win->next_frame;
    off = (unsigned int)idx * op->chunk;
    plen = min_t(unsigned int, op->chunk, op->total_len - off);
    sta = (idx + 1U == op->frame_count) ? M5IO_HUB_DATA_STA_END :
                          M5IO_HUB_DATA_STA_MID;
    seq = (u8)((op->base_seq + idx) & M5IO_HUB_DATA_SEQ_MASK);
    flen = m5io_hub_data_frame_build(frame, (u8)chn, win->pid, seq, sta,
                     &op->tx[off], (u8)plen);
    memcpy(&hub->io_tx_buf[batch->len], frame, flen);
    batch->len += flen;
    batch->data_mask |= (u16)BIT(chn);
    batch->data_frames++;
    atomic64_inc(&hub->dbg.data_frame_tx);
    win->inflight_frame = idx;
    win->inflight_sta = sta;
    win->inflight_seq = seq;
    win->inflight_payload_len = (u16)plen;
    win->awaiting_ack = true;
    win->next_frame = (u16)(idx + 1U);
    return true;
}

static void m5io_hub_tx_batch_data(struct m5io_hub *hub,
                   struct m5io_hub_tx_batch *batch)
{
    unsigned int chn;

    /* Advance existing windows first (at most one frame in flight per channel). */
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++) {
        if (batch->data_frames >= M5IO_HUB_TX_DATA_MAX)
            return;
        (void)m5io_hub_tx_batch_data_frame(hub, batch, chn);
    }

    /* Then open new windows from the queue; at most 4 DATA windows in flight per batch. */
    while (batch->data_frames < M5IO_HUB_TX_DATA_MAX) {
        struct m5io_hub_data_op *op = m5io_hub_data_queue_pick(hub);

        if (!op)
            return;
        if (m5io_hub_data_win_start(hub, op)) {
            m5io_hub_data_op_complete(op, -EBUSY);
            continue;
        }
        if (!m5io_hub_tx_batch_data_frame(hub, batch, op->chn))
            return; /* buffer cannot hold it: keep the window and send it in the next transaction */
    }
}

/* TOKEN request: occupies a TID (up to 4 concurrent); the frame is serialized directly into the batch. */
static bool m5io_hub_tx_batch_token(struct m5io_hub *hub,
                    struct m5io_hub_tx_batch *batch)
{
    struct m5io_hub_token_op *op = NULL;
    struct m5io_hub_token_op *iter;
    struct m5io_hub_token_op *tmp;
    u8 frame[M5IO_HUB_TOKEN_MAX_FRAME_LEN];
    unsigned int flen;
    int tid;

    if (batch->len + M5IO_HUB_TOKEN_MAX_FRAME_LEN > M5IO_HUB_IO_BUF_SIZE)
        return false;

    /*
     * Allocate the TID before taking token_lock to dequeue, avoiding a UAF /
     * slab address-reuse race from taking the op pointer first and releasing
     * the lock before TID allocation.
     */
    tid = m5io_hub_tid_alloc(hub);
    if (tid < 0) {
        /* When no TID is free, also clean up expired requests in the queue. */
        mutex_lock(&hub->token_lock);
        list_for_each_entry_safe(iter, tmp, &hub->token_queue, node) {
            if (time_after(jiffies, iter->deadline)) {
                list_del_init(&iter->node);
                iter->status = -ETIMEDOUT;
                complete(&iter->done);
            } else {
                break;
            }
        }
        mutex_unlock(&hub->token_lock);
        return false;
    }

    mutex_lock(&hub->token_lock);
    list_for_each_entry_safe(iter, tmp, &hub->token_queue, node) {
        if (time_after(jiffies, iter->deadline)) {
            list_del_init(&iter->node);
            iter->status = -ETIMEDOUT;
            complete(&iter->done);
            continue;
        }
        op = iter;
        list_del_init(&op->node);
        break;
    }
    mutex_unlock(&hub->token_lock);

    if (!op) {
        m5io_hub_tid_release(hub, tid);
        return false;
    }

    flen = m5io_hub_token_frame_build(frame, (u8)tid, op->func,
                      op->payload, op->payload_len);
    memcpy(&hub->io_tx_buf[batch->len], frame, flen);
    batch->len += flen;
    batch->token_mask |= (u8)BIT(tid);
    hub->token_slot[tid].op = op;
    /*
     * TOKEN timeout of 2000 ms includes queueing time (protocol 7.6): keep the
     * deadline computed at submission; do not restart it at transmission time.
     */
    hub->token_slot[tid].deadline = op->deadline;
    atomic64_inc(&hub->dbg.token_tx);
    return true;
}

/* Assemble a complete CS transaction MOSI batch. */
static void m5io_hub_tx_batch_build(struct m5io_hub *hub,
                    struct m5io_hub_tx_batch *batch)
{
    bool tokens_queued;

    memset(batch, 0, sizeof(*batch));
    /* ACKs first; then TOKEN replies/requests; finally DATA. */
    while (m5io_hub_tx_batch_ack(hub, batch))
        ;
    while (m5io_hub_tx_batch_ctrl(hub, batch))
        ;

    mutex_lock(&hub->token_lock);
    tokens_queued = !list_empty(&hub->token_queue);
    mutex_unlock(&hub->token_lock);
    while (tokens_queued && m5io_hub_tx_batch_token(hub, batch))
        ;

    m5io_hub_tx_batch_data(hub, batch);
}

/* SPI send failure: finish the TIDs/windows consumed by this batch so callers do not wait forever. */
static void m5io_hub_tx_batch_abort(struct m5io_hub *hub,
                    const struct m5io_hub_tx_batch *batch, int error)
{
    unsigned int i;

    for (i = 0; i < M5IO_HUB_TOKEN_NR_TIDS; i++) {
        struct m5io_hub_token_op *op;

        if (!(batch->token_mask & BIT(i)))
            continue;
        op = hub->token_slot[i].op;
        m5io_hub_tid_release(hub, (int)i);
        if (op) {
            op->status = error;
            op->reply_len = 0;
            complete(&op->done);
        }
    }
    for (i = 1; i <= M5IO_HUB_CHN_MAX; i++) {
        if (!(batch->data_mask & BIT(i)))
            continue;
        if (hub->data_win[i].op)
            m5io_hub_data_win_complete(hub, &hub->data_win[i], error);
    }
}

/* =====================================================================
 * SPI transactions and the state machine main loop
 * ===================================================================== */

/*
 * Length of this SPI exchange: the maximum of the host's pending TX length, the
 * bytes still needed to complete a partial frame, and the batch bytes remaining
 * declared by the guide frame; minimum 12 B (covers the guide frame 9 B window),
 * not rounded up, capped at the single IO buffer (2048 B).
 */
static unsigned int m5io_hub_exchange_len(struct m5io_hub *hub,
                      unsigned int tx_len)
{
    unsigned int len = max_t(unsigned int,
                 max_t(unsigned int, tx_len, m5io_hub_rx_need(hub)),
                 hub->batch_bytes_left);

    len = max_t(unsigned int, len, M5IO_HUB_IO_READ_MIN);
    if (len > M5IO_HUB_IO_BUF_SIZE)
        len = M5IO_HUB_IO_BUF_SIZE;
    return len;
}

/* Send the whole assembled MOSI batch in one go; MISO reads back the same length and feeds it to the parser. */
static int m5io_hub_spi_send_batch(struct m5io_hub *hub, unsigned int len)
{
    struct spi_transfer xfer = {
        .tx_buf = hub->io_tx_buf,
        .rx_buf = hub->io_rx_buf,
    };
    unsigned int frames = 0;
    unsigned int xlen;
    int ret;

    if (!len || len > M5IO_HUB_IO_BUF_SIZE)
        return -EINVAL;

    /* Pad the batch with 0xff to extend the exchange length to exchange_len. */
    xlen = m5io_hub_exchange_len(hub, len);
    if (xlen > len)
        memset(&hub->io_tx_buf[len], 0xff, xlen - len);
    memset(hub->io_rx_buf, 0xff, xlen);
    xfer.len = xlen;

    ret = spi_sync_transfer(hub->spi, &xfer, 1);
    hub->io_last_bytes = xlen;
    if (ret) {
        hub->rx_stream_len = 0;
        hub->txn_pos = 0;
        return ret;
    }

    m5io_hub_rx_feed(hub, hub->io_rx_buf, xlen, &frames);
    return 0;
}

/* Read transaction: MOSI is all 0xff, length computed by m5io_hub_exchange_len(). */
static int m5io_hub_spi_read_dummy(struct m5io_hub *hub, bool *slave_empty)
{
    struct spi_transfer xfer = {
        .tx_buf = hub->io_tx_buf,
        .rx_buf = hub->io_rx_buf,
    };
    unsigned int frames = 0;
    unsigned int len;
    unsigned int i;
    bool all_ff = true;
    int ret;

    len = m5io_hub_exchange_len(hub, 0);
    memset(hub->io_tx_buf, 0xff, len);
    memset(hub->io_rx_buf, 0xff, len);
    xfer.len = len;

    ret = spi_sync_transfer(hub->spi, &xfer, 1);
    hub->io_last_bytes = len;
    *slave_empty = false;
    if (ret) {
        hub->rx_stream_len = 0;
        hub->txn_pos = 0;
        return ret;
    }

    m5io_hub_rx_feed(hub, hub->io_rx_buf, len, &frames);
    for (i = 0; i < len; i++) {
        if (hub->io_rx_buf[i] != 0xffU) {
            all_ff = false;
            break;
        }
    }
    *slave_empty = all_ff && !frames && !hub->rx_stream_len;
    if (*slave_empty) {
        /* Buffer drained: batch accounting and discard state are no longer meaningful. */
        hub->batch_bytes_left = 0;
        hub->batch_active = false;
        hub->rx_discard = false;
    }
    return 0;
}

/*
 * Work that needs later SPI transactions to make progress: in-flight
 * TOKEN/DATA, queued ACKs/reply frames, unconsumed partial frames and
 * unfinished uplink windows. needs_resync is not included here -- it is not
 * wire work but triggers session rebuild from io_run()/irq_thread() after
 * spi_lock is released; counting it in the drain-loop exit condition would make
 * io_run_locked spin up to M5IO_HUB_IO_MAX_XFERS 12 B read transactions (~77 ms)
 * after slave_empty on READY=0 detection, delaying the rebuild trigger.
 */
static bool m5io_hub_sm_busy(struct m5io_hub *hub)
{
    unsigned int tid;
    unsigned int chn;

    for (tid = 0; tid < M5IO_HUB_TOKEN_NR_TIDS; tid++)
        if (hub->token_slot[tid].op)
            return true;
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++)
        if (hub->data_win[chn].op)
            return true;
    if (hub->ack_queue_len || hub->ctrl_queue_len)
        return true;
    if (hub->rx_stream_len)
        return true;
    /*
     * Uplink windows are also outstanding work: unfinished windows rely on
     * timeout_work to check the 1 s resend request and 30 s timeout every 100 ms,
     * so the timer must not stop just because the downlink is idle.
     */
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++) {
        struct m5io_hub_rx_chan *chan = &hub->rx_chan[chn];
        unsigned int i;

        if (chan->pending.used)
            return true;
        for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++)
            if (chan->win[i].used)
                return true;
    }
    return false;
}

static bool m5io_hub_sm_outstanding(struct m5io_hub *hub)
{
    if (READ_ONCE(hub->needs_resync))
        return true;
    return m5io_hub_sm_busy(hub);
}

static bool m5io_hub_sm_has_queued_work(struct m5io_hub *hub)
{
    bool queued;

    mutex_lock(&hub->token_lock);
    queued = !list_empty(&hub->token_queue);
    mutex_unlock(&hub->token_lock);
    if (queued)
        return true;
    mutex_lock(&hub->data_lock);
    queued = !list_empty(&hub->data_queue);
    mutex_unlock(&hub->data_lock);
    return queued;
}

static void m5io_hub_io_schedule_timeouts(struct m5io_hub *hub)
{
    if (READ_ONCE(hub->removing) || READ_ONCE(hub->ota_active))
        return;
    if (!m5io_hub_sm_outstanding(hub) && !m5io_hub_sm_has_queued_work(hub))
        return;
    /*
     * Only queue_delayed_work can be used here: this function is called
     * repeatedly from io_run() by the 20 ms poll_work / IRQ thread, so
     * mod_delayed_work would keep pushing an already queued timeout_work further
     * out (+100 ms each time), making timeout_work never run while operations
     * are in flight and disabling the 1 s resend request / 2 s TOKEN timeout /
     * 30 s abandon notification. queue_delayed_work is a no-op for an already
     * queued work item and does not delay it.
     */
    queue_delayed_work(system_wq, &hub->timeout_work,
               msecs_to_jiffies(M5IO_HUB_TIMER_PERIOD_MS));
}

/* Caller must already hold spi_lock. */
static void m5io_hub_io_run_locked(struct m5io_hub *hub)
{
    unsigned int xfers = 0;
    unsigned long bytes = 0;

    while (xfers < M5IO_HUB_IO_MAX_XFERS && bytes < M5IO_HUB_IO_MAX_BYTES) {
        struct m5io_hub_tx_batch batch;
        bool slave_empty = false;
        int ret;

        if (READ_ONCE(hub->removing) || READ_ONCE(hub->ota_active))
            break;

        m5io_hub_tx_batch_build(hub, &batch);
        if (batch.len) {
            ret = m5io_hub_spi_send_batch(hub, batch.len);
            if (ret) {
                dev_err_ratelimited(hub->dev,
                            "SPI batch send failed: %d\n", ret);
                m5io_hub_tx_batch_abort(hub, &batch, ret);
                break;
            }
            xfers++;
            bytes += hub->io_last_bytes;
            continue;
        }

        /* No pending TX frames: keep reading MISO only while there is uplink data or in-flight work. */
        if (!atomic_read(&hub->host_ready) && !m5io_hub_sm_busy(hub) &&
            !m5io_hub_sm_has_queued_work(hub))
            break;

        ret = m5io_hub_spi_read_dummy(hub, &slave_empty);
        if (ret) {
            dev_err_ratelimited(hub->dev, "SPI read failed: %d\n", ret);
            break;
        }
        xfers++;
        bytes += hub->io_last_bytes;

        if (slave_empty) {
            atomic_set(&hub->host_ready, 0);
            /*
             * When needs_resync is set, return immediately to trigger rebuild
             * once the current batch is drained; do not spin waiting for
             * in-flight operations of the old session. Other cases keep the
             * existing drain exit condition.
             */
            if (!hub->rx_stream_len &&
                (!m5io_hub_sm_busy(hub) ||
                 READ_ONCE(hub->needs_resync)))
                break;
        }
    }
}

static void m5io_hub_io_run(struct m5io_hub *hub)
{
    if (READ_ONCE(hub->ota_active) || !READ_ONCE(hub->sm_ready) ||
        READ_ONCE(hub->removing))
        return;

    mutex_lock(&hub->spi_lock);
    m5io_hub_io_run_locked(hub);
    mutex_unlock(&hub->spi_lock);
    /* READY=0 detection only sets the flag in the receive path; trigger rebuild here (spi_lock released). */
    if (!READ_ONCE(hub->session_ready) && READ_ONCE(hub->needs_resync))
        m5io_hub_session_trigger(hub, true);
    m5io_hub_io_schedule_timeouts(hub);
}

static void m5io_hub_kick_io(struct m5io_hub *hub)
{
    if (!hub || !READ_ONCE(hub->sm_ready) || READ_ONCE(hub->removing))
        return;
    schedule_work(&hub->io_work);
}

/* =====================================================================
 * Timeout handling: TOKEN 2 s + quarantine, DATA 30 s abandon notification, uplink 1 s resend request
 * ===================================================================== */

/* Uplink window maintenance: resend request after 1 s without a new frame (up to 3 times), drop after 30 s without progress. */
static void m5io_hub_rx_win_timer(struct m5io_hub *hub, u8 chn,
                  struct m5io_hub_rx_window *win)
{
    struct m5io_hub_rx_chan *chan = &hub->rx_chan[chn];
    unsigned long now = jiffies;

    if (!win->used)
        return;
    if (time_after(now, win->last_progress +
                 msecs_to_jiffies(M5IO_HUB_RX_WIN_TIMEOUT_MS))) {
        atomic64_inc(&hub->dbg.uplink_timeout);
        m5io_hub_rx_win_clear(win);
        return;
    }
    if (win->resend_count >= M5IO_HUB_RESEND_MAX)
        return;
    if (time_before(now, win->last_progress +
                msecs_to_jiffies(M5IO_HUB_T_RESEND_MS)))
        return;
    if (win->last_resend &&
        time_before(now, win->last_resend +
                msecs_to_jiffies(M5IO_HUB_T_RESEND_MS)))
        return;
    m5io_hub_rx_win_send_resend(hub, chn, win);
    /*
     * Protocol 8.3: after sending a resend request the receiver moves the window
     * to **pending-resume**, keeping reassembly state and the last received SEQ
     * while no longer occupying one of the 2 open slots; the first frame with a
     * new PID on that channel resumes it (see the resume branch in
     * m5io_hub_rx_uplink_frame). If pending is already in use, keep the window
     * open and request again on the next T_resend round.
     */
    if (win != &chan->pending && !chan->pending.used) {
        chan->pending = *win;
        /* Buffer ownership has transferred; clear the struct only, do not free. */
        memset(win, 0, sizeof(*win));
    }
}

static void m5io_hub_timeout_work(struct work_struct *work)
{
    struct m5io_hub *hub =
        container_of(to_delayed_work(work), struct m5io_hub, timeout_work);
    unsigned int tid;
    unsigned int chn;
    unsigned int i;
    unsigned int queued_before;
    bool more;
    bool session_pending;
    bool need_io;

    if (READ_ONCE(hub->removing))
        return;

    mutex_lock(&hub->spi_lock);
    if (READ_ONCE(hub->ota_active) || READ_ONCE(hub->removing)) {
        mutex_unlock(&hub->spi_lock);
        return;
    }
    queued_before = hub->ack_queue_len + hub->ctrl_queue_len;

    /* TOKEN: 2 s timeout -> quarantine; release the TID when quarantine expires. */
    for (tid = 0; tid < M5IO_HUB_TOKEN_NR_TIDS; tid++) {
        struct m5io_hub_token_op *op = hub->token_slot[tid].op;

        if (op && time_after(jiffies, hub->token_slot[tid].deadline)) {
            atomic64_inc(&hub->dbg.token_timeout);
            op->status = -ETIMEDOUT;
            op->reply_len = 0;
            complete(&op->done);
            m5io_hub_tid_quarantine(hub, (int)tid);
        }
        if (test_bit(tid, &hub->tid_busy) &&
            hub->tid_quarantine_until[tid] &&
            time_after(jiffies, hub->tid_quarantine_until[tid]))
            m5io_hub_tid_release(hub, (int)tid);
    }

    /* Downlink DATA: abandon after 30 s without progress (timed from status=0 ACKs) and notify the peer. */
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++) {
        struct m5io_hub_data_window *win = &hub->data_win[chn];

        if (!win->op || !time_after(jiffies, win->progress_deadline))
            continue;
        int err = -ETIMEDOUT;

        atomic64_inc(&hub->dbg.win_timeout);
        /*
         * The TX direction completed and only the returned data never arrived:
         * Profile §2.5 requires -EPROTO (not a generic window timeout).
         */
        if (win->op->tx_ack_ok &&
            (win->op->rx_hdr_want || win->op->rx_data_cap) &&
            !win->op->rx_done)
            err = -EPROTO;
        dev_warn_ratelimited(hub->dev,
                     "DATA chn %u window timeout: pid %u op %u/%u ack %u qfree %u\n",
                     chn, win->pid,
                     (unsigned int)win->next_frame,
                     (unsigned int)win->op->frame_count,
                     win->awaiting_ack ? 1U : 0U, win->qfree);
        /*
         * Abandon notification: kind=1,status=7 (protocol 8.3/8.7); SEQ is the
         * last SEQ sent in the abandoned window, and the receiver matches its
         * open/pending-resume windows by (CH,PID,SEQ).
         */
        m5io_hub_ack_enqueue(hub, (u8)chn, win->pid, win->inflight_seq,
                     M5IO_HUB_ACK_KIND_COMPLETE,
                     M5IO_HUB_STATUS_EIO, 255);
        hub->abandoned_pid[chn] = win->pid;
        hub->abandoned_at[chn] = jiffies;
        m5io_hub_data_win_complete(hub, win, err);
    }

    /*
     * Reply-data direction of a downlink window: if no new reply frame arrives
     * within T_resend after TX completion (tx_ack_ok), send one STATUS=5 resend
     * request (up to 3 times).
     * Reply data for CH1~CH6 reuses the downlink PID, and the MCU cannot switch
     * to a new PID per 8.3, so this only requests "resend with original PID +
     * original SEQ"; the receive side deduplicates by SEQ (a duplicate frame
     * resends the original ACK).
     */
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++) {
        struct m5io_hub_data_window *win = &hub->data_win[chn];
        struct m5io_hub_data_op *op = win->op;

        if (!op || !op->tx_ack_ok || op->rx_done)
            continue;
        if (!op->rx_hdr_want && !op->rx_data_cap)
            continue;
        if (op->rx_resend_count >= M5IO_HUB_RESEND_MAX)
            continue;
        if (time_before(jiffies, op->rx_last_progress +
                    msecs_to_jiffies(M5IO_HUB_T_RESEND_MS)))
            continue;
        if (op->rx_last_resend &&
            time_before(jiffies, op->rx_last_resend +
                    msecs_to_jiffies(M5IO_HUB_T_RESEND_MS)))
            continue;
        atomic64_inc(&hub->dbg.ack_resend_req);
        m5io_hub_ack_enqueue(hub, (u8)chn, win->pid,
                     op->rx_seq_valid ? op->rx_last_seq : 0,
                     M5IO_HUB_ACK_KIND_WINDOW,
                     M5IO_HUB_STATUS_RESEND,
                     m5io_hub_rx_op_qfree(op));
        op->rx_last_resend = jiffies;
        op->rx_resend_count++;
    }

    /* Uplink window maintenance (two open + one pending-resume). */
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++) {
        struct m5io_hub_rx_chan *chan = &hub->rx_chan[chn];

        for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++)
            m5io_hub_rx_win_timer(hub, (u8)chn, &chan->win[i]);
        if (chan->pending.used)
            m5io_hub_rx_win_timer(hub, (u8)chn, &chan->pending);
    }

    /*
     * This round may have queued three kinds of ACKs (uplink 1 s resend
     * request, downlink 30 s abandon notification, CH1~CH6 reply-data status=5
     * resend request), but ack_queue is driven only by io_work / the IRQ thread,
     * so timeout_work must kick once after unlocking; otherwise ACKs sit in the
     * queue forever. kick_io requires sm_ready; before the session is ready,
     * ACKs stay queued until the session is established.
     */
    need_io = (hub->ack_queue_len + hub->ctrl_queue_len) > queued_before;
    mutex_unlock(&hub->spi_lock);
    if (need_io)
        m5io_hub_kick_io(hub);

    /* Queued operations fall back to their own deadline for completion (so callers do not wait for the full upper-layer timeout). */
    {
        struct m5io_hub_data_op *op;
        struct m5io_hub_data_op *tmp;
        struct m5io_hub_token_op *top;
        struct m5io_hub_token_op *ttmp;

        mutex_lock(&hub->data_lock);
        list_for_each_entry_safe(op, tmp, &hub->data_queue, node) {
            if (time_after(jiffies, op->deadline)) {
                list_del_init(&op->node);
                m5io_hub_data_op_complete(op, -ETIMEDOUT);
            }
        }
        mutex_unlock(&hub->data_lock);

        mutex_lock(&hub->token_lock);
        list_for_each_entry_safe(top, ttmp, &hub->token_queue, node) {
            if (time_after(jiffies, top->deadline)) {
                list_del_init(&top->node);
                top->status = -ETIMEDOUT;
                complete(&top->done);
            }
        }
        mutex_unlock(&hub->token_lock);
    }

    more = m5io_hub_sm_outstanding(hub) || m5io_hub_sm_has_queued_work(hub);

    /* Retry SYS_VERSION/READY periodically while the session is not ready, so an MCU that powers up later also converges. */
    session_pending = READ_ONCE(hub->session_started) &&
              !READ_ONCE(hub->session_ready) &&
              !READ_ONCE(hub->session_running);
    if (session_pending &&
        time_after(jiffies, hub->session_last_try +
                 msecs_to_jiffies(M5IO_HUB_SESSION_RETRY_MS)))
        m5io_hub_session_trigger(hub, false);

    if (more && !READ_ONCE(hub->removing))
        mod_delayed_work(system_wq, &hub->timeout_work,
                 msecs_to_jiffies(M5IO_HUB_TIMER_PERIOD_MS));
    else if (session_pending && !READ_ONCE(hub->removing))
        mod_delayed_work(system_wq, &hub->timeout_work,
                 msecs_to_jiffies(M5IO_HUB_TIMER_PERIOD_MS));
}

static void m5io_hub_io_work(struct work_struct *work)
{
    m5io_hub_io_run(container_of(work, struct m5io_hub, io_work));
}

static void m5io_hub_poll_work(struct work_struct *work)
{
    struct m5io_hub *hub =
        container_of(to_delayed_work(work), struct m5io_hub, poll_work);

    if (!READ_ONCE(hub->poll_enabled) || READ_ONCE(hub->removing))
        return;
    atomic_set(&hub->host_ready, 1);
    m5io_hub_io_run(hub);
    if (READ_ONCE(hub->poll_enabled) && !READ_ONCE(hub->removing))
        mod_delayed_work(system_wq, &hub->poll_work,
                 msecs_to_jiffies(M5IO_HUB_POLL_PERIOD_MS));
}

static irqreturn_t m5io_hub_irq_thread(int irq, void *data)
{
    struct m5io_hub *hub = data;

    (void)irq;
    if (READ_ONCE(hub->removing))
        return IRQ_HANDLED;
    if (READ_ONCE(hub->ota_active)) {
        /* During the raw OTA IAP phase, HOST_READY is used as the IAP reply signal. */
        complete(&hub->ota_ready);
        return IRQ_HANDLED;
    }

    /* IRQ means the MCU has data to be read; io_run then performs a read transaction. */
    atomic_set(&hub->host_ready, 1);

    /*
     * OTA holds spi_lock throughout the raw IAP phase; use trylock here and hand
     * off to a workqueue on failure, never blocking the IRQ thread.
     */
    if (!mutex_trylock(&hub->spi_lock)) {
        schedule_work(&hub->io_work);
        return IRQ_HANDLED;
    }
    m5io_hub_io_run_locked(hub);
    mutex_unlock(&hub->spi_lock);
    if (!READ_ONCE(hub->session_ready) && READ_ONCE(hub->needs_resync))
        m5io_hub_session_trigger(hub, true);
    m5io_hub_io_schedule_timeouts(hub);
    return IRQ_HANDLED;
}

/* After a successful reset/FLUSH, clear the host-side windows and parser state for a single channel (other channels unaffected). */
static void m5io_hub_sm_abort_channel(struct m5io_hub *hub, u8 chn, int error)
{
    if (!hub || chn < 1 || chn > M5IO_HUB_CHN_MAX)
        return;

    mutex_lock(&hub->spi_lock);
    if (hub->data_win[chn].op)
        m5io_hub_data_win_complete(hub, &hub->data_win[chn], error);
    m5io_hub_rx_channel_reset(hub, chn);
    mutex_unlock(&hub->spi_lock);

    mutex_lock(&hub->data_lock);
    hub->data_seq[chn] = 0;
    mutex_unlock(&hub->data_lock);
}

/* Abort all in-flight operations (used for OTA takeover/unload/session rebuild); queued ops are handled by queues_abort. */
static void m5io_hub_sm_abort(struct m5io_hub *hub, int error)
{
    unsigned int tid;
    unsigned int chn;

    mutex_lock(&hub->spi_lock);
    for (tid = 0; tid < M5IO_HUB_TOKEN_NR_TIDS; tid++) {
        struct m5io_hub_token_op *op = hub->token_slot[tid].op;

        m5io_hub_tid_release(hub, (int)tid);
        if (op) {
            op->status = error;
            complete(&op->done);
        }
    }
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++) {
        if (hub->data_win[chn].op)
            m5io_hub_data_win_complete(hub, &hub->data_win[chn], error);
    }
    m5io_hub_rx_channels_reset(hub);
    m5io_hub_tx_queue_flush(hub);
    hub->rx_stream_len = 0;
    hub->txn_pos = 0;
    hub->guide_seq_valid = false;
    hub->batch_bytes_left = 0;
    hub->batch_active = false;
    hub->batch_end_pending = false;
    hub->rx_discard = false;
    hub->event_seq_valid = false;
    hub->event_last_seq = 0;
    mutex_unlock(&hub->spi_lock);
}

/* =====================================================================
 * Session rebuild (READY=0) and sub-driver resync registration
 * ===================================================================== */

static void m5io_hub_session_trigger(struct m5io_hub *hub, bool force)
{
    if (!hub || READ_ONCE(hub->removing) || !hub->session_wq)
        return;

    mutex_lock(&hub->session_lock);
    if (hub->session_running) {
        /* A forced request arrived while a rebuild is running: run another round afterwards to avoid overwriting state. */
        if (force)
            hub->session_again = true;
        mutex_unlock(&hub->session_lock);
        return;
    }
    if (!force && READ_ONCE(hub->session_ready)) {
        mutex_unlock(&hub->session_lock);
        return;
    }
    hub->session_again = false;
    hub->session_running = true;
    queue_delayed_work(hub->session_wq, &hub->session_work, 0);
    mutex_unlock(&hub->session_lock);
}

/*
 * During the first probe session, sub-device probes may race with MCU
 * power-up: if the MCU did not answer at that time, gpio/i2c/backlight probes
 * fail and stay unbound, with no retry path after the MCU comes up. After the
 * first session's SYS_VERSION succeeds, call device_attach() once on the
 * remaining unbound hub DT children so they probe again before READY is sent
 * (they register_resync + confirm first, so later READY=0 rebuilds cover them).
 * On a normal boot all children are already bound; this function only iterates
 * and checks, issuing no wire requests.
 */
static void m5io_hub_retry_unbound_children(struct m5io_hub *hub)
{
    struct platform_device *pdev;

    if (!hub->spi || !hub->spi->dev.of_node)
        return;
    for_each_available_child_of_node_scoped(hub->spi->dev.of_node, np) {
        pdev = of_find_device_by_node(np);
        if (!pdev)
            continue;
        if (!pdev->dev.driver) {
            int ret = device_attach(&pdev->dev);

            dev_info(hub->dev, "reattach unbound child %s: %d\n",
                dev_name(&pdev->dev), ret);
        }
        put_device(&pdev->dev);
    }
}

/*
 * Session rebuild work item. Runs on the core's dedicated ordered workqueue
 * (process context), not on the caller's thread, and calls sub-driver resync
 * callbacks without holding spi_lock, so callbacks may safely call m5io_hub_*
 * APIs to replay configuration.
 *
 * Flow: SYS_VERSION verifies the application is online -> sub-driver resync
 * (rebuild only) -> SYS_M5HUB_READY. If any resync or SYS command fails, READY
 * is **not** sent and needs_resync is kept so timeout_work retries the whole
 * rebuild later; setting READY=1 must not mask incomplete configuration.
 */
static void m5io_hub_session_work(struct work_struct *work)
{
    struct m5io_hub *hub = container_of(to_delayed_work(work),
                        struct m5io_hub, session_work);
    struct m5io_hub_resync_member *member;
    unsigned int tries;
    unsigned int failed = 0;
    int ret = -ETIMEDOUT;
    bool first;
    ktime_t session_start = ktime_get();
    ktime_t ready0_at = 0;

    if (READ_ONCE(hub->removing)) {
        ret = -ENODEV;
        goto out_done;
    }
    /* Record the end-to-end duration from READY=0 detection to ready in this round (diagnostics only). */
    ready0_at = READ_ONCE(hub->ready0_at);
    WRITE_ONCE(hub->ready0_at, (ktime_t)0);

    /*
     * 1. First abandon protocol state of the old session. The MCU may have
     *    restarted, so in-flight TOKEN/DATA and uplink windows are untrusted;
     *    waiting callers immediately get -ECONNRESET.
     *    needs_resync is cleared when processing starts: success leaves it clear,
     *    failure sets it again in out_retry; a new READY=0 during this round sets
     *    it again and requests another round.
     */
    WRITE_ONCE(hub->needs_resync, false);
    m5io_hub_queues_abort(hub, -ECONNRESET);
    atomic64_inc(&hub->dbg.session_resync);

    /* 2. Poll SYS_VERSION to confirm the MCU application is online. */
    for (tries = 0; tries < M5IO_HUB_SESSION_VERSION_TRIES; tries++) {
        if (READ_ONCE(hub->removing)) {
            ret = -ENODEV;
            goto out_done;
        }
        ret = m5io_hub_sys_version(hub, NULL);
        if (!ret)
            break;
        if (ret == -ENODEV)
            goto out_done;
        msleep(M5IO_HUB_SESSION_VERSION_DELAY_MS);
    }
    if (ret) {
        dev_warn_ratelimited(hub->dev,
                     "session rebuild: SYS_VERSION failed (%d)\n", ret);
        goto out_retry;
    }

    first = READ_ONCE(hub->session_first);
    if (first) {
        /*
         * 3a. First probe session: sub-drivers perform initial configuration in
         *     their probes; wait for all of them to report session_confirm, then
         *     send READY once (with a fallback timeout so a missing module never
         *     prevents READY).
         *
         * If some probes failed because the MCU was not ready during sub-device
         * probe, retry unbound children once; after reprobing they register
         * resync and confirm.
         */
        m5io_hub_retry_unbound_children(hub);
        wait_event_timeout(hub->session_wait,
                   READ_ONCE(hub->session_confirmed_count) >=
                   READ_ONCE(hub->session_member_count),
                   msecs_to_jiffies(M5IO_HUB_SESSION_CONFIRM_WAIT_MS));
        if (READ_ONCE(hub->session_confirmed_count) <
            READ_ONCE(hub->session_member_count))
            dev_dbg(hub->dev,
                "session: %u/%u subdriver(s) confirmed, sending READY anyway\n",
                READ_ONCE(hub->session_confirmed_count),
                READ_ONCE(hub->session_member_count));
    } else {
        /*
         * 3b. Session rebuild: serially call registered sub-drivers' resync
         *     callbacks to replay configuration. Failures do not block other
         *     drivers (all run to completion), but READY is not sent this round.
         *
         * Locking rules: resync callbacks call m5io_hub_* APIs, which wait for
         * io_work to make progress; therefore callbacks must **not** be called
         * with session_lock held (the IO path may be waiting for session_lock).
         * Snapshot the members under session_lock first, then call each one under
         * resync_lock (which prevents unregister from freeing members).
         */
        struct m5io_hub_resync_snap {
            struct device *dev;
            const struct m5io_hub_resync_ops *ops;
        } snap[M5IO_HUB_RESYNC_SNAP_MAX];
        unsigned int snap_count = 0;
        unsigned int j;
        int fm_ret;

        /*
         * funMode ownership must be replayed before gpio resync: an MCU reset
         * switches muxed pins back to native peripherals; restore the user's last
         * successfully applied funMode first so gpio resync can correctly replay
         * pinMode/digitalWrite/interrupt for that pin; pins owned by native
         * peripherals are skipped by the gpio sub-driver during resync.
         */
        fm_ret = m5io_hub_gpio_fun_mode_replay(hub);
        if (fm_ret) {
            failed++;
            dev_warn_ratelimited(hub->dev,
                         "resync: funMode replay failed: %d\n", fm_ret);
        }

        mutex_lock(&hub->resync_lock);
        mutex_lock(&hub->session_lock);
        list_for_each_entry(member, &hub->session_members, node) {
            if (snap_count >= ARRAY_SIZE(snap))
                break;
            snap[snap_count].dev = member->dev;
            snap[snap_count].ops = member->ops;
            snap_count++;
        }
        mutex_unlock(&hub->session_lock);

        for (j = 0; j < snap_count; j++) {
            int mret;

            if (READ_ONCE(hub->removing))
                break;
            if (!snap[j].ops || !snap[j].ops->resync)
                continue;
            mret = snap[j].ops->resync(snap[j].dev);
            if (mret) {
                failed++;
                dev_warn_ratelimited(hub->dev,
                             "resync %s failed: %d\n",
                             dev_name(snap[j].dev), mret);
            }
        }
        mutex_unlock(&hub->resync_lock);
        if (failed) {
            ret = -EIO;
            goto out_retry;
        }
    }

    /* 4. SYS_M5HUB_READY: set the MCU ready flag to 1; the next guide batch carries 1. */
    ret = m5io_hub_sys_ready(hub);
    if (ret) {
        dev_warn_ratelimited(hub->dev,
                     "session: SYS_M5HUB_READY failed (%d)\n", ret);
        goto out_retry;
    }

    WRITE_ONCE(hub->session_ready, true);
    WRITE_ONCE(hub->needs_resync, false);
    WRITE_ONCE(hub->session_first, false);
    atomic64_inc(&hub->dbg.session_ready);
    {
        ktime_t now = ktime_get();
        s64 resync_ns = ktime_to_ns(ktime_sub(now, session_start));
        s64 detect_ns = ready0_at ?
                ktime_to_ns(ktime_sub(now, ready0_at)) : 0;

        WRITE_ONCE(hub->last_resync_ms,
               (u64)(resync_ns > 0 ? resync_ns / 1000000LL : 0));
        WRITE_ONCE(hub->last_detect_ms,
               (u64)(detect_ns > 0 ? detect_ns / 1000000LL : 0));
    }
    dev_info(hub->dev, "M5IO-HUB session ready (SYS_VERSION ok, READY=1)\n");
    goto out_done;

out_retry:
    /* Keep the pending-rebuild flag for periodic retry by timeout_work; do not set READY to 1. */
    if (!READ_ONCE(hub->removing)) {
        if (READ_ONCE(hub->session_ready)) {
            WRITE_ONCE(hub->session_ready, false);
            m5io_hub_queues_abort(hub, -ECONNRESET);
        }
        WRITE_ONCE(hub->needs_resync, true);
    }
out_done:
    hub->session_last_try = jiffies;
    mutex_lock(&hub->session_lock);
    hub->session_running = false;
    hub->session_gen++;
    mutex_unlock(&hub->session_lock);
    /*
     * Wake waiters on session_wait (e.g. sys_reset) and first-round confirm
     * waiters; if a forced request arrived during rebuild, run another round.
     */
    wake_up_all(&hub->session_wait);
    if (READ_ONCE(hub->session_again) && !READ_ONCE(hub->removing))
        m5io_hub_session_trigger(hub, true);
    /*
     * Ensure timeout_work keeps running while the session is not ready:
     * otherwise, when a REQ failure leaves no in-flight operation, nobody would
     * schedule the 5 s retry again (recovery would stall halfway).
     */
    if (!READ_ONCE(hub->session_ready) && !READ_ONCE(hub->removing))
        mod_delayed_work(system_wq, &hub->timeout_work,
                 msecs_to_jiffies(M5IO_HUB_TIMER_PERIOD_MS));
}

/*
 * Wait for session rebuild to produce a result; returns 0 when the session is
 * ready. Uses a generation counter to detect "another round completed", so it
 * does not immediately return a stale result because completion is already
 * signaled.
 */
static int m5io_hub_session_wait(struct m5io_hub *hub, unsigned int timeout_ms)
{
    unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
    unsigned int gen = READ_ONCE(hub->session_gen);

    for (;;) {
        unsigned long remain;

        if (READ_ONCE(hub->session_ready))
            return 0;
        if (time_after_eq(jiffies, deadline))
            return -ETIMEDOUT;
        remain = deadline - jiffies;
        wait_event_timeout(hub->session_wait,
                   READ_ONCE(hub->session_gen) != gen,
                   remain);
        if (READ_ONCE(hub->session_gen) != gen) {
            gen = READ_ONCE(hub->session_gen);
            if (READ_ONCE(hub->session_ready))
                return 0;
            if (READ_ONCE(hub->session_running))
                continue;
            /*
             * One round ended but not ready: if a background retry is planned
             * (needs_resync triggers timeout_work again after 5 s), keep waiting
             * within the total budget; otherwise report an error.
             */
            if (READ_ONCE(hub->needs_resync))
                continue;
            return -EIO;
        }
    }
}

int m5io_hub_session_resync(struct m5io_hub *hub)
{
    if (!hub)
        return -EINVAL;
    m5io_hub_session_trigger(hub, true);
    return m5io_hub_session_wait(hub, M5IO_HUB_SESSION_TIMEOUT_MS);
}
EXPORT_SYMBOL_GPL(m5io_hub_session_resync);

int m5io_hub_register_resync(struct m5io_hub *hub, struct device *dev,
                 const struct m5io_hub_resync_ops *ops)
{
    struct m5io_hub_resync_member *member;

    if (!hub || !dev || !ops)
        return -EINVAL;
    member = kzalloc(sizeof(*member), GFP_KERNEL);
    if (!member)
        return -ENOMEM;
    member->dev = dev;
    member->ops = ops;
    INIT_LIST_HEAD(&member->node);

    mutex_lock(&hub->session_lock);
    list_add_tail(&member->node, &hub->session_members);
    hub->session_member_count++;
    mutex_unlock(&hub->session_lock);
    wake_up_all(&hub->session_wait);
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_register_resync);

void m5io_hub_unregister_resync(struct m5io_hub *hub, struct device *dev)
{
    struct m5io_hub_resync_member *member;
    struct m5io_hub_resync_member *tmp;

    if (!hub || !dev)
        return;
    /* Wait for running resync callbacks to finish before freeing members, so a callback cannot use a freed dev. */
    mutex_lock(&hub->resync_lock);
    mutex_lock(&hub->session_lock);
    list_for_each_entry_safe(member, tmp, &hub->session_members, node) {
        if (member->dev != dev)
            continue;
        list_del(&member->node);
        if (hub->session_member_count)
            hub->session_member_count--;
        if (member->confirmed && hub->session_confirmed_count)
            hub->session_confirmed_count--;
        kfree(member);
        break;
    }
    mutex_unlock(&hub->session_lock);
    mutex_unlock(&hub->resync_lock);
    wake_up_all(&hub->session_wait);
}
EXPORT_SYMBOL_GPL(m5io_hub_unregister_resync);

int m5io_hub_session_confirm(struct m5io_hub *hub, struct device *dev)
{
    struct m5io_hub_resync_member *member;
    int ret = -EINVAL;

    if (!hub || !dev)
        return -EINVAL;
    mutex_lock(&hub->session_lock);
    list_for_each_entry(member, &hub->session_members, node) {
        if (member->dev != dev)
            continue;
        if (!member->confirmed) {
            member->confirmed = true;
            hub->session_confirmed_count++;
        }
        ret = 0;
        break;
    }
    mutex_unlock(&hub->session_lock);
    wake_up_all(&hub->session_wait);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_session_confirm);

bool m5io_hub_session_is_ready(struct m5io_hub *hub)
{
    return hub && READ_ONCE(hub->session_ready);
}
EXPORT_SYMBOL_GPL(m5io_hub_session_is_ready);

/* =====================================================================
 * API entry points: OTA exclusivity check + active call counting
 * ===================================================================== */

static int m5io_hub_api_enter(struct m5io_hub *hub)
{
    if (!hub || !hub->spi)
        return -ENODEV;
    if (READ_ONCE(hub->removing))
        return -ENODEV;
    /* During maintenance (OTA), only the thread holding bus ownership may continue issuing requests. */
    if (READ_ONCE(hub->ota_active) && READ_ONCE(hub->bus_owner) != current)
        return -EBUSY;
    atomic_inc(&hub->active_apis);
    if (READ_ONCE(hub->removing) ||
        (READ_ONCE(hub->ota_active) && READ_ONCE(hub->bus_owner) != current)) {
        if (atomic_dec_and_test(&hub->active_apis))
            wake_up(&hub->api_wait);
        return READ_ONCE(hub->removing) ? -ENODEV : -EBUSY;
    }
    return 0;
}

static void m5io_hub_api_leave(struct m5io_hub *hub)
{
    if (atomic_dec_and_test(&hub->active_apis))
        wake_up(&hub->api_wait);
}

/* Send one TOKEN request (payload[0]=SUB) and only inspect the status code. */
static int m5io_hub_api_token(struct m5io_hub *hub, u8 func, u8 sub,
                  const void *params, u8 params_len)
{
    int ret = m5io_hub_api_enter(hub);

    if (ret)
        return ret;
    ret = m5io_hub_token_submit(hub, func, sub, params, params_len, NULL,
                    0, NULL);
    m5io_hub_api_leave(hub);
    return ret;
}

/* Send one TOKEN request and retrieve the reply payload (payload[0]=status, followed by data). */
static int m5io_hub_api_token_reply(struct m5io_hub *hub, u8 func, u8 sub,
                    const void *params, u8 params_len,
                    u8 *reply, u8 reply_cap, u8 *reply_len)
{
    int ret = m5io_hub_api_enter(hub);

    if (ret)
        return ret;
    ret = m5io_hub_token_submit(hub, func, sub, params, params_len, reply,
                    reply_cap, reply_len);
    m5io_hub_api_leave(hub);
    return ret;
}

/* =====================================================================
 * FUNC=1 GPIO
 * ===================================================================== */

int m5io_hub_gpio_pinMode(struct m5io_hub *hub, u8 pin, u8 mode)
{
    u8 params[2];

    if (pin >= M5IO_HUB_NGPIO || mode > M5IO_HUB_GPIO_DIR_INPUT)
        return -EINVAL;
    params[0] = pin;
    params[1] = mode;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_GPIO,
                  M5IO_HUB_GPIO_SUB_PINMODE, params, sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_gpio_pinMode);

int m5io_hub_gpio_digitalWrite(struct m5io_hub *hub, u8 pin, u8 value)
{
    u8 params[2];

    if (pin >= M5IO_HUB_NGPIO)
        return -EINVAL;
    params[0] = pin;
    params[1] = value ? 1 : 0;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_GPIO,
                  M5IO_HUB_GPIO_SUB_DIGITAL_WRITE, params,
                  sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_gpio_digitalWrite);

int m5io_hub_gpio_digitalRead(struct m5io_hub *hub, u8 pin)
{
    u8 params[1];
    u8 reply[2] = {};
    u8 reply_len = 0;
    int ret;

    if (pin >= M5IO_HUB_NGPIO)
        return -EINVAL;
    params[0] = pin;
    ret = m5io_hub_api_token_reply(hub, M5IO_HUB_FUNC_GPIO,
                       M5IO_HUB_GPIO_SUB_DIGITAL_READ, params,
                       sizeof(params), reply, sizeof(reply),
                       &reply_len);
    if (ret)
        return ret;
    if (reply_len != 2)
        return -EPROTO;
    return reply[1] ? 1 : 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_gpio_digitalRead);

int m5io_hub_gpio_attachInterrupt(struct m5io_hub *hub, u8 pin, u8 type,
                  m5io_hub_gpio_irq_handler_t handler,
                  void *data)
{
    u8 params[2];
    int ret;

    if (pin >= M5IO_HUB_NGPIO || !handler)
        return -EINVAL;
    if (type > M5IO_HUB_GPIO_EDGE_BOTH)
        return -EINVAL;
    params[0] = pin;
    params[1] = type;
    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_GPIO,
                 M5IO_HUB_GPIO_SUB_ATTACH_INTERRUPT, params,
                 sizeof(params));
    if (ret)
        return ret;

    mutex_lock(&hub->gpio_irq_lock);
    hub->gpio_irq_handler[pin] = handler;
    hub->gpio_irq_data[pin] = data;
    mutex_unlock(&hub->gpio_irq_lock);
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_gpio_attachInterrupt);

int m5io_hub_gpio_detachInterrupt(struct m5io_hub *hub, u8 pin)
{
    u8 params[1];
    int ret;

    if (pin >= M5IO_HUB_NGPIO)
        return -EINVAL;
    params[0] = pin;
    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_GPIO,
                 M5IO_HUB_GPIO_SUB_DETACH_INTERRUPT, params,
                 sizeof(params));
    if (ret)
        return ret;

    mutex_lock(&hub->gpio_irq_lock);
    hub->gpio_irq_handler[pin] = NULL;
    hub->gpio_irq_data[pin] = NULL;
    mutex_unlock(&hub->gpio_irq_lock);
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_gpio_detachInterrupt);

int m5io_hub_gpio_funMode(struct m5io_hub *hub, u8 pin, u8 mode,
              u8 *mode_info)
{
    u8 params[3];
    u8 reply[3] = {};
    u8 reply_len = 0;
    u8 effective;
    int ret;

    if (pin >= M5IO_HUB_NGPIO || mode > M5IO_HUB_GPIO_FUN_GPIO)
        return -EINVAL;
    params[0] = pin;
    params[1] = mode;
    params[2] = 0; /* sub is currently fixed to 0 */
    ret = m5io_hub_api_token_reply(hub, M5IO_HUB_FUNC_GPIO,
                       M5IO_HUB_GPIO_SUB_FUN_MODE, params,
                       sizeof(params), reply, sizeof(reply),
                       &reply_len);
    if (ret)
        return ret;
    if (reply_len != 3)
        return -EPROTO;
    effective = (reply[1] <= M5IO_HUB_GPIO_FUN_GPIO) ? reply[1] : mode;
    if (mode_info)
        *mode_info = effective;

    /*
     * Remember the last successfully applied mux ownership: replay it first on
     * session rebuild so an MCU reset does not switch a muxed pin the user
     * switched to GPIO back to a native peripheral, which would make the MCU
     * reject the following gpio resync pinMode with EINVAL and stall the whole
     * rebuild.
     */
    mutex_lock(&hub->gpio_fun_mode_lock);
    hub->gpio_fun_mode[pin] = effective;
    set_bit(pin, &hub->gpio_fun_mode_set);
    mutex_unlock(&hub->gpio_fun_mode_lock);
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_gpio_funMode);

/* Session rebuild: replay all successfully applied funMode settings before the gpio sub-driver resync. */
static int m5io_hub_gpio_fun_mode_replay(struct m5io_hub *hub)
{
    unsigned long pins;
    u8 modes[M5IO_HUB_NGPIO];
    unsigned int pin;
    u8 mode;
    int ret, first_err = 0;

    mutex_lock(&hub->gpio_fun_mode_lock);
    pins = hub->gpio_fun_mode_set;
    memcpy(modes, hub->gpio_fun_mode, sizeof(modes));
    mutex_unlock(&hub->gpio_fun_mode_lock);

    for_each_set_bit(pin, &pins, M5IO_HUB_NGPIO) {
        mode = modes[pin];
        /*
         * Muxed pins at indices 17~20 are in native mode by default after
         * hardware reset, and transport rebuild preserves that mode; replaying
         * NATIVE is both unnecessary and rejected by the MCU with EINVAL per
         * Profile §4.3 when the owning peripheral (UART1/I2C2) is configured.
         * Replay only GPIO ownership, plus pins that default to plain GPIO where
         * only PB5 (index 2) may be retained in native mode.
         */
        if (mode == M5IO_HUB_GPIO_FUN_NATIVE &&
            pin >= M5IO_HUB_GPIO_MUX_NATIVE_FIRST)
            continue;
        ret = m5io_hub_gpio_funMode(hub, (u8)pin, mode, NULL);
        if (ret) {
            if (mode == M5IO_HUB_GPIO_FUN_NATIVE) {
                /*
                 * Restoring PB5 native retention is best-effort; BUSY cases such
                 * as SPI secondary chip-select temporarily borrowing it must not
                 * stall the whole session rebuild; retry on the next rebuild.
                 */
                dev_warn_ratelimited(hub->dev,
                             "resync: failed to restore GPIO %u funMode %u: %d (ignored)\n",
                             pin, mode, ret);
                continue;
            }
            dev_warn_ratelimited(hub->dev,
                         "resync: failed to restore GPIO %u funMode %u: %d\n",
                         pin, mode, ret);
            if (!first_err)
                first_err = ret;
        }
    }
    return first_err;
}

int m5io_hub_gpio_fun_mode_get(struct m5io_hub *hub, u8 pin, u8 *mode)
{
    int ret = 0;

    if (!hub || !mode || pin >= M5IO_HUB_NGPIO)
        return -EINVAL;
    mutex_lock(&hub->gpio_fun_mode_lock);
    if (!test_bit(pin, &hub->gpio_fun_mode_set))
        ret = -ENOENT;
    else
        *mode = hub->gpio_fun_mode[pin];
    mutex_unlock(&hub->gpio_fun_mode_lock);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_gpio_fun_mode_get);

/* =====================================================================
 * FUNC=2 I2C (DATA CH=bus)
 * ===================================================================== */

int m5io_hub_i2c_config(struct m5io_hub *hub, u8 bus, u8 clk)
{
    u8 params[2];

    if (bus < 1 || bus > 2 || clk > M5IO_HUB_I2C_CLK_400KHZ)
        return -EINVAL;
    params[0] = bus;
    params[1] = clk;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_I2C,
                  M5IO_HUB_I2C_SUB_CONFIG, params,
                  sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_i2c_config);

int m5io_hub_i2c_reset(struct m5io_hub *hub, u8 bus)
{
    u8 params[1];
    int ret;

    if (bus < 1 || bus > 2)
        return -EINVAL;
    params[0] = bus;
    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_I2C,
                 M5IO_HUB_I2C_SUB_RESET, params,
                 sizeof(params));
    if (!ret)
        m5io_hub_sm_abort_channel(hub, M5IO_HUB_I2C_CHN(bus),
                      -ECANCELED);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_i2c_reset);

/*
 * I2C DATA wait budget: Profile §5.5 requires it to scale with length.
 * At 100 kHz the worst case is about 9 bit/byte (including ACK), times 2 for
 * headroom => about 0.18 ms per byte; add 200 ms fixed overhead; minimum
 * 1000 ms, capped at the protocol DATA budget of 30 s.
 */
static unsigned int m5io_hub_i2c_timeout_ms(unsigned int bytes)
{
    u64 ms = 200ULL + (u64)bytes * 18ULL / 100ULL;

    if (ms < 1000ULL)
        ms = 1000ULL;
    if (ms > M5IO_HUB_DATA_TIMEOUT_MS)
        ms = M5IO_HUB_DATA_TIMEOUT_MS;
    return (unsigned int)ms;
}

/* Encode write data as {0xAA, u8 addr, u16 wrlen, data} and send it. */
static int m5io_hub_i2c_write(struct m5io_hub *hub, u8 bus, u8 addr,
                  const u8 *data, u16 len)
{
    u8 *payload;
    int ret;

    payload = kvmalloc(4U + len, GFP_KERNEL);
    if (!payload)
        return -ENOMEM;
    payload[0] = M5IO_HUB_I2C_OP_WRITE;
    payload[1] = addr;
    payload[2] = (u8)(len & 0xffU);
    payload[3] = (u8)(len >> 8);
    if (len)
        memcpy(&payload[4], data, len);
    ret = m5io_hub_data_submit(hub, M5IO_HUB_I2C_CHN(bus), payload,
                   4U + len, M5IO_HUB_DATA_MAX_PAYLOAD,
                   NULL, 0, NULL, 0, NULL,
                   m5io_hub_i2c_timeout_ms(4U + len));
    kvfree(payload);
    return ret;
}

/* Read / write-then-read: request {0xAB, addr, u16 wrlen, u16 rdlen, wdata}; reply
 * data streams directly into the caller's rd buffer; the message header
 * {0xAB,addr,u16 rdlen} is staged and validated by the core. */
static int m5io_hub_i2c_read(struct m5io_hub *hub, u8 bus, u8 addr,
                 const u8 *wdata, u16 wrlen, u8 *rdata,
                 u16 rdlen)
{
    u8 *payload;
    u8 hdr[M5IO_HUB_DATA_RX_HDR_MAX] = {};
    unsigned int total = 0;
    int ret;

    payload = kvmalloc(6U + wrlen, GFP_KERNEL);
    if (!payload)
        return -ENOMEM;
    payload[0] = M5IO_HUB_I2C_OP_READ;
    payload[1] = addr;
    payload[2] = (u8)(wrlen & 0xffU);
    payload[3] = (u8)(wrlen >> 8);
    payload[4] = (u8)(rdlen & 0xffU);
    payload[5] = (u8)(rdlen >> 8);
    if (wrlen)
        memcpy(&payload[6], wdata, wrlen);

    ret = m5io_hub_data_submit(hub, M5IO_HUB_I2C_CHN(bus), payload,
                   6U + wrlen, M5IO_HUB_DATA_MAX_PAYLOAD, hdr, 4,
                   rdata, rdlen, &total,
                   m5io_hub_i2c_timeout_ms(6U + wrlen + rdlen));
    kvfree(payload);
    if (ret)
        return ret;
    if (total != 4U + rdlen)
        return -EPROTO;
    if (hdr[0] != M5IO_HUB_I2C_OP_READ || hdr[1] != addr ||
        (u16)(hdr[2] | ((u16)hdr[3] << 8)) != rdlen)
        return -EPROTO;
    return 0;
}

int m5io_hub_i2c_transfer(struct m5io_hub *hub, u8 bus, struct i2c_msg *msgs,
              int num)
{
    int ret;

    if (!hub || !msgs || num < 1 || num > 2 || bus < 1 || bus > 2)
        return -EINVAL;

    if (num == 1) {
        struct i2c_msg *m = &msgs[0];

        if (m->addr < M5IO_HUB_I2C_ADDR_MIN ||
            m->addr > M5IO_HUB_I2C_ADDR_MAX)
            return -EINVAL;
        if (m->flags & ~(I2C_M_RD | I2C_M_DMA_SAFE))
            return -EOPNOTSUPP;
        if (m->flags & I2C_M_RD) {
            if (!m->len || !m->buf)
                return -EINVAL;
            ret = m5io_hub_i2c_read(hub, bus, m->addr, NULL, 0, m->buf,
                        m->len);
        } else {
            if (!m->len || !m->buf)
                return -EINVAL;
            ret = m5io_hub_i2c_write(hub, bus, m->addr, m->buf,
                         m->len);
        }
    } else {
        struct i2c_msg *w = &msgs[0];
        struct i2c_msg *r = &msgs[1];

        if ((w->flags & ~I2C_M_DMA_SAFE) ||
            (r->flags & ~(I2C_M_RD | I2C_M_DMA_SAFE)) ||
            !(r->flags & I2C_M_RD) || w->addr != r->addr ||
            w->addr < M5IO_HUB_I2C_ADDR_MIN ||
            w->addr > M5IO_HUB_I2C_ADDR_MAX || !w->len || !w->buf ||
            !r->len || !r->buf)
            return -EINVAL;
        ret = m5io_hub_i2c_read(hub, bus, w->addr, w->buf,
                    (u16)w->len, r->buf, (u16)r->len);
    }

    return ret ? ret : num;
}
EXPORT_SYMBOL_GPL(m5io_hub_i2c_transfer);

int m5io_hub_i2c_quick(struct m5io_hub *hub, u8 bus, u8 addr, bool read)
{
    u8 payload[3] = {M5IO_HUB_I2C_OP_QUICK, addr, read ? 1 : 0};
    u8 hdr[M5IO_HUB_DATA_RX_HDR_MAX] = {};
    unsigned int total = 0;
    int ret;

    if (!hub || bus < 1 || bus > 2 || addr < M5IO_HUB_I2C_ADDR_MIN ||
        addr > M5IO_HUB_I2C_ADDR_MAX)
        return -EINVAL;

    ret = m5io_hub_data_submit(hub, M5IO_HUB_I2C_CHN(bus), payload,
                   sizeof(payload), M5IO_HUB_DATA_MAX_PAYLOAD, hdr,
                   3, NULL, 0, &total,
                   m5io_hub_i2c_timeout_ms(sizeof(payload) + 3U));
    if (ret)
        return ret;
    if (total != 3 || hdr[0] != M5IO_HUB_I2C_OP_QUICK || hdr[1] != addr)
        return -EPROTO;
    return hdr[2] ? 0 : -ENXIO;
}
EXPORT_SYMBOL_GPL(m5io_hub_i2c_quick);

int m5io_hub_i2c_quick_write(struct m5io_hub *hub, u8 bus, u8 addr)
{
    return m5io_hub_i2c_quick(hub, bus, addr, false);
}
EXPORT_SYMBOL_GPL(m5io_hub_i2c_quick_write);

int m5io_hub_i2c_quick_read(struct m5io_hub *hub, u8 bus, u8 addr)
{
    return m5io_hub_i2c_quick(hub, bus, addr, true);
}
EXPORT_SYMBOL_GPL(m5io_hub_i2c_quick_read);

/* =====================================================================
 * FUNC=3 external SPI (DATA CH=3+bus)
 * ===================================================================== */

/* Send one SPI_CONFIG and update the cache with the result. Caller holds spi_cfg_lock. */
static int m5io_hub_spi_config_locked(struct m5io_hub *hub, u8 bus, u8 mode,
                      u8 datasize, u16 clk_khz)
{
    u8 params[5];
    int ret;

    params[0] = bus;
    params[1] = mode;
    params[2] = datasize;
    params[3] = (u8)(clk_khz & 0xffU);
    params[4] = (u8)(clk_khz >> 8);
    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_SPI,
                 M5IO_HUB_SPI_SUB_CONFIG, params, sizeof(params));
    if (ret) {
        /* On failure (including timeout) the MCU-side configuration is unknown, so the next exchange must resend it. */
        hub->spi_cfg[bus].valid = false;
        return ret;
    }
    hub->spi_cfg[bus].valid = true;
    hub->spi_cfg[bus].mode = mode;
    hub->spi_cfg[bus].datasize = datasize;
    hub->spi_cfg[bus].clk_khz = clk_khz;
    return 0;
}

static bool m5io_hub_spi_config_args_ok(u8 bus, u8 mode, u8 datasize,
                    u16 clk_khz)
{
    return bus < 4 && mode <= 3 && (datasize == 8 || datasize == 16) &&
           clk_khz >= 250 && clk_khz <= 20000;
}

/* Explicit configuration: always sent (session rebuild resync also uses this path); refresh the cache on success. */
int m5io_hub_spi_config(struct m5io_hub *hub, u8 bus, u8 mode, u8 datasize,
            u16 clk_khz)
{
    int ret;

    if (!m5io_hub_spi_config_args_ok(bus, mode, datasize, clk_khz))
        return -EINVAL;
    mutex_lock(&hub->spi_cfg_lock);
    ret = m5io_hub_spi_config_locked(hub, bus, mode, datasize, clk_khz);
    mutex_unlock(&hub->spi_cfg_lock);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_spi_config);

/* Ensure the MCU configuration matches this group before exchanging: a cache hit sends no SPI_CONFIG. */
static int m5io_hub_spi_config_cached(struct m5io_hub *hub, u8 bus, u8 mode,
                      u8 datasize, u16 clk_khz)
{
    int ret = 0;

    if (!m5io_hub_spi_config_args_ok(bus, mode, datasize, clk_khz))
        return -EINVAL;
    mutex_lock(&hub->spi_cfg_lock);
    if (!hub->spi_cfg[bus].valid || hub->spi_cfg[bus].mode != mode ||
        hub->spi_cfg[bus].datasize != datasize ||
        hub->spi_cfg[bus].clk_khz != clk_khz)
        ret = m5io_hub_spi_config_locked(hub, bus, mode, datasize,
                         clk_khz);
    mutex_unlock(&hub->spi_cfg_lock);
    return ret;
}

int m5io_hub_spi_reset(struct m5io_hub *hub, u8 bus)
{
    u8 params[1];
    int ret;

    if (bus >= 4)
        return -EINVAL;
    params[0] = bus;
    /* RESET puts the MCU back into the unconfigured state; invalidate the cache regardless of the reply status. */
    mutex_lock(&hub->spi_cfg_lock);
    hub->spi_cfg[bus].valid = false;
    mutex_unlock(&hub->spi_cfg_lock);
    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_SPI,
                 M5IO_HUB_SPI_SUB_RESET, params,
                 sizeof(params));
    if (!ret)
        m5io_hub_sm_abort_channel(hub, M5IO_HUB_SPI_CHN(bus),
                      -ECANCELED);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_spi_reset);

int m5io_hub_spi_flush_resid(struct m5io_hub *hub, u8 bus, u8 resid[3])
{
    u8 params[1];
    u8 reply[4] = {};
    u8 reply_len = 0;
    int ret;

    if (bus >= 4)
        return -EINVAL;
    params[0] = bus;
    ret = m5io_hub_api_token_reply(hub, M5IO_HUB_FUNC_SPI,
                       M5IO_HUB_SPI_SUB_FLUSH, params,
                       sizeof(params), reply, sizeof(reply),
                       &reply_len);
    if (ret)
        return ret;
    if (reply_len != 4)
        return -EPROTO;
    if (resid) {
        resid[0] = reply[1];
        resid[1] = reply[2];
        resid[2] = reply[3];
    }
    m5io_hub_sm_abort_channel(hub, M5IO_HUB_SPI_CHN(bus), -ECANCELED);
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_spi_flush_resid);

int m5io_hub_spi_flush(struct m5io_hub *hub, u8 bus)
{
    return m5io_hub_spi_flush_resid(hub, bus, NULL);
}
EXPORT_SYMBOL_GPL(m5io_hub_spi_flush);

/* Validate one SPI message; produces no bus activity. */
static int m5io_hub_spi_validate_msg(u8 bus, u8 nss, struct spi_message *msg)
{
    struct spi_transfer *t;
    unsigned int speed = 0;
    unsigned int bits = 0;
    unsigned int group = 0;

    if (bus >= 4 || nss > M5IO_HUB_SPI_NSS_SECONDARY || !msg || !msg->spi)
        return -EINVAL;
    if (msg->spi->mode & ~(SPI_CPOL | SPI_CPHA))
        return -EINVAL;
    if (msg->spi->word_delay.value || msg->spi->cs_setup.value ||
        msg->spi->cs_hold.value || msg->spi->cs_inactive.value)
        return -EOPNOTSUPP;

    list_for_each_entry(t, &msg->transfers, transfer_list) {
        if (!t->len || t->len > 512)
            return -EINVAL;
        if (t->bits_per_word != 8 && t->bits_per_word != 16)
            return -EINVAL;
        if (t->bits_per_word == 16 && (t->len & 1U))
            return -EINVAL;
        if (!t->speed_hz || t->speed_hz < 250000 || t->speed_hz > 20000000)
            return -EINVAL;
        if (t->cs_off || t->delay.value || t->word_delay.value ||
            t->tx_nbits > SPI_NBITS_SINGLE ||
            t->rx_nbits > SPI_NBITS_SINGLE)
            return -EOPNOTSUPP;

        if (!group) {
            speed = t->speed_hz;
            bits = t->bits_per_word;
        } else if (speed != t->speed_hz || bits != t->bits_per_word) {
            return -EOPNOTSUPP;
        }
        group += t->len;
        if (group > 512)
            return -EMSGSIZE;
        if (t->cs_change)
            group = 0;
    }
    return 0;
}

/*
 * Convert a transfer's speed_hz into SPI_CONFIG clk_khz (protocol 250~20000).
 * When speed_hz is 0, fall back to the spi_device's max_speed_hz per Linux SPI
 * convention; the conversion uses DIV_ROUND_CLOSEST and clamps to the protocol
 * range, matching the cfg_clk_khz caching algorithm in m5io-hub-spi.c. Kept as a
 * separate static function so KUnit can directly cover boundary values.
 */
static u16 m5io_hub_spi_clk_khz(u32 speed_hz, u32 max_speed_hz)
{
    if (!speed_hz)
        speed_hz = max_speed_hz;
    return (u16)clamp_t(u32, DIV_ROUND_CLOSEST(speed_hz, 1000U),
                250U, 20000U);
}

int m5io_hub_spi_transfer(struct m5io_hub *hub, u8 bus, u8 nss,
              struct spi_message *msg)
{
    struct spi_transfer *t;
    struct spi_transfer *group_first = NULL;
    u8 *txbuf = NULL;
    u8 *rxbuf = NULL;
    unsigned int group_len = 0;
    unsigned int offset = 0;
    unsigned int group_bits = 8;
    u8 chn = M5IO_HUB_SPI_CHN(bus);
    bool window_open = false;
    bool group_has_rx = false;
    u16 clk_khz;
    int ret;

    if (!hub || !hub->spi || !msg || !msg->spi) {
        if (msg)
            msg->status = -EINVAL;
        return -EINVAL;
    }

    ret = m5io_hub_spi_validate_msg(bus, nss, msg);
    if (ret) {
        msg->status = ret;
        return ret;
    }

    /* txbuf = 4 B inline header + this group's MOSI; rxbuf = this group's MISO. */
    txbuf = kmalloc(M5IO_HUB_SPI_HDR_LEN + 512, GFP_KERNEL);
    rxbuf = kmalloc(512, GFP_KERNEL);
    if (!txbuf || !rxbuf) {
        ret = -ENOMEM;
        goto out_free;
    }

    msg->actual_length = 0;
    msg->status = 0;

    list_for_each_entry(t, &msg->transfers, transfer_list) {
        struct spi_transfer *u;
        unsigned int group_bits_local;
        bool group_done;

        if (!group_first) {
            group_first = t;
            group_len = 0;
            offset = 0;
            group_bits = t->bits_per_word;
            group_has_rx = false;
        }
        group_bits_local = group_bits;
        if (t->rx_buf)
            group_has_rx = true;

        /* Concatenate this group's MOSI; segments with tx_buf == NULL are zero-filled, and 16 bit goes on the wire in big-endian word order. */
        if (group_bits_local == 8) {
            if (t->tx_buf)
                memcpy(&txbuf[M5IO_HUB_SPI_HDR_LEN + offset], t->tx_buf, t->len);
            else
                memset(&txbuf[M5IO_HUB_SPI_HDR_LEN + offset], 0, t->len);
        } else if (t->tx_buf) {
            unsigned int i;

            for (i = 0; i < t->len; i += 2) {
                const u8 *src = (const u8 *)t->tx_buf + i;

                txbuf[M5IO_HUB_SPI_HDR_LEN + offset + i] = src[1];
                txbuf[M5IO_HUB_SPI_HDR_LEN + offset + i + 1] = src[0];
            }
        } else {
            memset(&txbuf[M5IO_HUB_SPI_HDR_LEN + offset], 0, t->len);
        }
        offset += t->len;
        group_len += t->len;

        group_done = list_is_last(&t->transfer_list, &msg->transfers) ||
                 t->cs_change;
        if (!group_done)
            continue;

        /*
         * Per group: (on config change) CONFIG -> one CH3 DATA message with
         * the inline header {op, nss, u16 len, MOSI[len]}. The MCU parses the
         * first frame's header and asserts CS itself, then releases CS and
         * returns MISO after the last byte is exchanged (TXONLY returns
         * {status}).
         */
        clk_khz = m5io_hub_spi_clk_khz(group_first->speed_hz,
                           msg->spi->max_speed_hz);
        ret = m5io_hub_spi_config_cached(hub, bus,
                         (u8)(msg->spi->mode &
                              (SPI_CPOL | SPI_CPHA)),
                         (u8)group_bits_local, clk_khz);
        if (ret)
            goto out_free;

        {
            /*
             * In 16 bit mode every frame's MOSI must have even length: the first
             * frame = 4 B header + 250 B, later frames 254 B each; total length
             * 4+len is even, so every frame's MOSI is even.
             */
            unsigned int chunk = (group_bits_local == 16) ? 254U : 255U;
            unsigned int total = 0;

            txbuf[0] = group_has_rx ? M5IO_HUB_SPI_OP_XFER :
                          M5IO_HUB_SPI_OP_XFER_TXONLY;
            txbuf[1] = nss;
            txbuf[2] = (u8)(group_len & 0xffU);
            txbuf[3] = (u8)(group_len >> 8);
            window_open = true;

            if (group_has_rx) {
                ret = m5io_hub_data_submit(hub, chn, txbuf,
                               M5IO_HUB_SPI_HDR_LEN + group_len,
                               chunk, NULL, 0, rxbuf,
                               group_len, &total,
                               M5IO_HUB_DATA_TIMEOUT_MS);
                if (ret)
                    goto out_free;
                if (total != group_len) {
                    ret = -EPROTO;
                    goto out_free;
                }
                window_open = false;

                /* Slice MISO back into rx_buf by each segment's len; 16 bit is restored to host word order from big-endian. */
                offset = 0;
                for (u = group_first;;
                     u = list_next_entry(u, transfer_list)) {
                    if (u->rx_buf) {
                        if (group_bits_local == 8) {
                            memcpy(u->rx_buf, &rxbuf[offset],
                                   u->len);
                        } else {
                            unsigned int i;

                            for (i = 0; i < u->len; i += 2) {
                                u8 *dst =
                                    (u8 *)u->rx_buf + i;

                                dst[0] = rxbuf[offset + i + 1];
                                dst[1] = rxbuf[offset + i];
                            }
                        }
                    }
                    offset += u->len;
                    if (u == t)
                        break;
                }
            } else {
                /* TX-only group: the MCU discards MISO and returns one {u8 status} frame after receiving len bytes. */
                u8 status[1] = {0xff};

                ret = m5io_hub_data_submit(hub, chn, txbuf,
                               M5IO_HUB_SPI_HDR_LEN + group_len,
                               chunk, status, 1, NULL, 0,
                               &total,
                               M5IO_HUB_DATA_TIMEOUT_MS);
                if (ret)
                    goto out_free;
                /* The uplink status frame must be exactly 1 B; a non-zero status maps to errno. */
                if (total != 1) {
                    ret = -EPROTO;
                    goto out_free;
                }
                window_open = false;
                if (status[0]) {
                    ret = m5io_hub_status_to_errno(status[0]);
                    goto out_free;
                }
            }
        }

        msg->actual_length += group_len;
        group_first = NULL;
        group_len = 0;
        offset = 0;
    }

out_free:
    /*
     * Any failure after a message is submitted (timeout, partial frame rejected,
     * missing uplink) may leave the MCU in a window with CS still asserted; finish
     * per protocol with FLUSH. The MCU releases CS itself when a frame is
     * rejected, so FLUSH is only a fallback and has no side effect on an idle
     * window.
     *
     * -ECONNRESET/-ECANCELED/-ENODEV mean this group was aborted by session
     * rebuild, OTA takeover or unload: MCU-side state is handled by the following
     * rebuild/reset, and sending FLUSH here would insert into the rebuild flow and
     * could make an SPI resync waiting on ms->lock wait out a full TOKEN timeout,
     * so skip it.
     */
    if (ret && window_open && ret != -ECONNRESET &&
        ret != -ECANCELED && ret != -ENODEV) {
        int flush_ret = m5io_hub_spi_flush(hub, bus);

        if (flush_ret)
            dev_dbg_ratelimited(hub->dev,
                        "SPI bus %u flush after failure: %d\n",
                        bus, flush_ret);
    }
    kfree(txbuf);
    kfree(rxbuf);
    if (ret)
        msg->status = ret;
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_spi_transfer);

/* =====================================================================
 * FUNC=4 UART (DATA CH=7+port-1)
 * ===================================================================== */

int m5io_hub_uart_config(struct m5io_hub *hub, u8 port, u32 baud, u8 dbit,
             u8 parity, u8 sbit)
{
    u8 params[8];

    if (port < 1 || port > 3 || baud < 1200 || baud > 1000000 ||
        (dbit != 7 && dbit != 8) || parity > 2 || (sbit != 1 && sbit != 2))
        return -EINVAL;
    params[0] = port;
    params[1] = (u8)(baud & 0xffU);
    params[2] = (u8)((baud >> 8) & 0xffU);
    params[3] = (u8)((baud >> 16) & 0xffU);
    params[4] = (u8)((baud >> 24) & 0xffU);
    params[5] = dbit;
    params[6] = parity;
    params[7] = sbit;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_UART,
                  M5IO_HUB_UART_SUB_CONFIG, params,
                  sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_config);

int m5io_hub_uart_reset(struct m5io_hub *hub, u8 port)
{
    u8 params[1];
    int ret;

    if (port < 1 || port > 3)
        return -EINVAL;
    params[0] = port;
    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_UART,
                 M5IO_HUB_UART_SUB_RESET, params,
                 sizeof(params));
    if (!ret)
        m5io_hub_sm_abort_channel(hub, M5IO_HUB_UART_CHN(port),
                      -ECANCELED);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_reset);

int m5io_hub_uart_send_data(struct m5io_hub *hub, u8 port, const u8 *data,
                unsigned int len)
{
    if (port < 1 || port > 3 || !data || !len)
        return -EINVAL;
    return m5io_hub_data_submit(hub, M5IO_HUB_UART_CHN(port), data, len,
                   M5IO_HUB_DATA_MAX_PAYLOAD, NULL, 0, NULL, 0,
                   NULL, M5IO_HUB_DATA_TIMEOUT_MS);
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_send_data);

int m5io_hub_uart_register_rx(struct m5io_hub *hub, u8 port,
                  m5io_hub_chn_data_handler_t handler,
                  void *data)
{
    u8 chn;

    if (!hub || port < 1 || port > 3 || !handler)
        return -EINVAL;
    chn = M5IO_HUB_UART_CHN(port);
    mutex_lock(&hub->chn_lock);
    hub->chn_handler[chn] = handler;
    hub->chn_handler_data[chn] = data;
    mutex_unlock(&hub->chn_lock);
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_register_rx);

void m5io_hub_uart_unregister_rx(struct m5io_hub *hub, u8 port)
{
    u8 chn;

    if (!hub || port < 1 || port > 3)
        return;
    chn = M5IO_HUB_UART_CHN(port);
    mutex_lock(&hub->chn_lock);
    hub->chn_handler[chn] = NULL;
    hub->chn_handler_data[chn] = NULL;
    mutex_unlock(&hub->chn_lock);
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_unregister_rx);

int m5io_hub_uart_tx_empty(struct m5io_hub *hub, u8 port)
{
    u8 params[1];
    u8 reply[2] = {};
    u8 reply_len = 0;
    int ret;

    if (port < 1 || port > 3)
        return -EINVAL;
    params[0] = port;
    ret = m5io_hub_api_token_reply(hub, M5IO_HUB_FUNC_UART,
                       M5IO_HUB_UART_SUB_IS_TX_EMPTY, params,
                       sizeof(params), reply, sizeof(reply),
                       &reply_len);
    if (ret)
        return ret;
    if (reply_len != 2)
        return -EPROTO;
    return reply[1] ? 1 : 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_tx_empty);

int m5io_hub_uart_stop_tx(struct m5io_hub *hub, u8 port)
{
    u8 params[1];

    if (port < 1 || port > 3)
        return -EINVAL;
    params[0] = port;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_UART,
                  M5IO_HUB_UART_SUB_STOP_TX, params,
                  sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_stop_tx);

int m5io_hub_uart_start_tx(struct m5io_hub *hub, u8 port)
{
    u8 params[1];

    if (port < 1 || port > 3)
        return -EINVAL;
    params[0] = port;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_UART,
                  M5IO_HUB_UART_SUB_START_TX, params,
                  sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_start_tx);

int m5io_hub_uart_stop_rx(struct m5io_hub *hub, u8 port)
{
    u8 params[1];

    if (port < 1 || port > 3)
        return -EINVAL;
    params[0] = port;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_UART,
                  M5IO_HUB_UART_SUB_STOP_RX, params,
                  sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_uart_stop_rx);

/* =====================================================================
 * FUNC=5 backlight PWM (no DATA channel)
 * ===================================================================== */

int m5io_hub_backlight_config(struct m5io_hub *hub, u16 freq_hz,
                  u16 *actual_hz)
{
    u8 params[2];
    u8 reply[3] = {};
    u8 reply_len = 0;
    int ret;

    if (!freq_hz)
        return -EINVAL;
    params[0] = (u8)(freq_hz & 0xffU);
    params[1] = (u8)(freq_hz >> 8);
    ret = m5io_hub_api_token_reply(hub, M5IO_HUB_FUNC_PWM,
                       M5IO_HUB_PWM_SUB_CONFIG, params,
                       sizeof(params), reply, sizeof(reply),
                       &reply_len);
    if (ret)
        return ret;
    if (reply_len != 3)
        return -EPROTO;
    if (actual_hz)
        *actual_hz = (u16)(reply[1] | ((u16)reply[2] << 8));
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_backlight_config);

int m5io_hub_backlight_set(struct m5io_hub *hub, u8 brightness)
{
    u8 params[1];

    params[0] = brightness;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_PWM,
                  M5IO_HUB_PWM_SUB_SET, params, sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_backlight_set);

/* =====================================================================
 * FUNC=6 infrared (DATA CH=9, raw u16 µs pulse sequence)
 * ===================================================================== */

int m5io_hub_ir_config(struct m5io_hub *hub, u16 carrier_hz,
               u8 duty_percent, u16 *actual_hz, u8 *actual_duty)
{
    u8 params[3];
    u8 reply[4] = {};
    u8 reply_len = 0;
    int ret;

    if (carrier_hz < M5IO_HUB_IR_CARRIER_MIN_HZ ||
        carrier_hz > M5IO_HUB_IR_CARRIER_MAX_HZ ||
        duty_percent < M5IO_HUB_IR_DUTY_MIN ||
        duty_percent > M5IO_HUB_IR_DUTY_MAX)
        return -EINVAL;
    params[0] = (u8)(carrier_hz & 0xffU);
    params[1] = (u8)(carrier_hz >> 8);
    params[2] = duty_percent;
    ret = m5io_hub_api_token_reply(hub, M5IO_HUB_FUNC_IR,
                       M5IO_HUB_IR_SUB_CONFIG, params,
                       sizeof(params), reply, sizeof(reply),
                       &reply_len);
    if (ret)
        return ret;
    if (reply_len != 4)
        return -EPROTO;
    if (actual_hz)
        *actual_hz = (u16)(reply[1] | ((u16)reply[2] << 8));
    if (actual_duty)
        *actual_duty = reply[3];
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_ir_config);

int m5io_hub_ir_receive(struct m5io_hub *hub, bool enable)
{
    u8 params[1];

    params[0] = enable ? 1 : 0;
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_IR,
                  M5IO_HUB_IR_SUB_RECEIVE, params,
                  sizeof(params));
}
EXPORT_SYMBOL_GPL(m5io_hub_ir_receive);

int m5io_hub_ir_reset(struct m5io_hub *hub)
{
    int ret;

    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_IR,
                 M5IO_HUB_IR_SUB_RESET, NULL, 0);
    if (!ret)
        m5io_hub_sm_abort_channel(hub, M5IO_HUB_IR_CHN, -ECANCELED);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_ir_reset);

int m5io_hub_ir_send_data(struct m5io_hub *hub, const u8 *data,
              unsigned int len)
{
    if (!data || !len || (len & 1U))
        return -EINVAL;
    /* At most 127 entries (254 B) per frame; multiple frames concatenate into one message; ACK is returned only after the last frame has been transmitted. */
    return m5io_hub_data_submit(hub, M5IO_HUB_IR_CHN, data, len, 254,
                   NULL, 0, NULL, 0, NULL,
                   M5IO_HUB_DATA_TIMEOUT_MS);
}
EXPORT_SYMBOL_GPL(m5io_hub_ir_send_data);

int m5io_hub_ir_register_rx(struct m5io_hub *hub,
                m5io_hub_chn_data_handler_t handler, void *data)
{
    if (!hub || !handler)
        return -EINVAL;
    mutex_lock(&hub->chn_lock);
    hub->chn_handler[M5IO_HUB_IR_CHN] = handler;
    hub->chn_handler_data[M5IO_HUB_IR_CHN] = data;
    mutex_unlock(&hub->chn_lock);
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_ir_register_rx);

void m5io_hub_ir_unregister_rx(struct m5io_hub *hub)
{
    if (!hub)
        return;
    mutex_lock(&hub->chn_lock);
    hub->chn_handler[M5IO_HUB_IR_CHN] = NULL;
    hub->chn_handler_data[M5IO_HUB_IR_CHN] = NULL;
    mutex_unlock(&hub->chn_lock);
}
EXPORT_SYMBOL_GPL(m5io_hub_ir_unregister_rx);

/* =====================================================================
 * FUNC=8 SYS (version / ready / reset / ota)
 * ===================================================================== */

int m5io_hub_sys_version(struct m5io_hub *hub,
             struct m5io_hub_sys_info *info)
{
    u8 reply[M5IO_HUB_SYS_VERSION_REPLY_LEN] = {};
    u8 reply_len = 0;
    struct m5io_hub_sys_info parsed = {};
    int ret;

    ret = m5io_hub_api_token_reply(hub, M5IO_HUB_FUNC_SYS,
                       M5IO_HUB_SYS_SUB_VERSION, NULL, 0, reply,
                       sizeof(reply), &reply_len);
    if (ret)
        return ret;
    if (reply_len != M5IO_HUB_SYS_VERSION_REPLY_LEN)
        return -EPROTO;
    parsed.firmware_version = reply[M5IO_HUB_SYS_VERSION_FW_OFFSET];
    parsed.feature_bitmap = reply[M5IO_HUB_SYS_VERSION_FEATURE_OFFSET];
    parsed.reserved = reply[3];
    memcpy(parsed.uid, &reply[M5IO_HUB_SYS_VERSION_UID_OFFSET],
           M5IO_HUB_SYS_VERSION_UID_LEN);

    /* Cache the last successful query result for /sys/kernel/debug/m5io-hub/stats acceptance. */
    mutex_lock(&hub->session_lock);
    hub->sys_info = parsed;
    WRITE_ONCE(hub->sys_info_valid, true);
    mutex_unlock(&hub->session_lock);
    if (info)
        *info = parsed;
    return 0;
}
EXPORT_SYMBOL_GPL(m5io_hub_sys_version);

int m5io_hub_sys_ready(struct m5io_hub *hub)
{
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_SYS,
                  M5IO_HUB_SYS_SUB_M5HUB_READY, NULL, 0);
}
EXPORT_SYMBOL_GPL(m5io_hub_sys_ready);

/*
 * Software-reset the MCU and rebuild the session:
 *   1) SYS_MCU_RESET, wait for status 0 (the MCU resets after the reply is read);
 *   2) abandon old-session protocol state and trigger session rebuild
 *      (SYS_VERSION -> sub-driver resync -> SYS_M5HUB_READY), then wait
 *      synchronously for completion.
 */
int m5io_hub_sys_reset(struct m5io_hub *hub)
{
    int ret;

    ret = m5io_hub_api_token(hub, M5IO_HUB_FUNC_SYS,
                 M5IO_HUB_SYS_SUB_MCU_RESET, NULL, 0);
    if (ret)
        return ret;

    WRITE_ONCE(hub->session_ready, false);
    WRITE_ONCE(hub->session_first, false);
    WRITE_ONCE(hub->needs_resync, true);
    /*
     * The MCU resets only after the reply has been read; give it some time to
     * actually restart so that an old session still answering before reset is not
     * mistaken for "rebuild succeeded".
     */
    msleep(50);
    m5io_hub_session_trigger(hub, true);
    ret = m5io_hub_session_wait(hub, M5IO_HUB_SESSION_TIMEOUT_MS);
    if (ret)
        dev_warn(hub->dev, "SYS_MCU_RESET: session rebuild failed: %d\n",
             ret);
    return ret;
}
EXPORT_SYMBOL_GPL(m5io_hub_sys_reset);

int m5io_hub_sys_ota(struct m5io_hub *hub)
{
    /* status: 0=enter upgrade mode; 2=-EOPNOTSUPP; 4=-EBUSY; 7=-EIO (generic mapping). */
    return m5io_hub_api_token(hub, M5IO_HUB_FUNC_SYS,
                  M5IO_HUB_SYS_SUB_MCU_OTA, NULL, 0);
}
EXPORT_SYMBOL_GPL(m5io_hub_sys_ota);

/* =====================================================================
 * OTA upgrade (hubdev misc device + raw IAP command stream)
 *
 * SYS_MCU_OTA (FUNC=8 SUB=4) makes the MCU reset after the reply is read and
 * stay in "firmware upgrade mode"; the host then sends the image directly using
 * the IAP protocol. During upgrade the data line is exclusive:
 * ota_active/bus_owner make regular APIs return -EBUSY, and queued operations
 * are cancelled by queues_abort.
 * ===================================================================== */

/* ---- STM32 IAP command stream constants (bootloader protocol, unrelated to m5io-hub data frames) ---- */
#define M5IO_HUB_IAP_READ               0x03
#define M5IO_HUB_IAP_WREN               0x06
#define M5IO_HUB_IAP_ENTRY              0x5a
#define M5IO_HUB_IAP_START              0x77
#define M5IO_HUB_IAP_RESPONSE_SIZE      8
#define M5IO_HUB_IAP_HEADER_SIZE        8
/*
 * One page WREN packet = 8 B IAP header + 2048 B data = 2056 B. Raw IAP
 * transfers borrow io_tx_buf / io_rx_buf for DMA bouncing, so these two buffers
 * must be sized for an OTA packet; the protocol-layer SPI exchange length limit
 * is still M5IO_HUB_IO_BUF_SIZE (2048).
 */
#define M5IO_HUB_OTA_PACKET_MAX \
    (M5IO_HUB_IAP_HEADER_SIZE + M5IO_HUB_OTA_PAGE_SIZE)
/* Actual allocation size of io_tx_buf/io_rx_buf: protocol frames and OTA page writes share these two buffers. */
#define M5IO_HUB_IO_ALLOC_SIZE \
    ((M5IO_HUB_IO_BUF_SIZE > M5IO_HUB_OTA_PACKET_MAX) ? \
         M5IO_HUB_IO_BUF_SIZE : M5IO_HUB_OTA_PACKET_MAX)
static_assert(M5IO_HUB_OTA_PACKET_MAX <= M5IO_HUB_IO_ALLOC_SIZE,
          "OTA page packet must fit the DMA-safe io buffers");
#define M5IO_HUB_IAP_DEFAULT_TIMEOUT_MS 2000
#define M5IO_HUB_IAP_MIN_TIMEOUT_MS     100
#define M5IO_HUB_IAP_MAX_TIMEOUT_MS     30000
#define M5IO_HUB_IAP_REARM_DELAY_US      2000
#define M5IO_HUB_IAP_POKE_DELAY_US          500
#define M5IO_HUB_IAP_ENTRY_REPROBE_DELAY_US 1000
#define M5IO_HUB_IAP_ENTRY_PROBE_TIMEOUT_MS 10
#define M5IO_HUB_IAP_ENTRY_ATTEMPTS         24
#define M5IO_HUB_IAP_ENTRY_DRAIN_EVERY      4
#define M5IO_HUB_IAP_POLL_DELAY_US          1000
#define M5IO_HUB_STOP_SM_WAIT_TRIES         200

/* Exclusive data line: regular APIs immediately get -EBUSY; queued/waiting operations are cancelled. */
static void m5io_hub_ota_bus_lock(struct m5io_hub *hub)
{
    WARN_ON_ONCE(READ_ONCE(hub->bus_owner));
    mutex_lock(&hub->ota_lock);
    WRITE_ONCE(hub->bus_owner, current);
    WRITE_ONCE(hub->ota_active, true);
    /*
     * Repeatedly clear queues until no active API remains: a composite operation
     * already in progress (e.g. the next segment of spi_transfer) may submit new
     * operations after an abort.
     */
    while (atomic_read(&hub->active_apis) > 0) {
        m5io_hub_queues_abort(hub, -ECANCELED);
        wait_event_timeout(hub->api_wait,
                   !atomic_read(&hub->active_apis),
                   msecs_to_jiffies(5));
    }
    /* First restore ota_active=false so OTA phase 1 can send SYS commands through the normal state machine. */
    WRITE_ONCE(hub->ota_active, false);
}

static void m5io_hub_ota_bus_unlock(struct m5io_hub *hub)
{
    WRITE_ONCE(hub->ota_active, false);
    WRITE_ONCE(hub->bus_owner, NULL);
    mutex_unlock(&hub->ota_lock);
}

/* Enter the raw IAP command stream; regular operation queues were already cleared when exclusivity began, and the state machine is frozen here. */
static void m5io_hub_ota_begin(struct m5io_hub *hub)
{
    WRITE_ONCE(hub->ota_active, true);
    m5io_hub_queues_abort(hub, -ECANCELED);
    mutex_lock(&hub->spi_lock);
}

static void m5io_hub_ota_end(struct m5io_hub *hub)
{
    mutex_unlock(&hub->spi_lock);
    WRITE_ONCE(hub->ota_active, false);
    m5io_hub_queues_abort(hub, -ECANCELED);
}

/*
 * The raw OTA IAP phase already holds spi_lock.
 * All raw IAP transfers (8 B command/response, and 2056 B page write packets)
 * borrow the DMA-safe io_tx_buf / io_rx_buf for bouncing; stack memory must
 * never be handed directly to SPI DMA.
 */
static int m5io_hub_ota_spi_xfer(struct m5io_hub *hub,
                 const void *tx, void *rx, unsigned int len)
{
    struct spi_transfer transfer = {
        .len = len,
    };
    int ret;

    if (len > M5IO_HUB_OTA_PACKET_MAX) {
        WARN_ONCE(1, "m5io-hub: OTA xfer length %u exceeds DMA-safe buffer\n",
              len);
        return -EINVAL;
    }

    if (tx) {
        memcpy(hub->io_tx_buf, tx, len);
        transfer.tx_buf = hub->io_tx_buf;
    }
    if (rx) {
        memset(hub->io_rx_buf, 0, len);
        transfer.rx_buf = hub->io_rx_buf;
    }
    ret = spi_sync_transfer(hub->spi, &transfer, 1);
    if (!ret && rx)
        memcpy(rx, hub->io_rx_buf, len);
    return ret;
}

static int m5io_hub_ota_drain(struct m5io_hub *hub,
                  struct m5io_hub_ota_request *result)
{
    u8 read_command[M5IO_HUB_IAP_RESPONSE_SIZE];
    u8 response[M5IO_HUB_IAP_RESPONSE_SIZE];
    int ret;

    memset(read_command, 0xff, sizeof(read_command));
    read_command[0] = M5IO_HUB_IAP_READ;
    memset(response, 0xff, sizeof(response));

    ret = m5io_hub_ota_spi_xfer(hub, read_command, response,
                    sizeof(response));
    usleep_range(M5IO_HUB_IAP_REARM_DELAY_US,
             M5IO_HUB_IAP_REARM_DELAY_US + 2000);
    if (ret)
        return ret;

    if (response[0] == 0xff)
        return 0;

    result->response_command = response[0];
    result->response_status = response[1];
    result->response_address = ((u32)response[2] << 24) |
                   ((u32)response[3] << 16) |
                   ((u32)response[4] << 8) | response[5];
    result->response_length = ((u16)response[6] << 8) | response[7];
    dev_info(hub->dev,
         "OTA: drained pending reply cmd=0x%02x status=%u addr=0x%08x\n",
         result->response_command, result->response_status,
         result->response_address);
    return 0;
}

static int m5io_hub_ota_probe(struct m5io_hub *hub,
                  struct m5io_hub_ota_request *result)
{
    u8 read_command[M5IO_HUB_IAP_RESPONSE_SIZE];
    u8 response[M5IO_HUB_IAP_RESPONSE_SIZE];
    int ret;

    memset(read_command, 0xff, sizeof(read_command));
    read_command[0] = M5IO_HUB_IAP_READ;
    memset(response, 0, sizeof(response));

    ret = m5io_hub_ota_spi_xfer(hub, read_command, response,
                    sizeof(response));
    usleep_range(M5IO_HUB_IAP_REARM_DELAY_US,
             M5IO_HUB_IAP_REARM_DELAY_US + 2000);
    if (ret)
        return ret;

    result->response_command = response[0];
    result->response_status = response[1];
    result->response_address = ((u32)response[2] << 24) |
                   ((u32)response[3] << 16) |
                   ((u32)response[4] << 8) | response[5];
    result->response_length = ((u16)response[6] << 8) | response[7];
    return 0;
}

/*
 * IAP entry poke.
 *
 * The IAP bootloader only listens for OPC_IAP during the first 300 ms after
 * reset. This helper issues that entry poke as a single one-byte OPC_IAP
 * transaction (the bootloader rejects any other length), then reads the reply
 * with OPC_READ. When the poke lands inside the window the bootloader parks in
 * IAP and keeps answering OPC_READ, so the caller can enter the flashing path
 * immediately.
 */
static int m5io_hub_ota_entry_poke(struct m5io_hub *hub,
                   struct m5io_hub_ota_request *result)
{
    u8 entry = M5IO_HUB_IAP_ENTRY;
    u8 discard[M5IO_HUB_IAP_RESPONSE_SIZE];
    int ret;

    memset(discard, 0, sizeof(discard));
    ret = m5io_hub_ota_spi_xfer(hub, &entry, discard, 1);
    if (ret)
        return ret;
    usleep_range(M5IO_HUB_IAP_POKE_DELAY_US,
             M5IO_HUB_IAP_POKE_DELAY_US + 500);
    return m5io_hub_ota_probe(hub, result);
}

static int m5io_hub_ota_command(struct m5io_hub *hub,
                const u8 *command, unsigned int command_len,
                u8 expected_command, u32 expected_address,
                u16 expected_length,
                unsigned int timeout_ms,
                struct m5io_hub_ota_request *result)
{
    u8 read_command[M5IO_HUB_IAP_RESPONSE_SIZE];
    u8 response[M5IO_HUB_IAP_RESPONSE_SIZE];
    unsigned long timeout = 0;
    unsigned int poll;
    bool ready;
    int ret;

    reinit_completion(&hub->ota_ready);
    ret = m5io_hub_ota_spi_xfer(hub, command, NULL, command_len);
    if (ret)
        return ret;

    if (hub->irq > 0) {
        timeout = wait_for_completion_timeout(&hub->ota_ready,
                              msecs_to_jiffies(timeout_ms));
        ready = timeout != 0;
    } else {
        ready = false;
    }

    /*
     * When the HOST_READY interrupt is not wired or a reply is lost, poll the IAP
     * response directly. During erase/program IAP DMA is stopped and these short
     * reads are ignored; once the response is published, reads return the normal
     * reply.
     */
    for (poll = 0; !ready && poll < timeout_ms; poll++) {
        memset(read_command, 0xff, sizeof(read_command));
        read_command[0] = M5IO_HUB_IAP_READ;
        memset(response, 0xff, sizeof(response));
        ret = m5io_hub_ota_spi_xfer(hub, read_command, response,
                        sizeof(read_command));
        if (ret)
            return ret;
        if (response[0] != 0xff) {
            ready = true;
            break;
        }
        usleep_range(M5IO_HUB_IAP_POLL_DELAY_US,
                 M5IO_HUB_IAP_POLL_DELAY_US + 500);
    }
    if (!ready) {
        dev_warn(hub->dev,
             "OTA command 0x%02x timed out waiting for HOST_READY (irq=%d)\n",
             expected_command, hub->irq);
        return -ETIMEDOUT;
    }

    if (timeout) {
        memset(read_command, 0xff, sizeof(read_command));
        read_command[0] = M5IO_HUB_IAP_READ;
        memset(response, 0, sizeof(response));
        ret = m5io_hub_ota_spi_xfer(hub, read_command, response,
                        sizeof(read_command));
        if (ret)
            return ret;
    }

    /* Allow the IAP loop to re-arm its DMA before the next NSS assertion. */
    usleep_range(M5IO_HUB_IAP_REARM_DELAY_US,
             M5IO_HUB_IAP_REARM_DELAY_US + 2000);

    result->response_command = response[0];
    result->response_status = response[1];
    result->response_address = ((u32)response[2] << 24) |
                   ((u32)response[3] << 16) |
                   ((u32)response[4] << 8) | response[5];
    result->response_length = ((u16)response[6] << 8) | response[7];

    if (response[0] != expected_command || response[1] != 0 ||
        result->response_address != expected_address ||
        result->response_length != expected_length) {
        dev_warn(hub->dev,
             "OTA response mismatch: got cmd=0x%02x status=%u addr=0x%08x len=%u\n",
             response[0], response[1], result->response_address,
             result->response_length);
        return response[1] ? -EIO : -EPROTO;
    }

    return 0;
}

/*
 * Firmware upgrade entry:
 *   1) SYS_MCU_OTA makes the APP reset after the reply is read and enter upgrade
 *      mode;
 *   2) freeze the bus immediately (the bootloader only listens for OPC_IAP within
 *      300 ms after reset);
 *   3) probe the bootloader (any real reply means it is online), then send
 *      OPC_IAP;
 *   4) WREN page by page, then START.
 * Any failure calls ota_end + bus_unlock and marks the session as pending
 * rebuild (timeout_work converges via SYS_VERSION -> resync -> READY once the
 * new firmware boots).
 */
static int m5io_hub_ota_update(struct m5io_hub *hub,
                   struct m5io_hub_ota_request *request)
{
    u8 *image = NULL;
    u8 *packet = NULL;
    u32 page;
    unsigned int timeout_ms;
    unsigned long entry_start;
    int reset_ret = -1;
    unsigned int attempt;
    unsigned int sample;
    unsigned int entered = 0;
    int ret;

    if ((request->image_len != M5IO_HUB_OTA_IMAGE_SIZE &&
         request->image_len != M5IO_HUB_OTA_APP_SIZE) ||
        (request->reserved & ~M5IO_HUB_OTA_WAIT_FOR_IAP) ||
        !request->image_ptr)
        return -EINVAL;

    timeout_ms = request->timeout_ms;
    if (!timeout_ms)
        timeout_ms = M5IO_HUB_IAP_DEFAULT_TIMEOUT_MS;
    if (timeout_ms < M5IO_HUB_IAP_MIN_TIMEOUT_MS ||
        timeout_ms > M5IO_HUB_IAP_MAX_TIMEOUT_MS)
        return -EINVAL;

    m5io_hub_ota_bus_lock(hub);

    image = memdup_user(u64_to_user_ptr(request->image_ptr),
                request->image_len);
    if (IS_ERR(image)) {
        ret = PTR_ERR(image);
        goto out_unlock_bus;
    }

    packet = kmalloc(M5IO_HUB_IAP_HEADER_SIZE + M5IO_HUB_OTA_PAGE_SIZE,
             GFP_KERNEL);
    if (!packet) {
        ret = -ENOMEM;
        goto out_free_image;
    }

    request->completed_pages = 0;
    request->response_command = 0;
    request->response_status = 0xff;
    request->response_address = 0;
    request->response_length = 0;

    dev_info(hub->dev, "OTA start: image=%u bytes timeout=%u ms irq=%d\n",
         request->image_len, timeout_ms, hub->irq);

    packet[0] = M5IO_HUB_IAP_ENTRY;
    entry_start = jiffies;

    /*
     * Step 1: make the running APP reset and enter upgrade mode.
     * status=2 (no bootloader) is an explicit rejection; never inject raw IAP
     * bytes in that case. status=4 (busy) returns -EBUSY so userspace can retry
     * later; a timeout is inconclusive, so keep probing whether the MCU is already
     * in the bootloader (recovery path after an interrupted upgrade).
     */
    if (request->reserved & M5IO_HUB_OTA_WAIT_FOR_IAP) {
        dev_info(hub->dev,
             "OTA: waiting up to 60 seconds for external MCU reset\n");
        reset_ret = -EOPNOTSUPP;
    } else {
        reset_ret = m5io_hub_sys_ota(hub);
        if (reset_ret && reset_ret != -ETIMEDOUT) {
            dev_warn(hub->dev, "OTA: SYS_MCU_OTA rejected: %d\n",
                 reset_ret);
            ret = reset_ret;
            goto out_free_packet;
        }
    }
    if (reset_ret)
        dev_info(hub->dev,
             "OTA: SYS_MCU_OTA not acknowledged after %ums (%d), probing for a bootloader already parked in IAP\n",
             jiffies_to_msecs(jiffies - entry_start), reset_ret);
    else
        dev_info(hub->dev, "OTA: SYS_MCU_OTA acknowledged after %ums\n",
             jiffies_to_msecs(jiffies - entry_start));

    /* Step 2: freeze the bus immediately (bootloader's 300 ms entry window). */
    m5io_hub_ota_begin(hub);

    for (sample = 1;; sample++) {
        bool external = request->reserved & M5IO_HUB_OTA_WAIT_FOR_IAP;

        if (signal_pending(current)) {
            ret = -EINTR;
            goto out_unlock_ota;
        }
        if ((external &&
             time_after_eq(jiffies,
                   entry_start + msecs_to_jiffies(60000))) ||
            (!external && sample > M5IO_HUB_IAP_ENTRY_ATTEMPTS)) {
            ret = -ETIMEDOUT;
            goto out_unlock_ota;
        }
        if (m5io_hub_ota_entry_poke(hub, request)) {
            dev_warn(hub->dev, "OTA probe transfer failed\n");
            ret = -EIO;
            goto out_unlock_ota;
        }
        dev_dbg(hub->dev,
            "OTA probe %u/%u: %ums after OTA start, resp cmd=0x%02x status=%u\n",
            sample, M5IO_HUB_IAP_ENTRY_ATTEMPTS,
            jiffies_to_msecs(jiffies - entry_start),
            request->response_command, request->response_status);
        /* Poke path: the single-byte OPC_IAP poke landed inside the
         * 300 ms boot window and the bootloader answered OPC_IAP/OK. */
        if (request->response_command == M5IO_HUB_IAP_ENTRY &&
            request->response_status == 0) {
            dev_info(hub->dev,
                 "OTA: bootloader entered via power-up poke\n");
            entered = 1;
            break;
        }
        /* Any real reply proves the bootloader is online (BAD_COMMAND: cmd=0xff,status=2). */
        if (request->response_command == 0xff &&
            request->response_status == 2 &&
            request->response_address == 0 &&
            request->response_length == 0) {
            dev_info(hub->dev,
                 "OTA: bootloader detected (status=%u), entering IAP\n",
                 request->response_status);
            entered = 1;
            break;
        }
        usleep_range(M5IO_HUB_IAP_ENTRY_REPROBE_DELAY_US,
                 M5IO_HUB_IAP_ENTRY_REPROBE_DELAY_US + 500);
    }

    if (entered) {
        /* The poke already parked the bootloader in IAP; no need to try OPC_IAP
         * one by one. */
        ret = 0;
    } else
    for (attempt = 1; attempt <= M5IO_HUB_IAP_ENTRY_ATTEMPTS; attempt++) {
        dev_info(hub->dev,
             "OTA: OPC_IAP attempt %u/%u, %ums after OTA start (bootloader window is 300 ms)\n",
             attempt, M5IO_HUB_IAP_ENTRY_ATTEMPTS,
             jiffies_to_msecs(jiffies - entry_start));

        ret = m5io_hub_ota_command(hub, packet, 1, M5IO_HUB_IAP_ENTRY,
                       M5IO_HUB_OTA_START_ADDRESS, 0,
                       M5IO_HUB_IAP_ENTRY_PROBE_TIMEOUT_MS, request);
        if (!ret)
            break;
        if (ret != -ETIMEDOUT) {
            dev_warn(hub->dev,
                 "OTA: IAP entry rejected, reply cmd=0x%02x status=%u\n",
                 request->response_command, request->response_status);
            break;
        }
        if (((attempt % M5IO_HUB_IAP_ENTRY_DRAIN_EVERY) == 0) &&
            m5io_hub_ota_drain(hub, request))
            break;
    }

    if (ret) {
        if (ret == -ETIMEDOUT)
            dev_warn(hub->dev,
                 "OTA: OPC_IAP got no answer in %u attempts over %ums; power-cycle the device to recover\n",
                 M5IO_HUB_IAP_ENTRY_ATTEMPTS,
                 jiffies_to_msecs(jiffies - entry_start));
        goto out_unlock_ota;
    }

    dev_info(hub->dev, "OTA: IAP entered, writing %u pages\n",
         M5IO_HUB_OTA_APP_PAGES);

    for (page = 0; page < M5IO_HUB_OTA_APP_PAGES; page++) {
        u32 address = M5IO_HUB_OTA_START_ADDRESS +
                  page * M5IO_HUB_OTA_PAGE_SIZE;

        packet[0] = M5IO_HUB_IAP_WREN;
        packet[1] = address >> 24;
        packet[2] = address >> 16;
        packet[3] = address >> 8;
        packet[4] = address;
        packet[5] = (u8)(M5IO_HUB_OTA_PAGE_SIZE >> 8);
        packet[6] = (u8)(M5IO_HUB_OTA_PAGE_SIZE & 0xff);
        packet[7] = 0;
        memcpy(packet + M5IO_HUB_IAP_HEADER_SIZE,
               image + page * M5IO_HUB_OTA_PAGE_SIZE,
               M5IO_HUB_OTA_PAGE_SIZE);

        ret = m5io_hub_ota_command(hub, packet,
                       M5IO_HUB_IAP_HEADER_SIZE +
                       M5IO_HUB_OTA_PAGE_SIZE,
                       M5IO_HUB_IAP_WREN, address,
                       M5IO_HUB_OTA_PAGE_SIZE, timeout_ms, request);
        if (ret)
            goto out_unlock_ota;
        request->completed_pages = page + 1;
    }

    packet[0] = M5IO_HUB_IAP_START;
    ret = m5io_hub_ota_command(hub, packet, 1, M5IO_HUB_IAP_START,
                   M5IO_HUB_OTA_START_ADDRESS, 0, timeout_ms,
                   request);

out_unlock_ota:
    m5io_hub_ota_end(hub);
out_free_packet:
    kfree(packet);
out_free_image:
    kfree(image);
out_unlock_bus:
    m5io_hub_ota_bus_unlock(hub);

    /*
     * Whether it succeeded or failed, MCU state is now uncertain: mark the
     * session as pending rebuild and let the session workqueue converge via
     * SYS_VERSION -> sub-driver resync -> SYS_M5HUB_READY.
     */
    if (!READ_ONCE(hub->removing)) {
        WRITE_ONCE(hub->session_ready, false);
        WRITE_ONCE(hub->session_first, false);
        WRITE_ONCE(hub->needs_resync, true);
        m5io_hub_session_trigger(hub, true);
    }
    return ret;
}

/* =====================================================================
 * hubdev: /dev/m5io-hubdev generic userspace entry point
 *
 * One misc device carries OTA (struct m5io_hub_ota_request ABI), GPIO funMode
 * and UART3 (port 3 / DATA CH11, bypassing the tty sub-driver). Single-instance
 * open: register the UART3 RX callback on open, unregister on release and RESET
 * the MCU port if it was configured.
 * Mutual exclusion with OTA is handled by the m5io_hub_* APIs themselves
 * (returning -EBUSY while ota_active); no extra lock is taken here.
 * ===================================================================== */

#define M5IO_HUB_HUBDEV_NAME                "m5io-hubdev"
#define M5IO_HUB_HUBDEV_UART3_PORT          3U
#define M5IO_HUB_HUBDEV_UART3_FIFO_SIZE     4096U
#define M5IO_HUB_HUBDEV_UART3_BAUD_MIN      1200U
#define M5IO_HUB_HUBDEV_UART3_BAUD_MAX      1000000U
/* CONFIG hits MCU BUSY (RX queue not empty): at most 6 retries after the first try, 20 ms apart. */
#define M5IO_HUB_HUBDEV_UART3_CFG_RETRIES   6U
#define M5IO_HUB_HUBDEV_UART3_CFG_DELAY_MS  20U

static_assert(M5IO_HUB_HUBDEV_UART3_FIFO_SIZE >= M5IO_HUBDEV_UART3_IO_MAX,
          "UART3 RX fifo must hold one maximal RECV");
static_assert(sizeof(struct m5io_hubdev_info) == 16, "hubdev info ABI");
static_assert(sizeof(struct m5io_hub_gpio_fun_mode) == 16, "fun_mode ABI");
static_assert(sizeof(struct m5io_hubdev_uart3_config) == 20, "uart3 cfg ABI");
static_assert(sizeof(struct m5io_hubdev_uart3_io) == 24, "uart3 io ABI");
static_assert(sizeof(struct m5io_hubdev_uart3_status) == 16, "uart3 st ABI");
static_assert(sizeof(struct m5io_hub_ota_request) == 32, "OTA ABI frozen");

static struct m5io_hub *m5io_hub_hubdev_from_file(struct file *file)
{
    struct miscdevice *misc = file->private_data;

    return container_of(misc, struct m5io_hub, hubdev_misc);
}

/* Clear the UART3 RX buffer and overflow counter; the RX callback may run kfifo_in concurrently, so hold the spinlock. */
static void m5io_hub_hubdev_uart3_flush(struct m5io_hub *hub)
{
    unsigned long flags;

    spin_lock_irqsave(&hub->uart3_fifo_lock, flags);
    kfifo_reset(&hub->uart3_fifo);
    spin_unlock_irqrestore(&hub->uart3_fifo_lock, flags);
    atomic_set(&hub->uart3_rx_overflow, 0);
}

/*
 * UART3 uplink callback: core workqueue context; must not sleep or call
 * copy_to_user. One complete uplink message per call; bytes that do not fit are
 * counted in uart3_rx_overflow and dropped. Push into the fifo, count drops,
 * wake readers.
 */
static void m5io_hub_hubdev_uart3_rx(void *data, const u8 *buf,
                     unsigned int len)
{
    struct m5io_hub *hub = data;
    unsigned long flags;
    unsigned int done;

    if (!len)
        return;
    spin_lock_irqsave(&hub->uart3_fifo_lock, flags);
    done = kfifo_in(&hub->uart3_fifo, buf, len);
    spin_unlock_irqrestore(&hub->uart3_fifo_lock, flags);
    if (done < len)
        atomic_add(len - done, &hub->uart3_rx_overflow);
    if (done)
        wake_up_interruptible(&hub->uart3_wait);
}

static int m5io_hub_hubdev_open(struct inode *inode, struct file *file)
{
    struct m5io_hub *hub = m5io_hub_hubdev_from_file(file);
    int ret;

    /* Keep file->private_data as the miscdevice pointer set by the misc framework; do not override it. */
    mutex_lock(&hub->hubdev_lock);
    if (hub->hubdev_open) {
        mutex_unlock(&hub->hubdev_lock);
        return -EBUSY;
    }
    m5io_hub_hubdev_uart3_flush(hub);
    WRITE_ONCE(hub->uart3_configured, false);
    ret = m5io_hub_uart_register_rx(hub, M5IO_HUB_HUBDEV_UART3_PORT,
                    m5io_hub_hubdev_uart3_rx, hub);
    if (ret) {
        mutex_unlock(&hub->hubdev_lock);
        dev_err(hub->dev, "hubdev: UART3 rx register failed: %d\n", ret);
        return ret;
    }
    hub->uart3_rx_registered = true;
    hub->hubdev_open = true;
    mutex_unlock(&hub->hubdev_lock);
    return nonseekable_open(inode, file);
}

static int m5io_hub_hubdev_release(struct inode *inode, struct file *file)
{
    struct m5io_hub *hub = m5io_hub_hubdev_from_file(file);
    int ret;

    mutex_lock(&hub->hubdev_lock);
    if (hub->uart3_rx_registered) {
        m5io_hub_uart_unregister_rx(hub, M5IO_HUB_HUBDEV_UART3_PORT);
        hub->uart3_rx_registered = false;
    }
    if (hub->uart3_configured) {
        /* Return the MCU port; during OTA or session not ready this returns -EBUSY; log only, do not retry. */
        ret = m5io_hub_uart_reset(hub, M5IO_HUB_HUBDEV_UART3_PORT);
        if (ret == -EBUSY)
            dev_dbg(hub->dev, "hubdev: UART3 reset on release busy\n");
        else if (ret)
            dev_err(hub->dev, "hubdev: UART3 reset on release: %d\n",
                ret);
        WRITE_ONCE(hub->uart3_configured, false);
    }
    m5io_hub_hubdev_uart3_flush(hub);
    hub->hubdev_open = false;
    mutex_unlock(&hub->hubdev_lock);
    return 0;
}

static long m5io_hub_hubdev_info(void __user *argp)
{
    struct m5io_hubdev_info info = {
        .abi_version = M5IO_HUBDEV_ABI_VERSION,
        .capabilities = M5IO_HUBDEV_CAP_OTA |
                M5IO_HUBDEV_CAP_GPIO_FUN_MODE |
                M5IO_HUBDEV_CAP_UART3,
    };

    if (copy_to_user(argp, &info, sizeof(info)))
        return -EFAULT;
    return 0;
}

/* OTA: read and write struct m5io_hub_ota_request in place, byte-for-byte. */
static long m5io_hub_hubdev_ota(struct m5io_hub *hub, void __user *argp)
{
    struct m5io_hub_ota_request request;
    long ret;

    if (copy_from_user(&request, argp, sizeof(request)))
        return -EFAULT;

    /* Concurrent OTA calls are serialized by ota_lock in m5io_hub_ota_bus_lock(). */
    ret = m5io_hub_ota_update(hub, &request);

    if (copy_to_user(argp, &request, sizeof(request)))
        return -EFAULT;
    return ret;
}

static long m5io_hub_hubdev_gpio_fun_mode(struct m5io_hub *hub,
                      void __user *argp)
{
    struct m5io_hub_gpio_fun_mode fm;
    u8 mode_info = 0;
    int ret;

    if (copy_from_user(&fm, argp, sizeof(fm)))
        return -EFAULT;
    if (fm.pin >= M5IO_HUB_NGPIO || fm.mode > M5IO_HUB_GPIO_FUN_GPIO ||
        fm.reserved)
        return -EINVAL;

    ret = m5io_hub_gpio_funMode(hub, (u8)fm.pin, (u8)fm.mode, &mode_info);
    if (ret)
        return ret;
    fm.mode_info = mode_info;
    if (copy_to_user(argp, &fm, sizeof(fm)))
        return -EFAULT;
    return 0;
}

static long m5io_hub_hubdev_uart3_config(struct m5io_hub *hub,
                     void __user *argp)
{
    struct m5io_hubdev_uart3_config cfg;
    unsigned int attempt;
    int ret;

    if (copy_from_user(&cfg, argp, sizeof(cfg)))
        return -EFAULT;
    if (cfg.baud < M5IO_HUB_HUBDEV_UART3_BAUD_MIN ||
        cfg.baud > M5IO_HUB_HUBDEV_UART3_BAUD_MAX ||
        (cfg.dbit != 7 && cfg.dbit != 8) || cfg.parity > 2 ||
        (cfg.sbit != 1 && cfg.sbit != 2) || cfg.reserved0 ||
        cfg.reserved[0] || cfg.reserved[1] || cfg.reserved[2])
        return -EINVAL;

    mutex_lock(&hub->hubdev_lock);
    for (attempt = 0;; attempt++) {
        ret = m5io_hub_uart_config(hub, M5IO_HUB_HUBDEV_UART3_PORT,
                       cfg.baud, cfg.dbit, cfg.parity,
                       cfg.sbit);
        if (ret != -EBUSY ||
            attempt >= M5IO_HUB_HUBDEV_UART3_CFG_RETRIES)
            break;
        msleep(M5IO_HUB_HUBDEV_UART3_CFG_DELAY_MS);
    }
    if (!ret) {
        WRITE_ONCE(hub->uart3_configured, true);
        m5io_hub_hubdev_uart3_flush(hub);
    }
    mutex_unlock(&hub->hubdev_lock);
    if (ret)
        dev_dbg(hub->dev, "hubdev: UART3 config failed: %d\n", ret);
    return ret;
}

static long m5io_hub_hubdev_uart3_send(struct m5io_hub *hub,
                       void __user *argp)
{
    struct m5io_hubdev_uart3_io io;
    u8 *buf;
    int ret;

    if (copy_from_user(&io, argp, sizeof(io)))
        return -EFAULT;
    if (!READ_ONCE(hub->uart3_configured))
        return -ENODEV;
    if (!io.buf_len || io.buf_len > M5IO_HUBDEV_UART3_IO_MAX || io.reserved)
        return -EINVAL;

    buf = memdup_user(u64_to_user_ptr(io.buf_ptr), io.buf_len);
    if (IS_ERR(buf))
        return PTR_ERR(buf);

    /* Do not hold hubdev_lock: at low baud rates the send confirmation can be slow and would block RECV/STATUS. */
    ret = m5io_hub_uart_send_data(hub, M5IO_HUB_HUBDEV_UART3_PORT, buf,
                      io.buf_len);
    kfree(buf);
    if (ret)
        return ret;

    io.transferred = io.buf_len;
    if (copy_to_user(argp, &io, sizeof(io)))
        return -EFAULT;
    return 0;
}

/* kfifo_out into a kernel buffer under the spinlock (no sleeping), then copy_to_user after unlocking. */
static unsigned int m5io_hub_hubdev_uart3_take(struct m5io_hub *hub, u8 *buf,
                           unsigned int len)
{
    unsigned long flags;
    unsigned int copied;

    spin_lock_irqsave(&hub->uart3_fifo_lock, flags);
    copied = kfifo_out(&hub->uart3_fifo, buf, len);
    spin_unlock_irqrestore(&hub->uart3_fifo_lock, flags);
    return copied;
}

static long m5io_hub_hubdev_uart3_recv(struct m5io_hub *hub,
                       void __user *argp)
{
    struct m5io_hubdev_uart3_io io;
    unsigned long remain;
    unsigned int copied;
    long ret = 0;
    long wret;
    u8 *buf;

    if (copy_from_user(&io, argp, sizeof(io)))
        return -EFAULT;
    if (!READ_ONCE(hub->uart3_configured))
        return -ENODEV;
    if (!io.buf_len || io.buf_len > M5IO_HUBDEV_UART3_IO_MAX ||
        io.timeout_ms > M5IO_HUBDEV_UART3_RECV_TIMEOUT_MAX_MS || io.reserved)
        return -EINVAL;

    /* Pre-check the userspace destination buffer so a post-dequeue copy_to_user failure does not discard received bytes. */
    if (!access_ok(u64_to_user_ptr(io.buf_ptr), io.buf_len))
        return -EFAULT;

    /* 4 KiB does not go on the kernel stack. */
    buf = kmalloc(io.buf_len, GFP_KERNEL);
    if (!buf)
        return -ENOMEM;

    copied = m5io_hub_hubdev_uart3_take(hub, buf, io.buf_len);
    if (!copied && !io.timeout_ms) {
        ret = -EAGAIN;
        goto out;
    }

    remain = msecs_to_jiffies(io.timeout_ms);
    while (!copied) {
        wret = wait_event_interruptible_timeout(hub->uart3_wait,
                            !kfifo_is_empty(&hub->uart3_fifo),
                            remain);
        if (wret < 0) {
            ret = -ERESTARTSYS;
            goto out;
        }
        /* Take once more after wakeup; data arriving exactly at the timeout boundary still counts as success. */
        copied = m5io_hub_hubdev_uart3_take(hub, buf, io.buf_len);
        if (copied)
            break;
        if (!wret) {
            ret = -ETIMEDOUT;
            goto out;
        }
        remain = wret;
    }

    if (copy_to_user(u64_to_user_ptr(io.buf_ptr), buf, copied)) {
        /* The pre-check rejects invalid pointers; concurrent munmap etc. can still lose this batch of dequeued bytes. */
        ret = -EFAULT;
        goto out;
    }
    io.transferred = copied;
    if (copy_to_user(argp, &io, sizeof(io)))
        ret = -EFAULT;
out:
    kfree(buf);
    return ret;
}

static long m5io_hub_hubdev_uart3_status(struct m5io_hub *hub,
                     void __user *argp)
{
    struct m5io_hubdev_uart3_status st = {};
    unsigned long flags;
    int ret;

    /* Do the possibly sleeping MCU query first, then sample local buffer state under the spinlock. */
    ret = m5io_hub_uart_tx_empty(hub, M5IO_HUB_HUBDEV_UART3_PORT);
    if (ret >= 0) {
        st.tx_empty = ret ? 1U : 0U;
        ret = 0;
    }
    st.configured = READ_ONCE(hub->uart3_configured) ? 1U : 0U;
    spin_lock_irqsave(&hub->uart3_fifo_lock, flags);
    st.rx_pending = kfifo_len(&hub->uart3_fifo);
    spin_unlock_irqrestore(&hub->uart3_fifo_lock, flags);
    st.rx_overflow = (u32)atomic_read(&hub->uart3_rx_overflow);

    /* Even if the query failed, fill in the remaining fields; the ioctl returns that error code. */
    if (copy_to_user(argp, &st, sizeof(st)))
        return -EFAULT;
    return ret;
}

static long m5io_hub_hubdev_uart3_reset(struct m5io_hub *hub)
{
    int ret;

    mutex_lock(&hub->hubdev_lock);
    ret = m5io_hub_uart_reset(hub, M5IO_HUB_HUBDEV_UART3_PORT);
    if (!ret) {
        WRITE_ONCE(hub->uart3_configured, false);
        m5io_hub_hubdev_uart3_flush(hub);
    }
    mutex_unlock(&hub->hubdev_lock);
    return ret;
}

static long m5io_hub_hubdev_ioctl(struct file *file, unsigned int command,
                  unsigned long argument)
{
    struct m5io_hub *hub = m5io_hub_hubdev_from_file(file);
    void __user *argp = (void __user *)argument;

    switch (command) {
    case M5IO_HUB_IOCTL_HUBDEV_INFO:
        return m5io_hub_hubdev_info(argp);
    case M5IO_HUB_IOCTL_OTA:
        return m5io_hub_hubdev_ota(hub, argp);
    case M5IO_HUB_IOCTL_GPIO_FUN_MODE:
        return m5io_hub_hubdev_gpio_fun_mode(hub, argp);
    case M5IO_HUB_IOCTL_UART3_CONFIG:
        return m5io_hub_hubdev_uart3_config(hub, argp);
    case M5IO_HUB_IOCTL_UART3_SEND:
        return m5io_hub_hubdev_uart3_send(hub, argp);
    case M5IO_HUB_IOCTL_UART3_RECV:
        return m5io_hub_hubdev_uart3_recv(hub, argp);
    case M5IO_HUB_IOCTL_UART3_STATUS:
        return m5io_hub_hubdev_uart3_status(hub, argp);
    case M5IO_HUB_IOCTL_UART3_STOP_TX:
        return m5io_hub_uart_stop_tx(hub, M5IO_HUB_HUBDEV_UART3_PORT);
    case M5IO_HUB_IOCTL_UART3_START_TX:
        return m5io_hub_uart_start_tx(hub, M5IO_HUB_HUBDEV_UART3_PORT);
    case M5IO_HUB_IOCTL_UART3_STOP_RX:
        return m5io_hub_uart_stop_rx(hub, M5IO_HUB_HUBDEV_UART3_PORT);
    case M5IO_HUB_IOCTL_UART3_RESET:
        return m5io_hub_hubdev_uart3_reset(hub);
    default:
        return -ENOTTY;
    }
}

static const struct file_operations m5io_hub_hubdev_fops = {
    .owner = THIS_MODULE,
    .open = m5io_hub_hubdev_open,
    .release = m5io_hub_hubdev_release,
    .unlocked_ioctl = m5io_hub_hubdev_ioctl,
#ifdef CONFIG_COMPAT
    .compat_ioctl = m5io_hub_hubdev_ioctl,
#endif
    .llseek = noop_llseek,
};

static void m5io_hub_hubdev_deregister(void *data)
{
    struct m5io_hub *hub = data;

    misc_deregister(&hub->hubdev_misc);
}

static void m5io_hub_hubdev_fifo_free(void *data)
{
    struct m5io_hub *hub = data;

    kfifo_free(&hub->uart3_fifo);
}

static void m5io_hub_dispose_irq(void *data)
{
    struct m5io_hub *hub = data;

    if (hub->irq_from_of && hub->irq > 0)
        irq_dispose_mapping(hub->irq);
}

/* =====================================================================
 * Stopping the state machine and cleanup
 * ===================================================================== */

/*
 * Stop the state machine and session workqueue, wake all blocked operations and
 * wait for active APIs to drop to zero. Registered as a devm callback so both a
 * failed probe (avoiding work UAF) and remove clean up safely.
 */
static void m5io_hub_stop_sm(void *data)
{
    struct m5io_hub *hub = data;
    unsigned int tries;

    if (!hub)
        return;

    WRITE_ONCE(hub->removing, true);
    WRITE_ONCE(hub->poll_enabled, false);
    cancel_delayed_work_sync(&hub->poll_work);
    cancel_delayed_work_sync(&hub->timeout_work);
    if (hub->session_wq) {
        cancel_delayed_work_sync(&hub->session_work);
        destroy_workqueue(hub->session_wq);
        hub->session_wq = NULL;
    }
    mutex_lock(&hub->session_lock);
    hub->session_running = false;
    hub->session_gen++;
    mutex_unlock(&hub->session_lock);
    wake_up_all(&hub->session_wait);
    m5io_hub_queues_abort(hub, -ENODEV);
    cancel_work_sync(&hub->io_work);

    /*
     * Wait for entered APIs to exit. In the normal path queues_abort/sm_abort
     * wakes them immediately; a bounded loop remains here so an abnormal caller
     * cannot make unbind hang in module unload forever.
     */
    for (tries = 0; tries < M5IO_HUB_STOP_SM_WAIT_TRIES; tries++) {
        if (!atomic_read(&hub->active_apis))
            break;
        m5io_hub_queues_abort(hub, -ENODEV);
        wait_event_timeout(hub->api_wait,
                   !atomic_read(&hub->active_apis),
                   msecs_to_jiffies(10));
    }
    WARN_ONCE(atomic_read(&hub->active_apis),
          "m5io-hub: %u API user(s) still active after %u ms\n",
          atomic_read(&hub->active_apis),
          M5IO_HUB_STOP_SM_WAIT_TRIES * 10U);
}

/* =====================================================================
 * Read-only debugfs diagnostics
 *
 *   /sys/kernel/debug/m5io-hub/stats  host-side protocol counters and session state
 *
 * Zero cost by default; for bring-up/forensics only, never affects protocol
 * behavior.
 * ===================================================================== */

static int m5io_hub_dbg_stats_show(struct seq_file *s, void *unused)
{
    struct m5io_hub *hub = s->private;
    struct m5io_hub_sys_info sys_info;
    unsigned int chn;
    bool sys_info_valid;

    (void)unused;
    mutex_lock(&hub->session_lock);
    sys_info = hub->sys_info;
    sys_info_valid = READ_ONCE(hub->sys_info_valid);
    mutex_unlock(&hub->session_lock);
    if (sys_info_valid)
        seq_printf(s, "fw=0x%02x feat=0x%02x uid=%*phN\n",
               sys_info.firmware_version, sys_info.feature_bitmap,
               (int)M5IO_HUB_SYS_VERSION_UID_LEN, sys_info.uid);
    else
        seq_printf(s, "fw=n/a feat=n/a uid=n/a\n");
    seq_printf(s,
           "token_tx=%lld token_rx=%lld token_timeout=%lld\n",
           (long long)atomic64_read(&hub->dbg.token_tx),
           (long long)atomic64_read(&hub->dbg.token_rx),
           (long long)atomic64_read(&hub->dbg.token_timeout));
    seq_printf(s,
           "data_frame_tx=%lld data_frame_rx=%lld ack_tx=%lld ack_rx=%lld\n",
           (long long)atomic64_read(&hub->dbg.data_frame_tx),
           (long long)atomic64_read(&hub->dbg.data_frame_rx),
           (long long)atomic64_read(&hub->dbg.ack_tx),
           (long long)atomic64_read(&hub->dbg.ack_rx));
    seq_printf(s,
           "ack_resend_req=%lld ack_abandon=%lld win_timeout=%lld uplink_timeout=%lld\n",
           (long long)atomic64_read(&hub->dbg.ack_resend_req),
           (long long)atomic64_read(&hub->dbg.ack_abandon),
           (long long)atomic64_read(&hub->dbg.win_timeout),
           (long long)atomic64_read(&hub->dbg.uplink_timeout));
    seq_printf(s,
           "crc_resync=%lld guide_rejected=%lld guide_restart=%lld frame_discard=%lld batch_overrun=%lld\n",
           (long long)atomic64_read(&hub->dbg.crc_resync),
           (long long)atomic64_read(&hub->dbg.guide_rejected),
           (long long)atomic64_read(&hub->dbg.guide_restart),
           (long long)atomic64_read(&hub->dbg.frame_discard),
           (long long)atomic64_read(&hub->dbg.batch_overrun));
    seq_printf(s,
           "event_rx=%lld event_dropped=%lld log_rx=%lld\n",
           (long long)atomic64_read(&hub->dbg.event_rx),
           (long long)atomic64_read(&hub->dbg.event_dropped),
           (long long)atomic64_read(&hub->dbg.log_rx));
    seq_printf(s,
           "session_resync=%lld session_ready=%lld session_current=%u needs_resync=%u first=%u\n",
           (long long)atomic64_read(&hub->dbg.session_resync),
           (long long)atomic64_read(&hub->dbg.session_ready),
           READ_ONCE(hub->session_ready) ? 1U : 0U,
           READ_ONCE(hub->needs_resync) ? 1U : 0U,
           READ_ONCE(hub->session_first) ? 1U : 0U);
    seq_printf(s,
           "ready0_rx=%lld ready0_triggers=%lld ready0_dup=%lld last_resync_ms=%llu last_detect_ms=%llu\n",
           (long long)atomic64_read(&hub->dbg.ready0_rx),
           (long long)atomic64_read(&hub->dbg.ready0_triggers),
           (long long)atomic64_read(&hub->dbg.ready0_dup),
           (unsigned long long)READ_ONCE(hub->last_resync_ms),
           (unsigned long long)READ_ONCE(hub->last_detect_ms));
    seq_printf(s,
           "subdrivers=%u confirmed=%u host_ready=%d irq=%d poll=%u\n",
           READ_ONCE(hub->session_member_count),
           READ_ONCE(hub->session_confirmed_count),
           atomic_read(&hub->host_ready), hub->irq,
           READ_ONCE(hub->poll_enabled) ? 1U : 0U);
    seq_printf(s, "guide_seq=%u batch_active=%u batch_left=%u rx_discard=%u\n",
           hub->guide_seq, hub->batch_active ? 1U : 0U,
           hub->batch_bytes_left, hub->rx_discard ? 1U : 0U);
    for (chn = 1; chn <= M5IO_HUB_CHN_MAX; chn++) {
        struct m5io_hub_data_window *win = &hub->data_win[chn];
        unsigned int i;
        unsigned int open = 0;
        unsigned int pend;

        for (i = 0; i < M5IO_HUB_DATA_NR_CHN_WINDOWS; i++)
            if (hub->rx_chan[chn].win[i].used)
                open++;
        pend = hub->rx_chan[chn].pending.used ? 1U : 0U;
        if (!win->op && !open && !pend)
            continue;
        seq_printf(s,
               "chn %u: tx_op=%u pid=%u next=%u ack=%u qfree=%u | rx_win=%u pending=%u\n",
               chn, win->op ? 1U : 0U, win->pid,
               win->op ? (unsigned int)win->next_frame : 0U,
               win->awaiting_ack ? 1U : 0U, win->qfree, open, pend);
    }
    return 0;
}
DEFINE_SHOW_ATTRIBUTE(m5io_hub_dbg_stats);

static void m5io_hub_dbg_remove(void *data)
{
    struct m5io_hub *hub = data;

    debugfs_remove_recursive(hub->dbg_dir);
    hub->dbg_dir = NULL;
}

static void m5io_hub_dbg_init(struct m5io_hub *hub)
{
    hub->dbg_dir = debugfs_create_dir("m5io-hub", NULL);
    if (IS_ERR_OR_NULL(hub->dbg_dir)) {
        hub->dbg_dir = NULL;
        return;
    }
    debugfs_create_file("stats", 0400, hub->dbg_dir, hub,
                &m5io_hub_dbg_stats_fops);
    if (devm_add_action_or_reset(hub->dev, m5io_hub_dbg_remove, hub))
        m5io_hub_dbg_remove(hub);
}

/* =====================================================================
 * Framework layer: SPI driver registration and child devices
 * ===================================================================== */

static int m5io_hub_probe(struct spi_device *spi)
{
    struct m5io_hub *hub;
    unsigned int i;
    int ret;

    hub = devm_kzalloc(&spi->dev, sizeof(*hub), GFP_KERNEL);
    if (!hub)
        return -ENOMEM;

    hub->dev = &spi->dev;
    hub->spi = spi;
    hub->irq = 0;

    /* Queues and locks */
    mutex_init(&hub->token_lock);
    INIT_LIST_HEAD(&hub->token_queue);
    mutex_init(&hub->data_lock);
    INIT_LIST_HEAD(&hub->data_queue);
    mutex_init(&hub->tid_lock);
    mutex_init(&hub->chn_lock);
    mutex_init(&hub->gpio_irq_lock);
    mutex_init(&hub->spi_lock);
    mutex_init(&hub->spi_cfg_lock);
    mutex_init(&hub->ota_lock);
    mutex_init(&hub->session_lock);
    mutex_init(&hub->resync_lock);
    mutex_init(&hub->gpio_fun_mode_lock);
    INIT_LIST_HEAD(&hub->session_members);
    init_waitqueue_head(&hub->session_wait);
    hub->session_gen = 0;
    hub->session_first = true;

    /* Work items */
    INIT_WORK(&hub->io_work, m5io_hub_io_work);
    INIT_DELAYED_WORK(&hub->timeout_work, m5io_hub_timeout_work);
    INIT_DELAYED_WORK(&hub->poll_work, m5io_hub_poll_work);
    INIT_DELAYED_WORK(&hub->session_work, m5io_hub_session_work);

    /* Pending queues and OTA state */
    INIT_LIST_HEAD(&hub->ack_queue);
    INIT_LIST_HEAD(&hub->ctrl_queue);
    atomic_set(&hub->host_ready, 0);
    init_completion(&hub->ota_ready);
    init_waitqueue_head(&hub->api_wait);
    atomic_set(&hub->active_apis, 0);
    WRITE_ONCE(hub->ota_active, false);
    WRITE_ONCE(hub->bus_owner, NULL);

    /* hubdev file state and UART3 userspace bridge */
    mutex_init(&hub->hubdev_lock);
    spin_lock_init(&hub->uart3_fifo_lock);
    init_waitqueue_head(&hub->uart3_wait);
    atomic_set(&hub->uart3_rx_overflow, 0);
    hub->hubdev_open = false;
    hub->uart3_rx_registered = false;
    hub->uart3_configured = false;

    /* Windows / SEQ / callback tables */
    for (i = 0; i <= M5IO_HUB_CHN_MAX; i++) {
        m5io_hub_data_win_clear(&hub->data_win[i]);
        hub->data_seq[i] = 0;
    }
    for (i = 0; i < M5IO_HUB_NGPIO; i++) {
        hub->gpio_irq_handler[i] = NULL;
        hub->gpio_irq_data[i] = NULL;
    }
    hub->pid_used = 0;
    hub->pid_next = 0;

    /* SPI DMA-safe TX/RX buffers (shared by protocol frames and OTA page writes). */
    hub->io_tx_buf = devm_kmalloc(&spi->dev, M5IO_HUB_IO_ALLOC_SIZE,
                      GFP_KERNEL);
    hub->io_rx_buf = devm_kmalloc(&spi->dev, M5IO_HUB_IO_ALLOC_SIZE,
                      GFP_KERNEL);
    if (!hub->io_tx_buf || !hub->io_rx_buf)
        return -ENOMEM;

    /* UART3 RX buffer (hubdev): devm action guarantees it is freed before the hub itself. */
    ret = kfifo_alloc(&hub->uart3_fifo, M5IO_HUB_HUBDEV_UART3_FIFO_SIZE,
              GFP_KERNEL);
    if (ret)
        return dev_err_probe(&spi->dev, ret,
                     "failed to allocate hubdev UART3 fifo\n");
    ret = devm_add_action_or_reset(&spi->dev, m5io_hub_hubdev_fifo_free,
                       hub);
    if (ret)
        return ret;

    /* Session rebuild workqueue (ordered, so rebuilds are serialized) and cleanup callback. */
    hub->session_wq = alloc_ordered_workqueue("m5io-hub-session", 0);
    if (!hub->session_wq)
        return -ENOMEM;
    ret = devm_add_action_or_reset(&spi->dev, m5io_hub_stop_sm, hub);
    if (ret)
        return ret;

    spi->bits_per_word = 8;
    ret = spi_setup(spi);
    if (ret)
        return dev_err_probe(&spi->dev, ret, "failed to setup SPI\n");

    /* Sub-drivers get the hub handle from the parent device's drvdata; must be set before populate. */
    dev_set_drvdata(&spi->dev, hub);

    WRITE_ONCE(hub->sm_ready, true);

    /* HOST_READY interrupt; without an interrupt, poll_work polls every 20 ms. */
    {
        int irq = spi->irq;

        if (irq <= 0 && spi->dev.of_node) {
            irq = of_irq_get(spi->dev.of_node, 0);
            if (irq > 0)
                hub->irq_from_of = true;
        }
        if (irq == -EPROBE_DEFER)
            return -EPROBE_DEFER;
        if (irq <= 0) {
            WRITE_ONCE(hub->poll_enabled, true);
        } else {
            unsigned long irqflags = IRQF_ONESHOT;
            int trigger = irq_get_trigger_type(irq);

            hub->irq = irq;
            if (hub->irq_from_of) {
                ret = devm_add_action_or_reset(&spi->dev,
                                   m5io_hub_dispose_irq,
                                   hub);
                if (ret)
                    return ret;
            }

            irqflags |= trigger ? (unsigned long)trigger :
                          IRQF_TRIGGER_LOW;
            ret = devm_request_threaded_irq(&spi->dev, irq, NULL,
                            m5io_hub_irq_thread, irqflags,
                            "m5io-hub", hub);
            if (ret)
                return dev_err_probe(&spi->dev, ret,
                             "failed to request HOST_READY irq\n");
        }
    }

    if (READ_ONCE(hub->poll_enabled))
        mod_delayed_work(system_wq, &hub->poll_work, 0);

    /* /dev/m5io-hubdev: generic userspace entry point carrying the OTA ioctl ABI. */
    snprintf(hub->hubdev_misc_name, sizeof(hub->hubdev_misc_name), "%s",
         M5IO_HUB_HUBDEV_NAME);
    hub->hubdev_misc.minor = MISC_DYNAMIC_MINOR;
    hub->hubdev_misc.name = hub->hubdev_misc_name;
    hub->hubdev_misc.fops = &m5io_hub_hubdev_fops;
    hub->hubdev_misc.parent = &spi->dev;
    ret = misc_register(&hub->hubdev_misc);
    if (ret)
        return dev_err_probe(&spi->dev, ret,
                     "failed to register hubdev misc\n");
    ret = devm_add_action_or_reset(&spi->dev, m5io_hub_hubdev_deregister,
                       hub);
    if (ret)
        return ret;

    ret = devm_of_platform_populate(&spi->dev);
    if (ret)
        return dev_err_probe(&spi->dev, ret,
                     "failed to populate DT children\n");

    m5io_hub_dbg_init(hub);

    /*
     * probe session: wait for the workqueue to first confirm the MCU application
     * is online via SYS_VERSION, wait for sub-drivers to report initial
     * configuration completion via session_confirm, then send SYS_M5HUB_READY.
     * (For timing see the "session rebuild" section of m5io-hub-api.h.)
     */
    WRITE_ONCE(hub->session_started, true);
    m5io_hub_session_trigger(hub, true);

    dev_info(&spi->dev,
         "m5io-hub core probed: protocol v2 (DRAFT-26), irq=%d, poll=%u\n",
         hub->irq, READ_ONCE(hub->poll_enabled) ? 1U : 0U);
    return 0;
}

static void m5io_hub_remove(struct spi_device *spi)
{
    struct m5io_hub *hub = dev_get_drvdata(&spi->dev);

    /*
     * Stop the state machine and reject new APIs first; devres then tears down
     * DT children, hubdev misc, IRQ, UART3 fifo and buffers in reverse
     * registration order.
     */
    m5io_hub_stop_sm(hub);
}

static const struct of_device_id m5io_hub_of_match[] = {
    {.compatible = "m5stack,m5io-hub"}, {}};
MODULE_DEVICE_TABLE(of, m5io_hub_of_match);

static const struct spi_device_id m5io_hub_spi_id[] = {{"m5io-hub", 0}, {}};
MODULE_DEVICE_TABLE(spi, m5io_hub_spi_id);

static struct spi_driver m5io_hub_driver = {
    .driver =
        {
            .name = "m5io-hub",
            .of_match_table = m5io_hub_of_match,
        },
    .probe = m5io_hub_probe,
    .remove = m5io_hub_remove,
    .id_table = m5io_hub_spi_id,
};
module_spi_driver(m5io_hub_driver);

MODULE_DESCRIPTION("M5Stack M5IO-HUB core driver");
MODULE_LICENSE("GPL");
