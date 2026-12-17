/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef __LINUX_M5IO_HUB_API_H
#define __LINUX_M5IO_HUB_API_H

#include <linux/types.h>
#include <linux/kernel.h>

/* Forward declarations for the opaque handle and the external types used by
 * the prototypes below. Without them, "struct m5io_hub *" would only be a
 * hidden tag local to the parameter list, and callers passing their own
 * same-named structure would be treated as an incompatible type; the same
 * applies to struct i2c_msg and struct spi_message. */
struct m5io_hub;
struct i2c_msg;
struct spi_message;

/* =====================================================================
 * M5IO-HUB v2 protocol (DRAFT-M5STACK-M5IO-HUB-26, revision 26)
 * ---------------------------------------------------------------------
 * Link: SoC (SPI master) <-> STM32G070 (SPI slave). The host initiates CS
 * transactions; the MCU uses HOST_READY (active low) to signal that the
 * physical transmit stream holds unread bytes.
 *
 * Frames come in two classes, distinguished by the TYPE bit of byte0; all
 * multi-byte fields are little-endian and every frame ends with a 1 B
 * CRC-8/ATM (poly 0x07, init 0x00, covering frame header + payload, not the
 * CRC itself). A 0xff at a frame boundary is idle padding (skipped); a 0xff
 * inside a frame is ordinary data.
 *
 * 1) TOKEN frame (3 + LEN bytes, LEN 0..255)
 *
 *      byte0 = TYPE(0) | TID(2 bit)<<1 | FUNC(5 bit)<<3
 *      byte1 = LEN
 *      payload[LEN]
 *      CRC
 *
 *    Request payload[0] = SUB (partition subcommand code), followed by
 *    parameters; reply payload[0] = status, followed by command data on
 *    success.
 *    FUNC=0 is reserved (silently dropped on receipt, no reply; the host
 *    must not send it); FUNC=7 is an MCU-initiated event (TID=0); FUNC=8 is
 *    the SYS system partition; 9..31 are reserved.
 *    TID 0..3 are four concurrent slots; replies are filled in under the
 *    same TID.
 *
 * 2) DATA frame (normal frame 4+LEN, guide frame 5, ACK frame 5)
 *
 *      byte0 = TYPE(1) | PID(2 bit)<<1 | CHN(5 bit)<<3
 *      byte1 = STA(2 bit)<<6 | SEQ(6 bit)
 *      byte2 = LEN (only STA=0/2)
 *      payload[LEN] (only STA=0/2)
 *      CRC
 *
 *      STA=0 middle frame; STA=1 guide frame; STA=2 final frame (single-frame
 *      messages also use 2); STA=3 ACK frame (DATA ACK, fixed 5 B).
 *
 *   Guide frame (STA=1, MCU->SoC only):
 *      byte1 = STA(1)<<6 | EVT<<5 | READY<<4 | SEQ4 (independent 4 bit
 *      batch number)
 *      byte2..3 = total on-wire bytes of the subsequent frames in this batch,
 *      u16 LE (not including the guide frame itself)
 *      It sits at the head of every MCU uplink batch, occupies no window, and
 *      never needs an ACK in any case.
 *      READY=0 means the MCU was powered up, reset, or the link was
 *      re-established, so previous configuration cannot be assumed valid;
 *      after (re)configuring, the host sends SYS_M5HUB_READY to set it to 1.
 *      EVT is a reserved bit, always 0 in this revision; a read value of 1 is
 *      handled as 0.
 *      The host only accepts a guide frame within the first 9 B of a CS
 *      transaction (frame start offset 0..4); an STA=1 elsewhere is a byte
 *      coincidence and is dropped as a bad frame. Guide frames with a
 *      duplicate SEQ or size<3 are dropped along with the whole batch (ring
 *      transmit buffer wrap-around).
 *
 *   ACK frame (STA=3, DATA ACK, fixed 5 B):
 *      byte0 echoes the CHN/PID of the acknowledged frame
 *      byte1 = STA(3)<<6 | SEQ (normally 0; when status=5 resend request, the
 *      last SEQ received by the receiver)
 *      byte2 = kind<<7 | status (kind 0=WINDOW, 1=COMPLETE)
 *      byte3 = qfree (bytes the receiver can still accept on this channel in
 *      this direction, saturating at 255)
 *      byte4 = CRC
 *      Every real DATA frame (STA=0/2) gets exactly one ACK; guide frames and
 *      ACKs themselves produce no ACK.
 *
 * 3) TOKEN reply status codes (payload[0])
 *
 *      0 OK, 2 EOPNOTSUPP, 3 EINVAL, 4 BUSY, 7 EIO;
 *      1 INPROGRESS reserved, unused; 5 RESEND is only used for DATA ACK and
 *      never for TOKEN replies.
 *
 * 4) DATA windows and flow control (identical rules on both sides)
 *
 *      Each side independently maintains 4 DATA windows (PID 0..3); at most 2
 *      windows per direction per channel, with one frame in flight per window
 *      at a time (the next frame is sent only after its ACK arrives).
 *      The sender caches the "most recent unacknowledged frame" per window
 *      (<=259 B).
 *      ACKs match by (CHN, PID): kind=0,status=0 -> send the next frame;
 *      kind=1,status=0 -> message sent; status=5 -> resend request;
 *      any other status!=0 -> message failed.
 *      On status=5 (resend request): close the old window, release the old
 *      PID, allocate a new PID, and resend the most recent unacknowledged
 *      frame verbatim (CH/STA/SEQ/LEN/payload unchanged, only PID changes);
 *      the remaining frames continue on the new PID; the number of windows
 *      and cached frames does not increase.
 *      If 30 s pass without progress (the timer restarts on every status=0
 *      ACK), abandon the window: release the PID and cache, send one
 *      kind=1/status=7 abandon notification, fail the message, and do not
 *      replay automatically.
 *      When qfree=0, pause further frames on that channel until an ACK with
 *      qfree>0 arrives.
 *
 *      The receiver keeps 2 open windows + 1 pending-resume window per
 *      channel and reassembles by (CHN, PID). On STA=2 it delivers to the
 *      channel callback once; messages that were failed/timed out/abandoned
 *      are not delivered. A window with no new frame for 1 s sends a resend
 *      request (at most 3 times); 30 s without progress drops it.
 *
 * 5) Windows and channels
 *
 *      Downlink (SoC->MCU) CH1~CH6 data carries requests; uplink (MCU->SoC)
 *      CH1~CH6 data reuses the downlink window PID (reply data), while
 *      CH7~CH11 are MCU-initiated data whose PIDs the MCU allocates in
 *      rotation, avoiding the host's current downlink PID on that channel.
 *
 * 6) FUNC / DATA channel allocation (Profile CQ-05 v1.32)
 *
 *      FUNC=1 GPIO (no DATA channel)
 *      FUNC=2 I2C bridge       DATA CH1/CH2 (bus 1..2)
 *      FUNC=3 external SPI bridge DATA CH3~CH6 (bus 0..3)
 *      FUNC=4 UART bridge      DATA CH7/CH8 (port 1/2) + CH11 (port 3, hubdev only)
 *      FUNC=5 backlight PWM (no DATA channel)
 *      FUNC=6 IR               DATA CH9
 *      FUNC=7 GPIO interrupt event (MCU-initiated TOKEN frame, TID=0, host must reply with a TOKEN reply)
 *      FUNC=8 SYS system commands (version/ready/reset/ota)
 *      DATA CH10 = MCU log (uplink only)
 *      DATA CH11 = UART port 3 (pin-swap test port, /dev/m5io-hubdev only)
 *
 * 7) Timing parameters
 *
 *      TOKEN timeout 2000 ms, followed by 2 s quarantine (late replies only
 *      release the TID); no automatic retransmission. DATA message timeout
 *      30000 ms (timed by progress).
 *      T_resend = 1000 ms, at most 3 times per window. Timeout check period
 *      100 ms; poll every 20 ms when no HOST_READY interrupt is available.
 *      Single CS exchange 12..2048 B.
 * ===================================================================== */

/* ---------------------------------------------------------------------
 * Frame constants
 * ------------------------------------------------------------------- */

/* TYPE bit of byte0: TOKEN=0, DATA=1. */
#define M5IO_HUB_FRAME_TYPE_TOKEN 0x00U
#define M5IO_HUB_FRAME_TYPE_DATA  0x01U
#define M5IO_HUB_FRAME_TYPE_MASK  0x01U

/* TOKEN: 2 B header + 0..255 B payload + 1 B CRC. */
#define M5IO_HUB_TOKEN_HEADER_LEN    2U
#define M5IO_HUB_TOKEN_MAX_PAYLOAD   255U
#define M5IO_HUB_TOKEN_MAX_FRAME_LEN (3U + M5IO_HUB_TOKEN_MAX_PAYLOAD)
#define M5IO_HUB_TOKEN_TID_MASK      0x03U
#define M5IO_HUB_TOKEN_TID_SHIFT     1U
#define M5IO_HUB_TOKEN_FUNC_MASK     0x1fU
#define M5IO_HUB_TOKEN_FUNC_SHIFT    3U
#define M5IO_HUB_TOKEN_NR_TIDS       4U

/* DATA: CHN 1..30 valid; 0 and 31 reserved (CHN=31 with PID=3 yields 0xFF as the frame's first byte). */
#define M5IO_HUB_DATA_HEADER_LEN  3U
#define M5IO_HUB_DATA_MAX_PAYLOAD 255U
#define M5IO_HUB_DATA_MAX_FRAME_LEN \
    (M5IO_HUB_DATA_HEADER_LEN + M5IO_HUB_DATA_MAX_PAYLOAD + 1U)
#define M5IO_HUB_DATA_PID_MASK   0x03U
#define M5IO_HUB_DATA_PID_SHIFT  1U
#define M5IO_HUB_DATA_CHN_MASK   0x1fU
#define M5IO_HUB_DATA_CHN_SHIFT  3U
#define M5IO_HUB_DATA_SEQ_MASK   0x3fU
#define M5IO_HUB_DATA_STA_MASK   0xc0U
#define M5IO_HUB_DATA_STA_SHIFT  6U
/* ACK frame fixed 5 B: byte2=kind|status, byte3=qfree. */
#define M5IO_HUB_ACK_FRAME_LEN 5U
#define M5IO_HUB_ACK_KIND_BIT  BIT(7)
#define M5IO_HUB_ACK_STATUS_MASK 0x7fU
/* Guide frame fixed 5 B: byte1 status bits, byte2..3=u16 size. */
#define M5IO_HUB_GUIDE_FRAME_LEN 5U
#define M5IO_HUB_GUIDE_MIN_SIZE  3U
#define M5IO_HUB_GUIDE_SEQ_MASK  0x0fU
#define M5IO_HUB_GUIDE_EVT        BIT(5) /* byte1: reserved bit, always 0 in this revision */
#define M5IO_HUB_GUIDE_READY      BIT(4) /* byte1: ready flag */
#define M5IO_HUB_GUIDE_WINDOW     9U     /* accept guide frame within first 9 B of a transaction */

/* STA: position of the frame within the same message. */
enum m5io_hub_data_sta {
    M5IO_HUB_DATA_STA_MID   = 0, /* middle frame */
    M5IO_HUB_DATA_STA_GUIDE = 1, /* guide frame (MCU->SoC, fixed 5 B) */
    M5IO_HUB_DATA_STA_END   = 2, /* final frame (single-frame messages also use 2) */
    M5IO_HUB_DATA_STA_ACK   = 3, /* ACK frame (DATA ACK, fixed 5 B) */
};

/* ACK kind: 0=WINDOW (middle frame acknowledged), 1=COMPLETE (final frame completed). */
enum m5io_hub_ack_kind {
    M5IO_HUB_ACK_KIND_WINDOW   = 0,
    M5IO_HUB_ACK_KIND_COMPLETE = 1,
};

/* Protocol status codes (shared by TOKEN reply payload[0] and DATA ACK status). */
enum m5io_hub_status {
    M5IO_HUB_STATUS_OK         = 0,
    M5IO_HUB_STATUS_INPROGRESS = 1, /* reserved, unused in v2 */
    M5IO_HUB_STATUS_EOPNOTSUPP = 2,
    M5IO_HUB_STATUS_EINVAL     = 3,
    M5IO_HUB_STATUS_BUSY       = 4,
    M5IO_HUB_STATUS_RESEND     = 5, /* DATA ACK only: resend request */
    M5IO_HUB_STATUS_EIO        = 7,
};

/* ---------------------------------------------------------------------
 * Timing, window, and transport parameters
 * ------------------------------------------------------------------- */
#define M5IO_HUB_TOKEN_TIMEOUT_MS     2000U
#define M5IO_HUB_TID_QUARANTINE_MS    2000U
#define M5IO_HUB_DATA_TIMEOUT_MS      30000U /* timed by progress */
#define M5IO_HUB_T_RESEND_MS          1000U  /* resend request interval */
#define M5IO_HUB_RESEND_MAX           3U     /* max resend requests per window */
#define M5IO_HUB_TIMER_PERIOD_MS      100U   /* timeout check period */
#define M5IO_HUB_POLL_PERIOD_MS       20U    /* poll period without interrupt */
#define M5IO_HUB_XFER_MIN             12U    /* minimum single CS exchange */
#define M5IO_HUB_XFER_MAX             2048U  /* maximum single CS exchange */
#define M5IO_HUB_DATA_NR_WINDOWS      4U     /* total DATA windows per side */
#define M5IO_HUB_DATA_NR_CHN_WINDOWS  2U     /* max windows per direction per channel */
#define M5IO_HUB_RX_MSG_MAX           4096U  /* max uplink message reassembly buffer */

/* ---------------------------------------------------------------------
 * FUNC: TOKEN partitions (one FUNC per peripheral partition)
 * ------------------------------------------------------------------- */
enum m5io_hub_func {
    M5IO_HUB_FUNC_RESERVED = 0, /* reserved: silently dropped on receipt, host must not send */
    M5IO_HUB_FUNC_GPIO     = 1,
    M5IO_HUB_FUNC_I2C      = 2,
    M5IO_HUB_FUNC_SPI      = 3,
    M5IO_HUB_FUNC_UART     = 4,
    M5IO_HUB_FUNC_PWM      = 5,
    M5IO_HUB_FUNC_IR       = 6,
    M5IO_HUB_FUNC_EVENT    = 7, /* GPIO interrupt event: MCU->SoC initiated frame */
    M5IO_HUB_FUNC_SYS      = 8,
    M5IO_HUB_FUNC_MAX      = 31,
};

/* FUNC=1 GPIO subcommands (request payload[0]). SUB=7 is reserved. */
enum m5io_hub_gpio_sub {
    M5IO_HUB_GPIO_SUB_PINMODE         = 1,
    M5IO_HUB_GPIO_SUB_DIGITAL_WRITE   = 2,
    M5IO_HUB_GPIO_SUB_DIGITAL_READ    = 3,
    M5IO_HUB_GPIO_SUB_ATTACH_INTERRUPT = 4,
    M5IO_HUB_GPIO_SUB_DETACH_INTERRUPT = 5,
    M5IO_HUB_GPIO_SUB_FUN_MODE        = 6,
};

/* GPIO logical index 0..M5IO_HUB_NGPIO-1; the SoC gpiochip offset equals the
 * MCU logical index and must match the MCU firmware's logical pin table
 * (currently 21 pins). */
#define M5IO_HUB_NGPIO 21

/*
 * The name array is indexed by gpiochip offset (offset == MCU logical index)
 * and its length must equal M5IO_HUB_NGPIO; otherwise gpiolib would read out
 * of bounds on this array when handling 21 pins. Unnamed pins use NULL and
 * gpiolib falls back to "gpio-<n>".
 *   0..2  GPIO1..3     3..5  LED1..3      6  SD_DET
 *   7     MIC_EN       8     CAMERA_EN    9  GROVE1_EN   10  SD_EN
 *   11    AMP_EN       12    QWIIC_EN     13 HAT_EN      14  GROVE2_EN
 *   15    MIC_SW       16    LCD_KEY_RST  17 UART1TX-PA9  18 UART1RX-PA10  19 I2C2SCL-PB10  20 I2C2SDA-PB11
 * Defined and exported in m5io-hub-core.c (avoids an unused copy per
 * translation unit).
 */
extern const char *const m5io_hub_gpio_names[M5IO_HUB_NGPIO];

/* Wire encoding of pinMode @mode: 0=output, 1=input. */
#define M5IO_HUB_GPIO_DIR_OUTPUT 0
#define M5IO_HUB_GPIO_DIR_INPUT  1

/* Wire encoding of funMode @mode: 0=native peripheral, 1=plain GPIO. */
#define M5IO_HUB_GPIO_FUN_NATIVE 0
#define M5IO_HUB_GPIO_FUN_GPIO   1

/*
 * Wire encoding of attachInterrupt @type: 0=falling edge, 1=rising edge,
 * 2=both edges. It is completely different from the Linux IRQ_TYPE_EDGE_*
 * bit definitions (FALLING=0x2, RISING=0x1, BOTH=0x3), so it must be
 * translated explicitly and never passed through directly.
 */
#define M5IO_HUB_GPIO_EDGE_FALLING 0
#define M5IO_HUB_GPIO_EDGE_RISING  1
#define M5IO_HUB_GPIO_EDGE_BOTH    2

/* FUNC=2 I2C subcommands: TOKEN only configures and resets; bus traffic goes over DATA CH=bus. */
enum m5io_hub_i2c_sub {
    M5IO_HUB_I2C_SUB_CONFIG = 1,
    M5IO_HUB_I2C_SUB_RESET  = 7,
};
/* I2C_CONFIG @clk setting: 0=100 kHz, 1=400 kHz (not a Hz value). */
#define M5IO_HUB_I2C_CLK_100KHZ 0
#define M5IO_HUB_I2C_CLK_400KHZ 1
/* Opcode in the first byte of the I2C DATA payload. */
#define M5IO_HUB_I2C_OP_WRITE 0xAAU
#define M5IO_HUB_I2C_OP_READ  0xABU
#define M5IO_HUB_I2C_OP_QUICK 0xACU
#define M5IO_HUB_I2C_ADDR_MIN 0x08U
#define M5IO_HUB_I2C_ADDR_MAX 0x77U

/* FUNC=3 external SPI subcommands. */
enum m5io_hub_spi_sub {
    M5IO_HUB_SPI_SUB_CONFIG       = 1,
    /* SUB 2/3/4 are reserved and unused: one CS group is one CH3 DATA
     * message with an inline header (Profile §6.2); the MCU replies
     * EOPNOTSUPP for these values. */
    M5IO_HUB_SPI_SUB_RESET        = 6,
    M5IO_HUB_SPI_SUB_FLUSH        = 8,
};
/* CH3 DATA message inline header: {u8 op, u8 nss, u16 len}, followed by MOSI[len]. */
#define M5IO_HUB_SPI_HDR_LEN        4U
#define M5IO_HUB_SPI_OP_XFER        0xB0U /* full duplex, uplink MISO[len] */
#define M5IO_HUB_SPI_OP_XFER_TXONLY 0xB1U /* transmit only, uplink {u8 status} */
/* Inline header @nss chip-select encoding. */
#define M5IO_HUB_SPI_NSS_PRIMARY   0U /* PB12 (SPI2 first chip select) */
#define M5IO_HUB_SPI_NSS_SECONDARY 1U /* PB5 (software NSS second chip select; STM32G070 has no SPI2_CS2 alternate function) */
/* SPI bus -> DATA channel: CH = 3 + bus (bus 0..3). */
#define M5IO_HUB_SPI_CHN(bus) ((u8)(3U + (u8)(bus)))

/* FUNC=4 UART subcommands. Note that the port (1/2) in the payload and the channel number are not the same numbering scheme. */
enum m5io_hub_uart_sub {
    M5IO_HUB_UART_SUB_CONFIG      = 1,
    M5IO_HUB_UART_SUB_IS_TX_EMPTY = 2,
    M5IO_HUB_UART_SUB_STOP_TX     = 3,
    M5IO_HUB_UART_SUB_START_TX    = 4,
    M5IO_HUB_UART_SUB_STOP_RX     = 5,
    M5IO_HUB_UART_SUB_RESET       = 6,
};
/* UART port -> DATA channel: port 1/2 -> CH7/CH8, port 3 (pin-swap test port) -> CH11. */
#define M5IO_HUB_UART_CHN(port) \
    ((u8)(((port) == 3U) ? M5IO_HUB_UART3_CHN : (6U + (u8)(port))))

/* FUNC=5 backlight PWM subcommands (fixed PA8/TIM1_CH1, no DATA channel, no readback). */
enum m5io_hub_pwm_sub {
    M5IO_HUB_PWM_SUB_CONFIG = 1, /* request {SUB, u16 freq_hz}, reply {status,u16 actual_hz} */
    M5IO_HUB_PWM_SUB_SET    = 2, /* request {SUB, u8 brightness}, reply {status} */
};

/* FUNC=6 IR subcommands: TOKEN handles carrier configuration and receive enable; waveforms go over DATA CH9. */
enum m5io_hub_ir_sub {
    M5IO_HUB_IR_SUB_CONFIG  = 1, /* request {SUB, u16 carrier_hz, u8 duty%}, reply 4 B */
    M5IO_HUB_IR_SUB_RECEIVE = 3, /* request {SUB, u8 enable} */
    M5IO_HUB_IR_SUB_RESET   = 5, /* request {SUB} */
};
#define M5IO_HUB_IR_CARRIER_MIN_HZ 20000U
#define M5IO_HUB_IR_CARRIER_MAX_HZ 60000U
#define M5IO_HUB_IR_DUTY_MIN       10U
#define M5IO_HUB_IR_DUTY_MAX       50U
#define M5IO_HUB_IR_DEFAULT_CARRIER_HZ 38000U
#define M5IO_HUB_IR_DEFAULT_DUTY       33U

/* FUNC=8 SYS subcommands; request payload is only SUB (LEN=1). */
enum m5io_hub_sys_sub {
    M5IO_HUB_SYS_SUB_VERSION    = 1, /* success reply LEN=16: {status,fw,feature,reserved,uid[12]} */
    M5IO_HUB_SYS_SUB_M5HUB_READY = 2, /* success reply LEN=1; sets the MCU ready flag */
    M5IO_HUB_SYS_SUB_MCU_RESET  = 3, /* success reply LEN=1 (resets after the reply is read) */
    M5IO_HUB_SYS_SUB_MCU_OTA    = 4, /* success reply LEN=1 (enters upgrade mode after the reply is read) */
};
/* Fixed length of a SYS_VERSION success reply (including the status byte). */
#define M5IO_HUB_SYS_VERSION_REPLY_LEN 16U
#define M5IO_HUB_SYS_VERSION_FW_OFFSET 1U
#define M5IO_HUB_SYS_VERSION_FEATURE_OFFSET 2U
#define M5IO_HUB_SYS_VERSION_UID_OFFSET 4U
#define M5IO_HUB_SYS_VERSION_UID_LEN 12U

/* FUNC=7 GPIO interrupt event: payload {u8 pin, u16 seq} (LEN=3), TID=0. */
#define M5IO_HUB_EVENT_PAYLOAD_LEN 3U
/* Host TOKEN reply to this event: FUNC=7, TID=0, LEN=1, payload={0}. */

/* DATA channel allocation (Profile CQ-05 §3.2). */
#define M5IO_HUB_CHN_MAX 11U
#define M5IO_HUB_I2C_CHN(bus)  ((u8)(bus))              /* bus 1..2 -> CH1/CH2 */
#define M5IO_HUB_UART1_CHN     7U
#define M5IO_HUB_UART2_CHN     8U
#define M5IO_HUB_IR_CHN        9U
#define M5IO_HUB_LOG_CHN       10U
#define M5IO_HUB_UART3_CHN     11U   /* pin-swap test port (CH11) */
/* Channel class: CH1~CH6 uplink replies reuse the downlink PID; CH7~CH11 are initiated data. */
#define M5IO_HUB_CHN_IS_RESPONSE(chn) ((chn) >= 1 && (chn) <= 6)
#define M5IO_HUB_CHN_IS_EVENT(chn)    ((chn) >= 7 && (chn) <= M5IO_HUB_CHN_MAX)

/* ---------------------------------------------------------------------
 * Callback types
 * ------------------------------------------------------------------- */

/* GPIO event callback: after core receives a FUNC=7 event, deduplicates it
 * by seq, and finds the registered entry by pin, it invokes this callback.
 * It runs in the core SPI receive context (threaded IRQ or workqueue, process
 * context); the callback must be short and must not block or wait, and must
 * not call m5io_hub_* APIs (which would wait for core packet reception). */
typedef void (*m5io_hub_gpio_irq_handler_t)(void *data, unsigned int pin);

/* DATA channel uplink message callback: called once when a message's final
 * frame (STA=2) arrives and reassembly completes; buf is valid only during
 * the callback; failed/timed-out messages are not delivered.
 * Runs in the core SPI receive context (process context); the callback must
 * be short and must not block or wait, and must not call m5io_hub_* APIs.
 * CH10 log registers no callback and goes directly to dev_dbg. */
typedef void (*m5io_hub_chn_data_handler_t)(void *data, const u8 *buf,
                        unsigned int len);

/* =====================================================================
 * Public API
 *
 * Calling convention: all m5io_hub_* APIs exported by this file may sleep
 * (mutex, GFP_KERNEL/kvmalloc, wait_for_completion) and must be called from
 * sleepable process context. Callbacks that may run in atomic context, such
 * as uart_ops.stop_tx/start_tx/tx_empty, must not call these APIs directly
 * and need to bounce through a workqueue in the subdriver.
 * Without MCU firmware or a working link, calls wait for the corresponding
 * timeout and return -ETIMEDOUT.
 * ===================================================================== */

/* ---------------------------------------------------------------------
 * FUNC=1 GPIO (no DATA channel)
 * ------------------------------------------------------------------- */

/**
 * m5io_hub_gpio_pinMode - set pin direction
 * @hub: hub handle
 * @pin: logical index 0..M5IO_HUB_NGPIO-1
 * @mode: M5IO_HUB_GPIO_DIR_OUTPUT / M5IO_HUB_GPIO_DIR_INPUT
 *
 * Request: FUNC=1 SUB=1 LEN=3 {SUB,pin,mode}; reply LEN=1 {status}.
 * Return: 0 on success; -EINVAL if index/mode out of range; other values are
 * protocol error codes.
 */
int m5io_hub_gpio_pinMode(struct m5io_hub *hub, u8 pin, u8 mode);

/**
 * m5io_hub_gpio_digitalWrite - output level
 * @hub: hub handle
 * @pin: 0..M5IO_HUB_NGPIO-1
 * @value: 0=low, non-zero=high
 *
 * Request: FUNC=1 SUB=2 LEN=3 {SUB,pin,value}; reply LEN=1 {status}.
 */
int m5io_hub_gpio_digitalWrite(struct m5io_hub *hub, u8 pin, u8 value);

/**
 * m5io_hub_gpio_digitalRead - read level
 * @hub: hub handle
 * @pin: 0..M5IO_HUB_NGPIO-1
 *
 * Request: FUNC=1 SUB=3 LEN=2 {SUB,pin}; reply LEN=2 {status,level}.
 * Return: 0/1 level; negative errno on failure.
 */
int m5io_hub_gpio_digitalRead(struct m5io_hub *hub, u8 pin);

/**
 * m5io_hub_gpio_attachInterrupt - enable edge interrupt and register event callback
 * @hub: hub handle
 * @pin: 0..M5IO_HUB_NGPIO-1
 * @type: M5IO_HUB_GPIO_EDGE_* (wire encoding, not Linux IRQ_TYPE_*)
 * @handler: event callback (FUNC=7 events dispatched by pin)
 * @data: private data for the callback
 *
 * Request: FUNC=1 SUB=4 LEN=3 {SUB,pin,type}; reply LEN=1 {status}.
 * The MCU reports events as FUNC=7 initiated TOKEN frames; core deduplicates
 * by seq and then invokes the callback; a duplicate seq still gets a TOKEN
 * reply (the MCU resends until acknowledged).
 */
int m5io_hub_gpio_attachInterrupt(struct m5io_hub *hub, u8 pin, u8 type,
                  m5io_hub_gpio_irq_handler_t handler,
                  void *data);

/**
 * m5io_hub_gpio_detachInterrupt - disable edge interrupt
 * @hub: hub handle
 * @pin: 0..M5IO_HUB_NGPIO-1
 *
 * Request: FUNC=1 SUB=5 LEN=2 {SUB,pin}; reply LEN=1 {status}.
 * Returns success for a pin that was never attached (idempotent).
 */
int m5io_hub_gpio_detachInterrupt(struct m5io_hub *hub, u8 pin);

/**
 * m5io_hub_gpio_funMode - pin mux switch (plain GPIO <-> native peripheral)
 * @hub: hub handle
 * @pin: 0..M5IO_HUB_NGPIO-1
 * @mode: M5IO_HUB_GPIO_FUN_NATIVE / M5IO_HUB_GPIO_FUN_GPIO
 * @mode_info: optional output: effective mode returned by the MCU
 *
 * Request: FUNC=1 SUB=6 LEN=4 {SUB,pin,mode,0}; reply LEN=3 {status,mode_info,reserved}.
 * The success result is cached by core: on session rebuild (READY=0) it
 * replays the most recent successful funMode before subdriver resync, so
 * after an MCU reset the pin ownership matches the host record.
 */
int m5io_hub_gpio_funMode(struct m5io_hub *hub, u8 pin, u8 mode,
              u8 *mode_info);

/**
 * m5io_hub_gpio_fun_mode_get - query the most recent successful funMode ownership
 * @hub: hub handle
 * @pin: 0..M5IO_HUB_NGPIO-1
 * @mode: output: M5IO_HUB_GPIO_FUN_NATIVE / M5IO_HUB_GPIO_FUN_GPIO
 *
 * Used by the gpio subdriver resync to decide whether the pin already
 * belongs to a native peripheral (if so, skip GPIO state replay). A pin that
 * was never successfully set via funMode returns -ENOENT.
 * Return: 0 on success; -ENOENT if never set; -EINVAL on invalid argument.
 */
int m5io_hub_gpio_fun_mode_get(struct m5io_hub *hub, u8 pin, u8 *mode);

/* ---------------------------------------------------------------------
 * FUNC=2 I2C (DATA CH=bus)
 * ------------------------------------------------------------------- */

/**
 * m5io_hub_i2c_config - configure one I2C controller (writes timing registers only, no bus activity)
 * @hub: hub handle
 * @bus: bus number 1 or 2 (maps to DATA CH1/CH2)
 * @clk: M5IO_HUB_I2C_CLK_100KHZ / _400KHZ
 *
 * Request: FUNC=2 SUB=1 LEN=3 {SUB,bus,clk}; reply LEN=1 {status}.
 */
int m5io_hub_i2c_config(struct m5io_hub *hub, u8 bus, u8 clk);

/**
 * m5io_hub_i2c_reset - reset one I2C controller and recover the bus
 * @hub: hub handle
 * @bus: bus number 1 or 2
 *
 * Request: FUNC=2 SUB=7 LEN=2 {SUB,bus}; reply LEN=1 {status}.
 * On success the host discards the channel's in-flight windows and frame
 * sequence state; the "configured" state is preserved.
 */
int m5io_hub_i2c_reset(struct m5io_hub *hub, u8 bus);

/**
 * m5io_hub_i2c_transfer - perform one I2C message transfer (DATA CH=bus)
 * @hub: hub handle
 * @bus: bus number 1 or 2
 * @msgs: Linux I2C message array (1 or 2 entries; 2 entries must be a
 *        write+read to the same address)
 * @num: number of messages 1..2
 *
 * DATA payload (Profile CQ-05 §5.2):
 *   write:          {0xAA, addr, u16 wrlen, data}          total 4+wrlen
 *   read:           {0xAB, addr, u16 wrlen=0, u16 rdlen}   total 6
 *   write then read:{0xAB, addr, u16 wrlen, u16 rdlen, wdata}
 *   read reply:     {0xAB, addr, u16 rdlen, data}          total 4+rdlen
 *   Quick:          {0xAC, addr, rw}; reply {0xAC, addr, acked}
 * Write/read each <=65535 B; writes carry no return data (final-frame
 * completion acknowledgement means success).
 * Return: num on success; -ENXIO on Quick NAK; negative errno on failure.
 */
int m5io_hub_i2c_transfer(struct m5io_hub *hub, u8 bus, struct i2c_msg *msgs,
              int num);

/**
 * m5io_hub_i2c_quick - SMBus Quick Command (address-only transaction)
 * @hub: hub handle
 * @bus: bus number 1 or 2
 * @addr: 7 bit slave address 0x08..0x77
 * @read: false=Quick Write, true=Quick Read
 *
 * DATA CH=bus, payload {0xAC,addr,rw}; reply {0xAC,addr,acked}.
 * Return: 0 on ACK; -ENXIO on NAK; negative errno on failure.
 */
int m5io_hub_i2c_quick(struct m5io_hub *hub, u8 bus, u8 addr, bool read);

/** m5io_hub_i2c_quick_write - SMBus Quick Write (default i2cdetect probe) */
int m5io_hub_i2c_quick_write(struct m5io_hub *hub, u8 bus, u8 addr);

/** m5io_hub_i2c_quick_read - SMBus Quick Read */
int m5io_hub_i2c_quick_read(struct m5io_hub *hub, u8 bus, u8 addr);

/* ---------------------------------------------------------------------
 * FUNC=3 external SPI (DATA CH=3+bus)
 * ------------------------------------------------------------------- */

/**
 * m5io_hub_spi_config - configure an external SPI bus
 * @hub: hub handle
 * @bus: bus number 0..3 (CH=3+bus). This hardware only exposes bus0; bus 1..3
 *       are still sent normally, and the MCU replies status=3 (EINVAL) for
 *       that bus -> -EINVAL, not -EOPNOTSUPP. Locally only bus>3 is rejected
 *       (also -EINVAL).
 * @mode: SPI_CPOL|SPI_CPHA combination 0..3
 * @datasize: 8 or 16
 * @clk_khz: SCLK frequency in kHz (250..20000)
 *
 * Request: FUNC=3 SUB=1 LEN=6 {SUB,bus,mode,datasize,u16 clk_khz}; reply LEN=1.
 */
int m5io_hub_spi_config(struct m5io_hub *hub, u8 bus, u8 mode, u8 datasize,
            u16 clk_khz);

/**
 * m5io_hub_spi_reset - discard configuration and windows, return to unconfigured state
 * @hub: hub handle
 * @bus: bus number 0..3
 *
 * Request: FUNC=3 SUB=6 LEN=2 {SUB,bus}; reply LEN=1.
 */
int m5io_hub_spi_reset(struct m5io_hub *hub, u8 bus);

/**
 * m5io_hub_spi_flush - discard an incomplete MCU-side exchange and release the external CS
 * @hub: hub handle
 * @bus: bus number 0..3
 *
 * Request: FUNC=3 SUB=8 LEN=2 {SUB,bus}; reply LEN=4 {status,r0,r1,r2}.
 */
int m5io_hub_spi_flush(struct m5io_hub *hub, u8 bus);

/**
 * m5io_hub_spi_flush_resid - like m5io_hub_spi_flush, additionally returning residual counts
 * @hub: hub handle
 * @bus: bus number 0..3
 * @resid: optional output: 3-byte residual counts (for diagnostics)
 */
int m5io_hub_spi_flush_resid(struct m5io_hub *hub, u8 bus, u8 resid[3]);

/**
 * m5io_hub_spi_transfer - execute one Linux SPI message (grouped by CS, one exchange per group)
 * @hub: hub handle
 * @bus: bus number 0..3
 * @nss: chip-select encoding used by this controller (0=PB12, 1=PB5)
 * @msg: message to execute; segments within a group must share speed_hz/bits_per_word
 *
 * Each group executes (CONFIG is sent only when configuration or cache differs)
 * CONFIG -> one CH3 DATA message {u8 op, u8 nss, u16 len, MOSI[len]}; the MCU
 * drives and releases CS itself and returns MISO on the uplink (TX-only
 * groups return {status}). Failures are cleaned up with FLUSH.
 * Validation (failure means no bus activity is generated):
 *   - -EINVAL: bus number >=4, nss out of range, segment len 0 or >512,
 *     speed_hz outside 250 kHz..20 MHz, bits_per_word not 8/16, odd segment
 *     length in 16 bit mode, device-level mode with bits other than CPOL/CPHA,
 *     chip_select >=2 (only nss 0/1 is supported);
 *   - -EOPNOTSUPP: cs_off, delay, or word_delay non-zero, tx_nbits>1,
 *     rx_nbits>1, segments in a group with mismatched speed_hz/bits_per_word;
 *     device-level cs_gpio (SoC GPIO chip select), cs_setup/cs_hold/
 *     cs_inactive/word_delay non-zero are also rejected at setup;
 *   - -EMSGSIZE: total bytes of one CS group >512.
 * In 16 bit mode the host splits/joins each data word in big-endian order.
 * Return: 0 on success; negative errno (also written to msg->status).
 */
int m5io_hub_spi_transfer(struct m5io_hub *hub, u8 bus, u8 nss,
              struct spi_message *msg);

/* ---------------------------------------------------------------------
 * FUNC=4 UART (port 1/2 -> DATA CH7/CH8; port 3 -> CH11)
 * ------------------------------------------------------------------- */

/**
 * m5io_hub_uart_config - open and configure one UART
 * @hub: hub handle
 * @port: port number 1=USART1(CH7), 2=USART2(CH8), 3=pin-swap test port(CH11, hubdev only)
 * @baud: baud rate 1200..1000000 Hz
 * @dbit: data bits 7/8
 * @parity: 0=none, 1=even, 2=odd
 * @sbit: stop bits 1/2
 *
 * Request: FUNC=4 SUB=1 LEN=9 {SUB,port,u32 baud,dbit,parity,sbit};
 * success reply LEN=9 (echoes the actual configuration; the host only checks
 * the length).
 * BUSY (status=4) is retried by the caller (suggest 6 attempts, 20 ms apart).
 */
int m5io_hub_uart_config(struct m5io_hub *hub, u8 port, u32 baud, u8 dbit,
             u8 parity, u8 sbit);

/**
 * m5io_hub_uart_reset - close one UART (DISABLE)
 * @hub: hub handle
 * @port: port number 1, 2, or 3 (3 = pin-swap test port, hubdev only)
 *
 * Request: FUNC=4 SUB=6 LEN=2 {SUB,port}; reply LEN=1.
 */
int m5io_hub_uart_reset(struct m5io_hub *hub, u8 port);

/**
 * m5io_hub_uart_send_data - send serial bytes (port 1/2 -> CH7/CH8; port 3 -> CH11)
 * @hub: hub handle
 * @port: port number 1, 2, or 3 (3 = pin-swap test port, hubdev only)
 * @data: raw bytes
 * @len: byte count (core fragments at 255 B/frame)
 *
 * DATA downlink: raw serial bytes with no prefix; the MCU sends the final
 * frame's completion acknowledgement only after the last stop bit has gone
 * out (at low baud rates this may take tens of seconds: 1200 baud 8N1 takes
 * about 34 s on the wire for 4 KiB).
 * Return: 0 on success; negative errno on failure.
 */
int m5io_hub_uart_send_data(struct m5io_hub *hub, u8 port, const u8 *data,
                unsigned int len);

/**
 * m5io_hub_uart_register_rx - register a serial receive callback
 * @hub: hub handle
 * @port: port number 1, 2, or 3 (3 = pin-swap test port, hubdev only)
 * @handler: called when an uplink message (usually one frame) arrives
 * @data: private pointer
 *
 * DATA uplink: port 1/2 -> CH7/CH8, port 3 -> CH11; the window number is
 * allocated by the MCU in rotation.
 */
int m5io_hub_uart_register_rx(struct m5io_hub *hub, u8 port,
                  m5io_hub_chn_data_handler_t handler,
                  void *data);

/**
 * m5io_hub_uart_unregister_rx - unregister the serial receive callback (clears the slot only)
 *
 * Only clears the callback slot under chn_lock; it does not wait for a
 * callback that has already fetched the function pointer and is running
 * outside the lock. The caller must guarantee the lifetime of the data used
 * by the callback (the hub structure itself is only freed at module unload).
 */
void m5io_hub_uart_unregister_rx(struct m5io_hub *hub, u8 port);

/**
 * m5io_hub_uart_tx_empty - query whether the transmit queue is empty
 * @hub: hub handle
 * @port: port number 1, 2, or 3 (3 = pin-swap test port, hubdev only)
 *
 * Request: FUNC=4 SUB=2 LEN=2 {SUB,port}; reply LEN=2 {status,empty}.
 * Return: 1 if empty, 0 if not; negative errno on failure.
 */
int m5io_hub_uart_tx_empty(struct m5io_hub *hub, u8 port);

/** m5io_hub_uart_stop_tx - stop transmitting and drop unsent bytes on the MCU side (configuration preserved) */
int m5io_hub_uart_stop_tx(struct m5io_hub *hub, u8 port);

/** m5io_hub_uart_start_tx - resume accepting downlink DATA (configuration preserved) */
int m5io_hub_uart_start_tx(struct m5io_hub *hub, u8 port);

/** m5io_hub_uart_stop_rx - stop reporting RX DATA for this port (configuration preserved; restored by re-running CONFIG) */
int m5io_hub_uart_stop_rx(struct m5io_hub *hub, u8 port);

/* ---------------------------------------------------------------------
 * FUNC=5 backlight PWM (no DATA channel)
 * ------------------------------------------------------------------- */

/**
 * m5io_hub_backlight_config - configure backlight PWM frequency
 * @hub: hub handle
 * @freq_hz: frequency 1..65535 Hz
 * @actual_hz: optional output: actual frequency after hardware rounding
 *
 * Request: FUNC=5 SUB=1 LEN=3 {SUB,u16 freq_hz}; reply LEN=3 {status,u16 actual_hz}.
 */
int m5io_hub_backlight_config(struct m5io_hub *hub, u16 freq_hz,
                  u16 *actual_hz);

/**
 * m5io_hub_backlight_set - set brightness
 * @hub: hub handle
 * @brightness: 0=off, 255=brightest
 *
 * Request: FUNC=5 SUB=2 LEN=2 {SUB,brightness}; reply LEN=1 {status}.
 */
int m5io_hub_backlight_set(struct m5io_hub *hub, u8 brightness);

/* ---------------------------------------------------------------------
 * FUNC=6 IR (DATA CH=9)
 * ------------------------------------------------------------------- */

/**
 * m5io_hub_ir_config - configure the IR carrier
 * @hub: hub handle
 * @carrier_hz: carrier frequency 20000..60000 Hz (default 38000)
 * @duty_percent: duty cycle 10..50 (33 recommended)
 * @actual_hz: optional output: effective carrier
 * @actual_duty: optional output: effective duty cycle
 *
 * Request: FUNC=6 SUB=1 LEN=4 {SUB,u16 carrier_hz,u8 duty}; reply LEN=4.
 */
int m5io_hub_ir_config(struct m5io_hub *hub, u16 carrier_hz, u8 duty_percent,
               u16 *actual_hz, u8 *actual_duty);

/**
 * m5io_hub_ir_receive - enable/disable IR receive reporting
 * @hub: hub handle
 * @enable: true=on, false=off
 *
 * Request: FUNC=6 SUB=3 LEN=2 {SUB,enable}; reply LEN=1.
 */
int m5io_hub_ir_receive(struct m5io_hub *hub, bool enable);

/**
 * m5io_hub_ir_reset - disable IR (RESET)
 * @hub: hub handle
 *
 * Request: FUNC=6 SUB=5 LEN=1 {SUB}; reply LEN=1.
 */
int m5io_hub_ir_reset(struct m5io_hub *hub);

/**
 * m5io_hub_ir_send_data - send one raw pulse sequence
 * @hub: hub handle
 * @data: u16 LE duration sequence (us, alternating MARK/SPACE; entry 0 must be MARK)
 * @len: byte count (even; core fragments at 255 B/frame and concatenates multiple frames into one message)
 *
 * DATA downlink CH9: the MCU sends the completion acknowledgement only after
 * transmission finishes (deferred ACK).
 * Return: 0 on success; negative errno on failure.
 */
int m5io_hub_ir_send_data(struct m5io_hub *hub, const u8 *data,
              unsigned int len);

/**
 * m5io_hub_ir_register_rx - register the IR receive callback
 * @hub: hub handle
 * @handler: called when an uplink message (raw u16 LE pulse sequence) arrives
 * @data: private pointer
 */
int m5io_hub_ir_register_rx(struct m5io_hub *hub,
                m5io_hub_chn_data_handler_t handler, void *data);

/**
 * m5io_hub_ir_unregister_rx - unregister the IR receive callback (clears the slot only)
 *
 * Same as m5io_hub_uart_unregister_rx: does not wait for a callback already
 * running outside the lock.
 */
void m5io_hub_ir_unregister_rx(struct m5io_hub *hub);

/* ---------------------------------------------------------------------
 * FUNC=8 SYS system commands (no DATA channel)
 * ------------------------------------------------------------------- */

/** Parsed SYS_VERSION success reply (Profile CQ-05 §11.2). */
struct m5io_hub_sys_info {
    /* APP firmware version reported by the MCU (FUNC8_SYS_FIRMWARE_VERSION in
     * Core/User/FUNC8_SYS/func8_sys.h). Diagnostic only; not used in protocol
     * negotiation. */
    u8 firmware_version;
    u8 feature_bitmap;   /* capability bits (currently 0x01) */
    u8 reserved;
    u8 uid[M5IO_HUB_SYS_VERSION_UID_LEN]; /* STM32 96 bit UID, low address first */
};

/**
 * m5io_hub_sys_version - query the MCU application version and UID
 * @hub: hub handle
 * @info: optional output (parsed when non-NULL)
 *
 * Request: FUNC=8 SUB=1 LEN=1 {1}; success reply LEN=16.
 * Read-only with no side effects; may be sent at any time (including while
 * peripheral commands are in flight).
 * Used by probe to confirm the MCU application is online, and after reset to
 * poll for application readiness.
 */
int m5io_hub_sys_version(struct m5io_hub *hub,
             struct m5io_hub_sys_info *info);

/**
 * m5io_hub_sys_ready - set the MCU ready flag (SYS_M5HUB_READY)
 * @hub: hub handle
 *
 * Request: FUNC=8 SUB=2 LEN=1 {2}; reply LEN=1. May be sent repeatedly (idempotent).
 * The host should call it after re-applying all peripheral configuration; on
 * success the next guide frames carry READY=1.
 */
int m5io_hub_sys_ready(struct m5io_hub *hub);

/**
 * m5io_hub_sys_reset - software-reset the MCU and rebuild the session (synchronous)
 * @hub: hub handle
 *
 * Request: FUNC=8 SUB=3 LEN=1 {3}; the MCU resets after the host reads the reply.
 * This function then: abandons in-flight windows/requests -> polls
 * SYS_VERSION until the application is back online -> re-applies subdriver
 * configuration through the registered resync callbacks -> SYS_M5HUB_READY.
 * Return: 0 if the session recovered; -ETIMEDOUT if the MCU did not reply
 * within budget; other errors.
 */
int m5io_hub_sys_reset(struct m5io_hub *hub);

/**
 * m5io_hub_sys_ota - request MCU reset into firmware upgrade mode
 * @hub: hub handle
 *
 * Request: FUNC=8 SUB=4 LEN=1 {4}; reply LEN=1.
 * status=0: the MCU resets after the reply is read and stays in upgrade mode; returns 0;
 * status=2: unsupported (no bootloader flashed) -> -EOPNOTSUPP;
 * status=4: entry conditions not met (busy) -> -EBUSY, caller may retry later;
 * status=7: execution failed -> -EIO.
 */
int m5io_hub_sys_ota(struct m5io_hub *hub);

/* ---------------------------------------------------------------------
 * Session rebuild (READY=0) and subdriver attachment
 *
 * Background: after the MCU powers up, resets, or the link is re-established,
 * guide frames carry READY=0, so previous peripheral configuration cannot be
 * assumed still valid. If core had previously been ready and then receives
 * READY=0, it automatically triggers one session rebuild:
 *
 *   1. Abandon in-flight TOKEN / DATA windows (waiters immediately get -ECONNRESET);
 *   2. Poll SYS_VERSION to confirm the MCU application is back online (2 s budget, retryable);
 *   3. Call the registered subdrivers' resync callbacks in order to re-apply their configuration;
 *   4. SYS_M5HUB_READY sets the ready flag to 1.
 *
 * Subdriver attachment:
 *   - At probe, call m5io_hub_register_resync() first, then do the initial
 *     configuration; after initial configuration succeeds, report via
 *     m5io_hub_session_confirm(); core waits in the "probe session" for all
 *     registered subdrivers to confirm before sending SYS_M5HUB_READY (with a
 *     fallback timeout);
 *   - The resync callback re-applies this driver's cached configuration (it
 *     may sleep but must not call this driver's remove path; core will not
 *     start another rebuild concurrently while it runs);
 *   - Call m5io_hub_unregister_resync() on remove.
 * ------------------------------------------------------------------- */

/** Session rebuild callback table. resync runs in process context (core workqueue) and may sleep. */
struct m5io_hub_resync_ops {
    /**
     * @resync: re-apply this subdriver's peripheral configuration.
     * @dev: subdevice pointer passed at registration.
     * Return: 0 on success; a negative value is logged and other subdrivers continue.
     */
    int (*resync)(struct device *dev);
};

/**
 * m5io_hub_register_resync - register a session rebuild callback
 * @hub: hub handle
 * @dev: subdriver device pointer (callback argument)
 * @ops: callback table; core only keeps the pointer, caller must guarantee lifetime
 *
 * Return: 0 on success; -EINVAL invalid argument; -ENOMEM.
 */
int m5io_hub_register_resync(struct m5io_hub *hub, struct device *dev,
                 const struct m5io_hub_resync_ops *ops);

/**
 * m5io_hub_unregister_resync - unregister a session rebuild callback
 * @hub: hub handle
 * @dev: subdevice pointer passed at registration
 *
 * Waits for an executing resync callback to finish (must not be called from
 * within the callback).
 */
void m5io_hub_unregister_resync(struct m5io_hub *hub, struct device *dev);

/**
 * m5io_hub_session_confirm - subdriver reports "initial configuration complete"
 * @hub: hub handle
 * @dev: subdevice pointer passed at registration
 *
 * Only used during probe initialization; core uses it to decide when to send
 * SYS_M5HUB_READY.
 * Return: 0 on success; -EINVAL if not registered.
 */
int m5io_hub_session_confirm(struct m5io_hub *hub, struct device *dev);

/**
 * m5io_hub_session_is_ready - query whether the current session is ready (READY=1)
 * @hub: hub handle
 */
bool m5io_hub_session_is_ready(struct m5io_hub *hub);

/**
 * m5io_hub_session_resync - manually trigger one session rebuild (synchronous)
 * @hub: hub handle
 *
 * READY=0 detection, sys_reset, and subdriver debugging all go through here;
 * serialized internally, safe for concurrent calls.
 * Return: 0 if the session recovered; negative errno.
 */
int m5io_hub_session_resync(struct m5io_hub *hub);

#endif /* __LINUX_M5IO_HUB_API_H */
