/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
#ifndef _UAPI_M5IO_HUB_H
#define _UAPI_M5IO_HUB_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* CardputerQ STM32 IAP image: APP, CRC word, and persistent user pages. */
#define M5IO_HUB_OTA_START_ADDRESS 0x08002800U
#define M5IO_HUB_OTA_END_ADDRESS   0x08020000U
#define M5IO_HUB_OTA_PAGE_SIZE     0x0800U
#define M5IO_HUB_OTA_IMAGE_SIZE \
    (M5IO_HUB_OTA_END_ADDRESS - M5IO_HUB_OTA_START_ADDRESS)
#define M5IO_HUB_OTA_PAGE_COUNT \
    (M5IO_HUB_OTA_IMAGE_SIZE / M5IO_HUB_OTA_PAGE_SIZE)

/* APP maintenance never erases the persistent 8 KiB user region. */
#define M5IO_HUB_OTA_APP_SIZE (0x0801E000U - M5IO_HUB_OTA_START_ADDRESS)
#define M5IO_HUB_OTA_APP_PAGES (M5IO_HUB_OTA_APP_SIZE / M5IO_HUB_OTA_PAGE_SIZE)

/*
 * Recovery mode flag: do not send SYS_MCU_OTA to the MCU; instead wait up to
 * 60 seconds for external means (button/power-on sequence) to reset the MCU
 * into the bootloader. Normal upgrades keep this 0.
 */
#define M5IO_HUB_OTA_WAIT_FOR_IAP 0x01U

#define M5IO_HUB_IOC_MAGIC 'M'

/*
 * image_ptr points to a complete M5IO-HUB/STM32 IAP image in the calling
 * process.  The ioctl is synchronous.
 *
 * reserved == 0: first send SYS_MCU_OTA (FUNC=8 SUB=4, protocol-level TOKEN);
 * the MCU resets after the reply is read and stays in upgrade mode; the driver
 * then sends the image directly using the IAP protocol.
 *   - MCU returns status=2 (no bootloader/unsupported) -> ioctl returns -EOPNOTSUPP
 *   - MCU returns status=4 (upgrade entry conditions not met/busy) -> ioctl
 *     returns -EBUSY, retryable
 *   - other failures -> -EIO; timeout -> -ETIMEDOUT
 * reserved & M5IO_HUB_OTA_WAIT_FOR_IAP: skip SYS_MCU_OTA and wait for an
 * external reset.
 *
 * On return, completed_pages and response_* reflect the last page / last IAP
 * command reply.
 * When the upgrade ends (whether success or failure) the driver automatically
 * rebuilds the M5IO-HUB session.
 */
struct m5io_hub_ota_request {
    __u64 image_ptr;
    __u32 image_len;
    __u32 timeout_ms;
    __u32 completed_pages;
    __u32 response_status;
    __u32 response_address;
    __u16 response_length;
    __u8 response_command;
    /* 0 = use SYS_MCU_OTA; M5IO_HUB_OTA_WAIT_FOR_IAP = wait for external reset. */
    __u8 reserved;
};

#define M5IO_HUB_IOCTL_OTA \
    _IOWR(M5IO_HUB_IOC_MAGIC, 0x01, struct m5io_hub_ota_request)

/* =====================================================================
 * /dev/m5io-hubdev: generic user-space entry point (OTA + GPIO fun mode + UART3)
 * One misc device carries all ioctls; only one opener is allowed at a time
 * (others get -EBUSY). See docs/M5IO-HUBDEV.md.
 * ===================================================================== */

/* ABI version and capability bits for user space to probe supported features */
#define M5IO_HUBDEV_ABI_VERSION 1U
#define M5IO_HUBDEV_CAP_OTA           (1U << 0)
#define M5IO_HUBDEV_CAP_GPIO_FUN_MODE (1U << 1)
#define M5IO_HUBDEV_CAP_UART3         (1U << 2)

/* UART3 SEND/RECV per-call buf_len limit; RECV blocking timeout_ms limit. */
#define M5IO_HUBDEV_UART3_IO_MAX             4096U
#define M5IO_HUBDEV_UART3_RECV_TIMEOUT_MAX_MS 60000U

/* 0x00: probe ABI version and capabilities */
struct m5io_hubdev_info {
    __u32 abi_version;   /* output: M5IO_HUBDEV_ABI_VERSION */
    __u32 capabilities;  /* output: bitwise OR of M5IO_HUBDEV_CAP_* */
    __u32 reserved[2];   /* 0 on input and output */
};
#define M5IO_HUB_IOCTL_HUBDEV_INFO \
    _IOWR(M5IO_HUB_IOC_MAGIC, 0x00, struct m5io_hubdev_info)

/* 0x02: GPIO pin mux switch (TOKEN only, no DATA channel needed) */
struct m5io_hub_gpio_fun_mode {
    __u32 pin;        /* input: 0..M5IO_HUB_NGPIO-1 (= gpiochip offset) */
    __u32 mode;       /* input: 0=native peripheral (M5IO_HUB_GPIO_FUN_NATIVE), 1=plain GPIO */
    __u32 mode_info;  /* output: effective mode returned by the MCU */
    __u32 reserved;   /* 0 on input */
};
#define M5IO_HUB_IOCTL_GPIO_FUN_MODE \
    _IOWR(M5IO_HUB_IOC_MAGIC, 0x02, struct m5io_hub_gpio_fun_mode)

/* 0x03: UART3 open and configure (FUNC=4 SUB=1, port=3) */
struct m5io_hubdev_uart3_config {
    __u32 baud;        /* 1200..1000000 */
    __u8  dbit;        /* 7 or 8 */
    __u8  parity;      /* 0=none, 1=even, 2=odd */
    __u8  sbit;        /* 1 or 2 */
    __u8  reserved0;
    __u32 reserved[3]; /* 0 on input */
};
#define M5IO_HUB_IOCTL_UART3_CONFIG \
    _IOWR(M5IO_HUB_IOC_MAGIC, 0x03, struct m5io_hubdev_uart3_config)

/* 0x04/0x05: UART3 send (DATA CH11 downlink) / receive (driver RX buffer) */
struct m5io_hubdev_uart3_io {
    __u64 buf_ptr;     /* user-space buffer address */
    __u32 buf_len;     /* input: byte count; SEND max 4096, RECV max 4096 */
    __u32 transferred; /* output: bytes actually completed */
    __u32 timeout_ms;  /* input: RECV only; 0=non-blocking */
    __u32 reserved;    /* 0 on input */
};
#define M5IO_HUB_IOCTL_UART3_SEND \
    _IOWR(M5IO_HUB_IOC_MAGIC, 0x04, struct m5io_hubdev_uart3_io)
#define M5IO_HUB_IOCTL_UART3_RECV \
    _IOWR(M5IO_HUB_IOC_MAGIC, 0x05, struct m5io_hubdev_uart3_io)

/* 0x06: UART3 status */
struct m5io_hubdev_uart3_status {
    __u32 configured;   /* output: driver considers it configured */
    __u32 tx_empty;     /* output: whether the MCU transmit queue is empty (1/0; 0 on query failure, and the ioctl returns an error) */
    __u32 rx_pending;   /* output: bytes pending in the driver RX buffer */
    __u32 rx_overflow;  /* output: cumulative bytes dropped due to RX buffer overflow */
};
#define M5IO_HUB_IOCTL_UART3_STATUS \
    _IOWR(M5IO_HUB_IOC_MAGIC, 0x06, struct m5io_hubdev_uart3_status)

/* 0x07..0x0a: UART3 flow control/reset (no payload) */
#define M5IO_HUB_IOCTL_UART3_STOP_TX  _IO(M5IO_HUB_IOC_MAGIC, 0x07)
#define M5IO_HUB_IOCTL_UART3_START_TX _IO(M5IO_HUB_IOC_MAGIC, 0x08)
#define M5IO_HUB_IOCTL_UART3_STOP_RX  _IO(M5IO_HUB_IOC_MAGIC, 0x09)
#define M5IO_HUB_IOCTL_UART3_RESET    _IO(M5IO_HUB_IOC_MAGIC, 0x0a)

#endif /* _UAPI_M5IO_HUB_H */
