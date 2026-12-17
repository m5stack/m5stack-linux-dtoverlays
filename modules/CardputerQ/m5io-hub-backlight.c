/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * M5IO-HUB LCD backlight driver
 *
 * Per Profile CQ-05 chapter 8: every brightness change issues two TOKENs:
 *   1. FUNC=5 SUB=1 PWM_CONFIG{freq_hz}, whose reply carries the actual
 *      frequency after hardware rounding;
 *   2. FUNC=5 SUB=2 PWM_SET{brightness}.
 * The protocol has no read-back command, so the Linux backlight class is the
 * authoritative cache; the driver caches the frequency and brightness of the
 * last successfully issued commands for idempotence checks, and the resync
 * callback reissues both commands after an MCU restart (boot frame READY=0).
 */

#include <linux/backlight.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/types.h>

#include "m5io-hub.h"

#define M5IO_HUB_BACKLIGHT_MAX_BRIGHTNESS   255U
/* MCU power-on default is 30 kHz; use it as the Linux-side cached frequency
 * when DT gives none. */
#define M5IO_HUB_BACKLIGHT_DEFAULT_FREQ_HZ  30000U
#define M5IO_HUB_BACKLIGHT_MIN_FREQ_HZ      1U
#define M5IO_HUB_BACKLIGHT_MAX_FREQ_HZ      65535U

struct m5io_hub_backlight {
  struct m5io_hub *hub;
  struct backlight_device *bl;
  /* Serializes apply (the CONFIG + SET commands) with session-rebuild replay. */
  struct mutex lock;
  u32 frequency_hz;
  u8 applied_brightness;
  bool applied;
};

/* Caller must hold backlight->lock. */
static int m5io_hub_backlight_program(struct m5io_hub_backlight *backlight,
                                      u8 brightness)
{
  u16 actual_hz = 0;
  int ret;

  ret = m5io_hub_backlight_config(backlight->hub,
                                  (u16)backlight->frequency_hz, &actual_hz);
  if (ret)
    return ret;
  /* Hardware rounds the frequency; feed the actual value back as the input to
   * the next CONFIG to avoid oscillation. */
  if (actual_hz && actual_hz != backlight->frequency_hz)
    backlight->frequency_hz = actual_hz;

  ret = m5io_hub_backlight_set(backlight->hub, brightness);
  if (ret)
    return ret;

  WRITE_ONCE(backlight->applied_brightness, brightness);
  WRITE_ONCE(backlight->applied, true);
  return 0;
}

static int m5io_hub_backlight_apply(struct m5io_hub_backlight *backlight,
                                    u8 brightness)
{
  int ret;

  mutex_lock(&backlight->lock);
  ret = m5io_hub_backlight_program(backlight, brightness);
  mutex_unlock(&backlight->lock);
  return ret;
}

/* Session rebuild: after an MCU restart PWM frequency and brightness return to
 * power-on defaults; replay from cache. */
static int m5io_hub_backlight_resync(struct device *dev)
{
  struct m5io_hub_backlight *backlight = dev_get_drvdata(dev);
  int ret;

  if (!backlight)
    return 0;
  mutex_lock(&backlight->lock);
  ret = READ_ONCE(backlight->applied) ?
            m5io_hub_backlight_program(
                backlight, READ_ONCE(backlight->applied_brightness)) :
            0;
  mutex_unlock(&backlight->lock);
  if (ret)
    dev_warn(dev, "resync failed to restore backlight state: %d\n", ret);
  return ret;
}

static const struct m5io_hub_resync_ops m5io_hub_backlight_resync_ops = {
    .resync = m5io_hub_backlight_resync,
};

/*
 * The backlight core calls update_status under the bd->update_lock mutex
 * (see the update_lock comment in backlight.h), so the sleepable core API can
 * be used here; PWM_CONFIG + PWM_SET are two TOKENs plus wait for completion.
 */
static int m5io_hub_backlight_update_status(struct backlight_device *bl)
{
  struct m5io_hub_backlight *backlight = bl_get_data(bl);

  might_sleep();
  u8 brightness = backlight_get_brightness(bl);
  int ret;

  /* The backlight core already serializes with update_lock; skip redundant
   * reissues here. */
  mutex_lock(&backlight->lock);
  if (READ_ONCE(backlight->applied) &&
      brightness == READ_ONCE(backlight->applied_brightness)) {
    mutex_unlock(&backlight->lock);
    return 0;
  }

  ret = m5io_hub_backlight_program(backlight, brightness);
  mutex_unlock(&backlight->lock);
  return ret;
}

static int m5io_hub_backlight_get_brightness(struct backlight_device *bl)
{
  struct m5io_hub_backlight *backlight = bl_get_data(bl);

  /* FUNC=5 has no read command: return the last successfully issued value. */
  return READ_ONCE(backlight->applied_brightness);
}

static const struct backlight_ops m5io_hub_backlight_ops = {
    .options = BL_CORE_SUSPENDRESUME,
    .update_status = m5io_hub_backlight_update_status,
    .get_brightness = m5io_hub_backlight_get_brightness,
};

static int m5io_hub_backlight_probe(struct platform_device *pdev)
{
  struct device *dev = &pdev->dev;
  struct m5io_hub_backlight *backlight;
  struct backlight_properties properties = {};
  struct m5io_hub *hub;
  u32 default_brightness = M5IO_HUB_BACKLIGHT_MAX_BRIGHTNESS;
  u32 frequency_hz = M5IO_HUB_BACKLIGHT_DEFAULT_FREQ_HZ;
  bool configure_frequency = false;
  int ret;

  hub = dev_get_drvdata(dev->parent);
  if (!hub)
    return -EPROBE_DEFER;

  backlight = devm_kzalloc(dev, sizeof(*backlight), GFP_KERNEL);
  if (!backlight)
    return -ENOMEM;
  backlight->hub = hub;
  mutex_init(&backlight->lock);
  backlight->frequency_hz = frequency_hz;
  platform_set_drvdata(pdev, backlight);

  ret = device_property_read_u32(dev, "default-brightness-level",
                                 &default_brightness);
  if (ret && ret != -EINVAL && ret != -ENODATA)
    return dev_err_probe(dev, ret, "failed to read default brightness\n");
  if (default_brightness > M5IO_HUB_BACKLIGHT_MAX_BRIGHTNESS)
    return dev_err_probe(dev, -EINVAL,
                         "default brightness %u exceeds %u\n",
                         default_brightness,
                         M5IO_HUB_BACKLIGHT_MAX_BRIGHTNESS);

  /*
   * Configure the frequency if DT explicitly provides one; otherwise use the
   * MCU power-on default of 30 kHz. The specification requires every
   * brightness change to issue PWM_CONFIG(freq) -> PWM_SET(brightness), so a
   * CONFIG is always sent; its frequency matches the MCU's current default
   * when DT does not specify one.
   */
  ret = device_property_read_u32(dev, "pwm-frequency-hz", &frequency_hz);
  if (!ret) {
    if (frequency_hz < M5IO_HUB_BACKLIGHT_MIN_FREQ_HZ ||
        frequency_hz > M5IO_HUB_BACKLIGHT_MAX_FREQ_HZ)
      return dev_err_probe(dev, -EINVAL,
                           "pwm-frequency-hz %u out of range\n",
                           frequency_hz);
    configure_frequency = true;
  } else if (ret != -EINVAL && ret != -ENODATA) {
    return dev_err_probe(dev, ret, "failed to read PWM frequency\n");
  }

  backlight->frequency_hz = frequency_hz;

  /* Register the session rebuild callback before issuing the initial
   * configuration (brightness can only be issued via PWM_SET). */
  ret = m5io_hub_register_resync(hub, dev,
                                 &m5io_hub_backlight_resync_ops);
  if (ret)
    return dev_err_probe(dev, ret, "failed to register session resync\n");

  /*
   * Initial issue: configure the frequency and set the initial brightness.
   * This must run even when DT gives no frequency, because the initial
   * brightness can only be issued through PWM_SET; CONFIG then carries the
   * MCU's existing default value, so reissuing it has no side effect.
   */
  ret = m5io_hub_backlight_apply(backlight, (u8)default_brightness);
  if (ret) {
    m5io_hub_unregister_resync(hub, dev);
    return dev_err_probe(dev, ret, "failed to apply backlight state\n");
  }
  dev_dbg(dev, "initial backlight state: %u Hz, brightness %u%s\n",
          frequency_hz, default_brightness,
          configure_frequency ? "" : " (MCU default frequency kept)");

  properties.type = BACKLIGHT_RAW;
  properties.max_brightness = M5IO_HUB_BACKLIGHT_MAX_BRIGHTNESS;
  properties.brightness = default_brightness;
  properties.power = BACKLIGHT_POWER_ON;

  backlight->bl = devm_backlight_device_register(
      dev, dev_name(dev), dev, backlight, &m5io_hub_backlight_ops,
      &properties);
  if (IS_ERR(backlight->bl)) {
    m5io_hub_unregister_resync(hub, dev);
    return dev_err_probe(dev, PTR_ERR(backlight->bl),
                         "failed to register backlight\n");
  }

  ret = m5io_hub_session_confirm(hub, dev);
  if (ret)
    dev_dbg(dev, "session confirm skipped: %d\n", ret);

  dev_info(dev, "M5IO-HUB backlight registered, PWM %u Hz, brightness %u\n",
           backlight->frequency_hz, backlight->applied_brightness);
  return 0;
}

static void m5io_hub_backlight_remove(struct platform_device *pdev)
{
  struct m5io_hub_backlight *backlight = platform_get_drvdata(pdev);

  if (!backlight)
    return;
  /* Wait for any in-progress resync to finish before devres unregisters the
   * backlight device. */
  m5io_hub_unregister_resync(backlight->hub, &pdev->dev);
}

static const struct of_device_id m5io_hub_backlight_of_match[] = {
    {.compatible = "m5stack,m5io-hub-backlight"},
    {},
};
MODULE_DEVICE_TABLE(of, m5io_hub_backlight_of_match);

static struct platform_driver m5io_hub_backlight_driver = {
    .probe = m5io_hub_backlight_probe,
    .remove = m5io_hub_backlight_remove,
    .driver = {
        .name = "m5io-hub-backlight",
        .of_match_table = m5io_hub_backlight_of_match,
    },
};

module_platform_driver(m5io_hub_backlight_driver);

MODULE_AUTHOR("M5Stack");
MODULE_DESCRIPTION("M5IO-HUB LCD backlight driver");
MODULE_LICENSE("GPL");
