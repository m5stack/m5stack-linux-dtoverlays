/*
 * SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
 *
 * SPDX-License-Identifier: MIT
 */
/*
 * M5Stack M5IO-HUB GPIO child driver
 *
 * All hardware access goes through the m5io_hub_gpio_* interface exposed by
 * m5io-hub-api.h: these are TOKEN subcommand wrappers for FUNC=1
 * (M5IO_HUB_FUNC_GPIO) with no DATA channel, so this driver does not deal with
 * frame format, TID, CRC or SPI transport.
 *
 * Interrupts are registered per pin: m5io_hub_gpio_attachInterrupt() sets the
 * edge and binds the callback, and detach unregisters both; trigger types use
 * the on-wire values 0=falling/1=rising/2=both edges.
 *
 * Session rebuild: after core detects a boot frame with READY=0 (the MCU has
 * restarted), it calls this driver's resync callback, which replays the cached
 * direction, output level and interrupt attach list. Once initial
 * configuration (gpiochip registration in probe, including DT hogs) is done,
 * m5io_hub_session_confirm() is called to report it. Before calling this
 * driver's resync, core replays the funMode values that hubdev successfully
 * issued; pins already owned by a native peripheral (queried through
 * m5io_hub_gpio_fun_mode_get()) are skipped by resync and their GPIO cache is
 * cleared (after MCU reset the pin returns to its native alternate function
 * and must no longer receive GPIO commands).
 */

#include <linux/bitops.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/version.h>

#include "m5io-hub.h"

/* @mode values for m5io_hub_gpio_pinMode(): 0=output, 1=input (not Arduino
 * numbering). */
#define M5IO_HUB_PIN_MODE_OUTPUT 0
#define M5IO_HUB_PIN_MODE_INPUT  1

struct m5io_hub_gpio {
  struct m5io_hub *hub;
  struct gpio_chip gc;
  struct mutex irq_lock;
  /*
   * Session rebuild replay state: directions explicitly issued (pinmode_set)
   * and the last successfully written output levels (out_set/out_value).
   * These settings are all lost after an MCU restart, so resync replays them
   * in the same order (pinMode -> digitalWrite -> attachInterrupt).
   */
  unsigned long pinmode_set;
  unsigned long out_set;
  u8 out_value[M5IO_HUB_NGPIO];
  /* Bitmap of pins unmasked on the Linux side. */
  unsigned long irq_enabled;
  /* Bitmap of pins attached on the MCU (the difference from irq_enabled is
   * what remains to be synced). */
  unsigned long irq_hw_enabled;
  /* Linux trigger types requested by the user (IRQ_TYPE_*). */
  unsigned int irq_type[M5IO_HUB_NGPIO];
  /* On-wire trigger type currently active on the MCU (0/1/2); valid only when
   * irq_hw_enabled is set. */
  u8 irq_wire_type[M5IO_HUB_NGPIO];
  /*
   * Cached line direction.  The protocol has no command that reads a pin's
   * direction back, so the driver records what it was asked to set.  Zero means
   * input, which is also the MCU power-on default.  Without the matching
   * get_direction callback gpiolib hits WARN_ON(!gc->get_direction) on any
   * direction read -- and reading /sys/kernel/debug/gpio reads every line.
   */
  u8 direction[M5IO_HUB_NGPIO];
};

/* Defined after irq_chip; passed to core in sync_unlock as the per-pin
 * attachInterrupt callback. */
static void m5io_hub_gpio_irq_report(void *data, unsigned int pin);

/* Resync callback (core session rebuild, process context, may sleep); defined
 * after the IRQ code. */
static int m5io_hub_gpio_resync(struct device *dev);

static const struct m5io_hub_resync_ops m5io_hub_gpio_resync_ops = {
    .resync = m5io_hub_gpio_resync,
};

static void m5io_hub_gpio_irq_bus_lock(struct irq_data *data) {
  struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);

  mutex_lock(&mg->irq_lock);
}

static void m5io_hub_gpio_irq_mask(struct irq_data *data) {
  struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);

  clear_bit(irqd_to_hwirq(data), &mg->irq_enabled);
  gpiochip_disable_irq(gc, irqd_to_hwirq(data));
}

static void m5io_hub_gpio_irq_unmask(struct irq_data *data) {
  struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);

  set_bit(irqd_to_hwirq(data), &mg->irq_enabled);
  gpiochip_enable_irq(gc, irqd_to_hwirq(data));
}

/*
 * The attach interface only accepts on-wire encodings; translate the Linux
 * type into 0/1/2 here. A negative return means the type is not supported by
 * the MCU (level-triggered, IRQ_TYPE_NONE, etc.).
 */
static int m5io_hub_gpio_wire_type(unsigned int type) {
  switch (type) {
  case IRQ_TYPE_EDGE_FALLING:
    return M5IO_HUB_GPIO_EDGE_FALLING;
  case IRQ_TYPE_EDGE_RISING:
    return M5IO_HUB_GPIO_EDGE_RISING;
  case IRQ_TYPE_EDGE_BOTH:
    return M5IO_HUB_GPIO_EDGE_BOTH;
  default:
    return -EINVAL;
  }
}

/*
 * Whether the last funMode successfully issued for this pin belongs to a
 * native peripheral. If so, after an MCU reset the pin returns to its native
 * alternate function (possibly in use by UART/I2C/SPI), and the cached GPIO
 * direction/level/interrupt are all invalid: skip the replay and clear the
 * cache, avoiding a pinMode rejection (EINVAL) from the MCU that would stall
 * the whole session rebuild; this also matches the ownership rule that the
 * last issued command owns the pin.
 */
static bool m5io_hub_gpio_pin_native(struct m5io_hub_gpio *mg,
                                     unsigned int pin) {
  u8 mode;

  if (m5io_hub_gpio_fun_mode_get(mg->hub, (u8)pin, &mode))
    return false;
  return mode == M5IO_HUB_GPIO_FUN_NATIVE;
}

static int m5io_hub_gpio_irq_set_type(struct irq_data *data,
                                      unsigned int type) {
  struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);
  unsigned int pin = irqd_to_hwirq(data);

  type &= IRQ_TYPE_SENSE_MASK;
  if (m5io_hub_gpio_wire_type(type) < 0)
    return -EINVAL;

  mg->irq_type[pin] = type;
  irq_set_handler_locked(data, handle_edge_irq);
  return 0;
}

static void m5io_hub_gpio_irq_bus_sync_unlock(struct irq_data *data) {
  struct gpio_chip *gc = irq_data_get_irq_chip_data(data);
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);
  unsigned int pin;

  for (pin = 0; pin < gc->ngpio; pin++) {
    int ret;

    if (test_bit(pin, &mg->irq_enabled)) {
      int wire = m5io_hub_gpio_wire_type(mg->irq_type[pin]);

      /* irq_set_type() already filters invalid types; this is only a safety
       * net. */
      if (wire < 0)
        continue;

      if (test_bit(pin, &mg->irq_hw_enabled) &&
          mg->irq_wire_type[pin] == (u8)wire)
        continue;

      /*
       * attach both registers the callback and sets the edge: a repeated
       * attach handles both initial enable and trigger-type-only changes
       * (the callback and private pointer stay the same; core overrides by
       * pin).
       */
      ret = m5io_hub_gpio_attachInterrupt(
          mg->hub, pin, (u8)wire, m5io_hub_gpio_irq_report, mg);
      if (ret) {
        dev_err_ratelimited(gc->parent,
                            "failed to enable irq for GPIO %u: %d\n", pin,
                            ret);
        continue;
      }

      set_bit(pin, &mg->irq_hw_enabled);
      mg->irq_wire_type[pin] = (u8)wire;
    } else if (test_bit(pin, &mg->irq_hw_enabled)) {
      /* detach also unregisters the callback for this pin. */
      ret = m5io_hub_gpio_detachInterrupt(mg->hub, pin);
      if (ret) {
        dev_err_ratelimited(gc->parent,
                            "failed to disable irq for GPIO %u: %d\n", pin,
                            ret);
        continue;
      }

      clear_bit(pin, &mg->irq_hw_enabled);
      mg->irq_wire_type[pin] = 0;
    }
  }

  mutex_unlock(&mg->irq_lock);
}

static const struct irq_chip m5io_hub_gpio_irqchip = {
    .name = "m5io-hub-gpio",
    .irq_mask = m5io_hub_gpio_irq_mask,
    .irq_unmask = m5io_hub_gpio_irq_unmask,
    .irq_set_type = m5io_hub_gpio_irq_set_type,
    .irq_bus_lock = m5io_hub_gpio_irq_bus_lock,
    .irq_bus_sync_unlock = m5io_hub_gpio_irq_bus_sync_unlock,
    .flags = IRQCHIP_IMMUTABLE,
    GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

/*
 * One callback per pin (registered by attachInterrupt), so @data is this
 * gpiochip; MCU uplink events carry only the pin, and core recovers the
 * private pointer by pin.
 */
static void m5io_hub_gpio_irq_report(void *data, unsigned int pin) {
  struct m5io_hub_gpio *mg = data;
  unsigned int irq;

  if (!mg || pin >= mg->gc.ngpio || !test_bit(pin, &mg->irq_enabled))
    return;

  irq = irq_find_mapping(mg->gc.irq.domain, pin);
  if (irq)
    handle_nested_irq(irq);
  else
    dev_dbg(mg->gc.parent, "no Linux IRQ mapped for GPIO %u\n", pin);
}

static int m5io_hub_gpio_get(struct gpio_chip *gc, unsigned int offset) {
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);

  /* Returns 0/1 on success; on failure returns a negative error code, which
   * gpiolib propagates unchanged. */
  return m5io_hub_gpio_digitalRead(mg->hub, (u8)offset);
}

#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
static int m5io_hub_gpio_set(struct gpio_chip *gc, unsigned int offset,
                             int value) {
#else
static void m5io_hub_gpio_set(struct gpio_chip *gc, unsigned int offset,
                              int value) {
#endif
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);
  int ret;

  /* Interface semantics: non-zero=high, 0=low; firmware rejects writes to
   * input pins (returns something like -EINVAL). */
  ret = m5io_hub_gpio_digitalWrite(mg->hub, (u8)offset, value ? 1 : 0);
  if (ret) {
    dev_err_ratelimited(gc->parent, "failed to set GPIO %u: %d\n", offset,
                        ret);
  } else {
    /* Remember the last successfully issued level for session rebuild replay. */
    mg->out_value[offset] = value ? 1 : 0;
    set_bit(offset, &mg->out_set);
  }
#if LINUX_VERSION_CODE >= KERNEL_VERSION(7, 0, 0)
  return ret;
#endif
}

static int m5io_hub_gpio_get_direction(struct gpio_chip *gc,
                                       unsigned int offset) {
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);

  return mg->direction[offset] ? GPIO_LINE_DIRECTION_OUT
                               : GPIO_LINE_DIRECTION_IN;
}

static int m5io_hub_gpio_direction_input(struct gpio_chip *gc,
                                         unsigned int offset) {
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);
  int ret;

  ret = m5io_hub_gpio_pinMode(mg->hub, (u8)offset, M5IO_HUB_PIN_MODE_INPUT);
  if (!ret) {
    mg->direction[offset] = 0;
    set_bit(offset, &mg->pinmode_set);
  }
  return ret;
}

static int m5io_hub_gpio_direction_output(struct gpio_chip *gc,
                                          unsigned int offset, int value) {
  struct m5io_hub_gpio *mg = gpiochip_get_data(gc);
  int ret;

  /* MCU rejects digitalWrite on an input; the protocol has no atomic mode/value command. */
  ret = m5io_hub_gpio_pinMode(mg->hub, (u8)offset, M5IO_HUB_PIN_MODE_OUTPUT);
  if (ret)
    return ret;
  mg->direction[offset] = 1;
  set_bit(offset, &mg->pinmode_set);

  ret = m5io_hub_gpio_digitalWrite(mg->hub, (u8)offset, value ? 1 : 0);
  if (!ret) {
    mg->out_value[offset] = value ? 1 : 0;
    set_bit(offset, &mg->out_set);
  }
  return ret;
}

/*
 * Session rebuild: after an MCU restart, direction, output level and
 * edge-interrupt settings all return to power-on defaults; replay the state
 * cached by this driver across both the GPIO and interrupt dimensions.
 * The order matches the userspace path: direction first (plus level for output
 * pins), then re-attach interrupts.
 */
static int m5io_hub_gpio_resync(struct device *dev) {
  struct m5io_hub_gpio *mg = dev_get_drvdata(dev);
  unsigned int pin;
  int ret, first_err = 0;

  if (!mg)
    return 0;

  mutex_lock(&mg->irq_lock);
  for_each_set_bit(pin, &mg->pinmode_set, mg->gc.ngpio) {
    if (m5io_hub_gpio_pin_native(mg, pin)) {
      clear_bit(pin, &mg->pinmode_set);
      clear_bit(pin, &mg->out_set);
      continue;
    }
    ret = m5io_hub_gpio_pinMode(
        mg->hub, (u8)pin,
        mg->direction[pin] ? M5IO_HUB_PIN_MODE_OUTPUT : M5IO_HUB_PIN_MODE_INPUT);
    if (ret) {
      dev_warn(dev, "resync: failed to restore GPIO %u mode: %d\n", pin, ret);
      if (!first_err)
        first_err = ret;
      continue;
    }
    if (!mg->direction[pin] || !test_bit(pin, &mg->out_set))
      continue;
    ret = m5io_hub_gpio_digitalWrite(mg->hub, (u8)pin, mg->out_value[pin]);
    if (ret) {
      dev_warn(dev, "resync: failed to restore GPIO %u level: %d\n", pin, ret);
      if (!first_err)
        first_err = ret;
    }
  }
  for_each_set_bit(pin, &mg->irq_hw_enabled, mg->gc.ngpio) {
    if (m5io_hub_gpio_pin_native(mg, pin)) {
      clear_bit(pin, &mg->irq_hw_enabled);
      mg->irq_wire_type[pin] = 0;
      continue;
    }
    /* Same semantics as irq_bus_sync_unlock: a repeated attach only overrides
     * the trigger type. */
    ret = m5io_hub_gpio_attachInterrupt(mg->hub, (u8)pin,
                                        mg->irq_wire_type[pin],
                                        m5io_hub_gpio_irq_report, mg);
    if (ret) {
      dev_warn(dev, "resync: failed to re-attach GPIO %u irq: %d\n", pin, ret);
      if (!first_err)
        first_err = ret;
    }
  }
  mutex_unlock(&mg->irq_lock);

  dev_dbg(dev, "session resync done (first_err=%d)\n", first_err);
  return first_err;
}

static int m5io_hub_gpio_probe(struct platform_device *pdev) {
  struct m5io_hub *hub;
  struct m5io_hub_gpio *mg;
  struct gpio_irq_chip *girq;
  int ret;

  /*
   * struct m5io_hub is an opaque handle: the driver only waits for the parent
   * device to attach the handle to drvdata; individual interfaces return
   * -ENODEV while the underlying layer is not ready.
   */
  if (!pdev->dev.parent)
    return -EPROBE_DEFER;
  hub = dev_get_drvdata(pdev->dev.parent);
  if (!hub)
    return -EPROBE_DEFER;

  mg = devm_kzalloc(&pdev->dev, sizeof(*mg), GFP_KERNEL);
  if (!mg)
    return -ENOMEM;

  mg->hub = hub;
  mutex_init(&mg->irq_lock);
  platform_set_drvdata(pdev, mg);

  /*
   * Register the session rebuild callback with core before initial
   * configuration, so that if the MCU restarts during probe, core can replay
   * the gpiochip hog/default configuration as well. confirm is reported after
   * gpiochip registration succeeds (with hogs already issued), and core uses it
   * to send SYS_M5HUB_READY at the end of the probe session.
   */
  ret = m5io_hub_register_resync(hub, &pdev->dev,
                                 &m5io_hub_gpio_resync_ops);
  if (ret)
    return dev_err_probe(&pdev->dev, ret,
                         "failed to register session resync\n");

  mg->gc.label = "m5io-hub-gpio";
  mg->gc.parent = &pdev->dev;
  mg->gc.owner = THIS_MODULE;
  mg->gc.base = -1;
  mg->gc.ngpio = M5IO_HUB_NGPIO;
  mg->gc.names = m5io_hub_gpio_names;
  mg->gc.get = m5io_hub_gpio_get;
  mg->gc.set = m5io_hub_gpio_set;
  mg->gc.get_direction = m5io_hub_gpio_get_direction;
  mg->gc.direction_input = m5io_hub_gpio_direction_input;
  mg->gc.direction_output = m5io_hub_gpio_direction_output;
  mg->gc.can_sleep = true;

  girq = &mg->gc.irq;
  gpio_irq_chip_set_chip(girq, &m5io_hub_gpio_irqchip);
  girq->handler = handle_edge_irq;
  girq->default_type = IRQ_TYPE_NONE;
  girq->threaded = true;

  /*
   * Interrupt callbacks are registered per pin via attachInterrupt(); no pins
   * need binding during probe, so register the gpiochip directly.
   */
  ret = devm_gpiochip_add_data(&pdev->dev, &mg->gc, mg);
  if (ret) {
    dev_err(&pdev->dev, "failed to register gpiochip: %d\n", ret);
    m5io_hub_unregister_resync(hub, &pdev->dev);
    return ret;
  }

  ret = m5io_hub_session_confirm(hub, &pdev->dev);
  if (ret)
    dev_dbg(&pdev->dev, "session confirm skipped: %d\n", ret);

  dev_info(&pdev->dev, "registered %u GPIOs with interrupt support\n",
           mg->gc.ngpio);
  return 0;
}

static void m5io_hub_gpio_remove(struct platform_device *pdev) {
  struct m5io_hub_gpio *mg = platform_get_drvdata(pdev);
  unsigned int pin;

  if (!mg)
    return;

  /* Unregister the callback first (waits for any in-progress resync), then
   * tear down this driver's state. */
  m5io_hub_unregister_resync(mg->hub, &pdev->dev);

  mutex_lock(&mg->irq_lock);
  for_each_set_bit(pin, &mg->irq_hw_enabled, mg->gc.ngpio) {
    if (m5io_hub_gpio_detachInterrupt(mg->hub, (u8)pin))
      dev_warn(&pdev->dev, "failed to disable irq for GPIO %u\n", pin);
  }
  mg->irq_hw_enabled = 0;
  mutex_unlock(&mg->irq_lock);
}

static const struct of_device_id m5io_hub_gpio_of_match[] = {
    {.compatible = "m5stack,m5io-hub-gpio"},
    {},
};
MODULE_DEVICE_TABLE(of, m5io_hub_gpio_of_match);

static struct platform_driver m5io_hub_gpio_driver = {
    .driver =
        {
            .name = "m5io-hub-gpio",
            .of_match_table = m5io_hub_gpio_of_match,
        },
    .probe = m5io_hub_gpio_probe,
    .remove = m5io_hub_gpio_remove,
};
module_platform_driver(m5io_hub_gpio_driver);

MODULE_DESCRIPTION("M5Stack M5IO-HUB GPIO driver");
MODULE_LICENSE("GPL");
