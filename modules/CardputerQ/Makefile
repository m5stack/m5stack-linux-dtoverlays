# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT

# M5IO-HUB external modules.
obj-m += m5io-hub-core.o
obj-m += m5io-hub-gpio.o
obj-m += m5io-hub-i2c.o
obj-m += m5io-hub-spi.o
obj-m += m5io-hub-backlight.o
obj-m += m5io-hub-uart.o
obj-m += m5io-hub-ir.o

KERNELDIR ?= /lib/modules/$(shell uname -r)/build
KERNEL_OUT ?=
EXTRADIR ?= /lib/modules/$(shell uname -r)/extra/m5io
ROOTFSPATH ?=
OVERLAYDIR ?= $(ROOTFSPATH)/boot/firmware/overlays
ARCH ?= $(shell uname -m)
ifeq ($(ARCH),aarch64)
ARCH = arm64
endif
ifeq ($(ARCH),arm64)
CROSS_COMPILE ?=
else
CROSS_COMPILE ?= aarch64-linux-gnu-
endif

DTC ?= dtc
CPP ?= cpp
DTS_INCLUDE ?= $(if $(KERNEL_OUT),$(KERNEL_OUT)/include,$(KERNELDIR)/include)
KBUILD_MODPOST_WARN ?= 1

MODULES := m5io-hub-core m5io-hub-gpio m5io-hub-i2c m5io-hub-spi \
	 m5io-hub-backlight m5io-hub-uart m5io-hub-ir
MODULE_KOS := $(addsuffix .ko,$(MODULES))
DTS_TARGETS := cardputerq-overlay.dtbo
# Suffix of the cpp preprocessed intermediate (e.g. cardputerq-overlay.dts.tmp).
# Shared by the build rule and the clean lists so generated paths stay in sync.
DTS_PREPROC_EXT := .dts.tmp
DTS_PREPROC := $(DTS_TARGETS:.dtbo=$(DTS_PREPROC_EXT))
# Files handled by the DT overlay build and clean targets: the final .dtbo,
# the cpp intermediate, and any "<target>.tmp" scratch files.
DTS_GENERATED := $(DTS_TARGETS) $(DTS_PREPROC) $(addsuffix .tmp,$(DTS_TARGETS))
RULES := 99-cardputerq-keyboard.rules
LCD_RULES := 99-cardputerq-lcd.rules
TCA8418_DIR ?= ../tca8418-1.0

# A complete DTB is intentionally installed only through install-dtb. The
# current QRB2210 boot flow does not dynamically load DTBO files.
DTB ?=
DTB_INSTALL_PATH ?=

KERNEL_BUILD_DIR := $(if $(KERNEL_OUT),$(KERNEL_OUT),$(KERNELDIR))
KERNEL_ARGS := $(if $(KERNEL_OUT),O=$(KERNEL_OUT)) M=$(CURDIR) \
	ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE) \
	KBUILD_MODPOST_WARN=$(KBUILD_MODPOST_WARN)

.PHONY: all module modules dtbs install install-module install-dtbs \
	install-rules install-uapi install-dtb install-tca8418 clean clean-dtbs help check-kernel

all: module dtbs

module modules: check-kernel
	$(MAKE) -C "$(KERNELDIR)" $(KERNEL_ARGS) modules

dtbs: $(DTS_TARGETS)

%.dtbo: %.dts
	$(CPP) -nostdinc -undef -D__DTS__ -x assembler-with-cpp \
		-I"$(DTS_INCLUDE)" -o $*$(DTS_PREPROC_EXT) $<
	$(DTC) -@ -I dts -O dtb -o $@ $*$(DTS_PREPROC_EXT)

check-kernel:
	@test -f "$(KERNELDIR)/Makefile" || { \
		echo "Kernel source tree not found: $(KERNELDIR)" >&2; \
		echo "Set it with: make KERNELDIR=/path/to/kernel" >&2; \
		exit 1; \
	}
	@test -f "$(KERNEL_BUILD_DIR)/include/config/auto.conf" || { \
		echo "Kernel build files are incomplete: $(KERNEL_BUILD_DIR)" >&2; \
		echo "Set KERNEL_OUT to a prepared kernel output directory." >&2; \
		exit 1; \
	}

install-module: module
	install -d "$(ROOTFSPATH)$(EXTRADIR)"
	for ko in $(MODULE_KOS); do install -m 0644 "$$ko" "$(ROOTFSPATH)$(EXTRADIR)/"; done
	@if [ "$(KERNELDIR)" = "/lib/modules/$(shell uname -r)/build" ] && \
		[ -z "$(ROOTFSPATH)" ]; then depmod -a; fi

install-dtbs: dtbs
	install -d "$(OVERLAYDIR)"
	for dtbo in $(DTS_TARGETS); do install -m 0644 "$$dtbo" "$(OVERLAYDIR)/"; done

install-rules:
	install -D -m 0644 "$(TCA8418_DIR)/$(RULES)" "$(ROOTFSPATH)/etc/udev/rules.d/$(RULES)"
	install -D -m 0644 "$(LCD_RULES)" "$(ROOTFSPATH)/etc/udev/rules.d/$(LCD_RULES)"

UAPI_INSTALL_DIR ?= $(ROOTFSPATH)/usr/include/linux
install-uapi:
	install -D -m 0644 m5io-hub-uapi.h "$(UAPI_INSTALL_DIR)/m5io-hub-uapi.h"

install-tca8418:
	@test -d "$(TCA8418_DIR)" || { \
		echo "TCA8418 module directory not found: $(TCA8418_DIR)" >&2; \
		exit 1; \
	}
	$(MAKE) -C "$(TCA8418_DIR)" all \
		KERNELDIR="$(if $(KERNEL_OUT),$(KERNEL_OUT),$(KERNELDIR))" \
		ARCH="$(ARCH)" CROSS_COMPILE="$(CROSS_COMPILE)" \
		KBUILD_MODPOST_WARN="$(KBUILD_MODPOST_WARN)"
	install -d "$(ROOTFSPATH)$(EXTRADIR)"
	install -m 0644 "$(TCA8418_DIR)/tca8418_keypad_m5stack.ko" \
		"$(ROOTFSPATH)$(EXTRADIR)/"
	install -D -m 0644 "$(TCA8418_DIR)/tca8418_keypad_m5stack_keymap.map" \
		"$(ROOTFSPATH)/usr/share/keymaps/tca8418_keypad_m5stack_keymap.map"
	install -D -m 0644 "$(TCA8418_DIR)/99-cardputer-keyboard.rules" \
		"$(ROOTFSPATH)/etc/udev/rules.d/99-cardputer-keyboard.rules"
	install -d "$(OVERLAYDIR)"
	install -m 0644 "$(TCA8418_DIR)/tca8418_m5stack.dtbo" "$(OVERLAYDIR)/"

# Install a prebuilt, already merged DTB only when both paths are supplied:
# make install-dtb DTB=merged.dtb DTB_INSTALL_PATH=/boot/efi/dtb/qcom/board.dtb
install-dtb:
	@test -n "$(DTB)" || { echo "Set DTB=/path/to/merged.dtb" >&2; exit 1; }
	@test -n "$(DTB_INSTALL_PATH)" || { echo "Set DTB_INSTALL_PATH=/boot/efi/dtb/qcom/board.dtb" >&2; exit 1; }
	install -D -m 0644 "$(DTB)" "$(ROOTFSPATH)$(DTB_INSTALL_PATH)"

install: all install-module install-dtbs install-rules install-uapi install-tca8418

clean:
	@if [ -f "$(KERNELDIR)/Makefile" ]; then \
		$(MAKE) -C "$(KERNELDIR)" $(KERNEL_ARGS) clean; \
	fi
	$(RM) $(DTS_GENERATED)

clean-dtbs:
	$(RM) $(DTS_GENERATED)

help:
	@echo "Targets:"
	@echo "  all             Build modules and DT overlays"
	@echo "  module          Build M5IO-HUB kernel modules"
	@echo "  dtbs            Build all DT overlays"
	@echo "  install         Install modules, overlays and udev rules"
	@echo "  install-tca8418 Install the sibling TCA8418 keyboard module"
	@echo "  install-dtb     Install a supplied, already merged complete DTB"
	@echo "  install-uapi    Install the userspace OTA ioctl header"
	@echo "  clean           Remove generated files"
	@echo ""
	@echo "Variables:"
	@echo "  KERNELDIR=$(KERNELDIR)"
	@echo "  KERNEL_OUT=$(KERNEL_OUT)"
	@echo "  ARCH=$(ARCH)"
	@echo "  CROSS_COMPILE=$(CROSS_COMPILE)"
	@echo "  ROOTFSPATH=$(ROOTFSPATH)"
	@echo "  EXTRADIR=$(EXTRADIR)"
	@echo "  OVERLAYDIR=$(OVERLAYDIR)"
