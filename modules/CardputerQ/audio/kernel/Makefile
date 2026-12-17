# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT

# CardputerZeroQ audio: out-of-tree replacements for two in-tree codec modules.
#
#   snd-soc-pm4125.ko    PM4125 codec with MBHC jack detection enabled
#                        (RCO clock, micbias/ground-detect callbacks).
#   snd-soc-wcd-mbhc.ko  WCD MBHC core with the PM4125 HS_DET polarity quirk.
#
# Both keep the in-tree module names so they override the stock ones from
# /lib/modules/<kver>/updates (depmod searches "updates" before "kernel").
obj-m += snd-soc-pm4125.o
snd-soc-pm4125-y := pm4125.o
obj-m += snd-soc-wcd-mbhc.o
snd-soc-wcd-mbhc-y := wcd-mbhc-v2.o

KERNELDIR ?= /lib/modules/$(shell uname -r)/build
KERNEL_OUT ?=
ROOTFSPATH ?=
KVER ?= $(shell uname -r)
UPDATESDIR ?= /lib/modules/$(KVER)/updates/cardputerzeroq-audio
ARCH ?= $(shell uname -m)
ifeq ($(ARCH),aarch64)
ARCH = arm64
endif
ifeq ($(ARCH),arm64)
CROSS_COMPILE ?=
else
CROSS_COMPILE ?= aarch64-linux-gnu-
endif

MODULE_KOS := snd-soc-pm4125.ko snd-soc-wcd-mbhc.ko
KERNEL_ARGS := $(if $(KERNEL_OUT),O=$(KERNEL_OUT)) M=$(CURDIR) \
	ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE)

.PHONY: all modules install clean

all modules:
	$(MAKE) -C "$(KERNELDIR)" $(KERNEL_ARGS) modules

install: modules
	install -d "$(ROOTFSPATH)$(UPDATESDIR)"
	for ko in $(MODULE_KOS); do install -m 0644 "$$ko" "$(ROOTFSPATH)$(UPDATESDIR)/"; done
	@if [ -z "$(ROOTFSPATH)" ]; then depmod -a $(KVER); fi

clean:
	$(MAKE) -C "$(KERNELDIR)" $(KERNEL_ARGS) clean
