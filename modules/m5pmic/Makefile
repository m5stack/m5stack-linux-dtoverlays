# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT

KERNELDIR ?= /lib/modules/$(shell uname -r)/build
KERNEL_OUT ?=
EXTRADIR ?= /lib/modules/$(shell uname -r)/extra
ROOTFSPATH ?=
ARCH ?= $(shell uname -m)
CROSS_COMPILE ?=

ifeq ($(ARCH),aarch64)
ARCH := arm64
endif

obj-m += m5pmic.o

KBUILD_ARGS := $(if $(KERNEL_OUT),O=$(KERNEL_OUT)) M=$(CURDIR) \
	ARCH=$(ARCH) CROSS_COMPILE=$(CROSS_COMPILE)

.PHONY: all module install clean help

all: module

module:
	$(MAKE) -C "$(KERNELDIR)" $(KBUILD_ARGS) modules

install: module
	install -d "$(ROOTFSPATH)$(EXTRADIR)"
	install -m 0644 m5pmic.ko "$(ROOTFSPATH)$(EXTRADIR)/"
	@if [ "$(KERNELDIR)" = "/lib/modules/$(shell uname -r)/build" ] && \
		[ -z "$(ROOTFSPATH)" ]; then depmod -a; fi

clean:
	@if [ -f "$(KERNELDIR)/Makefile" ]; then \
		$(MAKE) -C "$(KERNELDIR)" $(KBUILD_ARGS) clean; \
	fi

help:
	@echo "make KERNELDIR=/path/to/linux [KERNEL_OUT=/path/to/output]"
	@echo "make install [ROOTFSPATH=/path/to/rootfs] [EXTRADIR=/lib/modules/<kver>/extra]"
