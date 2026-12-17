# SPDX-FileCopyrightText: 2026 M5Stack Technology CO LTD
#
# SPDX-License-Identifier: MIT

KERNELDIR ?= /lib/modules/$(shell uname -r)/build
EXTRADIR ?= /lib/modules/$(shell uname -r)/extra
ROOTFSPATH ?=
PWD := $(shell pwd)
ARCH := $(shell uname -m)
ifeq ($(ARCH),aarch64)
ARCH = arm64
endif
Target_ko := tca8418_keypad_m5stack
Target_dts := tca8418_m5stack
RULES := 99-cardputer-keyboard.rules 99-cardputerq-keyboard.rules
obj-m += $(Target_ko).o

all: $(Target_ko).ko $(Target_dts).dtbo

$(Target_ko).ko: $(Target_ko).c tca8418_fsm.c
	$(MAKE) -C $(KERNELDIR) M=$(PWD) ARCH=$(ARCH) modules

$(Target_dts).dtbo: $(Target_dts).dts
	cpp -nostdinc -undef -x assembler-with-cpp $(DTS_CC_FLAGS) $< $<.tmp
	dtc -@ -I dts -O dtb -o $@ $<.tmp

clean:
	$(MAKE) -C $(KERNELDIR) M=$(PWD) clean
	rm -f $(Target_dts).dtbo *.tmp

install: all
	mkdir -p $(EXTRADIR)
	cp $(Target_ko).ko $(EXTRADIR)
	mkdir -p $(ROOTFSPATH)/usr/share/keymaps/
	cp tca8418_keypad_m5stack_keymap.map $(ROOTFSPATH)/usr/share/keymaps/
	cp $(RULES) $(ROOTFSPATH)/etc/udev/rules.d/
	if [ "$(KERNELDIR)" = "/lib/modules/$(shell uname -r)/build" ]; then depmod -a ; fi
	if [ -f $(Target_dts).dtbo ]; then cp $(Target_dts).dtbo /boot/firmware/overlays/; fi


.PHONY: all clean install
