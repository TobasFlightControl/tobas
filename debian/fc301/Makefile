# SPDX-License-Identifier: GPL-3.0-or-later

DTC ?= dtc
firmware := boot/firmware
bootdir := $(DESTDIR)/$(firmware)
overlays := build/tobas-fc301-buzzer.dtbo build/tobas-fc301-uart0-rx.dtbo

.PHONY: all install clean
.DELETE_ON_ERROR:

all: $(overlays)

build/%.dtbo: $(firmware)/overlays/%.dts
	mkdir -p build
	$(DTC) -@ -I dts -O dtb -o $@ $<

install: all $(firmware)/config.txt
ifeq ($(strip $(DESTDIR)),)
	test -f "$(bootdir)/kernel8_rt.img" || { echo "Missing $(bootdir)/kernel8_rt.img" >&2; exit 1; }
endif
	mkdir -p "$(bootdir)/overlays"
	install -m 0644 $(overlays) "$(bootdir)/overlays/"
	install -m 0644 $(firmware)/config.txt "$(bootdir)/config.txt.new"
	mv -f "$(bootdir)/config.txt.new" "$(bootdir)/config.txt"

clean:
	rm -f $(overlays)
