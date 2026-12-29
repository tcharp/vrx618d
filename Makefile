# SPDX-License-Identifier: GPL-2.0-only
#
# Builds vrx618d and vrx618stat. Besides the C library they need only the
# header of the PMI driver, which is part of the kernel drivers
# (https://github.com/RolandoMagico/vrx619-dsl):
#
#   make PMI_INCLUDE=/path/to/vrx619-dsl/dsl_gfast_drv_pmi/src/include
#
# For a cross build set CC, CFLAGS and LDFLAGS as usual.

PMI_INCLUDE ?= ../vrx619-dsl/dsl_gfast_drv_pmi/src/include

CFLAGS ?= -O2
CFLAGS += -Wall -Wextra
CPPFLAGS += -D_GNU_SOURCE -I$(PMI_INCLUDE)

DESTDIR ?=

all: vrx618d vrx618stat

vrx618d: src/vrx618d.c src/vrx618_tables.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ src/vrx618d.c $(LDFLAGS) -lm

vrx618stat: src/vrx618stat.c
	$(CC) $(CPPFLAGS) $(CFLAGS) -o $@ src/vrx618stat.c $(LDFLAGS)

# The files where the OpenWrt service expects them
install: all
	install -d $(DESTDIR)/usr/sbin $(DESTDIR)/etc/init.d \
		$(DESTDIR)/usr/lib/vrx618-dsl $(DESTDIR)/usr/libexec/rpcd \
		$(DESTDIR)/lib/upgrade/keep.d
	install -m 0755 vrx618d vrx618stat $(DESTDIR)/usr/sbin/
	install -m 0755 files/vrx618-dsl.init $(DESTDIR)/etc/init.d/vrx618-dsl
	install -m 0755 files/run.sh $(DESTDIR)/usr/lib/vrx618-dsl/
	install -m 0755 files/dsl.rpcd $(DESTDIR)/usr/libexec/rpcd/dsl
	install -m 0644 files/vrx618-dsl.keep $(DESTDIR)/lib/upgrade/keep.d/vrx618-dsl-control

clean:
	rm -f vrx618d vrx618stat

.PHONY: all install clean
