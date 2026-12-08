# Greenlight OS — HIL Bench Probes Makefile
#
# Native host build (macOS/Linux; omits Linux-only AF_PACKET ab_wire_prof on non-Linux):
#   make
#
# ARMv7 cross-compile (inside Linux/Docker toolchain):
#   make CROSS_COMPILE=arm-linux-gnueabihf- STRIP_BINS=1
#
# Cross-compile ARMv7 binaries from macOS using the standard Greenlight Docker image:
#   make docker-armhf OUT_DIR=/path/to/out

ifneq ($(CROSS_COMPILE),)
CC := $(CROSS_COMPILE)gcc
STRIP := $(CROSS_COMPILE)strip
else
CC ?= cc
STRIP ?= strip
endif
CFLAGS ?= -O2 -std=c99 -Wall -Wextra -Werror
OUT_DIR ?= build
DOCKER_IMAGE ?= greenlight-rust-armhf:latest
UNAME_S := $(shell uname -s)

PORTABLE_BINS := $(OUT_DIR)/drag_60fps $(OUT_DIR)/glrec_stat $(OUT_DIR)/udp_send
LINUX_BINS := $(OUT_DIR)/ab_wire_prof

ifeq ($(UNAME_S),Linux)
ALL_BINS := $(PORTABLE_BINS) $(LINUX_BINS)
else ifneq ($(CROSS_COMPILE),)
ALL_BINS := $(PORTABLE_BINS) $(LINUX_BINS)
else
ALL_BINS := $(PORTABLE_BINS)
endif

.PHONY: all clean docker-armhf

all: $(ALL_BINS)

$(OUT_DIR):
	mkdir -p $(OUT_DIR)

$(OUT_DIR)/drag_60fps: drag_60fps.c | $(OUT_DIR)
	$(CC) $(CFLAGS) -o $@ $< -lm
	$(if $(STRIP_BINS),$(STRIP) $@)

$(OUT_DIR)/glrec_stat: glrec_stat.c | $(OUT_DIR)
	$(CC) $(CFLAGS) -o $@ $<
	$(if $(STRIP_BINS),$(STRIP) $@)

$(OUT_DIR)/udp_send: udp_send.c | $(OUT_DIR)
	$(CC) $(CFLAGS) -o $@ $<
	$(if $(STRIP_BINS),$(STRIP) $@)

$(OUT_DIR)/ab_wire_prof: ab_wire_prof.c | $(OUT_DIR)
	$(CC) $(CFLAGS) -o $@ $<
	$(if $(STRIP_BINS),$(STRIP) $@)

docker-armhf:
	mkdir -p $(OUT_DIR)
	docker run --rm -v "$(CURDIR):/src:ro" -v "$(abspath $(OUT_DIR)):/out" $(DOCKER_IMAGE) \
		make -C /src CROSS_COMPILE=arm-linux-gnueabihf- STRIP_BINS=1 OUT_DIR=/out all

clean:
	rm -rf $(OUT_DIR)
