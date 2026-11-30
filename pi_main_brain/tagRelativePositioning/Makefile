# Build for Raspberry Pi 4B (64-bit Raspberry Pi OS) or Ubuntu/WSL2.
# Needs: sudo apt install build-essential pkg-config cmake git libpng-dev
# plus AprilTag built from source into ~/.local (see README.md). The apt
# package libapriltag-dev hides the matd_* functions the pose code uses.

# Prefer the source-built AprilTag in ~/.local over any system copy.
PKG_CONFIG := PKG_CONFIG_PATH=$(HOME)/.local/lib/pkgconfig:$(PKG_CONFIG_PATH) pkg-config

CC ?= gcc
CFLAGS ?= -O3 -Wall -Wextra

# Tune for the Pi 4B CPU when building on the Pi itself.
ifeq ($(shell uname -m),aarch64)
CFLAGS += -mcpu=cortex-a72
endif

APRILTAG_CFLAGS := $(shell $(PKG_CONFIG) --cflags apriltag 2>/dev/null)
APRILTAG_LIBS := $(shell $(PKG_CONFIG) --libs apriltag 2>/dev/null || echo -lapriltag)
LDLIBS := $(APRILTAG_LIBS) -lpng -lm -lpthread

COMMON := image_u8_read_png.c

all: relativePositionToApriltag detect_tags

relativePositionToApriltag: relativePositionToApriltag.c process_tag_pose.c $(COMMON) process_tag_pose.h image_u8_read_png.h
	$(CC) $(CFLAGS) $(APRILTAG_CFLAGS) -o $@ relativePositionToApriltag.c process_tag_pose.c $(COMMON) $(LDLIBS)

detect_tags: detect_tags.c $(COMMON) image_u8_read_png.h
	$(CC) $(CFLAGS) $(APRILTAG_CFLAGS) -o $@ detect_tags.c $(COMMON) $(LDLIBS)

clean:
	rm -f relativePositionToApriltag detect_tags

.PHONY: all clean
