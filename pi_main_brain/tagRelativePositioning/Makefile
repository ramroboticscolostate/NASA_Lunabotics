# Works on the Pi and in WSL. See README.md for setup.

# Use our own AprilTag build, not the apt one.
PKG_CONFIG := PKG_CONFIG_PATH=$(HOME)/.local/lib/pkgconfig:$(PKG_CONFIG_PATH) pkg-config

CC ?= gcc
CFLAGS ?= -O3 -Wall -Wextra

# Faster code on the Pi 4B.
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

test: relativePositionToApriltag
	python3 tests/synthetic_pose_test.py

clean:
	rm -f relativePositionToApriltag detect_tags

.PHONY: all test clean
