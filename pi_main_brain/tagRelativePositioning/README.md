# tagRelativePositioning

Finds AprilTags (family `tag25h9`) in an image and prints where the camera is
relative to each tag. Target hardware: Raspberry Pi 4B with a Pi Camera Module 3.

> Prototype. It reads PNG files, not live camera frames, and the camera
> intrinsics and tag size in `process_tag_pose.c` are placeholders that still
> need calibration.

## Files

| File | Purpose |
|---|---|
| `relativePositionToApriltag.c` | Main program: detect tags in a PNG, print camera position per tag |
| `process_tag_pose.c/.h` | Pose estimate for one detection, camera position in the tag frame |
| `image_u8_read_png.c/.h` | Loads a PNG as 8-bit grayscale for the detector |
| `detect_tags.c` | Quick check: lists tag IDs and pixel centers found in a PNG |

## Setup

The AprilTag library is built from source, not kept as a copy in this repo.
Don't use the apt package `libapriltag-dev`: it hides the `matd_*` matrix
functions that `process_tag_pose.c` uses, so linking fails.

On the Pi (64-bit Raspberry Pi OS) or Ubuntu / WSL2 on a laptop:

```bash
sudo apt install build-essential pkg-config cmake git libpng-dev
```

Then build AprilTag v3.4.5 as a static library into `~/.local` (no sudo needed):

```bash
mkdir -p ~/src && cd ~/src
git clone --depth 1 --branch v3.4.5 https://github.com/AprilRobotics/apriltag.git
cd apriltag
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF -DBUILD_PYTHON_WRAPPER=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX=$HOME/.local
cmake --build build -j4
cmake --install build
```

The Makefile looks in `~/.local` first.

## Build and run

```bash
make
./detect_tags image.png
./relativePositionToApriltag image.png
```

On the Pi, `make` adds `-mcpu=cortex-a72` automatically.
