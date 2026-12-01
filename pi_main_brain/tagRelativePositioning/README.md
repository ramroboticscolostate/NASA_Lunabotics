# tagRelativePositioning

Looks for AprilTags in a picture and tells you where the camera is compared
to each tag: how far away, how far left/right, and which way it's pointing.

Built for a Raspberry Pi 4B with a Pi Camera Module 3, using `tag25h9` tags.

**Status:** works on still photos (PNG). Not hooked up to the live camera yet,
and the camera isn't calibrated yet. See [TODO](#todo).

---

## Quick start

Already set up? Then:

```bash
cd pi_main_brain/tagRelativePositioning
make
./relativePositionToApriltag --tag-size 0.2333 --ids 0,1 photo.png
```

---

## One-time setup

Same steps on the Pi (64-bit Raspberry Pi OS) and on a Windows laptop with
WSL2 Ubuntu.

**1. Install the tools**

```bash
sudo apt update
sudo apt install -y build-essential pkg-config cmake git libpng-dev python3-opencv python3-numpy
```

**2. Build the AprilTag library**

Don't use `apt install libapriltag-dev`. That version hides functions we
need and the build will fail. Build it yourself instead (no sudo needed):

```bash
mkdir -p ~/src && cd ~/src
git clone --depth 1 --branch v3.4.5 https://github.com/AprilRobotics/apriltag.git
cd apriltag
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_SHARED_LIBS=OFF -DBUILD_PYTHON_WRAPPER=OFF -DBUILD_EXAMPLES=OFF -DBUILD_TESTING=OFF -DCMAKE_INSTALL_PREFIX=$HOME/.local
cmake --build build -j4
cmake --install build
```

**3. Build and test this project**

```bash
cd <repo>/pi_main_brain/tagRelativePositioning
make
make test
```

`make test` should end with `All checks passed.`

On Windows, open Ubuntu and get to the repo through `/mnt/c/...`, e.g.
`cd /mnt/c/Users/<you>/Documents/repos/LunarBot/NASA_Lunabotics/pi_main_brain/tagRelativePositioning`.

---

## Taking a test photo on the Pi

```bash
rpicam-still --width 1536 --height 864 --autofocus-mode manual --lens-position 0.3 -e png -o shot.png
```

- Use **1536x864**. The default camera numbers assume that size.
- **Lock the focus.** Autofocus changes the distances the program measures.
  `--lens-position` is 1 ÷ distance in meters: `0.3` is sharp around 3 m,
  `0` is infinity.

---

## Running it

```bash
./relativePositionToApriltag --tag-size 0.2333 --ids 0,1 shot.png
```

Example output:

```
Tag 0: camera at [0.680, 0.000, -1.878] m in tag frame, distance 1.997 m, yaw -20.0 deg, margin 243.2
```

### Reading the output

Picture yourself standing in front of the tag, looking at it:

| Value | Meaning |
|---|---|
| `x` | + = camera is to your right, - = to your left |
| `y` | + = camera is below the tag's center, - = above |
| `z` | how far in front of the tag (always negative when in front) |
| `distance` | straight-line distance to the tag center |
| `yaw` | which way the camera is turned. 0 = looking straight at the tag |
| `margin` | how sure the detector is. Real tags score high (90+), fakes score low |

So the example means: about 2 m away, 0.68 m to the right, turned 20 degrees.

**`AMBIGUOUS`** at the end of a line means: trust the distance, but left/right
might be flipped. That happens when the tag is far away or small in the
picture. Fix it with `--yaw-prior` (below), a bigger tag, or by getting closer.

**`yaw from prior`** means the program used the heading you gave it
instead of the tag's own angle.

### Options

| Option | What it does | Default |
|---|---|---|
| `--tag-size M` | size of the tag's **black square** in meters | `0.0778` (10 cm print) |
| `--ids 0,1,2` | only accept these tag numbers | any |
| `--yaw-prior DEG` | heading we expect (later from the IMU). Fixes left/right flips | off |
| `--yaw-tol DEG` | if the tag disagrees with the prior by more than this, trust the prior | `5` |
| `--fx --fy --cx --cy` | camera calibration numbers | datasheet guess |
| `--min-margin N` | throw out detections scoring below this | `25` |
| `--max-hamming N` | bit errors allowed (0 or 1) | `1` |
| `--threads N` | CPU threads | `4` |
| `--decimate N` | shrink the picture before searching. Faster, shorter range | `2.0` |
| `--csv` | print CSV instead of sentences | off |

Full list: `./relativePositionToApriltag --help`

### Seeing everything the detector finds

```bash
./detect_tags shot.png
```

Shows every tag it finds, fakes included, with scores. Use it when a tag
isn't showing up or you want to tune `--min-margin`.

---

## Printing tags

- Get tag images from
  https://github.com/AprilRobotics/apriltag-imgs/tree/master/tag25h9
  (e.g. `tag25_09_00000.png` is tag 0). They're tiny (9x9 pixels).
- Scale them up **without smoothing** so the edges stay sharp:
  ```bash
  python3 -c "import cv2; cv2.imwrite('tag0.png', cv2.resize(cv2.imread('tag25_09_00000.png', 0), (900, 900), interpolation=cv2.INTER_NEAREST))"
  ```
- Print about **30 cm wide**. 10 cm tags stop working past 3-4 m, and the arena
  is about 7 m long.
- **Measure the black square with a ruler** and use that number for
  `--tag-size`. Printers scale things. For a 30 cm print it should be about
  0.2333 m.
- Mount them flat. Bent or curled paper ruins the angle.

---

## Why left/right flips happen

From far away, a flat tag looks almost the same whether you're a bit to its
left and turned right, or a bit to its right and turned left. The distance
is always solid, but the side can come out wrong. In testing that put 30 cm
tags 1-3 m off at 5-8 m.

Ways to fix it:
- Give it the heading from the IMU with `--yaw-prior`. On the robot that's:
  robot heading - tag's facing direction + camera mounting angle.
- See two or more tags at once, spread apart.
- Use bigger tags or get closer.

---

## Tests

```bash
make test
```

Draws fake pictures of a tag at known spots and checks the answers:
- close-range accuracy
- color and 16-bit PNGs load correctly
- no fake tags in pure noise
- every bad answer gets flagged `AMBIGUOUS`
- `--yaw-prior` fixes flips for 30 cm tags

These are clean computer-drawn pictures, so real photos will do worse.

---

## Troubleshooting

| Problem | Fix |
|---|---|
| `png.h: No such file` | `sudo apt install libpng-dev` |
| `undefined reference to matd_...` | You're using apt's AprilTag. Do setup step 2 |
| `Makefile: missing separator` | Windows line endings. `git checkout -- Makefile` (the repo forces Linux endings) |
| No tags found | Run `./detect_tags`. Check focus, lighting, and that the tag is at least ~20 px wide in the picture |
| Everything is `AMBIGUOUS` | Tag too small in the picture. Get closer, use a bigger tag, or pass `--yaw-prior` |
| Distances are a few % off | Camera isn't calibrated yet. See TODO |

---

## TODO

**Now: Pi testing with still photos**
- [ ] Do the setup on the Pi 4B and get `make test` to pass
- [ ] Time one run (`time ./relativePositionToApriltag ...`). Goal: under 100 ms
- [ ] Check temperature under load (`vcgencmd measure_temp`). Add a fan if it passes 75 °C
- [ ] Print 30 cm tags and measure the black square
- [ ] Real accuracy test: tag at 1, 3, 5, 7 m, straight on and at an angle. Compare to a tape measure
- [ ] Calibrate the camera with a checkerboard to get real `--fx --fy --cx --cy`

**Next: live camera**
- [ ] `liveTags` program reading frames straight from
      `rpicam-vid --codec yuv420 -o - | ./liveTags`
- [ ] Decide tag IDs and where they mount on the starting-zone frame (2 sides allowed)
- [ ] Record a few test videos to replay in WSL

**Later: on the robot**
- [ ] Measure where the camera sits on the robot and output the **robot's** position, not the camera's
- [ ] Turn the IMU heading into `--yaw-prior` automatically
- [ ] Use every tag in view at once instead of one at a time
- [ ] Blend tag fixes with wheel odometry for when no tag is in view
- [ ] Test with dust and arena lighting

**Rules to keep in mind (2026-27 guidebook)**
- Tags only on the starting-zone frame (2 sides). Clamps/tape, no drilling. Put on during setup, take off after
- Tag mass counts toward the robot's mass limit
- Ask the autonomy judges early whether measuring where we mount the tags counts as "knowing the walls"

---

## Files

| File | What it is |
|---|---|
| `relativePositionToApriltag.c` | Main program |
| `process_tag_pose.c/.h` | The math: camera position, fake-tag filter, flip handling |
| `image_u8_read_png.c/.h` | Loads PNGs |
| `detect_tags.c` | Debug tool, shows every detection |
| `tests/synthetic_pose_test.py` | Tests (`make test`) |
| `tests/tag25_09_00000.png` | Tag 0, used by the tests |
