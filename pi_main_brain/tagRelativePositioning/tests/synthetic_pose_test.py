#!/usr/bin/env python3
"""Draws fake pictures of a tag where we know exactly where the camera is,
runs the program on them, and checks it gets the right answer.

Run with: make test
"""
import math
import os
import subprocess
import sys
import tempfile

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "..", "relativePositionToApriltag")
TAG_PNG = os.path.join(HERE, "tag25_09_00000.png")  # tag 0

W, H = 1536, 864
FX = FY = (4.74 / 0.0014) * W / 4608.0  # same as the C code
CX, CY = W / 2.0, H / 2.0
K = np.array([[FX, 0, CX], [0, FY, CY], [0, 0, 1]])

rng = np.random.default_rng(0)
tag_img = cv2.resize(cv2.imread(TAG_PNG, cv2.IMREAD_GRAYSCALE), (900, 900),
                     interpolation=cv2.INTER_NEAREST)


def rot_y(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0],
                     [-math.sin(a), 0, math.cos(a)]])


def render(R, t, printed_size):
    """Picture of the tag at a known spot."""
    h = printed_size / 2
    obj = np.array([[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]])
    cam = (R @ obj.T).T + t
    px = (K @ cam.T).T
    px = (px[:, :2] / px[:, 2:3]).astype(np.float32)
    src = np.array([[0, 0], [899, 0], [899, 899], [0, 899]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(src, px)
    img = np.full((H, W), 150, np.uint8)
    warped = cv2.warpPerspective(tag_img, M, (W, H), flags=cv2.INTER_AREA)
    mask = cv2.warpPerspective(np.full_like(tag_img, 255), M, (W, H),
                               flags=cv2.INTER_NEAREST)
    img[mask > 0] = warped[mask > 0]
    return add_noise(cv2.GaussianBlur(img, (3, 3), 0.8))


def add_noise(img):
    return np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)


def expected(R, t):
    pos = -R.T @ np.asarray(t)
    yaw = math.degrees(math.atan2(R[2, 0], R[2, 2]))
    return pos, yaw


def run(path, printed_size, yaw_prior=None):
    tagsize = printed_size * 7.0 / 9.0
    cmd = [BIN, "--csv", "--tag-size", str(tagsize)]
    if yaw_prior is not None:
        cmd += ["--yaw-prior", str(yaw_prior)]
    out = subprocess.run(cmd + [path], capture_output=True, text=True, check=True).stdout
    rows = []
    for line in out.strip().splitlines()[1:]:
        f = line.split(",")
        rows.append({"id": int(f[0]), "pos": np.array([float(v) for v in f[1:4]]),
                     "yaw": float(f[5]), "ambiguous": f[8] == "1",
                     "from_prior": f[9] == "1"})
    return rows


failures = []


def check(name, ok, detail):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")
    if not ok:
        failures.append(name)


def pose_case(tmp, name, R, t, printed, pos_tol, yaw_tol, save=cv2.imwrite, img=None):
    img = render(R, np.asarray(t), printed) if img is None else img
    path = os.path.join(tmp, name + ".png")
    save(path, img)
    exp_pos, exp_yaw = expected(R, t)
    rows = run(path, printed)
    if len(rows) != 1 or rows[0]["id"] != 0:
        check(name, False, f"expected exactly tag 0, got {[r['id'] for r in rows]}")
        return
    pos_err = np.linalg.norm(rows[0]["pos"] - exp_pos)
    yaw_err = abs(rows[0]["yaw"] - exp_yaw)
    check(name, pos_err <= pos_tol and yaw_err <= yaw_tol,
          f"position error {pos_err * 100:.1f} cm (limit {pos_tol * 100:.0f}), "
          f"yaw error {yaw_err:.1f} deg (limit {yaw_tol:.0f})")


def main():
    if not os.path.exists(BIN):
        sys.exit(f"Build first: {BIN} not found (run make)")

    with tempfile.TemporaryDirectory() as tmp:
        print("Part 1: correctness (10 cm printed tag)")
        pose_case(tmp, "straight_1m", rot_y(0), [0, 0, 1.0], 0.10, 0.03, 2)
        pose_case(tmp, "yaw30_offset_2m", rot_y(30), [0.2, -0.1, 2.0], 0.10, 0.10, 5)
        pose_case(tmp, "yaw-20_offset_1.5m", rot_y(-20), [-0.3, 0.05, 1.5], 0.10, 0.08, 5)

        # Color picture should work too.
        gray = render(rot_y(0), np.array([0, 0, 1.0]), 0.10)
        color = cv2.merge([gray, (gray * 0.8).astype(np.uint8), gray])
        pose_case(tmp, "color_png_1m", rot_y(0), [0, 0, 1.0], 0.10, 0.03, 2, img=color)

        # So should a 16-bit one.
        g16 = gray.astype(np.uint16) * 257
        pose_case(tmp, "gray16_png_1m", rot_y(0), [0, 0, 1.0], 0.10, 0.03, 2, img=g16)

        # Just noise, no tag. Should find nothing.
        fakes = 0
        for i in range(5):
            path = os.path.join(tmp, f"noise_{i}.png")
            cv2.imwrite(path, add_noise(np.full((H, W), 150, np.uint8)))
            fakes += len(run(path, 0.10))
        check("no_fake_tags_on_noise", fakes == 0, f"{fakes} fake detection(s) in 5 images")

        print("\nPart 2: range sweep with and without a heading prior")
        print("  Prior = true yaw + 3 deg, a realistic IMU/odometry heading error.")
        print("  Checks: no fake tags; every pose more than 25 cm off is flagged")
        print("  AMB when no prior is given; with a prior, 30 cm tags stay within")
        print("  7% of distance + 5 cm.")
        print(f"  {'tag':>5} {'dist':>4} {'yaw':>4} | {'no prior':<17} | with prior")
        silent_bad = []
        prior_bad = []
        for printed in (0.10, 0.30):
            for d in (1, 2, 3, 4, 5, 6, 7, 8):
                for yaw in (0, 20, -20, 40):
                    R = rot_y(yaw)
                    t = np.array([0, 0, float(d)])
                    path = os.path.join(tmp, f"sweep_{printed}_{d}_{yaw}.png")
                    cv2.imwrite(path, render(R, t, printed))
                    exp_pos, exp_yaw = expected(R, t)
                    label = f"{printed * 100:.0f}cm {d}m {yaw}deg"

                    no_prior = run(path, printed)
                    with_prior = run(path, printed, yaw_prior=exp_yaw + 3.0)
                    others = [r["id"] for r in no_prior + with_prior if r["id"] != 0]
                    if others:
                        failures.append(f"fake tag {others} in sweep {label}")

                    a = [r for r in no_prior if r["id"] == 0]
                    b = [r for r in with_prior if r["id"] == 0]
                    if a:
                        ea = np.linalg.norm(a[0]["pos"] - exp_pos)
                        if ea > 0.25 and not a[0]["ambiguous"]:
                            silent_bad.append(label)
                        ra = f"{ea * 100:6.1f} cm {'AMB' if a[0]['ambiguous'] else '   '}"
                    else:
                        ra = "not detected"
                    if b:
                        eb = np.linalg.norm(b[0]["pos"] - exp_pos)
                        if printed >= 0.30 and eb > 0.07 * d + 0.05:
                            prior_bad.append(label)
                        rb = f"{eb * 100:6.1f} cm ({'prior yaw' if b[0]['from_prior'] else 'tag yaw'})"
                    else:
                        rb = "not detected"
                    print(f"  {printed * 100:3.0f}cm {d:3d}m {yaw:4d} | {ra:<17} | {rb}")

        check("no_silent_bad_poses", not silent_bad,
              f"unflagged poses > 25 cm off: {silent_bad or 'none'}")
        check("prior_resolves_flips_30cm", not prior_bad,
              f"30 cm tag poses outside limit with prior: {prior_bad or 'none'}")

    print()
    if failures:
        print(f"FAILED: {', '.join(failures)}")
        sys.exit(1)
    print("All checks passed.")


if __name__ == "__main__":
    main()
