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
PROGRAM = os.path.join(HERE, "..", "relativePositionToApriltag")
TAG_PNG = os.path.join(HERE, "tag25_09_00000.png")  # tag 0

IMAGE_WIDTH, IMAGE_HEIGHT = 1536, 864
FOCAL_PX = (4.74 / 0.0014) * IMAGE_WIDTH / 4608.0  # same as the C code
CENTER_X, CENTER_Y = IMAGE_WIDTH / 2.0, IMAGE_HEIGHT / 2.0
CAMERA_MATRIX = np.array([[FOCAL_PX, 0, CENTER_X], [0, FOCAL_PX, CENTER_Y], [0, 0, 1]])

random_noise = np.random.default_rng(0)
tag_image = cv2.resize(cv2.imread(TAG_PNG, cv2.IMREAD_GRAYSCALE), (900, 900),
                       interpolation=cv2.INTER_NEAREST)


def rotation_about_vertical(angle_deg):
    angle_rad = math.radians(angle_deg)
    return np.array([[math.cos(angle_rad), 0, math.sin(angle_rad)], [0, 1, 0],
                     [-math.sin(angle_rad), 0, math.cos(angle_rad)]])


def render(rotation, tag_position, printed_size):
    """Picture of the tag at a known spot."""
    half_size = printed_size / 2
    tag_corners = np.array([[-half_size, -half_size, 0], [half_size, -half_size, 0],
                            [half_size, half_size, 0], [-half_size, half_size, 0]])
    corners_in_camera = (rotation @ tag_corners.T).T + tag_position
    projected = (CAMERA_MATRIX @ corners_in_camera.T).T
    corners_px = (projected[:, :2] / projected[:, 2:3]).astype(np.float32)
    tag_image_corners = np.array([[0, 0], [899, 0], [899, 899], [0, 899]], dtype=np.float32)
    warp = cv2.getPerspectiveTransform(tag_image_corners, corners_px)
    picture = np.full((IMAGE_HEIGHT, IMAGE_WIDTH), 150, np.uint8)
    size = (IMAGE_WIDTH, IMAGE_HEIGHT)
    warped_tag = cv2.warpPerspective(tag_image, warp, size, flags=cv2.INTER_AREA)
    tag_area = cv2.warpPerspective(np.full_like(tag_image, 255), warp, size,
                                   flags=cv2.INTER_NEAREST)
    picture[tag_area > 0] = warped_tag[tag_area > 0]
    return add_noise(cv2.GaussianBlur(picture, (3, 3), 0.8))


def add_noise(picture):
    noisy = picture + random_noise.normal(0, 3, picture.shape)
    return np.clip(noisy, 0, 255).astype(np.uint8)


def expected(rotation, tag_position):
    camera_position = -rotation.T @ np.asarray(tag_position)
    camera_yaw = math.degrees(math.atan2(rotation[2, 0], rotation[2, 2]))
    return camera_position, camera_yaw


def run(path, printed_size, yaw_prior=None):
    tagsize = printed_size * 7.0 / 9.0
    command = [PROGRAM, "--csv", "--tag-size", str(tagsize)]
    if yaw_prior is not None:
        command += ["--yaw-prior", str(yaw_prior)]
    output = subprocess.run(command + [path], capture_output=True, text=True,
                            check=True).stdout
    results = []
    for line in output.strip().splitlines()[1:]:
        fields = line.split(",")
        results.append({"id": int(fields[0]),
                        "position": np.array([float(value) for value in fields[1:4]]),
                        "yaw": float(fields[5]),
                        "ambiguous": fields[8] == "1",
                        "from_prior": fields[9] == "1"})
    return results


failures = []


def check(name, passed, detail):
    print(f"  [{'PASS' if passed else 'FAIL'}] {name}: {detail}")
    if not passed:
        failures.append(name)


def pose_case(temp_dir, name, rotation, tag_position, printed_size, position_limit,
              yaw_limit, picture=None):
    if picture is None:
        picture = render(rotation, np.asarray(tag_position), printed_size)
    path = os.path.join(temp_dir, name + ".png")
    cv2.imwrite(path, picture)
    expected_position, expected_yaw = expected(rotation, tag_position)
    results = run(path, printed_size)
    if len(results) != 1 or results[0]["id"] != 0:
        found_ids = [result["id"] for result in results]
        check(name, False, f"expected exactly tag 0, got {found_ids}")
        return
    position_error = np.linalg.norm(results[0]["position"] - expected_position)
    yaw_error = abs(results[0]["yaw"] - expected_yaw)
    check(name, position_error <= position_limit and yaw_error <= yaw_limit,
          f"position error {position_error * 100:.1f} cm (limit {position_limit * 100:.0f}), "
          f"yaw error {yaw_error:.1f} deg (limit {yaw_limit:.0f})")


def describe(results, expected_position, show_source):
    """One table cell: the error for tag 0, or 'not detected'."""
    tag_zero = [result for result in results if result["id"] == 0]
    if not tag_zero:
        return None, "not detected"
    result = tag_zero[0]
    error = np.linalg.norm(result["position"] - expected_position)
    if show_source:
        source = "prior yaw" if result["from_prior"] else "tag yaw"
        return error, f"{error * 100:6.1f} cm ({source})"
    flag = "AMB" if result["ambiguous"] else "   "
    return error, f"{error * 100:6.1f} cm {flag}"


def main():
    if not os.path.exists(PROGRAM):
        sys.exit(f"Build first: {PROGRAM} not found (run make)")

    straight = rotation_about_vertical(0)
    one_meter_ahead = [0, 0, 1.0]

    with tempfile.TemporaryDirectory() as temp_dir:
        print("Part 1: correctness (10 cm printed tag)")
        pose_case(temp_dir, "straight_1m", straight, one_meter_ahead, 0.10, 0.03, 2)
        pose_case(temp_dir, "yaw30_offset_2m", rotation_about_vertical(30),
                  [0.2, -0.1, 2.0], 0.10, 0.10, 5)
        pose_case(temp_dir, "yaw-20_offset_1.5m", rotation_about_vertical(-20),
                  [-0.3, 0.05, 1.5], 0.10, 0.08, 5)

        # Color picture should work too.
        gray = render(straight, np.array(one_meter_ahead), 0.10)
        color = cv2.merge([gray, (gray * 0.8).astype(np.uint8), gray])
        pose_case(temp_dir, "color_png_1m", straight, one_meter_ahead, 0.10, 0.03, 2,
                  picture=color)

        # So should a 16-bit one.
        gray_16bit = gray.astype(np.uint16) * 257
        pose_case(temp_dir, "gray16_png_1m", straight, one_meter_ahead, 0.10, 0.03, 2,
                  picture=gray_16bit)

        # Just noise, no tag. Should find nothing.
        fake_count = 0
        for noise_number in range(5):
            path = os.path.join(temp_dir, f"noise_{noise_number}.png")
            blank = np.full((IMAGE_HEIGHT, IMAGE_WIDTH), 150, np.uint8)
            cv2.imwrite(path, add_noise(blank))
            fake_count += len(run(path, 0.10))
        check("no_fake_tags_on_noise", fake_count == 0,
              f"{fake_count} fake detection(s) in 5 images")

        print("\nPart 2: range sweep with and without a heading prior")
        print("  Prior = true yaw + 3 deg, a realistic IMU/odometry heading error.")
        print("  Checks: no fake tags; every pose more than 25 cm off is flagged")
        print("  AMB when no prior is given; with a prior, 30 cm tags stay within")
        print("  7% of distance + 5 cm.")
        print(f"  {'tag':>5} {'dist':>4} {'yaw':>4} | {'no prior':<17} | with prior")
        silent_bad = []
        prior_bad = []
        for printed_size in (0.10, 0.30):
            for distance in (1, 2, 3, 4, 5, 6, 7, 8):
                for yaw in (0, 20, -20, 40):
                    rotation = rotation_about_vertical(yaw)
                    tag_position = np.array([0, 0, float(distance)])
                    path = os.path.join(temp_dir, f"sweep_{printed_size}_{distance}_{yaw}.png")
                    cv2.imwrite(path, render(rotation, tag_position, printed_size))
                    expected_position, expected_yaw = expected(rotation, tag_position)
                    label = f"{printed_size * 100:.0f}cm {distance}m {yaw}deg"

                    no_prior = run(path, printed_size)
                    with_prior = run(path, printed_size, yaw_prior=expected_yaw + 3.0)
                    fake_ids = [result["id"] for result in no_prior + with_prior
                                if result["id"] != 0]
                    if fake_ids:
                        failures.append(f"fake tag {fake_ids} in sweep {label}")

                    no_prior_error, no_prior_text = describe(no_prior, expected_position, False)
                    flagged = any(result["id"] == 0 and result["ambiguous"]
                                  for result in no_prior)
                    if no_prior_error is not None and no_prior_error > 0.25 and not flagged:
                        silent_bad.append(label)

                    prior_error, prior_text = describe(with_prior, expected_position, True)
                    if (prior_error is not None and printed_size >= 0.30
                            and prior_error > 0.07 * distance + 0.05):
                        prior_bad.append(label)

                    print(f"  {printed_size * 100:3.0f}cm {distance:3d}m {yaw:4d} | "
                          f"{no_prior_text:<17} | {prior_text}")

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
