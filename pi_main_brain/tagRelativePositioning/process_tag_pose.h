#ifndef PROCESS_TAG_POSE_H
#define PROCESS_TAG_POSE_H

#include <stdbool.h>

#include <apriltag/apriltag.h>
#include <apriltag/apriltag_pose.h>

typedef struct {
	double fx, fy;   // focal length (px)
	double cx, cy;   // image center (px)
	double tagsize;  // black square size (m)
} tag_camera_params_t;

// Rough Pi Camera Module 3 numbers from the datasheet. Swap in real
// calibration values once we have them.
tag_camera_params_t tag_camera_params_module3(int width, int height, double tagsize);

typedef struct {
	int max_hamming;          // bit errors allowed
	double min_margin;        // fake tags score really low here
	const int *allowed_ids;   // NULL = any ID
	int num_allowed_ids;
} tag_filter_t;

bool tag_detection_is_valid(const apriltag_detection_t *detection, const tag_filter_t *filter);

// Where the camera is, measured from the tag.
// Facing the tag: x is right, y is down, z goes into the tag,
// so a camera in front of the tag has negative z.
typedef struct {
	int id;
	double x, y, z;      // meters
	double distance;     // meters
	double yaw_deg;      // 0 = looking straight at the tag
	double error;
	double margin;
	double ambiguity_ratio;
	double tag_px;       // tag size in the image
	bool ambiguous;      // left/right might be flipped, distance is still fine
	bool yaw_from_prior; // we used the IMU heading instead of the tag's
} tag_relative_pose_t;

// From far away a single tag can't tell if you're on its left or right.
// Pass the heading we expect (from the IMU) and we'll pick the right one.
typedef struct {
	double yaw_deg;
	double tol_deg;  // if the tag disagrees by more than this, trust the IMU
} tag_yaw_prior_t;

// Picked from the synthetic tests.
#define TAG_AMBIGUITY_RATIO 10.0
#define TAG_MIN_PX_FOR_YAW 80.0

// prior can be NULL. Returns 0 if it worked.
int process_tag_pose(apriltag_detection_t *detection, const tag_camera_params_t *camera,
                     const tag_yaw_prior_t *prior, tag_relative_pose_t *out);

#endif
