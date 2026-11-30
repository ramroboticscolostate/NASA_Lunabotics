#include "process_tag_pose.h"

#include <stdio.h>

void process_tag_pose(apriltag_detection_t *det, apriltag_pose_t *pose) {
	apriltag_detection_info_t info;
	info.det = det;
	info.tagsize = (9.0-2.0)/9.0/10.0; // meters

	// pixels
	int horizontal_resolution = 1024;
	int vertical_resolution = horizontal_resolution;

	/* specs for a Raspberry Pi Camera Module 3 Standard */
	info.fx = 995.56;
	info.fy = info.fx;
	info.cx = horizontal_resolution/2.0;
	info.cy = vertical_resolution/2.0;

	// Estimate pose
	estimate_tag_pose(&info, pose);

	// pose->R and pose->t give the tag's pose in the camera frame.
	// Invert the rigid transform to get the camera's position in the
	// tag frame: t_camera = -R^T * t_tag
	matd_t *Rt = matd_transpose(pose->R);
	matd_t *t_camera_in_tag = matd_scale(matd_multiply(Rt, pose->t), -1.0);

	printf("Tag %d: camera position relative to tag: [%.3f, %.3f, %.3f] m, distance: %.3f m\n",
		det->id,
		MATD_EL(t_camera_in_tag, 0, 0),
		MATD_EL(t_camera_in_tag, 1, 0),
		MATD_EL(t_camera_in_tag, 2, 0),
		matd_vec_mag(t_camera_in_tag));

	matd_destroy(Rt);
	matd_destroy(t_camera_in_tag);
	matd_destroy(pose->R);
	matd_destroy(pose->t);
}
