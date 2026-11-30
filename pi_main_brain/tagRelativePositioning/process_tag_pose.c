#include "process_tag_pose.h"

#include <math.h>

#include <apriltag/common/matd.h>

tag_camera_params_t tag_camera_params_module3(int width, int height, double tagsize) {
	const double sensor_width_px = 4608.0;
	const double focal_mm = 4.74;
	const double pixel_mm = 0.0014;
	double f_full = focal_mm / pixel_mm;

	tag_camera_params_t p;
	p.fx = f_full * width / sensor_width_px;
	p.fy = p.fx;
	p.cx = width / 2.0;
	p.cy = height / 2.0;
	p.tagsize = tagsize;
	return p;
}

bool tag_detection_is_valid(const apriltag_detection_t *det, const tag_filter_t *filter) {
	if (det->hamming > filter->max_hamming) return false;
	if (det->decision_margin < filter->min_margin) return false;
	if (filter->allowed_ids == NULL) return true;
	for (int i = 0; i < filter->num_allowed_ids; i++) {
		if (filter->allowed_ids[i] == det->id) return true;
	}
	return false;
}

// Which way the camera is pointing, seen from the tag.
static double camera_yaw_deg(const matd_t *R) {
	return atan2(MATD_EL(R, 2, 0), MATD_EL(R, 2, 2)) * 180.0 / M_PI;
}

// a - b, kept between -180 and 180.
static double angle_diff_deg(double a, double b) {
	double d = fmod(a - b + 180.0, 360.0);
	if (d < 0) d += 360.0;
	return d - 180.0;
}

// Turn around the vertical axis.
static matd_t *rot_y(double deg) {
	double a = deg * M_PI / 180.0;
	double c = cos(a), s = sin(a);
	return matd_create_data(3, 3, (double[]) { c, 0, s, 0, 1, 0, -s, 0, c });
}

int process_tag_pose(apriltag_detection_t *det, const tag_camera_params_t *cam,
                     const tag_yaw_prior_t *prior, tag_relative_pose_t *out) {
	apriltag_detection_info_t info;
	info.det = det;
	info.tagsize = cam->tagsize;
	info.fx = cam->fx;
	info.fy = cam->fy;
	info.cx = cam->cx;
	info.cy = cam->cy;

	// The library gives up to two answers. Sometimes there's only one.
	double err1 = HUGE_VAL, err2 = HUGE_VAL;
	apriltag_pose_t pose1 = { 0 }, pose2 = { 0 };
	estimate_tag_pose_orthogonal_iteration(&info, &err1, &pose1, &err2, &pose2, 50);
	if (pose1.R == NULL) {
		if (pose2.R) {
			matd_destroy(pose2.R);
			matd_destroy(pose2.t);
		}
		return -1;
	}
	bool have2 = pose2.R != NULL;

	apriltag_pose_t *best = &pose1, *other = have2 ? &pose2 : NULL;
	double best_err = err1, other_err = err2;
	if (have2 && err2 < err1) {
		best = &pose2; other = &pose1;
		best_err = err2; other_err = err1;
	}

	// Small tags in the image give shaky angles.
	double edge_sum = 0;
	for (int i = 0; i < 4; i++) {
		int j = (i + 1) % 4;
		edge_sum += hypot(det->p[j][0] - det->p[i][0], det->p[j][1] - det->p[i][1]);
	}
	out->tag_px = edge_sum / 4.0;

	out->ambiguity_ratio = have2 && best_err > 0 ? other_err / best_err : INFINITY;
	out->ambiguous = (have2 && out->ambiguity_ratio < TAG_AMBIGUITY_RATIO) ||
	                 out->tag_px < TAG_MIN_PX_FOR_YAW;
	out->yaw_from_prior = false;

	// Pick the answer that matches the IMU heading.
	apriltag_pose_t *chosen = best;
	double chosen_err = best_err;
	if (prior && other) {
		double d_best = fabs(angle_diff_deg(camera_yaw_deg(best->R), prior->yaw_deg));
		double d_other = fabs(angle_diff_deg(camera_yaw_deg(other->R), prior->yaw_deg));
		if (d_other < d_best) {
			chosen = other;
			chosen_err = other_err;
		}
	}

	// Still way off from the IMU? Keep the distance from the tag but use
	// the IMU's heading.
	matd_t *R = matd_copy(chosen->R);
	if (prior) {
		double yaw = camera_yaw_deg(R);
		double diff = angle_diff_deg(yaw, prior->yaw_deg);
		if (fabs(diff) > prior->tol_deg) {
			matd_t *corr = rot_y(diff);
			matd_t *R2 = matd_multiply(R, corr);
			matd_destroy(corr);
			matd_destroy(R);
			R = R2;
			out->yaw_from_prior = true;
		}
	}

	// The library says where the tag is from the camera. Flip it around
	// to get where the camera is from the tag.
	matd_t *Rt = matd_transpose(R);
	matd_t *Rt_t = matd_multiply(Rt, chosen->t);

	out->id = det->id;
	out->x = -MATD_EL(Rt_t, 0, 0);
	out->y = -MATD_EL(Rt_t, 1, 0);
	out->z = -MATD_EL(Rt_t, 2, 0);
	out->distance = sqrt(out->x * out->x + out->y * out->y + out->z * out->z);
	out->yaw_deg = camera_yaw_deg(R);
	out->error = chosen_err;
	out->margin = det->decision_margin;

	matd_destroy(R);
	matd_destroy(Rt);
	matd_destroy(Rt_t);
	matd_destroy(pose1.R);
	matd_destroy(pose1.t);
	if (have2) {
		matd_destroy(pose2.R);
		matd_destroy(pose2.t);
	}
	return 0;
}
