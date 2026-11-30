#include "process_tag_pose.h"

#include <math.h>

#include <apriltag/common/matd.h>

tag_camera_params_t tag_camera_params_module3(int width, int height, double tagsize) {
	const double sensor_width_px = 4608.0;
	const double focal_length_mm = 4.74;
	const double pixel_size_mm = 0.0014;
	double focal_length_full_px = focal_length_mm / pixel_size_mm;

	tag_camera_params_t params;
	params.fx = focal_length_full_px * width / sensor_width_px;
	params.fy = params.fx;
	params.cx = width / 2.0;
	params.cy = height / 2.0;
	params.tagsize = tagsize;
	return params;
}

bool tag_detection_is_valid(const apriltag_detection_t *detection, const tag_filter_t *filter) {
	if (detection->hamming > filter->max_hamming) return false;
	if (detection->decision_margin < filter->min_margin) return false;
	if (filter->allowed_ids == NULL) return true;
	for (int id_index = 0; id_index < filter->num_allowed_ids; id_index++) {
		if (filter->allowed_ids[id_index] == detection->id) return true;
	}
	return false;
}

// Which way the camera is pointing, seen from the tag.
static double camera_yaw_deg(const matd_t *rotation) {
	return atan2(MATD_EL(rotation, 2, 0), MATD_EL(rotation, 2, 2)) * 180.0 / M_PI;
}

// first - second, kept between -180 and 180.
static double angle_diff_deg(double first_deg, double second_deg) {
	double wrapped = fmod(first_deg - second_deg + 180.0, 360.0);
	if (wrapped < 0) wrapped += 360.0;
	return wrapped - 180.0;
}

// Turn around the vertical axis.
static matd_t *rotation_about_vertical(double angle_deg) {
	double angle_rad = angle_deg * M_PI / 180.0;
	double cosine = cos(angle_rad), sine = sin(angle_rad);
	return matd_create_data(3, 3, (double[]) { cosine, 0, sine, 0, 1, 0, -sine, 0, cosine });
}

int process_tag_pose(apriltag_detection_t *detection, const tag_camera_params_t *camera,
                     const tag_yaw_prior_t *prior, tag_relative_pose_t *out) {
	apriltag_detection_info_t info;
	info.det = detection;
	info.tagsize = camera->tagsize;
	info.fx = camera->fx;
	info.fy = camera->fy;
	info.cx = camera->cx;
	info.cy = camera->cy;

	// The library gives up to two answers. Sometimes there's only one.
	double first_error = HUGE_VAL, second_error = HUGE_VAL;
	apriltag_pose_t first_pose = { 0 }, second_pose = { 0 };
	estimate_tag_pose_orthogonal_iteration(&info, &first_error, &first_pose,
	                                       &second_error, &second_pose, 50);
	if (first_pose.R == NULL) {
		if (second_pose.R) {
			matd_destroy(second_pose.R);
			matd_destroy(second_pose.t);
		}
		return -1;
	}
	bool has_second_pose = second_pose.R != NULL;

	apriltag_pose_t *best_pose = &first_pose;
	apriltag_pose_t *other_pose = has_second_pose ? &second_pose : NULL;
	double best_error = first_error, other_error = second_error;
	if (has_second_pose && second_error < first_error) {
		best_pose = &second_pose;
		other_pose = &first_pose;
		best_error = second_error;
		other_error = first_error;
	}

	// Small tags in the image give shaky angles.
	double edge_length_sum = 0;
	for (int corner = 0; corner < 4; corner++) {
		int next_corner = (corner + 1) % 4;
		edge_length_sum += hypot(detection->p[next_corner][0] - detection->p[corner][0],
		                         detection->p[next_corner][1] - detection->p[corner][1]);
	}
	out->tag_px = edge_length_sum / 4.0;

	out->ambiguity_ratio = has_second_pose && best_error > 0 ? other_error / best_error : INFINITY;
	out->ambiguous = (has_second_pose && out->ambiguity_ratio < TAG_AMBIGUITY_RATIO) ||
	                 out->tag_px < TAG_MIN_PX_FOR_YAW;
	out->yaw_from_prior = false;

	// Pick the answer that matches the IMU heading.
	apriltag_pose_t *chosen_pose = best_pose;
	double chosen_error = best_error;
	if (prior && other_pose) {
		double best_off_by = fabs(angle_diff_deg(camera_yaw_deg(best_pose->R), prior->yaw_deg));
		double other_off_by = fabs(angle_diff_deg(camera_yaw_deg(other_pose->R), prior->yaw_deg));
		if (other_off_by < best_off_by) {
			chosen_pose = other_pose;
			chosen_error = other_error;
		}
	}

	// Still way off from the IMU? Keep the distance from the tag but use
	// the IMU's heading.
	matd_t *rotation = matd_copy(chosen_pose->R);
	if (prior) {
		double tag_yaw = camera_yaw_deg(rotation);
		double yaw_gap = angle_diff_deg(tag_yaw, prior->yaw_deg);
		if (fabs(yaw_gap) > prior->tol_deg) {
			matd_t *correction = rotation_about_vertical(yaw_gap);
			matd_t *corrected_rotation = matd_multiply(rotation, correction);
			matd_destroy(correction);
			matd_destroy(rotation);
			rotation = corrected_rotation;
			out->yaw_from_prior = true;
		}
	}

	// The library says where the tag is from the camera. Flip it around
	// to get where the camera is from the tag.
	matd_t *rotation_inverse = matd_transpose(rotation);
	matd_t *flipped_position = matd_multiply(rotation_inverse, chosen_pose->t);

	out->id = detection->id;
	out->x = -MATD_EL(flipped_position, 0, 0);
	out->y = -MATD_EL(flipped_position, 1, 0);
	out->z = -MATD_EL(flipped_position, 2, 0);
	out->distance = sqrt(out->x * out->x + out->y * out->y + out->z * out->z);
	out->yaw_deg = camera_yaw_deg(rotation);
	out->error = chosen_error;
	out->margin = detection->decision_margin;

	matd_destroy(rotation);
	matd_destroy(rotation_inverse);
	matd_destroy(flipped_position);
	matd_destroy(first_pose.R);
	matd_destroy(first_pose.t);
	if (has_second_pose) {
		matd_destroy(second_pose.R);
		matd_destroy(second_pose.t);
	}
	return 0;
}
