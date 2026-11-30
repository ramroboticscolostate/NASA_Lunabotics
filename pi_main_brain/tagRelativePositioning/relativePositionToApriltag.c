// Finds tags in a picture and prints where the camera is from each one.
#include <getopt.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <apriltag/apriltag.h>
#include <apriltag/common/zarray.h>
#include <apriltag/tag25h9.h>

#include "image_u8_read_png.h"
#include "process_tag_pose.h"

#define MAX_IDS 64

static void usage(const char *program_name) {
	printf("Usage: %s [options] <image.png>\n"
	       "\n"
	       "Camera (defaults: Pi Camera Module 3 datasheet values scaled to the image size;\n"
	       "replace with calibration results):\n"
	       "  --fx N --fy N        focal length in pixels\n"
	       "  --cx N --cy N        principal point in pixels\n"
	       "  --tag-size M         black-square edge length in meters (default 0.0778,\n"
	       "                       i.e. a 10 cm printed tag25h9 including its white border)\n"
	       "\n"
	       "Filtering:\n"
	       "  --ids 0,1,2          only accept these tag IDs (default: any)\n"
	       "  --min-margin N       minimum decision_margin (default 25)\n"
	       "  --max-hamming N      bit errors allowed, 0 or 1 (default 1)\n"
	       "\n"
	       "Heading prior (resolves the mirror-pose ambiguity of a single tag):\n"
	       "  --yaw-prior DEG      expected camera yaw in the tag frame, e.g. from IMU/odometry\n"
	       "  --yaw-tol DEG        use the prior's yaw when the tag's yaw differs by more\n"
	       "                       than this (default 5)\n"
	       "\n"
	       "Detector:\n"
	       "  --threads N          worker threads (default 4, one per Pi 4B core)\n"
	       "  --decimate N         quad_decimate (default 2.0)\n"
	       "\n"
	       "Output:\n"
	       "  --csv                print id,x,y,z,distance,yaw_deg,error,margin,\n"
	       "                       ambiguous,yaw_from_prior\n"
	       "\n"
	       "A result marked AMBIGUOUS (no prior given) may be the mirror image of the\n"
	       "true pose: distance is reliable, sideways position and yaw are not.\n",
	       program_name);
}

static int parse_ids(const char *id_list, int *ids) {
	int id_count = 0;
	char *list_copy = strdup(id_list);
	for (char *token = strtok(list_copy, ","); token && id_count < MAX_IDS; token = strtok(NULL, ",")) {
		ids[id_count++] = atoi(token);
	}
	free(list_copy);
	return id_count;
}

int main(int argc, char **argv) {
	double focal_x_px = 0, focal_y_px = 0, center_x_px = -1, center_y_px = -1;
	double tagsize = (9.0 - 2.0) / 9.0 * 0.10;
	int ids[MAX_IDS];
	int num_ids = 0;
	double min_margin = 25.0;
	int max_hamming = 1;
	int threads = 4;
	double decimate = 2.0;
	int csv = 0;
	int have_prior = 0;
	tag_yaw_prior_t prior = { .yaw_deg = 0.0, .tol_deg = 5.0 };

	static struct option options[] = {
		{ "fx", required_argument, 0, 1 },
		{ "fy", required_argument, 0, 2 },
		{ "cx", required_argument, 0, 3 },
		{ "cy", required_argument, 0, 4 },
		{ "tag-size", required_argument, 0, 5 },
		{ "ids", required_argument, 0, 6 },
		{ "min-margin", required_argument, 0, 7 },
		{ "max-hamming", required_argument, 0, 8 },
		{ "threads", required_argument, 0, 9 },
		{ "decimate", required_argument, 0, 10 },
		{ "csv", no_argument, 0, 11 },
		{ "yaw-prior", required_argument, 0, 12 },
		{ "yaw-tol", required_argument, 0, 13 },
		{ "help", no_argument, 0, 'h' },
		{ 0, 0, 0, 0 }
	};

	int option;
	while ((option = getopt_long(argc, argv, "h", options, NULL)) != -1) {
		switch (option) {
		case 1: focal_x_px = atof(optarg); break;
		case 2: focal_y_px = atof(optarg); break;
		case 3: center_x_px = atof(optarg); break;
		case 4: center_y_px = atof(optarg); break;
		case 5: tagsize = atof(optarg); break;
		case 6: num_ids = parse_ids(optarg, ids); break;
		case 7: min_margin = atof(optarg); break;
		case 8: max_hamming = atoi(optarg); break;
		case 9: threads = atoi(optarg); break;
		case 10: decimate = atof(optarg); break;
		case 11: csv = 1; break;
		case 12: prior.yaw_deg = atof(optarg); have_prior = 1; break;
		case 13: prior.tol_deg = atof(optarg); break;
		case 'h': usage(argv[0]); return 0;
		default: usage(argv[0]); return 1;
		}
	}

	if (optind >= argc) {
		usage(argv[0]);
		return 1;
	}
	if (max_hamming < 0 || max_hamming > 1) {
		fprintf(stderr, "--max-hamming must be 0 or 1\n");
		return 1;
	}

	image_u8_t *image = image_u8_read_png(argv[optind]);
	if (image == NULL) {
		fprintf(stderr, "Failed to load png image: %s\n", argv[optind]);
		return 1;
	}

	tag_camera_params_t camera = tag_camera_params_module3(image->width, image->height, tagsize);
	if (focal_x_px > 0) camera.fx = focal_x_px;
	if (focal_y_px > 0) camera.fy = focal_y_px; else if (focal_x_px > 0) camera.fy = focal_x_px;
	if (center_x_px >= 0) camera.cx = center_x_px;
	if (center_y_px >= 0) camera.cy = center_y_px;

	tag_filter_t filter = {
		.max_hamming = max_hamming,
		.min_margin = min_margin,
		.allowed_ids = num_ids > 0 ? ids : NULL,
		.num_allowed_ids = num_ids,
	};

	apriltag_detector_t *detector = apriltag_detector_create();
	apriltag_family_t *tag_family = tag25h9_create();
	apriltag_detector_add_family_bits(detector, tag_family, max_hamming);
	detector->nthreads = threads;
	detector->quad_decimate = decimate;

	zarray_t *detections = apriltag_detector_detect(detector, image);

	if (csv) printf("id,x,y,z,distance,yaw_deg,error,margin,ambiguous,yaw_from_prior\n");
	int rejected = 0;
	for (int detection_index = 0; detection_index < zarray_size(detections); detection_index++) {
		apriltag_detection_t *detection;
		zarray_get(detections, detection_index, &detection);

		if (!tag_detection_is_valid(detection, &filter)) {
			rejected++;
			continue;
		}

		tag_relative_pose_t pose;
		if (process_tag_pose(detection, &camera, have_prior ? &prior : NULL, &pose) != 0) {
			rejected++;
			continue;
		}

		if (csv) {
			printf("%d,%.4f,%.4f,%.4f,%.4f,%.2f,%.3e,%.1f,%d,%d\n",
			       pose.id, pose.x, pose.y, pose.z, pose.distance, pose.yaw_deg,
			       pose.error, pose.margin, pose.ambiguous, pose.yaw_from_prior);
		} else {
			printf("Tag %d: camera at [%.3f, %.3f, %.3f] m in tag frame, distance %.3f m, "
			       "yaw %.1f deg, margin %.1f%s%s\n",
			       pose.id, pose.x, pose.y, pose.z, pose.distance, pose.yaw_deg, pose.margin,
			       pose.ambiguous && !have_prior ? ", AMBIGUOUS" : "",
			       pose.yaw_from_prior ? ", yaw from prior" : "");
		}
	}
	if (rejected > 0) fprintf(stderr, "Rejected %d detection(s) by filter\n", rejected);

	apriltag_detections_destroy(detections);
	apriltag_detector_destroy(detector);
	tag25h9_destroy(tag_family);
	image_u8_destroy(image);
	return 0;
}
