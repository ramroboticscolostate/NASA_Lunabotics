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

static void usage(const char *prog) {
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
	       prog);
}

static int parse_ids(const char *s, int *ids) {
	int n = 0;
	char *copy = strdup(s);
	for (char *tok = strtok(copy, ","); tok && n < MAX_IDS; tok = strtok(NULL, ",")) {
		ids[n++] = atoi(tok);
	}
	free(copy);
	return n;
}

int main(int argc, char **argv) {
	double fx = 0, fy = 0, cx = -1, cy = -1;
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

	static struct option opts[] = {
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

	int c;
	while ((c = getopt_long(argc, argv, "h", opts, NULL)) != -1) {
		switch (c) {
		case 1: fx = atof(optarg); break;
		case 2: fy = atof(optarg); break;
		case 3: cx = atof(optarg); break;
		case 4: cy = atof(optarg); break;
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

	image_u8_t *im = image_u8_read_png(argv[optind]);
	if (im == NULL) {
		fprintf(stderr, "Failed to load png image: %s\n", argv[optind]);
		return 1;
	}

	tag_camera_params_t cam = tag_camera_params_module3(im->width, im->height, tagsize);
	if (fx > 0) cam.fx = fx;
	if (fy > 0) cam.fy = fy; else if (fx > 0) cam.fy = fx;
	if (cx >= 0) cam.cx = cx;
	if (cy >= 0) cam.cy = cy;

	tag_filter_t filter = {
		.max_hamming = max_hamming,
		.min_margin = min_margin,
		.allowed_ids = num_ids > 0 ? ids : NULL,
		.num_allowed_ids = num_ids,
	};

	apriltag_detector_t *td = apriltag_detector_create();
	apriltag_family_t *tf = tag25h9_create();
	apriltag_detector_add_family_bits(td, tf, max_hamming);
	td->nthreads = threads;
	td->quad_decimate = decimate;

	zarray_t *detections = apriltag_detector_detect(td, im);

	if (csv) printf("id,x,y,z,distance,yaw_deg,error,margin,ambiguous,yaw_from_prior\n");
	int rejected = 0;
	for (int i = 0; i < zarray_size(detections); i++) {
		apriltag_detection_t *det;
		zarray_get(detections, i, &det);

		if (!tag_detection_is_valid(det, &filter)) {
			rejected++;
			continue;
		}

		tag_relative_pose_t p;
		if (process_tag_pose(det, &cam, have_prior ? &prior : NULL, &p) != 0) {
			rejected++;
			continue;
		}

		if (csv) {
			printf("%d,%.4f,%.4f,%.4f,%.4f,%.2f,%.3e,%.1f,%d,%d\n",
			       p.id, p.x, p.y, p.z, p.distance, p.yaw_deg, p.error, p.margin,
			       p.ambiguous, p.yaw_from_prior);
		} else {
			printf("Tag %d: camera at [%.3f, %.3f, %.3f] m in tag frame, distance %.3f m, "
			       "yaw %.1f deg, margin %.1f%s%s\n",
			       p.id, p.x, p.y, p.z, p.distance, p.yaw_deg, p.margin,
			       p.ambiguous && !have_prior ? ", AMBIGUOUS" : "",
			       p.yaw_from_prior ? ", yaw from prior" : "");
		}
	}
	if (rejected > 0) fprintf(stderr, "Rejected %d detection(s) by filter\n", rejected);

	apriltag_detections_destroy(detections);
	apriltag_detector_destroy(td);
	tag25h9_destroy(tf);
	image_u8_destroy(im);
	return 0;
}
