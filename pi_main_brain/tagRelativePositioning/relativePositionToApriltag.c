#include <stdio.h>
#include <stdlib.h>

#include <apriltag/apriltag.h>
#include <apriltag/apriltag_pose.h>
#include <apriltag/common/zarray.h>
#include <apriltag/tag25h9.h>

#include "image_u8_read_png.h"
#include "process_tag_pose.h"

int main(int argc, char **argv) {
	if (argc < 2) {
		printf("Usage: %s <grayscale_png_with_apriltags>\n", argv[0]);
		return 1;
	}

	image_u8_t *im = image_u8_read_png(argv[1]);

	if (im == NULL) {
		fprintf(stderr, "Failed to load png image.\n");
		exit(1);
	}

	apriltag_detector_t *td = apriltag_detector_create();
	apriltag_family_t *tf = tag25h9_create();
	apriltag_detector_add_family(td, tf);
	zarray_t *detections = apriltag_detector_detect(td, im);

	for (int i = 0; i < zarray_size(detections); i++) {
		apriltag_detection_t *det;

		// putting each detection into the above variable in turn
		zarray_get(detections, i, &det);

		// printing camera location relative to tag
		apriltag_pose_t pose;
		process_tag_pose(det, &pose);
	}

	// Cleanup.
	apriltag_detections_destroy(detections);
	apriltag_detector_destroy(td);
}
