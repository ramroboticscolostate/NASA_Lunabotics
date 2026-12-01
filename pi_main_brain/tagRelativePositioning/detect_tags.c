// Lists every tag it sees, fakes included, with their scores.
#include <stdio.h>
#include <stdlib.h>

#include <apriltag/apriltag.h>
#include <apriltag/common/zarray.h>
#include <apriltag/tag25h9.h>

#include "image_u8_read_png.h"

int main(int argc, char** argv){
	if(argc < 2){
		printf("usage: %s <image.png>\n", argv[0]);
		return 1;
	}

	image_u8_t* image = image_u8_read_png(argv[1]);

	if (image == NULL) {
		fprintf(stderr, "Failed to load png image: %s\n", argv[1]);
		return 1;
	}

	apriltag_detector_t *detector = apriltag_detector_create();
	apriltag_family_t *tag_family = tag25h9_create();
	apriltag_detector_add_family(detector, tag_family);
	detector->nthreads = 4;
	zarray_t *detections = apriltag_detector_detect(detector, image);

	for (int detection_index = 0; detection_index < zarray_size(detections); detection_index++) {
		apriltag_detection_t *detection;
		zarray_get(detections, detection_index, &detection);
		printf("Tag id %d at (%.1f, %.1f) px, hamming %d, margin %.1f\n",
		       detection->id, detection->c[0], detection->c[1],
		       detection->hamming, detection->decision_margin);
	}

	apriltag_detections_destroy(detections);
	apriltag_detector_destroy(detector);
	tag25h9_destroy(tag_family);
	image_u8_destroy(image);
	return 0;
}
