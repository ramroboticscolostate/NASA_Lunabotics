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

	image_u8_t* im = image_u8_read_png(argv[1]);

	if (im == NULL) {
		fprintf(stderr, "Failed to load png image: %s\n", argv[1]);
		return 1;
	}

	apriltag_detector_t *td = apriltag_detector_create();
	apriltag_family_t *tf = tag25h9_create();
	apriltag_detector_add_family(td, tf);
	td->nthreads = 4;
	zarray_t *detections = apriltag_detector_detect(td, im);

	for (int i = 0; i < zarray_size(detections); i++) {
		apriltag_detection_t *det;
		zarray_get(detections, i, &det);
		printf("Tag id %d at (%.1f, %.1f) px, hamming %d, margin %.1f\n",
		       det->id, det->c[0], det->c[1], det->hamming, det->decision_margin);
	}

	apriltag_detections_destroy(detections);
	apriltag_detector_destroy(td);
	tag25h9_destroy(tf);
	image_u8_destroy(im);
	return 0;
}
