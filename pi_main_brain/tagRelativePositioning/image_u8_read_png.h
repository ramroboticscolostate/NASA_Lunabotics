#ifndef IMAGE_U8_READ_PNG_H
#define IMAGE_U8_READ_PNG_H

#include <apriltag/common/image_u8.h>

// Load a PNG as an 8-bit grayscale image for the AprilTag detector.
// Returns NULL on failure. Free with image_u8_destroy().
image_u8_t *image_u8_read_png(const char *filepath);

#endif
