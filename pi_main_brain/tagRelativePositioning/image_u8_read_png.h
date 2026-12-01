#ifndef IMAGE_U8_READ_PNG_H
#define IMAGE_U8_READ_PNG_H

#include <apriltag/common/image_u8.h>

// Returns NULL if it fails. Free it with image_u8_destroy().
image_u8_t *image_u8_read_png(const char *filepath);

#endif
