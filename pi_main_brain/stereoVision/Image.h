#ifndef IMAGE_H
#define IMAGE_H

typedef struct {
	int w, h;
	unsigned char *px;   /* w*h, 8-bit grayscale */
} Image;

#endif
