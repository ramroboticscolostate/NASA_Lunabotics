#include "image_u8_read_png.h"

#include <png.h>
#include <stdio.h>
#include <stdlib.h>

// Loads any kind of PNG and turns it into plain grayscale.
image_u8_t *image_u8_read_png(const char *filepath)
{
    FILE *png_file = fopen(filepath, "rb");
    if (!png_file) return NULL;

    png_structp png = png_create_read_struct(PNG_LIBPNG_VER_STRING, NULL, NULL, NULL);
    if (!png) {
        fclose(png_file);
        return NULL;
    }

    png_infop info = png_create_info_struct(png);
    if (!info) {
        png_destroy_read_struct(&png, NULL, NULL);
        fclose(png_file);
        return NULL;
    }

    // volatile so we can still free these if libpng bails out.
    image_u8_t *volatile image = NULL;
    png_bytep *volatile rows = NULL;

    if (setjmp(png_jmpbuf(png))) {
        free(rows);
        if (image) image_u8_destroy(image);
        png_destroy_read_struct(&png, &info, NULL);
        fclose(png_file);
        return NULL;
    }

    png_init_io(png, png_file);
    png_read_info(png, info);

    png_byte color_type = png_get_color_type(png, info);
    png_byte bit_depth = png_get_bit_depth(png, info);

    if (bit_depth == 16) png_set_strip_16(png);
    if (color_type == PNG_COLOR_TYPE_PALETTE) png_set_palette_to_rgb(png);
    if (color_type == PNG_COLOR_TYPE_GRAY && bit_depth < 8) png_set_expand_gray_1_2_4_to_8(png);
    if (color_type & PNG_COLOR_MASK_ALPHA) png_set_strip_alpha(png);
    if (color_type == PNG_COLOR_TYPE_RGB || color_type == PNG_COLOR_TYPE_RGB_ALPHA ||
        color_type == PNG_COLOR_TYPE_PALETTE) {
        png_set_rgb_to_gray_fixed(png, 1, -1, -1);
    }

    png_read_update_info(png, info);

    if (png_get_channels(png, info) != 1 || png_get_bit_depth(png, info) != 8) {
        png_destroy_read_struct(&png, &info, NULL);
        fclose(png_file);
        return NULL;
    }

    int width = (int)png_get_image_width(png, info);
    int height = (int)png_get_image_height(png, info);

    image = image_u8_create(width, height);
    rows = (png_bytep *)malloc(sizeof(png_bytep) * height);
    if (!image || !rows) {
        free(rows);
        if (image) image_u8_destroy(image);
        png_destroy_read_struct(&png, &info, NULL);
        fclose(png_file);
        return NULL;
    }

    for (int row = 0; row < height; ++row) {
        rows[row] = image->buf + (size_t)row * image->stride;
    }

    png_read_image(png, rows);
    png_read_end(png, NULL);

    image_u8_t *result = image;
    free(rows);
    png_destroy_read_struct(&png, &info, NULL);
    fclose(png_file);

    return result;
}
