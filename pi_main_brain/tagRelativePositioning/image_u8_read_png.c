#include "image_u8_read_png.h"

#include <png.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

image_u8_t *image_u8_read_png(const char *filepath)
{
    FILE *fp = fopen(filepath, "rb");
    if (!fp) return NULL;

    png_structp png = png_create_read_struct(PNG_LIBPNG_VER_STRING, NULL, NULL, NULL);
    if (!png) {
        fclose(fp);
        return NULL;
    }

    png_infop info = png_create_info_struct(png);
    if (!info) {
        png_destroy_read_struct(&png, NULL, NULL);
        fclose(fp);
        return NULL;
    }

    if (setjmp(png_jmpbuf(png))) {
        png_destroy_read_struct(&png, &info, NULL);
        fclose(fp);
        return NULL;
    }

    png_init_io(png, fp);
    png_read_info(png, info);

    png_byte color_type = png_get_color_type(png, info);
    png_byte bit_depth = png_get_bit_depth(png, info);

    if (bit_depth == 16) png_set_strip_16(png);
    if (color_type == PNG_COLOR_TYPE_PALETTE) png_set_palette_to_rgb(png);
    if (color_type == PNG_COLOR_TYPE_RGB && bit_depth < 8) png_set_expand_gray_1_2_4_to_8(png);
    if (png_get_valid(png, info, PNG_INFO_tRNS)) png_set_tRNS_to_alpha(png);

    if (color_type == PNG_COLOR_TYPE_RGB || color_type == PNG_COLOR_TYPE_PALETTE) png_set_filler(png, 0xFF, PNG_FILLER_AFTER);

    png_read_update_info(png, info);

    int width = (int)png_get_image_width(png, info);
    int height = (int)png_get_image_height(png, info);
    size_t rowbytes = png_get_rowbytes(png, info);
    unsigned bpp = png_get_channels(png, info) * png_get_bit_depth(png, info) / 8;

    // Read the decoded PNG into a temporary buffer (may hold several
    // channels per pixel).
    uint8_t *raw = (uint8_t *)malloc(rowbytes * height);
    png_bytep *rows = (png_bytep *)malloc(sizeof(png_bytep) * height);
    for (int y = 0; y < height; ++y) {
        rows[y] = (png_bytep)(raw + y * rowbytes);
    }

    png_read_image(png, rows);

    // The stock libapriltag image_u8_t has const width/height/stride, so it
    // must be allocated by the library. Copy the first channel of each pixel
    // into it as the gray value.
    image_u8_t *img = image_u8_create(width, height);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            img->buf[y * img->stride + x] = rows[y][x * bpp];
        }
    }

    free(rows);
    free(raw);
    png_destroy_read_struct(&png, &info, NULL);
    fclose(fp);

    return img;
}
