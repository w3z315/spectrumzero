#pragma once
#include <stdint.h>

// Writes an RGB565 image as an 8-bit RGB PNG. Returns 0 on success.
int png_write_rgb565(const char *path, const uint16_t *px, int w, int h);
