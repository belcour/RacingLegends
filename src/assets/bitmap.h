#ifndef GPL_ASSETS_BITMAP_H
#define GPL_ASSETS_BITMAP_H

/* BMAP (.pbf, and the levels inside MIP) and MIP (.mip, and the MIP inside .srb).
 *
 * BMHD payload (14 bytes): u8 format, u32 width, u32 height, u32 stride (bytes), u8 unk.
 * MPHD payload (18 bytes): u8 format, u32 log2w, u32 log2h, u8 unk[3..], ... levels.
 * Pixel formats:
 *   0 = 4-bit indexed, 1 = 8-bit indexed, 2 = 4-bit indexed with palette alpha,
 *   3 = RGB565, 5 = ARGB4444.
 * Indexed formats use a CMAP chunk (u32 0xAARRGGBB entries) stored in the MIP or BMAP. */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

enum {
    BMFMT_I4 = 0,
    BMFMT_I8 = 1,
    BMFMT_I4A = 2,
    BMFMT_RGB565 = 3,
    BMFMT_ARGB4444 = 5,
};

typedef struct Bitmap {
    uint8_t format;
    uint32_t width, height, stride;
    const uint8_t *pixels; /* points into the source buffer */
    const uint8_t *cmap;   /* palette for indexed formats (NULL if none) */
    uint32_t ncolors;
} Bitmap;

#define MIP_MAX_LEVELS 16

typedef struct Mip {
    uint8_t format;
    uint32_t log2w, log2h;
    int levels;
    Bitmap level[MIP_MAX_LEVELS];
} Mip;

/* `data` points at a BMAP chunk payload (or a whole .pbf file when is_file is true). */
bool bitmap_parse(const uint8_t *data, size_t size, bool is_file, Bitmap *out);
bool mip_parse(const uint8_t *data, size_t size, bool is_file, Mip *out);

/* Convert to tightly packed RGBA8 (caller provides width*height*4 bytes). */
bool bitmap_to_rgba(const Bitmap *bm, uint8_t *rgba);

#endif
