#include "bitmap.h"
#include "piff.h"
#include "../core/bytes.h"

#define TAG_BMAP PIFF_TAG('B', 'M', 'A', 'P')
#define TAG_BMHD PIFF_TAG('B', 'M', 'H', 'D')
#define TAG_DATA PIFF_TAG('D', 'A', 'T', 'A')
#define TAG_MIP PIFF_TAG(' ', 'M', 'I', 'P')
#define TAG_MPHD PIFF_TAG('M', 'P', 'H', 'D')
#define TAG_CMAP PIFF_TAG('C', 'M', 'A', 'P')

static bool unwrap(const uint8_t **data, size_t *size, uint32_t tag)
{
    PiffChunk c;
    if (!piff_find(*data, *size, tag, &c))
        return false;
    *data = c.data;
    *size = c.size;
    return true;
}

bool bitmap_parse(const uint8_t *data, size_t size, bool is_file, Bitmap *out)
{
    if (is_file && !unwrap(&data, &size, TAG_BMAP))
        return false;
    PiffChunk hd, px;
    if (!piff_find(data, size, TAG_BMHD, &hd) || hd.size < 13)
        return false;
    if (!piff_find(data, size, TAG_DATA, &px))
        return false;
    out->format = hd.data[0];
    out->width = rd_u32(hd.data + 1);
    out->height = rd_u32(hd.data + 5);
    out->stride = rd_u32(hd.data + 9);
    out->pixels = px.data;
    PiffChunk cm;
    if (piff_find(data, size, TAG_CMAP, &cm)) {
        out->cmap = cm.data;
        out->ncolors = cm.size / 4;
    } else {
        out->cmap = NULL;
        out->ncolors = 0;
    }
    return (uint64_t)out->stride * out->height <= px.size;
}

bool mip_parse(const uint8_t *data, size_t size, bool is_file, Mip *out)
{
    if (is_file && !unwrap(&data, &size, TAG_MIP))
        return false;
    PiffIter it;
    PiffChunk c;
    const uint8_t *cmap = NULL;
    uint32_t ncolors = 0;
    out->levels = 0;
    piff_iter_init(&it, data, size);
    while (piff_next(&it, &c)) {
        if (c.tag == TAG_CMAP) {
            cmap = c.data;
            ncolors = c.size / 4;
        } else if (c.tag == TAG_MPHD && c.size >= 9) {
            out->format = c.data[0];
            out->log2w = rd_u32(c.data + 1);
            out->log2h = rd_u32(c.data + 5);
        } else if (c.tag == TAG_BMAP && out->levels < MIP_MAX_LEVELS) {
            Bitmap *bm = &out->level[out->levels];
            if (!bitmap_parse(c.data, c.size, false, bm))
                return false;
            if (!bm->cmap) {
                bm->cmap = cmap;
                bm->ncolors = ncolors;
            }
            out->levels++;
        }
    }
    return out->levels > 0;
}

static void palette_rgba(const Bitmap *bm, uint32_t index, uint8_t *o)
{
    if (!bm->cmap || index >= bm->ncolors) {
        o[0] = o[1] = o[2] = (uint8_t)(index * 17);
        o[3] = 255;
        return;
    }
    uint32_t c = rd_u32(bm->cmap + index * 4);
    o[0] = (uint8_t)(c >> 16);
    o[1] = (uint8_t)(c >> 8);
    o[2] = (uint8_t)c;
    o[3] = bm->format == BMFMT_I4A ? (uint8_t)(c >> 24) : 255;
}

bool bitmap_to_rgba(const Bitmap *bm, uint8_t *rgba)
{
    for (uint32_t y = 0; y < bm->height; y++) {
        const uint8_t *row = bm->pixels + (size_t)y * bm->stride;
        uint8_t *o = rgba + (size_t)y * bm->width * 4;
        for (uint32_t x = 0; x < bm->width; x++, o += 4) {
            if (bm->format == BMFMT_I4 || bm->format == BMFMT_I4A) {
                uint8_t b = row[x >> 1];
                palette_rgba(bm, (x & 1) ? (b >> 4) : (b & 15), o);
                continue;
            }
            if (bm->format == BMFMT_I8) {
                palette_rgba(bm, row[x], o);
                continue;
            }
            uint16_t p = rd_u16(row + x * 2);
            switch (bm->format) {
            case BMFMT_RGB565:
                o[0] = (uint8_t)(((p >> 11) & 31) * 255 / 31);
                o[1] = (uint8_t)(((p >> 5) & 63) * 255 / 63);
                o[2] = (uint8_t)((p & 31) * 255 / 31);
                o[3] = 255;
                break;
            case BMFMT_ARGB4444:
                o[0] = (uint8_t)(((p >> 8) & 15) * 17);
                o[1] = (uint8_t)(((p >> 4) & 15) * 17);
                o[2] = (uint8_t)((p & 15) * 17);
                o[3] = (uint8_t)((p >> 12) * 17);
                break;
            default:
                return false;
            }
        }
    }
    return true;
}
