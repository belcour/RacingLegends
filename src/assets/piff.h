#ifndef GPL_ASSETS_PIFF_H
#define GPL_ASSETS_PIFF_H

/* PIFF: Papyrus IFF. Each chunk is { u32 tag; u32 version; u32 size; u8 data[size]; }.
 * The tag is the little-endian u32 of an MSVC multi-character constant, so the file bytes
 * "PAMB" are the tag 'BMAP'. Container chunks hold child chunks in their payload. */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define PIFF_TAG(a, b, c, d) \
    (((uint32_t)(a) << 24) | ((uint32_t)(b) << 16) | ((uint32_t)(c) << 8) | (uint32_t)(d))

typedef struct PiffChunk {
    uint32_t tag;
    uint32_t version;
    uint32_t size;
    const uint8_t *data; /* payload */
} PiffChunk;

typedef struct PiffIter {
    const uint8_t *p, *end;
} PiffIter;

void piff_iter_init(PiffIter *it, const uint8_t *data, size_t size);
bool piff_next(PiffIter *it, PiffChunk *out);
/* Find the first direct child with tag `tag`. */
bool piff_find(const uint8_t *data, size_t size, uint32_t tag, PiffChunk *out);
/* Tag as printable 4-char string (MSB first), out must hold 5 bytes. */
const char *piff_tag_str(uint32_t tag, char out[5]);

#endif
