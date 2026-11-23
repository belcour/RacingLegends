#include "piff.h"
#include "../core/bytes.h"

void piff_iter_init(PiffIter *it, const uint8_t *data, size_t size)
{
    it->p = data;
    it->end = data + size;
}

bool piff_next(PiffIter *it, PiffChunk *out)
{
    if (it->end - it->p < 12)
        return false;
    out->tag = rd_u32(it->p);
    out->version = rd_u32(it->p + 4);
    out->size = rd_u32(it->p + 8);
    out->data = it->p + 12;
    if (out->size > (size_t)(it->end - out->data))
        return false;
    /* Chunks are padded to 4-byte boundaries. */
    size_t adv = (out->size + 3u) & ~3u;
    it->p = adv > (size_t)(it->end - out->data) ? it->end : out->data + adv;
    return true;
}

bool piff_find(const uint8_t *data, size_t size, uint32_t tag, PiffChunk *out)
{
    PiffIter it;
    piff_iter_init(&it, data, size);
    while (piff_next(&it, out))
        if (out->tag == tag)
            return true;
    return false;
}

const char *piff_tag_str(uint32_t tag, char out[5])
{
    for (int i = 0; i < 4; i++) {
        char c = (char)(tag >> (24 - 8 * i));
        out[i] = (c >= 32 && c < 127) ? c : '?';
    }
    out[4] = '\0';
    return out;
}
