#include "dat.h"
#include "../core/bytes.h"
#include "../core/fs.h"

#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define DAT_RECORD_SIZE 27

bool dat_open(DatArchive *a, const char *game_path)
{
    memset(a, 0, sizeof *a);
    if (!fs_read_all(game_path, &a->data, &a->size))
        return false;
    if (a->size < 2)
        goto fail;
    a->count = rd_u16(a->data);
    if (2 + (size_t)a->count * DAT_RECORD_SIZE > a->size)
        goto fail;
    a->entries = calloc((size_t)a->count, sizeof *a->entries);
    for (int i = 0; i < a->count; i++) {
        const uint8_t *r = a->data + 2 + (size_t)i * DAT_RECORD_SIZE;
        DatEntry *e = &a->entries[i];
        e->unk = r[0];
        e->method = r[1];
        e->size = rd_u32(r + 2);
        e->size2 = rd_u32(r + 6);
        memcpy(e->name, r + 10, 13);
        e->name[13] = '\0';
        e->offset = rd_u32(r + 23);
        if ((uint64_t)e->offset + e->size > a->size)
            goto fail;
    }
    return true;
fail:
    dat_close(a);
    return false;
}

void dat_close(DatArchive *a)
{
    free(a->entries);
    free(a->data);
    memset(a, 0, sizeof *a);
}

const DatEntry *dat_find(const DatArchive *a, const char *name)
{
    for (int i = 0; i < a->count; i++)
        if (strcasecmp(a->entries[i].name, name) == 0)
            return &a->entries[i];
    return NULL;
}

const uint8_t *dat_entry_data(const DatArchive *a, const DatEntry *e)
{
    return e->method == 0 ? a->data + e->offset : NULL;
}
