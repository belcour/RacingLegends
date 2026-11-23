#ifndef GPL_ASSETS_DAT_H
#define GPL_ASSETS_DAT_H

/* ".dat" library archives (psys libfile).
 *
 *   u16 count;
 *   struct { u8 unk; u8 method; u32 size; u32 size2; char name[13]; u32 offset; } [count];
 *
 * 27-byte packed records. `method` 0 = stored; the original reader rejects anything else.
 * Files are looked up by case-insensitive name. */

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

typedef struct DatEntry {
    char name[14];
    uint8_t unk, method;
    uint32_t size, size2, offset;
} DatEntry;

typedef struct DatArchive {
    uint8_t *data;
    size_t size;
    int count;
    DatEntry *entries;
} DatArchive;

bool dat_open(DatArchive *a, const char *game_path);
void dat_close(DatArchive *a);
const DatEntry *dat_find(const DatArchive *a, const char *name);
/* Pointer to the entry's bytes inside the archive buffer (stored entries only). */
const uint8_t *dat_entry_data(const DatArchive *a, const DatEntry *e);

#endif
