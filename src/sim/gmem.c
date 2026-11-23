#include "gmem.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>

static uint32_t g_size;

static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }
static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

bool gmem_load(const char *exe_path)
{
    FILE *f = fopen(exe_path, "rb");
    if (!f) {
        fprintf(stderr, "gmem: cannot open %s\n", exe_path);
        return false;
    }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *file = malloc((size_t)n);
    if (fread(file, 1, (size_t)n, f) != (size_t)n) {
        fclose(f);
        free(file);
        return false;
    }
    fclose(f);

    uint32_t pe = rd32(file + 0x3c);
    if (n < 0x200 || memcmp(file + pe, "PE\0\0", 4) != 0) {
        fprintf(stderr, "gmem: %s is not a PE file\n", exe_path);
        free(file);
        return false;
    }
    const uint8_t *coff = file + pe + 4;
    uint16_t nsec = rd16(coff + 2);
    uint16_t optsize = rd16(coff + 16);
    const uint8_t *opt = coff + 20;
    uint32_t base = rd32(opt + 28);
    uint32_t size = rd32(opt + 56);
    uint32_t hdrsize = rd32(opt + 60);
    if (base != GMEM_BASE) {
        fprintf(stderr, "gmem: unexpected image base %#x\n", base);
        free(file);
        return false;
    }

    void *m = mmap((void *)(uintptr_t)base, size, PROT_READ | PROT_WRITE,
                   MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
    if (m != (void *)(uintptr_t)base) {
        fprintf(stderr, "gmem: cannot map game memory at %#x\n", base);
        free(file);
        return false;
    }
    memcpy(m, file, hdrsize);
    const uint8_t *sec = opt + optsize;
    for (int i = 0; i < nsec; i++, sec += 40) {
        uint32_t va = rd32(sec + 12), raw = rd32(sec + 16), ptr = rd32(sec + 20);
        if (ptr + raw <= (uint32_t)n && va + raw <= size)
            memcpy((uint8_t *)m + va, file + ptr, raw);
    }
    g_size = size;
    free(file);
    return true;
}

uint32_t gmem_image_size(void) { return g_size; }

/* The game heap only needs to live in this process's address space; on i386 every address is
 * already 32-bit, so the C allocator is sufficient. */
void *gmem_alloc(size_t size) { return calloc(1, size ? size : 1); }
void gmem_free(void *p) { free(p); }
