/* Native implementation of the psys kernel services used by the translated simulation code:
 * memory (memAlloc), files (file*, libfile*), task timing. These replace G:\psys\kernel\*.cpp
 * and G:\psys\task\*.cpp; their signatures follow the original exports. */
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"

#include "core/fs.h"
#include "assets/dat.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

/* ---- memory --------------------------------------------------------------------------- */

success _memAlloc(void **p, ulong size)
{
    *p = gmem_alloc(size);
    return *p != NULL;
}

success _memAllocTemp(void **p, ulong size) { return _memAlloc(p, size); }

void memFree(void *p) { gmem_free(p); }

/* ---- files ------------------------------------------------------------------------------ */

struct PapyFile {
    uint8_t *data; /* whole file contents */
    uint32_t size, pos;
    char name[260];
};

static char g_cwd[512] = ""; /* game-relative current directory */
#define MAX_LIBS 8
static DatArchive g_libs[MAX_LIBS];
static int g_nlibs;

void psys_set_dir(const char *game_dir) { snprintf(g_cwd, sizeof g_cwd, "%s", game_dir); }

bool psys_add_library(const char *dat_path)
{
    if (g_nlibs >= MAX_LIBS)
        return false;
    if (!dat_open(&g_libs[g_nlibs], dat_path))
        return false;
    g_nlibs++;
    return true;
}

static PapyFile *pf_new(const char *name, uint8_t *data, uint32_t size)
{
    PapyFile *f = gmem_alloc(sizeof *f);
    f->data = data;
    f->size = size;
    snprintf(f->name, sizeof f->name, "%s", name);
    return f;
}

static bool read_disk(const char *name, uint8_t **data, size_t *size)
{
    char path[1024];
    if (g_cwd[0])
        snprintf(path, sizeof path, "%s/%s", g_cwd, name);
    else
        snprintf(path, sizeof path, "%s", name);
    return fs_read_all(path, data, size);
}

success fileOpenRead(PapyFile **out, char *name)
{
    uint8_t *data;
    size_t size;
    if (!read_disk(name, &data, &size)) {
        *out = NULL;
        return 0;
    }
    *out = pf_new(name, data, (uint32_t)size);
    return 1;
}

success libfileOpenRead(PapyFile **out, char *name)
{
    const char *base = name;
    for (const char *p = name; *p; p++)
        if (*p == '\\' || *p == '/')
            base = p + 1;
    for (int i = 0; i < g_nlibs; i++) {
        const DatEntry *e = dat_find(&g_libs[i], base);
        if (e && e->method == 0) {
            uint8_t *copy = malloc(e->size ? e->size : 1);
            memcpy(copy, dat_entry_data(&g_libs[i], e), e->size);
            *out = pf_new(base, copy, e->size);
            return 1;
        }
    }
    return fileOpenRead(out, name);
}

bool fileExists(char *name)
{
    char path[1024], real[4096];
    snprintf(path, sizeof path, "%s%s%s", g_cwd, g_cwd[0] ? "/" : "", name);
    return fs_resolve(path, real, sizeof real);
}

bool libfileExists(char *name)
{
    for (int i = 0; i < g_nlibs; i++)
        if (dat_find(&g_libs[i], name))
            return true;
    return fileExists(name);
}

success fileClose(PapyFile *f)
{
    if (f) {
        free(f->data);
        gmem_free(f);
    }
    return 1;
}

success fileReadAtMost(PapyFile *f, ulong *got, void *buf, ulong n)
{
    uint32_t avail = f->size - f->pos;
    if (n > avail)
        n = avail;
    memcpy(buf, f->data + f->pos, n);
    f->pos += (uint32_t)n;
    *got = n;
    return 1;
}

success fileReadExact(PapyFile *f, void *buf, ulong n)
{
    if (f->size - f->pos < n)
        return 0;
    memcpy(buf, f->data + f->pos, n);
    f->pos += (uint32_t)n;
    return 1;
}

success fileReadInt32(PapyFile *f, long *v) { return fileReadExact(f, v, 4); }
success fileReadUint32(PapyFile *f, ulong *v) { return fileReadExact(f, v, 4); }
success fileReadInt16(PapyFile *f, short *v) { return fileReadExact(f, v, 2); }
success fileReadUint16(PapyFile *f, ushort *v) { return fileReadExact(f, v, 2); }
success fileReadInt8(PapyFile *f, char *v) { return fileReadExact(f, v, 1); }
success fileReadUint8(PapyFile *f, byte *v) { return fileReadExact(f, v, 1); }
success fileReadFloat(PapyFile *f, float *v) { return fileReadExact(f, v, 4); }
success fileReadDouble(PapyFile *f, double *v) { return fileReadExact(f, v, 8); }

success fileSeekFromStart(PapyFile *f, long off)
{
    if (off < 0 || (ulong)off > f->size)
        return 0;
    f->pos = (uint32_t)off;
    return 1;
}

success fileSeekFromCurrent(PapyFile *f, long off) { return fileSeekFromStart(f, (long)f->pos + off); }
success fileSeekFromEnd(PapyFile *f, long off) { return fileSeekFromStart(f, (long)f->size + off); }
ulong fileSize(PapyFile *f) { return f->size; }
ulong fileGetCurrentPosition(PapyFile *f) { return f->pos; }
char *fileName(PapyFile *f) { return f->name; }

/* ---- task timing ------------------------------------------------------------------------ */

static int g_bg_count;
int taskGetRate(void) { return PSYS_TICK_RATE; }
int getBGCount(void) { return g_bg_count; }
int getSVCount(void) { return g_bg_count; }
bool inBackground(void) { return true; }
bool inForeground(void) { return false; }
bool inServer(void) { return false; }
int getIntCount(void) { return g_bg_count; }
void psys_tick(void) { g_bg_count++; }

/* ---- random numbers (psys rnd*, seed kept in game memory as in the original) ------------- */

#define RND_SEED (*(int32_t *)0x949d78)

void rndSeed(int seed) { RND_SEED = seed; }

int rndInt(void)
{
    RND_SEED = (int32_t)((uint32_t)RND_SEED * 0x19660du);
    return RND_SEED;
}

double rndUniform(void) { return (double)((uint32_t)rndInt() & 0x7fffffffu) * 4.656612873077393e-10; }

double rndNormal(void)
{
    long double v;
    for (;;) {
        double u1 = rndUniform(), u2 = rndUniform();
        v = (((long double)u2 - 0.5L) * 1.71552777L) / (long double)u1;
        if (v * v <= 5.0L - (long double)u1 * 5.136101667L)
            return (double)v;
        if (!(0.6931471805599453L * log2l((long double)u1) * -4.0L < v * v))
            return (double)v;
    }
}

/* ---- profile (ini) options: defaults only for now ---------------------------------------- */

success ProfileGetOption(char *section, char *key, char *def, char *out, ulong size)
{
    snprintf(out, size, "%s", def ? def : "");
    return 1;
}
