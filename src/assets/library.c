#include "library.h"
#include "dat.h"
#include "../core/fs.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

typedef struct Source {
    bool is_dat;
    DatArchive dat;
    char dir[512];
} Source;

typedef struct LooseFile {
    char name[64];
    uint8_t *data;
    size_t size;
} LooseFile;

typedef struct CachedObj {
    char name[64];
    Obj3D obj;
    bool valid;
} CachedObj;

struct Library {
    Source *src;
    int nsrc;
    LooseFile *loose;
    int nloose;
    CachedObj **objs;
    int nobjs;
};

Library *lib_create(void) { return calloc(1, sizeof(Library)); }

void lib_destroy(Library *lib)
{
    if (!lib)
        return;
    for (int i = 0; i < lib->nsrc; i++)
        if (lib->src[i].is_dat)
            dat_close(&lib->src[i].dat);
    for (int i = 0; i < lib->nloose; i++)
        free(lib->loose[i].data);
    for (int i = 0; i < lib->nobjs; i++) {
        if (lib->objs[i]->valid)
            obj3d_free(&lib->objs[i]->obj);
        free(lib->objs[i]);
    }
    free(lib->src);
    free(lib->loose);
    free(lib->objs);
    free(lib);
}

static Source *push_source(Library *lib)
{
    lib->src = realloc(lib->src, sizeof(Source) * (size_t)(lib->nsrc + 1));
    Source *s = &lib->src[lib->nsrc++];
    memset(s, 0, sizeof *s);
    return s;
}

bool lib_add_dat(Library *lib, const char *game_path)
{
    DatArchive a;
    if (!dat_open(&a, game_path))
        return false;
    Source *s = push_source(lib);
    s->is_dat = true;
    s->dat = a;
    return true;
}

bool lib_add_dir(Library *lib, const char *game_path)
{
    char real[4096];
    if (!fs_resolve(game_path, real, sizeof real))
        return false;
    Source *s = push_source(lib);
    snprintf(s->dir, sizeof s->dir, "%s", game_path);
    return true;
}

const uint8_t *lib_find(Library *lib, const char *name, size_t *size)
{
    for (int i = 0; i < lib->nloose; i++)
        if (strcasecmp(lib->loose[i].name, name) == 0) {
            *size = lib->loose[i].size;
            return lib->loose[i].data;
        }
    for (int i = 0; i < lib->nsrc; i++) {
        Source *s = &lib->src[i];
        if (s->is_dat) {
            const DatEntry *e = dat_find(&s->dat, name);
            if (e && e->method == 0) {
                *size = e->size;
                return dat_entry_data(&s->dat, e);
            }
        } else {
            char path[1024];
            snprintf(path, sizeof path, "%s/%s", s->dir, name);
            uint8_t *data;
            size_t n;
            if (fs_read_all(path, &data, &n)) {
                lib->loose = realloc(lib->loose, sizeof(LooseFile) * (size_t)(lib->nloose + 1));
                LooseFile *f = &lib->loose[lib->nloose++];
                snprintf(f->name, sizeof f->name, "%s", name);
                f->data = data;
                f->size = n;
                *size = n;
                return data;
            }
        }
    }
    return NULL;
}

const Obj3D *lib_object(Library *lib, const char *name)
{
    for (int i = 0; i < lib->nobjs; i++)
        if (strcasecmp(lib->objs[i]->name, name) == 0)
            return lib->objs[i]->valid ? &lib->objs[i]->obj : NULL;

    lib->objs = realloc(lib->objs, sizeof(CachedObj *) * (size_t)(lib->nobjs + 1));
    CachedObj *c = calloc(1, sizeof *c);
    lib->objs[lib->nobjs++] = c;
    snprintf(c->name, sizeof c->name, "%s", name);
    size_t size;
    const uint8_t *data = lib_find(lib, name, &size);
    if (data)
        c->valid = obj3d_parse(&c->obj, data, size);
    if (!c->valid)
        fprintf(stderr, "lib: cannot load object %s\n", name);
    return c->valid ? &c->obj : NULL;
}
