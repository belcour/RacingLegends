/* gpltool: inspect and convert Grand Prix Legends data files.
 *
 *   gpltool piff  <file>                 dump the PIFF chunk tree
 *   gpltool png   <file.pbf|.mip|.srb> <out.png> [level]
 *   gpltool dat   <archive.dat> [extract <outdir>]
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core/fs.h"
#include "assets/piff.h"
#include "assets/bitmap.h"
#include "assets/dat.h"
#include "assets/library.h"
#include "scene/objdraw.h"

#include <sys/stat.h>
#include "third_party/stb_image_write.h"

static void dump_piff(const uint8_t *data, size_t size, int depth)
{
    PiffIter it;
    PiffChunk c;
    char tag[5];
    piff_iter_init(&it, data, size);
    while (piff_next(&it, &c)) {
        printf("%*s%s v%u size=%u\n", depth * 2, "", piff_tag_str(c.tag, tag), c.version, c.size);
        /* Recurse when the payload itself looks like a chunk list. */
        PiffIter sub;
        PiffChunk sc;
        piff_iter_init(&sub, c.data, c.size);
        if (c.size >= 12 && piff_next(&sub, &sc)) {
            char t[5];
            piff_tag_str(sc.tag, t);
            int printable = 1;
            for (int i = 0; i < 4; i++)
                if (t[i] == '?')
                    printable = 0;
            if (printable && depth < 8)
                dump_piff(c.data, c.size, depth + 1);
        }
    }
}

static int write_png(const Bitmap *bm, const char *out)
{
    uint8_t *rgba = malloc((size_t)bm->width * bm->height * 4);
    if (!bitmap_to_rgba(bm, rgba)) {
        fprintf(stderr, "unsupported pixel format %u\n", bm->format);
        free(rgba);
        return 1;
    }
    int ok = stbi_write_png(out, (int)bm->width, (int)bm->height, 4, rgba, (int)bm->width * 4);
    free(rgba);
    printf("%s: %ux%u format %u\n", out, bm->width, bm->height, bm->format);
    return ok ? 0 : 1;
}

/* gpltool dat <archive.dat> [extract <outdir>] */
static int cmd_dat(int argc, char **argv)
{
    DatArchive a;
    if (!dat_open(&a, argv[2])) {
        fprintf(stderr, "cannot open archive %s\n", argv[2]);
        return 1;
    }
    bool extract = argc >= 5 && strcmp(argv[3], "extract") == 0;
    if (extract)
        mkdir(argv[4], 0755);
    for (int i = 0; i < a.count; i++) {
        const DatEntry *e = &a.entries[i];
        if (!extract) {
            printf("%-13s %9u %9u off=%08x unk=%u method=%u\n", e->name, e->size, e->size2,
                   e->offset, e->unk, e->method);
            continue;
        }
        const uint8_t *p = dat_entry_data(&a, e);
        if (!p) {
            fprintf(stderr, "%s: unsupported method %u\n", e->name, e->method);
            continue;
        }
        char path[4096];
        snprintf(path, sizeof path, "%s/%s", argv[4], e->name);
        FILE *f = fopen(path, "wb");
        if (f) {
            fwrite(p, 1, e->size, f);
            fclose(f);
        }
    }
    if (extract)
        printf("extracted %d files to %s\n", a.count, argv[4]);
    dat_close(&a);
    return 0;
}

/* gpltool 3do <object.3do> <out.obj> <archive.dat>... : run the PRIM program from a camera
 * high above the object and export the emitted polygons. */
static int cmd_3do(int argc, char **argv)
{
    if (argc < 4) {
        fprintf(stderr, "usage: gpltool 3do <name.3do> <out.obj> [archive.dat|dir]...\n");
        return 2;
    }
    Library *lib = lib_create();
    for (int i = 4; i < argc; i++)
        if (!lib_add_dat(lib, argv[i]) && !lib_add_dir(lib, argv[i]))
            fprintf(stderr, "warning: cannot add %s\n", argv[i]);
    const Obj3D *o = lib_object(lib, argv[2]);
    if (!o) {
        fprintf(stderr, "cannot load %s\n", argv[2]);
        return 1;
    }
    printf("%s: %d verts, %d normals, %d planes, prim %u bytes\n", argv[2], o->nverts, o->nnorms,
           o->nplanes, o->prim_size);

    DrawContext ctx = {0};
    ctx.lib = lib;
    ctx.camera = v3(0, 0, 10000);
    if (getenv("GPLTOOL_CAM"))
        sscanf(getenv("GPLTOOL_CAM"), "%f,%f,%f", &ctx.camera.x, &ctx.camera.y, &ctx.camera.z);
    ctx.lod_scale = 0.0f; /* highest detail everywhere */
    ctx.light_dir = v3_norm(v3(0.3f, 0.4f, 1.0f));
    DrawList dl = {0};
    Xform id = xf_identity();
    obj_draw(&ctx, &dl, o, &id);
    printf("emitted %u polygons, %u triangles\n", dl.polys, dl.count / 3);

    FILE *f = fopen(argv[3], "w");
    if (!f)
        return 1;
    for (uint32_t i = 0; i < dl.count; i++)
        fprintf(f, "v %f %f %f\n", dl.v[i].pos[0], dl.v[i].pos[1], dl.v[i].pos[2]);
    for (uint32_t i = 0; i < dl.count; i += 3)
        fprintf(f, "f %u %u %u\n", i + 1, i + 2, i + 3);
    fclose(f);
    drawlist_free(&dl);
    lib_destroy(lib);
    return 0;
}

int main(int argc, char **argv)
{
    if (argc < 3) {
        fprintf(stderr, "usage: gpltool piff <file> | png <file> <out.png> [level]\n");
        return 2;
    }
    if (strcmp(argv[1], "dat") == 0)
        return cmd_dat(argc, argv);
    if (strcmp(argv[1], "3do") == 0)
        return cmd_3do(argc, argv);

    uint8_t *data;
    size_t size;
    if (!fs_read_all(argv[2], &data, &size)) {
        fprintf(stderr, "cannot read %s\n", argv[2]);
        return 1;
    }

    if (strcmp(argv[1], "piff") == 0) {
        dump_piff(data, size, 0);
        return 0;
    }
    if (strcmp(argv[1], "png") == 0 && argc >= 4) {
        int level = argc >= 5 ? atoi(argv[4]) : 0;
        PiffIter it;
        PiffChunk c;
        piff_iter_init(&it, data, size);
        while (piff_next(&it, &c)) {
            if (c.tag == PIFF_TAG('B', 'M', 'A', 'P')) {
                Bitmap bm;
                if (bitmap_parse(c.data, c.size, false, &bm))
                    return write_png(&bm, argv[3]);
            } else if (c.tag == PIFF_TAG(' ', 'M', 'I', 'P')) {
                Mip mip;
                if (mip_parse(c.data, c.size, false, &mip) && level < mip.levels)
                    return write_png(&mip.level[level], argv[3]);
            }
        }
        fprintf(stderr, "no bitmap found\n");
        return 1;
    }
    fprintf(stderr, "unknown command\n");
    return 2;
}
