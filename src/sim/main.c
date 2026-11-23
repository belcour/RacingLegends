/* gplsim: headless 32-bit simulation host.
 *
 *   gplsim --root GPLDIR trk daytona          load the track model, print surface samples
 */
#include "ghidra.h"
#include "gmem.h"
#include "psys.h"
#include "core/fs.h"
#include "sim_gen.c.protos.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Track model globals of the original (see docs/ARCHITECTURE.md, .trk). */
#define TRK_LENGTH (*(int32_t *)0x6b3884)
#define TRK_NSTRIPS (*(int32_t *)0x6b1c1c)
#define TRK_NSECTIONS (*(int32_t *)0x6afb08)
#define TRK_DLAT ((int32_t *)0x6b3760)

static int cmd_trk(const char *track)
{
    char dir[256], dat[256], trk[64];
    snprintf(dir, sizeof dir, "tracks/%s", track);
    snprintf(dat, sizeof dat, "tracks/%s/%s.dat", track, track);
    snprintf(trk, sizeof trk, "%s.trk", track);
    psys_set_dir(dir);
    if (!psys_add_library(dat))
        fprintf(stderr, "warning: cannot open %s\n", dat);
    if (!FUN_0045f5c0(trk)) {
        fprintf(stderr, "track load failed\n");
        return 1;
    }
    printf("length %d units (%.2f m), %d sections, %d lateral strips\n", TRK_LENGTH,
           TRK_LENGTH / 19685.039, TRK_NSECTIONS, TRK_NSTRIPS);
    printf("strip dlat bounds:");
    for (int i = 0; i <= TRK_NSTRIPS && i < 16; i++)
        printf(" %d", TRK_DLAT[i]);
    printf("\n");
    /* Sample the centre line: dlong in track units, dlat = 0. */
    int hint = 0;
    for (int k = 0; k < 40; k++) {
        int32_t out[6] = {0};
        int dlong = (int)((int64_t)TRK_LENGTH * k / 40);
        hint = FUN_0045fc70(hint, out, dlong, 0);
        printf("dlong %9d -> sec %2d  x %10d y %10d z %8d  heading %11d  [%d %d]\n", dlong, hint,
               out[0], out[1], out[2], out[3], out[4], out[5]);
    }
    /* Dump a grid of surface points (meters) for validation against the 3D track. */
    FILE *f = fopen("/tmp/opencode/trk_points.txt", "w");
    if (f) {
        for (int dl = 0; dl < TRK_LENGTH; dl += 19685 * 4) {
            for (int s = 0; s < TRK_NSTRIPS; s++) {
                int32_t out[6] = {0};
                int dlat = TRK_DLAT[s] + 1;
                hint = FUN_0045fc70(hint, out, dl, dlat);
                fprintf(f, "%d %d %f %f %f\n", dl, s, out[0] / 19685.039, out[1] / 19685.039,
                        out[2] / 19685.039);
            }
        }
        fclose(f);
    }
    return 0;
}

int main(int argc, char **argv)
{
    const char *root = ".";
    int i = 1;
    if (i + 1 < argc && !strcmp(argv[i], "--root")) {
        root = argv[i + 1];
        i += 2;
    }
    fs_set_root(root);
    char exe[4096];
    if (!fs_resolve("gpl.exe", exe, sizeof exe) || !gmem_load(exe))
        return 1;
    if (i + 1 < argc && !strcmp(argv[i], "trk"))
        return cmd_trk(argv[i + 1]);
    fprintf(stderr, "usage: gplsim [--root DIR] trk <track>\n");
    return 2;
}
