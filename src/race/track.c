/* race/track: .trk loading, section geometry, world <-> track mapping, heights, bumps
 * (the original's G:\race\track.c, 0x45f400–0x467100). See track.h. */
#include "race/track.h"

#include "assets/dat.h"
#include "core/bytes.h"
#include "core/fs.h"
#include "race/rng.h"

#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TRK_MAGIC 0x5452414bu /* 'TRAK' (file bytes "KART") */
#define TRK_VERSION 3000
#define BIG 1e24              /* 0x6753c21c: open lateral bounds */

/* ---- numeric helpers reproducing the original ------------------------------------------- */

/* 0x697a10 table (FUN_0045f580) + one Newton step: the original's 1/sqrt(x). The table holds
 * 1/sqrt of the largest float of each bucket of 2^17 bit patterns, indexed by the float bits
 * >> 17; the Newton step leaves a relative error of up to ~1e-4. */
double track_rsqrt(double x)
{
    float xf = (float)x;
    uint32_t bits;
    memcpy(&bits, &xf, 4);
    uint32_t tb = ((uint32_t)((int32_t)bits >> 17) << 17) | 0x1ffffu;
    float tf;
    memcpy(&tf, &tb, 4);
    double y0 = (float)(1.0 / sqrt((double)tf));
    return (3.0 - x * y0 * y0) * y0 * 0.5;
}

/* x87 FISTP in the default round-to-nearest-even mode. */
static long round_even(double x)
{
    double f = floor(x);
    double r = x - f;
    long i = (long)f;
    if (r > 0.5 || (r == 0.5 && (i & 1)))
        i++;
    return i;
}

/* Q30 product as the original's 64-bit imul + shrd 30 (floor), truncated to 32 bits. */
static int32_t q30(int32_t a, int32_t b)
{
    int64_t p = (int64_t)a * b;
    int64_t q = p >= 0 ? p / (1 << 30) : -((-p + (1 << 30) - 1) / (1 << 30));
    return (int32_t)(uint32_t)(uint64_t)q;
}

/* FUN_0045fb60 / FUN_0045fb80: sin/cos of a binary angle, Q30, truncated. */
static int32_t sin_q30(int32_t a) { return (int32_t)(sin(a * 1.4629180792662743e-09) * 1073741824.0); }
static int32_t cos_q30(int32_t a) { return (int32_t)(cos(a * 1.4629180792662743e-09) * 1073741824.0); }

/* FUN_0049d320: surface code -> material kind. */
static int surface_kind(int code)
{
    switch (code) {
    case 1: return 1;
    case 2: case 9: case 0x801: case 0x809: return 2;
    case 3: return 3;
    case 4: return 4;
    case 5: return 5;
    case 6: return 6;
    case 7: return 7;
    case 8: return 8;
    case 0x802: case 0x80b: return 9;
    case 0x803: return 10;
    case 0x804: return 11;
    case 0x805: case 0x80a: return 12;
    case 0x806: return 13;
    case 0x807: return 14;
    case 0x808: return 15;
    default: return 0;
    }
}

/* ---- fixed-point geometry (FUN_00460080 / FUN_0045fc70 position part) --------------------- */

#define RS(t, s, k) ((t)->raw_sec[(s) * 13 + (k)])
#define RL(t, s, l, k) ((t)->raw_line[((s) * (t)->nlines + (l)) * 8 + (k)])

/* World position (units) of (dlong, dlat) in units on the line geometry. */
static void fixed_xy(const Track *t, int32_t dlong, int32_t dlat, int32_t *x, int32_t *y)
{
    int32_t L = t->length_units;
    if (L > 0) {
        while (dlong < 0)
            dlong += L;
        while (dlong >= L)
            dlong -= L;
    }
    int s = 1; /* FUN_0045fc20 */
    while (s < t->nsections && dlong >= RS(t, s, 1))
        s++;
    s--;
    int line = 1; /* FUN_0045ffe0 */
    while (line < t->nlines && dlat >= t->dlat_units[line])
        line++;
    line--;
    int32_t ds = dlong - RS(t, s, 1);
    int32_t dl = dlat - t->dlat_units[line];
    int32_t len = RS(t, s, 2) ? RS(t, s, 2) : 1;
    if (RS(t, s, 0) == 1) {
        *x = RL(t, s, line, 6) + q30(dl, RS(t, s, 7)) + q30(ds, RS(t, s, 5));
        *y = RL(t, s, line, 7) + q30(dl, RS(t, s, 8)) + q30(ds, RS(t, s, 6));
    } else {
        int32_t tq = (int32_t)(((int64_t)ds * (1 << 30)) / len);
        int32_t h = (int32_t)(uint32_t)((uint32_t)RS(t, s, 3) + (uint32_t)q30(RS(t, s, 7), tq) * 2u);
        int32_t r = RL(t, s, line, 6) - dl;
        *x = RS(t, s, 5) + q30(r, sin_q30(h));
        *y = RS(t, s, 6) + q30(r, -cos_q30(h));
    }
}

/* ---- loading ---------------------------------------------------------------------------- */

/* Runtime section (FUN_004611c0 and helpers). */
static void build_section(Track *t, int s)
{
    TrackSection *S = &t->sec[s];
    const int32_t *r = &t->raw_sec[s * 13];
    S->type = r[0];
    S->start = s == 0 ? 0.0 : t->sec[s - 1].start + t->sec[s - 1].length;
    int32_t x0, y0, x1, y1;
    fixed_xy(t, r[1], 0, &x0, &y0);
    fixed_xy(t, r[1] + r[2], 0, &x1, &y1);
    double sx = x0 * TRACK_UNIT, sy = y0 * TRACK_UNIT;
    double nx = 0, ny = 0; /* start cap normal */
    if (S->type == 1) {
        double dx = (x1 - x0) * TRACK_UNIT, dy = (y1 - y0) * TRACK_UNIT;
        double len = sqrt(dx * dx + dy * dy);
        if (len <= 0)
            len = 1e-6;
        S->length = len;
        S->inv_length = 1.0 / len;
        S->tmax = 1.0 + 0.05 / len;
        S->ax = dx / (len * len);
        S->ay = dy / (len * len);
        S->nx = -dy / len;
        S->ny = dx / len;
        S->ox = sx;
        S->oy = sy;
        float fdx = (float)(((float)x1 - (float)x0) * 5.08e-05);
        float fdy = (float)(((float)y1 - (float)y0) * 5.08e-05);
        S->length_f = (float)sqrtl((long double)fdx * fdx + (long double)fdy * fdy);
        nx = dx / len;
        ny = dy / len;
    } else if (S->type == 2) {
        S->ox = r[5] * TRACK_UNIT;
        S->oy = r[6] * TRACK_UNIT;
        double rx = sx - S->ox, ry = sy - S->oy;
        double ex = x1 * TRACK_UNIT - S->ox, ey = y1 * TRACK_UNIT - S->oy;
        double sweep = atan2(ey * rx - ex * ry, ex * rx + ey * ry);
        if (sweep == 0)
            sweep = 1e-9;
        S->angle0 = sweep >= 0 ? atan2(rx, -ry) : atan2(-rx, ry);
        S->inv_sweep = 1.0 / sweep;
        S->sweep = sweep;
        S->radius = sqrt(rx * rx + ry * ry);
        if (S->radius <= 0)
            S->radius = 1e-6;
        S->length = fabs(sweep) * S->radius;
        S->inv_length = 1.0 / S->length;
        S->tmax = 1.0 + 0.05 / S->length;
        S->ax = rx / S->radius;
        S->ay = ry / S->radius;
        {
            float cx = (float)(r[5] * 5.08e-05), cy = (float)(r[6] * 5.08e-05);
            float frx = (float)((float)x0 * 5.08e-05 - cx), fry = (float)((float)y0 * 5.08e-05 - cy);
            float fex = (float)((float)x1 * 5.08e-05 - cx), fey = (float)((float)y1 * 5.08e-05 - cy);
            float fsw = (float)atan2l((long double)fey * frx - (long double)fex * fry,
                                      (long double)fex * frx + (long double)fey * fry);
            float frad = (float)sqrtl((long double)frx * frx + (long double)fry * fry);
            S->length_f = fabsf(fsw) * frad;
        }
        if (S->inv_sweep >= 0) {
            nx = -S->ay;
            ny = S->ax;
        } else {
            nx = S->ay;
            ny = -S->ax;
        }
    } else {
        S->length = 1e-6;
        S->inv_length = 1e6;
        S->tmax = 1.0;
        S->length_f = 1e-6f;
    }
    S->cap[0] = nx;
    S->cap[1] = ny;
    S->cap[2] = -(sy * ny + sx * nx);

    /* heights: record 0 = line 0 (ΔZ 0), record l = line l-1 -> line l, record n(+1) = last line */
    int n = t->nlines;
    for (int k = 0; k <= n + 1; k++) {
        int line = k == 0 ? 0 : k - 1 < n ? k - 1 : n - 1;
        TrackHeight *h = &S->height[k];
        for (int c = 0; c < 4; c++)
            h->z0[c] = RL(t, s, line, c) * TRACK_UNIT;
        h->dz0[0] = h->z0[0] * 3.0;
        h->dz0[1] = h->z0[1] + h->z0[1];
    }
    for (int k = 0; k <= n + 1; k++) {
        TrackHeight *h = &S->height[k];
        const TrackHeight *nx2 = &S->height[k + 1 <= n + 1 ? k + 1 : k];
        bool zero = k == 0 || k >= n;
        for (int c = 0; c < 4; c++)
            h->dz[c] = zero ? 0.0 : nx2->z0[c] - h->z0[c];
        h->ddz[0] = zero ? 0.0 : nx2->dz0[0] - h->dz0[0];
        h->ddz[1] = zero ? 0.0 : nx2->dz0[1] - h->dz0[1];
    }
}

static bool parse(Track *t, const uint8_t *d, size_t size)
{
    if (size < 92 || rd_u32(d) != TRK_MAGIC || rd_s32(d + 4) != TRK_VERSION) {
        fprintf(stderr, "track: %s: not a TRAK v3000 file\n", t->name);
        return false;
    }
    t->length_units = rd_s32(d + 8);
    t->nlines = rd_s32(d + 12);
    t->nsections = rd_s32(d + 16);
    int32_t sa = rd_s32(d + 20), sb = rd_s32(d + 24);
    if (t->nlines < 1 || t->nlines > TRACK_MAX_LINES || t->nsections < 1 ||
        t->nsections > 100000 || sa < 0 || sb < 0) {
        fprintf(stderr, "track: %s: bad header\n", t->name);
        return false;
    }
    size_t need = 92 + (size_t)t->nsections * 4 + (size_t)t->nsections * t->nlines * 32 +
                  (size_t)sa + (size_t)sb;
    if (need > size) {
        fprintf(stderr, "track: %s: truncated (%zu < %zu)\n", t->name, size, need);
        return false;
    }
    for (int i = 0; i < TRACK_MAX_LINES; i++)
        t->dlat_units[i] = rd_s32(d + 28 + 4 * i);
    const uint8_t *offs = d + 92;
    const uint8_t *lines = offs + 4 * t->nsections;
    const uint8_t *A = lines + (size_t)t->nsections * t->nlines * 32;
    const uint8_t *B = A + sa;
    t->raw_sec = calloc((size_t)t->nsections * 13, sizeof(int32_t));
    t->raw_line = calloc((size_t)t->nsections * t->nlines * 8, sizeof(int32_t));
    t->sec = calloc((size_t)t->nsections, sizeof(TrackSection));
    if (!t->raw_sec || !t->raw_line || !t->sec)
        return false;
    size_t nsurf_total = 0;
    for (int s = 0; s < t->nsections; s++) {
        int32_t o = rd_s32(offs + 4 * s);
        if (o < 0 || (size_t)o + 52 > (size_t)sb) {
            fprintf(stderr, "track: %s: section %d offset out of range\n", t->name, s);
            return false;
        }
        for (int k = 0; k < 13; k++)
            t->raw_sec[s * 13 + k] = rd_s32(B + o + 4 * k);
        int32_t first_line = t->raw_sec[s * 13 + 10], nsurf = t->raw_sec[s * 13 + 11],
                first_surf = t->raw_sec[s * 13 + 12];
        if (first_line < 0 || (size_t)(first_line + t->nlines) > (size_t)t->nsections * t->nlines ||
            nsurf < 0 || first_surf < 0 || (size_t)(first_surf + nsurf) * 32 > (size_t)sa) {
            fprintf(stderr, "track: %s: section %d references out of range\n", t->name, s);
            return false;
        }
        for (int l = 0; l < t->nlines; l++)
            for (int k = 0; k < 8; k++)
                t->raw_line[(s * t->nlines + l) * 8 + k] = rd_s32(lines + (size_t)(first_line + l) * 32 + 4 * k);
        nsurf_total += (size_t)nsurf + 2;
    }
    /* lateral bounds table 0x6b37a0 (FUN_00461120/00461180/00461130) */
    int n = t->nlines;
    t->bound[0] = -BIG;
    for (int i = 1; i <= n; i++) {
        t->line_lat[i - 1] = t->dlat_units[i - 1] * TRACK_UNIT;
        t->bound[i] = t->line_lat[i - 1];
        t->inv_width[i] = 1.0 / (t->bound[i] - t->bound[i - 1]);
    }
    t->bound[n + 1] = BIG;
    t->inv_width[n + 1] = 1.0 / (BIG - t->bound[n]);
    t->inv_width[0] = 1.0;

    t->surf_pool = calloc(nsurf_total, sizeof(TrackSurf));
    if (!t->surf_pool)
        return false;
    size_t pool = 0;
    t->length = 0;
    for (int s = 0; s < t->nsections; s++) {
        build_section(t, s);
        TrackSection *S = &t->sec[s];
        const int32_t *r = &t->raw_sec[s * 13];
        S->nsurf = r[11];
        S->surf = &t->surf_pool[pool];
        pool += (size_t)S->nsurf + 2;
        uint32_t flags = (uint32_t)r[4];
        /* FUN_004617f0 / FUN_00461870 / FUN_00461830 */
        S->surf[0] = (TrackSurf){0, (int)(~flags & 1u), -BIG, 0, 0, 1e6, -1};
        for (int i = 1; i <= S->nsurf; i++) {
            const uint8_t *a = A + (size_t)(r[12] + i - 1) * 32;
            TrackSurf *f = &S->surf[i];
            int code = rd_s32(a + 8);
            f->code = code;
            if (code == 10) {
                f->kind = 0;
                f->wall = (int)((~flags >> 1) & 1u);
                f->height = 1e6;
            } else {
                f->kind = surface_kind(code);
                f->wall = (code & 0x800) ? ((rd_u32(a + 12) & 8u) != 0) + 1 : 0;
                f->height = rd_s32(a + 16) * TRACK_UNIT;
            }
            f->lat0 = rd_s32(a) * TRACK_UNIT;
            f->dlat = rd_s32(a + 4) * TRACK_UNIT - f->lat0;
            f->slope = S->type == 1 ? f->dlat / S->length
                     : S->type == 2 ? f->dlat / fabs(S->sweep) : 0.0;
        }
        S->surf[S->nsurf + 1] = (TrackSurf){0, (int)((~flags >> 1) & 1u), BIG, 0, 0, 1e6, -1};
        t->length += S->length;
    }
    return true;
}

/* Bump profile (FUN_00460e60 / FUN_00460f20 / FUN_00461040): recursive Hermite midpoint
 * subdivision with Gaussian offsets, values stored every 0.2 m. Floats where the original
 * stores floats (the arguments and the 0.2 m cursor), so the sample count matches. */
typedef struct BumpBuild {
    PapyRng rng;
    float cursor;
    double *v;
    int n, cap;
} BumpBuild;

static void bump_push(BumpBuild *b, double y)
{
    if (b->n >= b->cap) {
        int cap = b->cap ? b->cap * 2 : 4096;
        double *v = realloc(b->v, (size_t)cap * sizeof *v);
        if (!v)
            return;
        b->v = v;
        b->cap = cap;
    }
    b->v[b->n++] = y;
}

static void bump_subdivide(BumpBuild *b, float y0, float s0, float y1, float s1, float start, float len,
                           int depth)
{
    if (len >= 0.2f && depth < 40) {
        float a = (s1 - (y0 - y1) * -2.0f) + s0;
        float c = ((y1 - y0) * 3.0f - (s0 + s0)) - s1;
        double noise = rng_normal(&b->rng) * (double)len * (double)0.013f * 0.01;
        float ym = (float)((y0 - (s0 * -0.5 + c * -0.25 + a * -0.125)) + (float)noise);
        float sm = (float)((s0 - a * -0.75) + c);
        float half = len * 0.5f;
        bump_subdivide(b, y0, s0 * 0.5f, ym, sm * 0.5f, start, half, depth + 1);
        bump_subdivide(b, ym, sm * 0.5f, y1, s1 * 0.5f, start - len * -0.5f, half, depth + 1);
        return;
    }
    while (b->cursor < start) {
        b->cursor += 0.2f;
        bump_push(b, y0);
    }
}

static bool build_bumps(Track *t)
{
    BumpBuild b = {{0}, 0.0f, NULL, 0, 0};
    rng_seed(&b.rng, 1);
    float fstart = 0.0f; /* section +4 is a float running sum of float lengths */
    for (int s = 0; s < t->nsections; s++) {
        float flen = t->sec[s].length_f;
        bump_subdivide(&b, 0, 0, 0, 0, fstart, flen, 0);
        fstart = fstart + flen;
    }
    const TrackSection *L = &t->sec[t->nsections - 1];
    long need = round_even((L->length * L->tmax + L->start) * 5.0 + 1.0);
    while (b.n < need)
        bump_push(&b, 0.0);
    bump_push(&b, 0.0); /* guard for dlong exactly at the end */
    t->bump = b.v;
    t->nbump = b.n;
    return b.v != NULL;
}

Track *track_load_mem(const uint8_t *data, size_t size, const char *name)
{
    Track *t = calloc(1, sizeof *t);
    if (!t)
        return NULL;
    snprintf(t->name, sizeof t->name, "%s", name ? name : "?");
    if (!parse(t, data, size) || !build_bumps(t)) {
        track_free(t);
        return NULL;
    }
    return t;
}

Track *track_load(const char *name)
{
    char dat[256], trk[64];
    snprintf(dat, sizeof dat, "tracks/%s/%s.dat", name, name);
    snprintf(trk, sizeof trk, "%s.trk", name);
    DatArchive a;
    if (!dat_open(&a, dat)) {
        fprintf(stderr, "track: cannot open %s\n", dat);
        return NULL;
    }
    Track *t = NULL;
    const DatEntry *e = dat_find(&a, trk);
    const uint8_t *p = e ? dat_entry_data(&a, e) : NULL;
    if (p)
        t = track_load_mem(p, e->size, name);
    else
        fprintf(stderr, "track: %s not in %s\n", trk, dat);
    dat_close(&a);
    return t;
}

bool track_grid_stall0(const char *name, double *dlong, double *dlat)
{
    return track_grid_stall(name, 0, dlong, dlat);
}

/* track.ini [ starting_grid_0 ] stall_K = dlong dlat (metres) — the original's starting grid. */
bool track_grid_stall(const char *name, int stall, double *dlong, double *dlat)
{
    char key[24];
    snprintf(key, sizeof key, "stall_%d", stall);
    size_t klen = strlen(key);
    char path[256];
    snprintf(path, sizeof path, "tracks/%s/track.ini", name);
    uint8_t *data;
    size_t size;
    if (!fs_read_all(path, &data, &size))
        return false;
    char *text = malloc(size + 1);
    if (!text) {
        free(data);
        return false;
    }
    memcpy(text, data, size);
    text[size] = 0;
    free(data);
    bool in_grid = false, ok = false;
    for (char *line = strtok(text, "\r\n"); line && !ok; line = strtok(NULL, "\r\n")) {
        while (*line == ' ' || *line == '\t')
            line++;
        if (*line == '[')
            in_grid = strstr(line, "starting_grid_0") != NULL;
        else if (in_grid && !strncmp(line, key, klen) &&
                 (line[klen] == ' ' || line[klen] == '\t' || line[klen] == '=')) {
            char *eq = strchr(line, '=');
            ok = eq && sscanf(eq + 1, "%lf %lf", dlong, dlat) == 2;
        }
    }
    free(text);
    return ok;
}

void track_free(Track *t)
{
    if (!t)
        return;
    free(t->raw_sec);
    free(t->raw_line);
    free(t->sec);
    free(t->surf_pool);
    free(t->bump);
    free(t);
}

double track_length(const Track *t) { return t->length; }

/* ---- shared evaluation helpers (track_internal.h) --------------------------------------- */

#include "race/track_internal.h"

double track_bump(const Track *t, int kind, double dlong, double dlat)
{
    switch (kind) {
    case 1: case 2: case 3: {
        long i = round_even(dlong * 5.0);
        if (i < 0)
            i = 0;
        if (i >= t->nbump)
            i = t->nbump - 1;
        return t->bump[i];
    }
    case 4: case 5: case 6: case 7: {
        unsigned i = (unsigned)round_even(dlong * 5.0) & 15u;
        unsigned j = (unsigned)round_even(dlat * 5.0) & 15u;
        return track_bump_grid[i * 16 + j];
    }
    default:
        return 0.0;
    }
}

int trk_wrap_section(const Track *t, int s)
{
    if (s < 0)
        return t->nsections - 1;
    if (s >= t->nsections)
        return 0;
    return s;
}

/* t, lat, direction of (x, y) in section s (FUN_004649a0 / FUN_00461970 per-section part). */
void trk_section_coords(const TrackSection *S, double x, double y, double *t, double *lat,
                        double dir[2])
{
    if (S->type == 1) {
        double dx = x - S->ox, dy = y - S->oy;
        *t = S->ax * dx + S->ay * dy;
        *lat = dx * S->nx + dy * S->ny;
        dir[0] = S->ny;
        dir[1] = -S->nx;
    } else if (S->type == 2) {
        double dx = x - S->ox, dy = y - S->oy;
        /* the original's float differences pick the rsqrt table bucket (lat jumps by up to
         * ~1 cm at bucket boundaries on a 300 m radius) */
        float fdx = (float)((float)x - (float)S->ox), fdy = (float)((float)y - (float)S->oy);
        double k = track_rsqrt((double)fdy * fdy + (double)fdx * fdx);
        double ang = atan2(dy * S->ax - dx * S->ay, dy * S->ay + dx * S->ax);
        *t = ang * S->inv_sweep;
        *lat = S->radius - 1.0 / k;
        dir[0] = -(k * dy);
        dir[1] = k * dx;
        if (S->inv_sweep < 0) {
            *lat = -*lat;
            dir[0] = -dir[0];
            dir[1] = -dir[1];
        }
    } else {
        *t = 0;
        *lat = 0;
        dir[0] = 1;
        dir[1] = 0;
    }
}

/* Surface record walk: index j with b_j(t) <= lat, starting at record `start` (the original's
 * forward-then-backward search, so ties depend on the start like in the original). */
int trk_surf_walk(const TrackSection *S, int start, double t, double lat)
{
    int i = start;
    if (i > S->nsurf + 1)
        i = S->nsurf + 1;
    if (i < 1)
        i = 1;
    while (i < S->nsurf + 1 && S->surf[i].dlat * t + S->surf[i].lat0 < lat)
        i++;
    int j = i - 1;
    while (j > 0 && lat < S->surf[j].dlat * t + S->surf[j].lat0)
        j--;
    return j;
}

/* Height record walk on the lateral bounds: s with B_s <= lat. */
int trk_height_walk(const Track *t, int start, double lat)
{
    int i = start;
    if (i > t->nlines + 1)
        i = t->nlines + 1;
    if (i < 1)
        i = 1;
    while (i < t->nlines + 1 && t->bound[i] < lat)
        i++;
    int j = i - 1;
    while (j > 0 && lat < t->bound[j])
        j--;
    return j;
}

/* Height of record s at (t, lat): z (no bump) and the negated slopes along the track (per m)
 * and across. `edges`: FUN_00465d00's edge handling of dz/dt outside the record; otherwise the
 * interior formula everywhere (FUN_00461970/00462a50, wall planes). */
void trk_height(const Track *tr, const TrackSection *S, int s, double t, double lat, bool edges,
                double *z, double *gs, double *gl)
{
    const TrackHeight *h = &S->height[s];
    double u = (lat - tr->bound[s]) * tr->inv_width[s + 1];
    double Z0 = ((h->z0[0] * t + h->z0[1]) * t + h->z0[2]) * t + h->z0[3];
    double DZ = ((h->dz[0] * t + h->dz[1]) * t + h->dz[2]) * t + h->dz[3];
    double dZ0 = (h->dz0[0] * t + h->dz0[1]) * t + h->z0[2];
    double ddZ = (h->ddz[0] * t + h->ddz[1]) * t + h->dz[2];
    double dzdt;
    if (!edges || (lat - tr->bound[s + 1] < 0.0 && lat - tr->bound[s] > 0.0))
        dzdt = ddZ * u + dZ0;
    else if (lat - tr->bound[s + 1] < 0.0)
        dzdt = dZ0;
    else {
        const TrackHeight *n = &S->height[s + 1 <= tr->nlines + 1 ? s + 1 : s];
        dzdt = (n->dz0[0] * t + n->dz0[1]) * t + n->z0[2];
    }
    *z = u * DZ + Z0;
    *gs = -dzdt * S->inv_length;
    *gl = -DZ * tr->inv_width[s + 1];
}

/* Surface normal from the negated slopes and the direction (table rsqrt). */
RV3 trk_normal(double gs, double gl, const double dir[2])
{
    double nx = gs * dir[0] - gl * dir[1];
    double ny = gs * dir[1] + gl * dir[0];
    float fx = (float)nx, fy = (float)ny;
    double k = track_rsqrt((double)fy * fy + (double)fx * fx + 1.0);
    return rv3(k * nx, k * ny, k);
}

/* ---- world -> track ---------------------------------------------------------------------- */

static void fill_pos(const Track *t, int sec, double tt, double lat, const double dir[2], int surf,
                     int hrec, TrackPos *out)
{
    const TrackSection *S = &t->sec[sec];
    double z, gs, gl;
    trk_height(t, S, hrec, tt, lat, false, &z, &gs, &gl);
    out->section = sec;
    out->x = out->y = 0;
    out->t = tt;
    out->dlong = S->length * tt + S->start;
    out->dlat = lat;
    out->dir[0] = dir[0];
    out->dir[1] = dir[1];
    out->z = z;
    out->normal = trk_normal(gs, gl, dir);
    out->kind = S->surf[surf].kind;
    out->z_bump = z + track_bump(t, out->kind, out->dlong, lat);
    out->surf = surf;
    out->height_rec = hrec;
}

static int pack_hint(int surf, int hrec, int sec)
{
    return (int)(((uint32_t)(surf & 0xff) << 24) | ((uint32_t)(hrec & 0xff) << 16) |
                 ((uint32_t)sec & 0xffffu));
}

bool track_locate(const Track *t, double x, double y, int *hint, TrackPos *out)
{
    uint32_t h = hint ? (uint32_t)*hint : 0;
    int sec = (int)(h & 0xffff), hs = (int)((h >> 16) & 0xff), ss = (int)(h >> 24);
    if (sec >= t->nsections) {
        sec = 0;
        hs = 0;
        ss = 0;
    }
    double tt, lat, dir[2];
    int dirstep;
    double best;
    int best_sec;
    trk_section_coords(&t->sec[sec], x, y, &tt, &lat, dir);
    if (tt < 0) {
        dirstep = -1;
        best = BIG;
        best_sec = 0;
    } else if (tt <= t->sec[sec].tmax) {
        const TrackSection *S = &t->sec[sec];
        int j = trk_surf_walk(S, ss + 1, tt, lat);
        if (j > 0 && j < S->nsurf) {
            int hr = trk_height_walk(t, hs + 1, lat);
            fill_pos(t, sec, tt, lat, dir, j, hr, out);
            out->x = x;
            out->y = y;
            if (hint)
                *hint = pack_hint(j, hr, sec);
            return true;
        }
        dirstep = 1;
        best = fabs(lat);
        best_sec = sec;
    } else {
        dirstep = 1;
        best = BIG;
        best_sec = 0;
    }
    /* FUN_00461ff0: walk the sections in one direction until back at the start */
    int start = sec;
    int s = trk_wrap_section(t, sec + dirstep);
    for (int guard = 0; guard <= t->nsections + 1; guard++) {
        if (s == start) {
            const TrackSection *S = &t->sec[best_sec];
            trk_section_coords(S, x, y, &tt, &lat, dir);
            if (tt < 0 || tt > S->tmax)
                tt = 0;
            int j = trk_surf_walk(S, S->nsurf / 2 + 1, tt, lat);
            int hr = trk_height_walk(t, hs + 1, lat);
            fill_pos(t, best_sec, tt, lat, dir, j, hr, out);
            out->x = x;
            out->y = y;
            if (hint)
                *hint = pack_hint(j, hr, best_sec);
            return false;
        }
        const TrackSection *S = &t->sec[s];
        trk_section_coords(S, x, y, &tt, &lat, dir);
        if (tt >= 0 && tt <= S->tmax) {
            int j = trk_surf_walk(S, S->nsurf / 2 + 1, tt, lat);
            if (j > 0 && j < S->nsurf) {
                int hr = trk_height_walk(t, hs + 1, lat);
                fill_pos(t, s, tt, lat, dir, j, hr, out);
                out->x = x;
                out->y = y;
                if (hint)
                    *hint = pack_hint(j, hr, s);
                return true;
            }
            if (fabs(lat) < best) {
                best = fabs(lat);
                best_sec = s;
            }
        }
        s = trk_wrap_section(t, s + dirstep);
    }
    return false;
}

/* ---- track -> world ---------------------------------------------------------------------- */

bool track_point(const Track *t, double dlong, double dlat, int *hint, TrackPos *out)
{
    uint32_t h = hint ? (uint32_t)*hint : 0;
    int sec = (int)(h & 0xffff), hs = (int)((h >> 16) & 0xff), ss = (int)(h >> 24);
    if (t->length > 0) {
        while (dlong > t->length)
            dlong -= t->length;
        while (dlong < 0)
            dlong += t->length;
    }
    if (sec >= t->nsections) {
        sec = 0;
        hs = 0;
        ss = 0;
    }
    while (dlong < t->sec[sec].start && sec > 0)
        sec--;
    while (sec < t->nsections - 1 && t->sec[sec + 1].start <= dlong)
        sec++;
    const TrackSection *S = &t->sec[sec];
    double ds = dlong - S->start, tt = ds * S->inv_length, dir[2] = {1, 0}, x = 0, y = 0;
    if (S->type == 1) {
        dir[0] = S->ny;
        dir[1] = -S->nx;
        x = dir[0] * ds + dlat * S->nx + S->ox;
        y = dir[1] * ds + dlat * S->ny + S->oy;
    } else if (S->type == 2) {
        double a = S->sweep * tt + S->angle0;
        dir[0] = cos(a);
        dir[1] = sin(a);
        if (S->inv_sweep >= 0) {
            double r = S->radius - dlat;
            x = dir[1] * r + S->ox;
            y = S->oy - dir[0] * r;
        } else {
            double r = S->radius + dlat;
            x = S->ox - dir[1] * r;
            y = dir[0] * r + S->oy;
        }
    }
    int j = trk_surf_walk(S, ss + 1, tt, dlat);
    int hr = trk_height_walk(t, hs + 1, dlat);
    fill_pos(t, sec, tt, dlat, dir, j, hr, out);
    out->x = x;
    out->y = y;
    if (hint)
        *hint = pack_hint(j, hr, sec);
    return true;
}

bool track_place(const Track *t, double dlong, double dlat, RV3 *pos, double *heading)
{
    int hint = 0;
    TrackPos p;
    if (!track_point(t, dlong, dlat, &hint, &p))
        return false;
    if (pos)
        *pos = rv3(p.x, p.y, p.z_bump);
    if (heading)
        *heading = atan2(p.dir[1], p.dir[0]);
    return true;
}
