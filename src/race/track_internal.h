/* race/track: helpers shared by track.c and track_contact.c (not part of the public API). */
#ifndef GPL_RACE_TRACK_INTERNAL_H
#define GPL_RACE_TRACK_INTERNAL_H

#include "race/track.h"

extern const float track_bump_grid[256];

/* The original's 1/sqrt (table 0x697a10 + one Newton step). */
double track_rsqrt(double x);
int trk_wrap_section(const Track *t, int s);
void trk_section_coords(const TrackSection *S, double x, double y, double *t, double *lat,
                        double dir[2]);
int trk_surf_walk(const TrackSection *S, int start, double t, double lat);
int trk_height_walk(const Track *t, int start, double lat);
void trk_height(const Track *tr, const TrackSection *S, int s, double t, double lat, bool edges,
                double *z, double *gs, double *gl);
RV3 trk_normal(double gs, double gl, const double dir[2]);

#endif
