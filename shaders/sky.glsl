/* Procedural sky: single-scattering Earth atmosphere (Rayleigh, Mie, ozone), after Hillaire,
 * "A Scalable and Production Ready Sky and Atmosphere Rendering Technique" (EGSR 2020).
 * sky.comp fills a sky-view LUT (radiance per view direction, relative to the sun azimuth)
 * once per frame; shading passes read it with sky_radiance() and add the sun disc, clouds
 * and display encoding. Units: km, radiance for a sun of illuminance 1 (scaled by exposure). */

const float SKY_PI = 3.14159265;
const float R_GROUND = 6360.0;
const float R_TOP = 6460.0;
const vec3 RAYLEIGH_SCATTER = vec3(5.802, 13.558, 33.1) * 1e-3; /* per km */
const float RAYLEIGH_H = 8.0;
const float MIE_SCATTER = 3.996e-3;
const float MIE_EXTINCT = 4.40e-3;
const float MIE_H = 1.2;
const float MIE_G = 0.8;
const vec3 OZONE_ABSORB = vec3(0.650, 1.881, 0.085) * 1e-3;
/* The sun: a disc of the mean apparent radius (0.2666 deg, 959.6 arcsec), illuminance 1 at
 * the top of the atmosphere, limb-darkened I(mu)/I(1) = 1 - u (1 - mu) (linear law; u for
 * roughly 620/550/450 nm, after Neckel & Labs 1994). */
const float SUN_ANGULAR_RADIUS = 0.0046524;
const float SUN_SIN_RADIUS = 0.0046524;     /* sin(radius), to this precision the same */
const float SUN_ONE_MINUS_COS = 1.0822e-5;  /* 1 - cos(radius) = 2 sin^2(radius / 2) */
const float SUN_SOLID_ANGLE = 6.7999e-5;    /* 2 pi (1 - cos(radius)) sr */
const vec3 SUN_LIMB_U = vec3(0.50, 0.58, 0.72);

layout(set = 1, binding = 8) uniform sampler2D sky_lut;
#ifndef SKY_STATE_WRITE
#define SKY_STATE_ACCESS readonly
#else
#define SKY_STATE_ACCESS
#endif
layout(set = 1, binding = 9, std430) SKY_STATE_ACCESS buffer SkyState {
    vec4 sun_transmittance; /* sun colour seen from the camera (rgb) */
    vec4 zenith;            /* sky radiance straight up, for ambient light */
    vec4 irradiance_up;     /* sky irradiance on an upward surface (sky_dist.comp) */
    vec4 irradiance_down;   /* ... on a downward one (the ground below the horizon) */
} sky_state;

/* Sky-view LUT size (SKY_LUT_W/H in src/render/vkr.c) */
#define SKY_W 192
#define SKY_H 108

/* Importance sampling distribution over the LUT texels (sky_dist.comp): weight = luminance
 * x solid angle; marginal CDF over rows, conditional CDF within each row. */
#ifndef SKY_DIST_WRITE
#define SKY_DIST_ACCESS readonly
#else
#define SKY_DIST_ACCESS
#endif
layout(set = 1, binding = 10, std430) SKY_DIST_ACCESS buffer SkyDist {
    float total;
    float pad0, pad1, pad2;
    float marg[SKY_H];
    float cond[SKY_H * SKY_W];
} sky_dist;

bool sky_enabled() { return frame.sky.x > 0.5; }

/* camera position in the planet frame (z up from the planet centre), km */
float sky_altitude() { return clamp(frame.camera.z * 1e-3, 0.002, 50.0); }

vec3 sky_sun_dir() { return frame.sun_dir.xyz; }

/* distance to the sphere of radius r along a ray from height |p| (p.z, origin at centre),
 * -1 if missed; `far` picks the far intersection */
float ray_sphere(vec3 p, vec3 d, float r, bool far)
{
    float b = dot(p, d), c = dot(p, p) - r * r, disc = b * b - c;
    if (disc < 0.0)
        return -1.0;
    float s = sqrt(disc), t0 = -b - s, t1 = -b + s;
    if (far)
        return t1;
    return t0 >= 0.0 ? t0 : (t1 >= 0.0 ? t1 : -1.0);
}

/* extinction coefficient (rgb) and scattering parts at height h above the ground */
void medium(float h, out vec3 extinct, out vec3 ray_scat, out float mie_scat)
{
    float dr = exp(-h / RAYLEIGH_H), dm = exp(-h / MIE_H);
    float oz = max(0.0, 1.0 - abs(h - 25.0) / 15.0);
    ray_scat = RAYLEIGH_SCATTER * dr;
    mie_scat = MIE_SCATTER * dm;
    extinct = ray_scat + MIE_EXTINCT * dm + OZONE_ABSORB * oz;
}

vec3 transmittance_to_sun(vec3 p, vec3 sun)
{
    /* behind the planet: the sun below this point's horizon (an intersection test misfires
     * for points on the ground at float precision) */
    float r = length(p), mu = dot(p, sun) / r;
    if (mu < -sqrt(max(1.0 - (R_GROUND / r) * (R_GROUND / r), 0.0)))
        return vec3(0.0);
    float t_max = ray_sphere(p, sun, R_TOP, true);
    const int N = 10;
    vec3 od = vec3(0.0);
    float dt = t_max / float(N);
    for (int i = 0; i < N; i++) {
        vec3 q = p + sun * (float(i) + 0.5) * dt;
        vec3 e, rs;
        float ms;
        medium(length(q) - R_GROUND, e, rs, ms);
        od += e * dt;
    }
    return exp(-od);
}

float phase_rayleigh(float c) { return 3.0 / (16.0 * SKY_PI) * (1.0 + c * c); }

float phase_mie(float c)
{
    /* Cornette-Shanks */
    float g2 = MIE_G * MIE_G;
    return 3.0 / (8.0 * SKY_PI) * (1.0 - g2) * (1.0 + c * c) /
           ((2.0 + g2) * pow(1.0 + g2 - 2.0 * MIE_G * c, 1.5));
}

/* Radiance along a view ray (planet frame), with the ground (albedo `ground`) where it hits. */
vec3 integrate_sky(vec3 p, vec3 d, vec3 sun, vec3 ground)
{
    float t_ground = ray_sphere(p, d, R_GROUND, false);
    float t_max = t_ground > 0.0 ? t_ground : ray_sphere(p, d, R_TOP, true);
    float c = dot(d, sun);
    float pr = phase_rayleigh(c), pm = phase_mie(c);
    const int N = 40;
    vec3 L = vec3(0.0), T = vec3(1.0);
    float t_prev = 0.0;
    for (int i = 0; i < N; i++) {
        float f = (float(i) + 0.5) / float(N);
        float t = t_max * f * f; /* denser samples near the camera */
        float dt = t - t_prev;
        t_prev = t;
        vec3 q = p + d * t;
        vec3 e, rs;
        float ms;
        medium(length(q) - R_GROUND, e, rs, ms);
        vec3 ts = transmittance_to_sun(q, sun);
        /* scattered light, plus a crude isotropic multiple-scattering term */
        vec3 S = (rs * pr + ms * pm) * ts + (rs + ms) * 0.08 * max(sun.z, 0.0);
        vec3 step_t = exp(-e * dt);
        L += T * S * (1.0 - step_t) / max(e, vec3(1e-7)); /* energy-conserving step */
        T *= step_t;
    }
    if (t_ground > 0.0) {
        vec3 q = p + d * t_ground, n = normalize(q);
        vec3 ts = transmittance_to_sun(q, sun);
        L += T * ground / SKY_PI * (ts * max(dot(n, sun), 0.0) + 0.15 * max(sun.z, 0.0));
    }
    return L;
}

/* Sky-view LUT: u = angle from the sun's azimuth / pi, v = elevation with a square-root
 * mapping that concentrates texels around the horizon (Hillaire 2020, 5.3). */
vec2 sky_lut_uv(vec3 d)
{
    vec3 s = sky_sun_dir();
    float h = sky_altitude();
    float horizon = -acos(clamp(R_GROUND / (R_GROUND + h), 0.0, 1.0)); /* elevation, < 0 */
    float elev = asin(clamp(d.z, -1.0, 1.0));
    float v;
    if (elev >= horizon)
        v = 0.5 + 0.5 * sqrt((elev - horizon) / (0.5 * SKY_PI - horizon));
    else
        v = 0.5 - 0.5 * sqrt((horizon - elev) / (horizon + 0.5 * SKY_PI));
    vec2 a = normalize(d.xy + vec2(1e-6, 0.0)), b = normalize(s.xy + vec2(1e-6, 0.0));
    float u = acos(clamp(dot(a, b), -1.0, 1.0)) / SKY_PI;
    return vec2(u, v);
}

/* elevation of LUT coordinate v (inverse of the mapping in sky_lut_uv) */
float sky_lut_elev(float v)
{
    float h = sky_altitude();
    float horizon = -acos(clamp(R_GROUND / (R_GROUND + h), 0.0, 1.0));
    if (v >= 0.5) {
        float k = (v - 0.5) * 2.0;
        return horizon + k * k * (0.5 * SKY_PI - horizon);
    }
    float k = (0.5 - v) * 2.0;
    return horizon - k * k * (horizon + 0.5 * SKY_PI);
}

/* solid angle of one LUT texel in row `row` (one azimuth half: each texel stands for two
 * mirrored directions, left and right of the sun) */
float sky_texel_solid_angle(int row)
{
    float e0 = sky_lut_elev(float(row) / float(SKY_H)), e1 = sky_lut_elev(float(row + 1) / float(SKY_H));
    return abs(sin(e1) - sin(e0)) * SKY_PI / float(SKY_W);
}

/* Draw a sky direction with probability proportional to the LUT radiance (three uniform
 * numbers); returns the direction and its solid-angle pdf. */
vec3 sky_sample(vec3 u, out float pdf)
{
    int lo = 0, hi = SKY_H - 1;
    while (lo < hi) {
        int mid = (lo + hi) >> 1;
        if (sky_dist.marg[mid] > u.x) hi = mid; else lo = mid + 1;
    }
    int row = lo;
    float m0 = row > 0 ? sky_dist.marg[row - 1] : 0.0, pr = sky_dist.marg[row] - m0;
    int base = row * SKY_W;
    lo = 0;
    hi = SKY_W - 1;
    while (lo < hi) {
        int mid = (lo + hi) >> 1;
        if (sky_dist.cond[base + mid] > u.y) hi = mid; else lo = mid + 1;
    }
    int col = lo;
    float c0 = col > 0 ? sky_dist.cond[base + col - 1] : 0.0, pc = sky_dist.cond[base + col] - c0;
    /* reuse the leftover of the random numbers for the position inside the texel */
    float fv = clamp((u.x - m0) / max(pr, 1e-12), 0.0, 1.0);
    float fu = clamp((u.y - c0) / max(pc, 1e-12), 0.0, 1.0);
    float e0 = sky_lut_elev(float(row) / float(SKY_H)), e1 = sky_lut_elev(float(row + 1) / float(SKY_H));
    float sin_e = mix(sin(e0), sin(e1), fv); /* uniform in solid angle */
    float cos_e = sqrt(max(1.0 - sin_e * sin_e, 0.0));
    float az = (float(col) + fu) / float(SKY_W) * SKY_PI;
    if (u.z < 0.5)
        az = -az; /* mirrored half */
    vec3 s = sky_sun_dir();
    float sun_az = atan(s.y, s.x + 1e-9);
    float a = sun_az + az;
    pdf = pr * pc / (2.0 * sky_texel_solid_angle(row));
    return vec3(cos_e * cos(a), cos_e * sin(a), sin_e);
}

/* solid-angle pdf of sky_sample() for direction d */
float sky_pdf(vec3 d)
{
    vec2 uv = sky_lut_uv(d);
    int row = clamp(int(uv.y * float(SKY_H)), 0, SKY_H - 1);
    int col = clamp(int(uv.x * float(SKY_W)), 0, SKY_W - 1);
    float pr = sky_dist.marg[row] - (row > 0 ? sky_dist.marg[row - 1] : 0.0);
    int base = row * SKY_W;
    float pc = sky_dist.cond[base + col] - (col > 0 ? sky_dist.cond[base + col - 1] : 0.0);
    return pr * pc / (2.0 * sky_texel_solid_angle(row));
}

vec3 sky_lut_dir(vec2 uv, out vec3 sun_local)
{
    vec3 s = sky_sun_dir();
    float elev = sky_lut_elev(uv.y);
    float az = uv.x * SKY_PI;
    float se = s.z;
    sun_local = vec3(sqrt(max(1.0 - se * se, 0.0)), 0.0, se);
    return vec3(cos(elev) * cos(az), cos(elev) * sin(az), sin(elev));
}

vec3 sky_radiance(vec3 d) { return textureLod(sky_lut, sky_lut_uv(d), 0.0).rgb; }

/* ---- clouds: one procedural layer -------------------------------------------------------- */

float hash12(vec2 p)
{
    vec3 q = fract(vec3(p.xyx) * 0.1031);
    q += dot(q, q.yzx + 33.33);
    return fract((q.x + q.y) * q.z);
}

float value_noise(vec2 p)
{
    vec2 i = floor(p), f = fract(p);
    vec2 u = f * f * (3.0 - 2.0 * f);
    return mix(mix(hash12(i), hash12(i + vec2(1, 0)), u.x),
               mix(hash12(i + vec2(0, 1)), hash12(i + vec2(1, 1)), u.x), u.y);
}

float fbm(vec2 p)
{
    float s = 0.0, a = 0.5;
    mat2 rot = mat2(0.8, -0.6, 0.6, 0.8);
    for (int i = 0; i < 6; i++) {
        s += a * value_noise(p);
        p = rot * p * 2.03 + 17.1;
        a *= 0.5;
    }
    return s;
}

const float CLOUD_BASE = 1800.0; /* m above the camera's ground */

/* Clouds over the sky radiance `bg` along world direction d. */
vec3 sky_clouds(vec3 d, vec3 bg)
{
    float cover = frame.sky.z;
    if (cover <= 0.0 || d.z <= 0.005)
        return bg;
    float t = (CLOUD_BASE - max(frame.camera.z, 0.0)) / d.z;
    vec2 p = (frame.camera.xy + d.xy * t) * (1.0 / 2500.0) + vec2(frame.sky.w * 0.004, frame.sky.w * 0.0015);
    float n = fbm(p);
    float density = smoothstep(1.0 - cover, 1.0 - cover + 0.35, n);
    if (density <= 0.0)
        return bg;
    float thick = smoothstep(1.0 - cover, 1.0, fbm(p + vec2(0.07, 0.05)));
    vec3 sun = sky_state.sun_transmittance.rgb;
    float c = dot(d, sky_sun_dir());
    float silver = 0.35 + 2.5 * phase_mie(c) * 0.25;
    vec3 lit = sun * (0.09 * (1.0 - 0.6 * thick) * silver + 0.02) + sky_state.zenith.rgb * 1.6;
    float fade = exp(-t * 1.2e-5); /* thinner towards the horizon (aerial perspective) */
    return mix(bg, lit, density * fade * 0.95);
}

/* ---- display ---------------------------------------------------------------------------- */

vec3 sky_to_display(vec3 L)
{
    vec3 x = L * frame.sky.y;          /* exposure */
    x = 1.0 - exp(-x);                 /* soft shoulder */
    vec3 lo = x * 12.92, hi = 1.055 * pow(x, vec3(1.0 / 2.4)) - 0.055;
    return mix(lo, hi, step(vec3(0.0031308), x)); /* sRGB encode: the frame is display-referred */
}

/* Angle between d and the sun's centre, precise for small angles (acos of a dot product is
 * not, at float precision this close to 1). Negative behind the observer. */
float sun_angle(vec3 d)
{
    vec3 s = sky_sun_dir();
    float sin_t = length(cross(d, s));
    return dot(d, s) > 0.0 ? asin(min(sin_t, 1.0)) : -1.0;
}

bool in_sun_disc(vec3 d)
{
    float a = sun_angle(d);
    return a >= 0.0 && a < SUN_ANGULAR_RADIUS;
}

/* Radiance of the sun disc along d (0 outside), through the atmosphere. Normalised so the
 * disc integrates to the transmitted illuminance: the limb law averages to 1 - u/3. `aa` is
 * the angular size of a pixel for an anti-aliased edge (0 = hard edge, for lighting). */
vec3 sun_radiance(vec3 d, float aa)
{
    float a = sun_angle(d);
    if (a < 0.0)
        return vec3(0.0);
    float cover = aa > 0.0 ? clamp((SUN_ANGULAR_RADIUS - a) / aa + 0.5, 0.0, 1.0)
                           : (a < SUN_ANGULAR_RADIUS ? 1.0 : 0.0);
    if (cover <= 0.0)
        return vec3(0.0);
    float r = min(a / SUN_ANGULAR_RADIUS, 1.0);
    float mu = sqrt(max(1.0 - r * r, 0.0));
    vec3 limb = 1.0 - SUN_LIMB_U * (1.0 - mu);
    return sky_state.sun_transmittance.rgb * limb * cover / (SUN_SOLID_ANGLE * (1.0 - SUN_LIMB_U / 3.0));
}

/* Sampling the disc in proportion to its limb-darkened radiance (luminance-weighted limb
 * coefficient), so the sun's estimator is nearly constant. Small-angle disc: radial
 * position r = angle / radius, mu = sqrt(1 - r^2). */
const float SUN_SAMPLE_U = 0.58;

/* solid-angle pdf of sample_sun() (0 outside the disc) */
float sun_pdf(vec3 d)
{
    float a = sun_angle(d);
    if (a < 0.0 || a >= SUN_ANGULAR_RADIUS)
        return 0.0;
    float r = a / SUN_ANGULAR_RADIUS, mu = sqrt(max(1.0 - r * r, 0.0));
    return (1.0 - SUN_SAMPLE_U * (1.0 - mu)) / (SUN_SOLID_ANGLE * (1.0 - SUN_SAMPLE_U / 3.0));
}

vec3 sample_sun(vec2 u)
{
    /* invert F(mu) = [(1 - k)(1 - mu^2) + 2k/3 (1 - mu^3)] / (1 - k/3) = u.x (Newton) */
    const float k = SUN_SAMPLE_U;
    float target = u.x * (1.0 - k / 3.0);
    float mu = sqrt(max(1.0 - u.x, 0.0));
    for (int i = 0; i < 4; i++) {
        float f = (1.0 - k) * (1.0 - mu * mu) + 2.0 * k / 3.0 * (1.0 - mu * mu * mu) - target;
        float df = -2.0 * mu * (1.0 - k) - 2.0 * k * mu * mu;
        mu = clamp(mu - f / min(df, -1e-6), 0.0, 1.0);
    }
    float r = sqrt(max(1.0 - mu * mu, 0.0));
    float theta = r * SUN_ANGULAR_RADIUS;
    float s_half = sin(0.5 * theta);
    float cos_t = 1.0 - 2.0 * s_half * s_half, sin_t = sin(theta);
    vec3 axis = sky_sun_dir();
    float phi = 6.2831853 * u.y;
    vec3 t = normalize(abs(axis.z) < 0.999 ? cross(axis, vec3(0, 0, 1)) : cross(axis, vec3(1, 0, 0)));
    vec3 b = cross(axis, t);
    return normalize(t * (cos(phi) * sin_t) + b * (sin(phi) * sin_t) + axis * cos_t);
}

/* Full sky (display values) along world direction d, with the sun disc; `pixel_angle` is
 * the angular size of a pixel (disc edge anti-aliasing). */
vec3 sky_color(vec3 d, float pixel_angle)
{
    vec3 L = sky_radiance(d) + sun_radiance(d, pixel_angle);
    L = sky_clouds(d, L);
    return sky_to_display(L);
}

/* Fog colour that blends into the sky: the horizon in the direction of d. */
vec3 sky_fog_color(vec3 d)
{
    vec2 h = normalize(d.xy + vec2(1e-6, 0.0));
    return sky_to_display(sky_radiance(normalize(vec3(h, 0.02))));
}
