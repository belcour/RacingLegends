/* Shadow rays against the frame's TLAS (ray queries; built by src/render/vkr.c over the
 * world triangles). Without ray tracing support (shader variant without USE_RT) everything
 * is visible. */

#ifdef USE_RT
layout(set = 1, binding = 11) uniform accelerationStructureEXT tlas;
#endif

bool raytracing_available()
{
#ifdef USE_RT
    return frame.rt.y != 0u;
#else
    return false;
#endif
}

/* 1 if nothing blocks the ray from o along d (unit) up to t_max; `self` (triangle index in
 * the vertex buffer) is ignored. Cut-out and translucent polygons are alpha-tested. */
float visibility(vec3 o, vec3 d, float t_max, uint self)
{
#ifdef USE_RT
    if (frame.rt.y == 0u)
        return 1.0;
    rayQueryEXT rq;
    rayQueryInitializeEXT(rq, tlas, gl_RayFlagsTerminateOnFirstHitEXT, 0xFFu, o, 1e-4, d, t_max);
    while (rayQueryProceedEXT(rq)) {
        uint tri = uint(rayQueryGetIntersectionPrimitiveIndexEXT(rq, false)) + frame.rt.z;
        if (tri == self)
            continue;
        Vertex a = fetch_vertex(tri * 3u);
        if (a.color.a < 0.996 || texflags[a.tex] != 0u) {
            Vertex b = fetch_vertex(tri * 3u + 1u), c = fetch_vertex(tri * 3u + 2u);
            vec2 bc = rayQueryGetIntersectionBarycentricsEXT(rq, false);
            vec3 w = vec3(1.0 - bc.x - bc.y, bc.x, bc.y);
            vec2 uv = w.x * a.uv + w.y * b.uv + w.z * c.uv;
            float alpha = dot(w, vec3(a.color.a, b.color.a, c.color.a)) *
                          textureLod(textures[nonuniformEXT(a.tex)], uv, 0.0).a;
            if (alpha < 0.5)
                continue;
        }
        rayQueryConfirmIntersectionEXT(rq);
    }
    return rayQueryGetIntersectionTypeEXT(rq, true) == gl_RayQueryCommittedIntersectionNoneEXT ? 1.0 : 0.0;
#else
    return 1.0;
#endif
}

/* cosine-weighted direction around n (pdf cos / pi) */
vec3 sample_cosine(vec3 n, vec2 u)
{
    float r = sqrt(u.x), phi = 6.2831853 * u.y;
    vec3 t = normalize(abs(n.z) < 0.999 ? cross(n, vec3(0, 0, 1)) : cross(n, vec3(1, 0, 0)));
    vec3 b = cross(n, t);
    return normalize(t * (r * cos(phi)) + b * (r * sin(phi)) + n * sqrt(max(1.0 - u.x, 0.0)));
}

/* direction inside the sun's disc (soft shadows) */
vec3 sample_cone(vec3 axis, float cos_max, vec2 u)
{
    float cos_t = mix(1.0, cos_max, u.x), sin_t = sqrt(max(1.0 - cos_t * cos_t, 0.0));
    float phi = 6.2831853 * u.y;
    vec3 t = normalize(abs(axis.z) < 0.999 ? cross(axis, vec3(0, 0, 1)) : cross(axis, vec3(1, 0, 0)));
    vec3 b = cross(axis, t);
    return normalize(t * cos(phi) * sin_t + b * sin(phi) * sin_t + axis * cos_t);
}
