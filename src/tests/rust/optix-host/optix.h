// The device interface of OptiX on the host. optixTrace visits every object in a loop. It calls the intersection
// programs, the closest-hit program and the miss program of the shader files. An occlusion ray takes the nearest hit
// instead of any hit, with the same result. This header supplies what OptiX does in
// hardware: the motion transforms, the choice of the nearest hit and the triangle test. These parts use doubles.
#pragma once
#include "optix_types.h"
#include <vector>

namespace host {
struct Mesh {
    std::vector<float4> vertices;
    std::vector<uint4> faces;
};
// A traversable object. The matrices are the rows of the object-to-world transform at the two motion keys.
struct Object {
    void (*intersect)();  // null for a triangle mesh
    const Mesh* mesh;
    float key[2][12];
    const void* record;  // the shader binding table entry of the closest-hit program
};
struct Scene {
    std::vector<Object> objects;
    float begin = 0, end = 1;  // times of the motion keys
    const void* miss = nullptr;
    void (*closest_hit)() = nullptr;
    void (*miss_program)() = nullptr;
};
struct Ray {
    float3 origin, direction, object_origin, object_direction;
    float tmin, tmax, time;
    unsigned payload[3];
    const Object* object;
    double matrix[12], inverse[9];
    unsigned attributes[8];
    bool triangle;
    int primitive;
    float2 barycentrics;
};
inline const void* raygen;
inline uint3 index, dimensions;
inline std::vector<Ray*> rays;
inline Ray& ray() { return *rays.back(); }

inline void set_object(Ray& r, const Scene& scene, const Object& o) {
    double u = (double(r.time) - scene.begin) / (double(scene.end) - scene.begin);
    u = u < 0 ? 0 : u > 1 ? 1 : u;
    r.object = &o;
    double* m = r.matrix;
    for (int i = 0; i < 12; i++) m[i] = o.key[0][i] + (double(o.key[1][i]) - o.key[0][i]) * u;
    double* v = r.inverse;
    double c[3] = {m[5] * m[10] - m[6] * m[9], m[6] * m[8] - m[4] * m[10], m[4] * m[9] - m[5] * m[8]};
    double det = m[0] * c[0] + m[1] * c[1] + m[2] * c[2];
    v[0] = c[0] / det; v[1] = (m[2] * m[9] - m[1] * m[10]) / det; v[2] = (m[1] * m[6] - m[2] * m[5]) / det;
    v[3] = c[1] / det; v[4] = (m[0] * m[10] - m[2] * m[8]) / det; v[5] = (m[2] * m[4] - m[0] * m[6]) / det;
    v[6] = c[2] / det; v[7] = (m[1] * m[8] - m[0] * m[9]) / det; v[8] = (m[0] * m[5] - m[1] * m[4]) / det;
    double p[3] = {r.origin.x - m[3], r.origin.y - m[7], r.origin.z - m[11]};
    double d[3] = {r.direction.x, r.direction.y, r.direction.z};
    auto row = [&](int i, const double* a) { return float(v[3 * i] * a[0] + v[3 * i + 1] * a[1] + v[3 * i + 2] * a[2]); };
    r.object_origin = {row(0, p), row(1, p), row(2, p)};
    r.object_direction = {row(0, d), row(1, d), row(2, d)};
}
inline void triangles(Ray& r, const Mesh& mesh) {
    struct V { double x, y, z; };
    auto sub = [](V a, V b) { return V{a.x - b.x, a.y - b.y, a.z - b.z}; };
    auto dot = [](V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; };
    auto cross = [](V a, V b) { return V{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; };
    V o{r.object_origin.x, r.object_origin.y, r.object_origin.z}, d{r.object_direction.x, r.object_direction.y, r.object_direction.z};
    for (size_t i = 0; i < mesh.faces.size(); i++) {
        auto at = [&](unsigned k) { const float4& p = mesh.vertices[k]; return V{p.x, p.y, p.z}; };
        V a = at(mesh.faces[i].x), e = sub(at(mesh.faces[i].y), a), f = sub(at(mesh.faces[i].z), a);
        V p = cross(d, f);
        double det = dot(e, p);
        if (det == 0) continue;
        V s = sub(o, a), q = cross(s, e);
        double u = dot(s, p) / det, v = dot(d, q) / det, t = dot(f, q) / det;
        if (u < 0 || v < 0 || u + v > 1 || !(t > r.tmin && t < r.tmax)) continue;
        r.tmax = float(t);
        r.triangle = true;
        r.primitive = int(i);
        r.barycentrics = {float(u), float(v)};
    }
}
}  // namespace host

inline float3 optixGetWorldRayOrigin() { return host::ray().origin; }
inline float3 optixGetWorldRayDirection() { return host::ray().direction; }
inline float3 optixGetObjectRayOrigin() { return host::ray().object_origin; }
inline float3 optixGetObjectRayDirection() { return host::ray().object_direction; }
inline float optixGetRayTmin() { return host::ray().tmin; }
inline float optixGetRayTmax() { return host::ray().tmax; }
inline float optixGetRayTime() { return host::ray().time; }
inline bool optixIsTriangleHit() { return host::ray().triangle; }
inline unsigned optixGetPrimitiveIndex() { return host::ray().primitive; }
inline float2 optixGetTriangleBarycentrics() { return host::ray().barycentrics; }
inline uint3 optixGetLaunchIndex() { return host::index; }
inline uint3 optixGetLaunchDimensions() { return host::dimensions; }
inline unsigned long long optixGetSbtDataPointer() {
    if (host::rays.empty()) return reinterpret_cast<unsigned long long>(host::raygen);
    return reinterpret_cast<unsigned long long>(host::ray().object->record);
}
inline unsigned optixGetPayload_0() { return host::ray().payload[0]; }
inline unsigned optixGetPayload_1() { return host::ray().payload[1]; }
inline unsigned optixGetPayload_2() { return host::ray().payload[2]; }
#define HOST_ATTRIBUTE(I) inline unsigned optixGetAttribute_##I() { return host::ray().attributes[I]; }
HOST_ATTRIBUTE(0) HOST_ATTRIBUTE(1) HOST_ATTRIBUTE(2) HOST_ATTRIBUTE(3)
HOST_ATTRIBUTE(4) HOST_ATTRIBUTE(5) HOST_ATTRIBUTE(6) HOST_ATTRIBUTE(7)
#undef HOST_ATTRIBUTE
template <class... A> bool optixReportIntersection(float t, unsigned, A... attributes) {
    host::Ray& r = host::ray();
    if (!(t > r.tmin && t < r.tmax)) return false;
    unsigned values[8] = {unsigned(attributes)...};
    memcpy(r.attributes, values, sizeof values);
    r.tmax = t;
    r.triangle = false;
    return true;
}
inline float3 optixTransformNormalFromObjectToWorldSpace(float3 n) {
    const double* v = host::ray().inverse;
    auto column = [&](int i) { return float(v[i] * n.x + v[3 + i] * n.y + v[6 + i] * n.z); };
    return {column(0), column(1), column(2)};
}
inline float3 optixTransformPointFromObjectToWorldSpace(float3 p) {
    const double* m = host::ray().matrix;
    auto row = [&](int i) { return float(m[4 * i] * p.x + m[4 * i + 1] * p.y + m[4 * i + 2] * p.z + m[4 * i + 3]); };
    return {row(0), row(1), row(2)};
}
inline void optixTrace(OptixTraversableHandle root, float3 origin, float3 direction, float tmin, float tmax, float time,
                       OptixVisibilityMask, unsigned, unsigned, unsigned, unsigned, unsigned& p0, unsigned& p1, unsigned& p2) {
    const host::Scene& scene = *reinterpret_cast<const host::Scene*>(root);
    host::Ray r{};
    r.origin = origin; r.direction = direction;
    r.tmin = tmin; r.tmax = tmax; r.time = time;
    r.payload[0] = p0; r.payload[1] = p1; r.payload[2] = p2;
    host::rays.push_back(&r);
    host::Ray best = r;
    best.object = nullptr;
    for (const host::Object& o : scene.objects) {
        host::set_object(r, scene, o);
        float limit = r.tmax;
        if (o.mesh) host::triangles(r, *o.mesh); else o.intersect();
        if (r.tmax < limit) best = r;
    }
    r = best;
    if (r.object) {
        scene.closest_hit();
    } else {
        // The miss program reads its own record.
        host::Object miss{};
        miss.record = scene.miss;
        r.object = &miss;
        scene.miss_program();
    }
    host::rays.pop_back();
}
