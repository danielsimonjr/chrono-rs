// Scenes for the shader programs on the host. The program prints each scene and each sensor with its image, so the
// tests rebuild the same scene from the table. Every float is exact: 9 digits identify it.
//   v,x,y,z / n,x,y,z / t,u,v         vertices, normals and texture coordinates of the mesh
//   f,3 vertices,3 normals,3 uvs,material   one triangle
//   o,kind,3 sizes,start pose (7),end pose (7),material,3 velocities,3 spins,id   kind: 0 box, 1 sphere, 2 cylinder, 3 mesh
//   k,first,last                      times of the two motion keys after the padding of ChOptixGeometry
#pragma once
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono_sensor/optix/ChOptixDefinitions.h"
#include "optix.h"
#include <cstdarg>
#include <fstream>
#include <memory>
#include <random>

extern "C" {
inline ContextParameters params;
void __intersection__box_intersect();
void __intersection__sphere_intersect();
void __intersection__cylinder_intersect();
void __closesthit__material_shader();
void __miss__shader();
}

namespace host {
using namespace chrono;
#include "transform.inc"  // GetT3x4FromSRT and CalcInvRadialModel, extracted from the C++ sources

inline FILE* out;
inline void row(const char* tag, std::initializer_list<double> values) {
    fputs(tag, out);
    for (double v : values) fprintf(out, ",%.17g", v);
    fputc('\n', out);
}
inline float3 single(const ChVector3d& v) { return {float(v.x()), float(v.y()), float(v.z())}; }
inline float4 single(const ChQuaterniond& q) { return {float(q.e0()), float(q.e1()), float(q.e2()), float(q.e3())}; }

struct Body {
    int kind;
    ChVector3d size;
    ChFrame<> start, end;
    unsigned material = 0;
    ChVector3d velocity, spin;
    unsigned blended = 1;
};

struct World {
    Scene scene;
    Mesh mesh;
    std::vector<float4> normals;
    std::vector<float2> uvs;
    std::vector<uint4> normal_faces, uv_faces;
    std::vector<unsigned> face_materials;
    MeshParameters mesh_parameters{};
    std::vector<MaterialParameters> materials;
    std::vector<std::unique_ptr<MaterialRecordParameters>> records;
    MissParameters miss{};

    void vertex(float x, float y, float z) { mesh.vertices.push_back({x, y, z, 0}); row("v", {x, y, z}); }
    void normal(float x, float y, float z) { normals.push_back({x, y, z, 0}); row("n", {x, y, z}); }
    void uv(float x, float y) { uvs.push_back({x, y}); row("t", {x, y}); }
    void face(uint4 v, uint4 n, uint4 t, unsigned material) {
        mesh.faces.push_back(v); normal_faces.push_back(n); uv_faces.push_back(t); face_materials.push_back(material);
        row("f", {double(v.x), double(v.y), double(v.z), double(n.x), double(n.y), double(n.z), double(t.x), double(t.y), double(t.z), double(material)});
    }
    void body(const Body& b) {
        static void (*const programs[])() = {__intersection__box_intersect, __intersection__sphere_intersect, __intersection__cylinder_intersect, nullptr};
        Object o{};
        o.intersect = programs[b.kind];
        o.mesh = b.kind == 3 ? &mesh : nullptr;
        GetT3x4FromSRT(b.size, b.start.GetRotMat(), b.start.GetPos(), o.key[0]);
        GetT3x4FromSRT(b.size, b.end.GetRotMat(), b.end.GetPos(), o.key[1]);
        auto record = std::make_unique<MaterialRecordParameters>();
        *record = {b.material, b.blended, 0, single(b.velocity), single(b.spin), float(records.size())};
        o.record = record.get();
        auto pose = [](const ChFrame<>& f) { return std::vector<double>{f.GetPos().x(), f.GetPos().y(), f.GetPos().z(), f.GetRot().e0(), f.GetRot().e1(), f.GetRot().e2(), f.GetRot().e3()}; };
        auto a = pose(b.start), c = pose(b.end);
        row("o", {double(b.kind), b.size.x(), b.size.y(), b.size.z(), a[0], a[1], a[2], a[3], a[4], a[5], a[6], c[0], c[1], c[2], c[3], c[4], c[5], c[6],
                  double(b.material), b.velocity.x(), b.velocity.y(), b.velocity.z(), b.spin.x(), b.spin.y(), b.spin.z(), double(records.size())});
        if (b.blended > 1) row("q", {double(b.blended)});
        records.push_back(std::move(record));
        scene.objects.push_back(o);
    }
    void finish(float m_start_time, float m_end_time) {
        #include "interval.inc"  // the padding of short intervals in RebuildRootStructure
        scene.begin = m_start_time; scene.end = m_end_time;
        row("k", {m_start_time, m_end_time});
        mesh_parameters = {mesh.vertices.data(), normals.empty() ? nullptr : normals.data(), uvs.empty() ? nullptr : uvs.data(),
                           mesh.faces.data(), normals.empty() ? nullptr : normal_faces.data(), uvs.empty() ? nullptr : uv_faces.data(),
                           face_materials.data(), 0};
        scene.miss = &miss;
        scene.closest_hit = __closesthit__material_shader;
        scene.miss_program = __miss__shader;
        params.root = reinterpret_cast<OptixTraversableHandle>(&scene);
        params.scene_epsilon = 1e-3f;
        params.importance_cutoff = .01f;
        params.max_depth = 9;
        params.material_pool = materials.data();
        params.mesh_pool = &mesh_parameters;
    }
};

// The objects of every scene, inside a cube of 14 m. The mesh is a torus with smooth normals. Its faces have `faces`
// materials after the one of the object. The objects of material `blend` mix it with the next one.
inline void populate(World& world, bool moving, unsigned faces = 2, int materials = 3, bool cylinders = true, int blend = -1, bool meshes = true) {
    const int rings = 9, sides = 6;
    for (int i = 0; i < rings; i++) for (int j = 0; j < sides; j++) {
        double a = 2 * CH_PI * i / rings, b = 2 * CH_PI * j / sides;
        world.vertex(float((1 + .4 * cos(b)) * cos(a)), float((1 + .4 * cos(b)) * sin(a)), float(.4 * sin(b)));
        world.normal(float(cos(b) * cos(a)), float(cos(b) * sin(a)), float(sin(b)));
    }
    for (int i = 0; i <= rings; i++) for (int j = 0; j <= sides; j++) world.uv(float(i) / rings, float(j) / sides);
    for (unsigned i = 0; i < rings; i++) for (unsigned j = 0; j < sides; j++) {
        unsigned k = (i + 1) % rings, l = (j + 1) % sides;
        uint4 q{i * sides + j, k * sides + j, k * sides + l, i * sides + l};
        uint4 t{i * (sides + 1) + j, (i + 1) * (sides + 1) + j, (i + 1) * (sides + 1) + j + 1, i * (sides + 1) + j + 1};
        world.face({q.x, q.y, q.z, 0}, {q.x, q.y, q.z, 0}, {t.x, t.y, t.z, 0}, (i + j) % faces);
        world.face({q.x, q.z, q.w, 0}, {q.x, q.z, q.w, 0}, {t.x, t.z, t.w, 0}, (i + j) % faces);
    }
    std::mt19937 random(7);
    auto draw = [&](double low, double high) { return low + (high - low) * (random() / 4294967296.); };
    world.body({0, {16, 16, .5}, ChFrame<>({0, 0, -2.25}, QUNIT), ChFrame<>({0, 0, -2.25}, QUNIT), 0, VNULL, VNULL});
    for (int i = 0; i < 16; i++) {
        int kind = i % 4 == 2 && !cylinders ? 0 : i % 4 == 3 && !meshes ? 1 : i % 4;
        ChVector3d size(draw(.6, 1.6), draw(.6, 1.6), draw(.6, 1.6));
        if (kind == 1) size = ChVector3d(size.x() * .7);
        if (kind == 2) size = {size.x() * .6, size.x() * .6, size.z()};
        if (kind == 3) size = {.8, size.y(), 1};
        double angle = 2 * CH_PI * (i + draw(-.2, .2)) / 16, distance = draw(3, 6);
        ChVector3d position(distance * cos(angle), distance * sin(angle), draw(-1.5, 1.8));
        ChQuaterniond rotation = ChQuaterniond(draw(-1, 1), draw(-1, 1), draw(-1, 1), draw(-1, 1)).GetNormalized();
        Body b{kind, size, ChFrame<>(position, rotation), ChFrame<>(position, rotation), unsigned(i % materials), VNULL, VNULL, i % materials == blend ? 2u : 1u};
        if (moving && i % 5) {
            b.velocity = {draw(-3, 3), draw(-3, 3), draw(-1, 1)};
            b.spin = {draw(-2, 2), draw(-2, 2), draw(-2, 2)};
            b.end = ChFrame<>(position + b.velocity * .125, QuatFromRotVec(b.spin * .125) * rotation);
        }
        world.body(b);
    }
}

// Run a ray generation program for every pixel.
inline void launch(void (*program)(), const RaygenParameters& data, unsigned width, unsigned height) {
    raygen = &data;
    dimensions = {width, height, 1};
    for (unsigned y = 0; y < height; y++) for (unsigned x = 0; x < width; x++) {
        index = {x, y, 0};
        program();
    }
}
inline std::vector<curandState_t> random_states(uint32_t seed, unsigned count) {
    std::vector<curandState_t> states(count);
    for (unsigned i = 0; i < count; i++) states[i].state = seed + i * 2654435769u;
    return states;
}
}  // namespace host
