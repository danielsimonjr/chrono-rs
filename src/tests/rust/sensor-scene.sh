#!/usr/bin/env bash
# Usage: LD_LIBRARY_PATH=BUILD/lib bash src/tests/rust/sensor-scene.sh BUILD OUT (shared Chrono_core)
# The host functions of the ray-traced scenes: ChOptixScene::SetFogScatteringFromDistance and the one of ChMetalRTScene,
# the sprite list of ChOptixScene, ChOptixPipeline::UpdateDeformableMeshes with a real ChVisualShapeTriangleMesh, and
# ChNVDBVolume with ChNVDBShape. The functions are cut from their files; the copies to the device become memcpy.
# OUT/scene.csv, headerless:
#   f,distance,scattering of OptiX,scattering of Metal
#   s,sprites added one by one,sprites after SetSprites...   numbers of the bodies
#   d,vertices,normals,then x y z of each vertex and normal   a deformed mesh, input in double precision
#   u,the same values in the buffers after UpdateDeformableMeshes, padding left out
#   x,1 if a mesh with one more face is refused
#   v,size (3),density,visualize,mass,inertia xx (3),inertia xy (3),shapes,lengths of the shape (3)
# OUT/nvdb-shape.txt: ChArchiveOutJSON of the last ChNVDBShape, and the lengths that ArchiveIn reads from it.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sensor=$root/src/chrono_sensor
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sensor-scene.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/chrono_sensor"
printf '#include "chrono/ChConfig.h"\n' > "$tmp/chrono_sensor/ChConfigSensor.h"
{ sed -n '/ChOptixScene::SetFogScatteringFromDistance(/,/^}/p; /ChOptixScene::AddSprite(/,/^}/p' "$sensor/optix/ChOptixScene.cpp" | sed 's/^CH_SENSOR_API //'
} > "$tmp/scene.inc"
grep -E 'SetSprites|GetSprites?\(' "$sensor/optix/ChOptixScene.h" > "$tmp/sprites.inc"
sed -n '/void SetFogScatteringFromDistance(/,/^    }/p' "$sensor/metal/ChMetalRTScene.h" > "$tmp/metal.inc"
sed -n '/^void ChOptixPipeline::UpdateDeformableMeshes(/,/^}/p' "$sensor/optix/ChOptixPipeline.cpp" > "$tmp/pipeline.inc"
test "$(grep -c '^}' "$tmp/scene.inc")" = 2 && test "$(wc -l < "$tmp/sprites.inc")" = 3 && test -s "$tmp/metal.inc" && test -s "$tmp/pipeline.inc"
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/utils/ChUtils.h"
#include "chrono_sensor/optix/ChNVDBVolume.h"
using namespace chrono;
using namespace chrono::sensor;
typedef unsigned long long CUdeviceptr;
struct float4 { float x, y, z, w; };
float4 make_float4(float x, float y, float z, float w) { return {x, y, z, w}; }
enum { cudaMemcpyHostToDevice };
int cudaMemcpy(void* to, const void* from, size_t size, int) { memcpy(to, from, size); return 0; }
#define CUDA_ERROR_CHECK(x) x
struct ChOptixScene {
    void SetFogScatteringFromDistance(float distance);
    void AddSprite(std::shared_ptr<ChBody> sprite);
    #include "sprites.inc"
    float m_fog_scattering = 0;
    bool background_changed = false;
    std::vector<std::shared_ptr<ChBody>> m_sprites;
};
#include "scene.inc"
struct ChMetalRTScene {
    #include "metal.inc"
    float m_fog_scattering = 0;
    bool background_changed = false;
};
struct ChOptixPipeline {
    void UpdateDeformableMeshes();
    std::vector<std::tuple<std::shared_ptr<ChVisualShapeTriangleMesh>, CUdeviceptr, CUdeviceptr, unsigned int>> m_deformable_meshes;
};
#include "pipeline.inc"

int main(int, char** argv) {
    FILE* out = fopen(argv[1], "wb");
    for (float d : {100.f, 1.f, .37f, 2500.f, 1e-3f, 1e-4f, 0.f, -5.f, 1e16f, 1e17f, 5.5451775f}) {
        ChOptixScene optix;
        ChMetalRTScene metal;
        optix.SetFogScatteringFromDistance(d);
        metal.SetFogScatteringFromDistance(d);
        fprintf(out, "f,%.17g,%.17g,%.17g\n", d, optix.m_fog_scattering, metal.m_fog_scattering);
    }
    {
        ChOptixScene scene;
        std::vector<std::shared_ptr<ChBody>> bodies;
        for (int i = 0; i < 5; i++) { bodies.push_back(chrono_types::make_shared<ChBody>()); bodies[i]->SetTag(i); }
        for (int i : {3, 1, 3}) scene.AddSprite(bodies[i]);
        fprintf(out, "s");
        for (auto& b : scene.GetSprites()) fprintf(out, ",%d", b->GetTag());
        fputc('\n', out);
        scene.SetSprites({bodies[4], bodies[0], bodies[2], bodies[1]});
        scene.AddSprite(bodies[3]);
        fprintf(out, "s");
        for (int i = 0; i < 5; i++) fprintf(out, ",%d", scene.GetSprite(i)->GetTag());
        fputc('\n', out);
    }
    for (int normals : {0, 1}) {
        auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
        auto& v = mesh->GetCoordsVertices();
        const int n = 5;
        for (int i = 0; i < n * n; i++) v.push_back({.25 * (i % n) - .5, .25 * (i / n) - .5, 0});
        if (normals) mesh->GetCoordsNormals().resize(n * n, ChVector3d(0, 0, 1));
        for (int i = 0; i < n - 1; i++) for (int j = 0; j < n - 1; j++) {
            int k = i * n + j;
            mesh->GetIndicesVertices().push_back({k, k + 1, k + n + 1});
            mesh->GetIndicesVertices().push_back({k, k + n + 1, k + n});
        }
        auto shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
        shape->SetMesh(mesh);
        std::vector<float4> a(n * n), b(n * n, float4{0, 0, 1, 0});
        ChOptixPipeline pipeline;
        pipeline.m_deformable_meshes.push_back({shape, CUdeviceptr(a.data()), CUdeviceptr(b.data()), unsigned(mesh->GetIndicesVertices().size())});
        for (auto& p : v) p = {p.x() + .05 * std::sin(3 * p.y()), p.y() * 1.1, .3 * std::cos(2 * p.x()) - .1 * p.y()};
        for (auto& m : mesh->GetCoordsNormals()) { const auto& p = v[&m - mesh->GetCoordsNormals().data()]; m = ChVector3d(.6 * std::sin(2 * p.x()), .1, 1).GetNormalized(); }
        fprintf(out, "d,%zu,%zu", v.size(), mesh->GetCoordsNormals().size());
        for (auto* list : {&v, &mesh->GetCoordsNormals()}) for (auto& p : *list) fprintf(out, ",%.17g,%.17g,%.17g", p.x(), p.y(), p.z());
        pipeline.UpdateDeformableMeshes();
        fprintf(out, "\nu,%d,%d", n * n, normals ? n * n : 0);
        for (auto& p : a) fprintf(out, ",%.17g,%.17g,%.17g", p.x, p.y, p.z);
        if (normals) for (auto& p : b) fprintf(out, ",%.17g,%.17g,%.17g", p.x, p.y, p.z);
        mesh->GetIndicesVertices().push_back({0, 1, 2});
        int refused = 0;
        try { pipeline.UpdateDeformableMeshes(); } catch (const std::exception&) { refused = 1; }
        fprintf(out, "\nx,%d\n", refused);
    }
    std::shared_ptr<ChNVDBShape> last;
    const double sizes[][4] = {{1, 1, 1, 1000}, {.5, 2, .25, 1200}, {4, .1, 3, 2.5}, {.3, .7, 1.9, 7800}};
    for (auto& s : sizes) for (bool visualize : {false, true}) {
        ChNVDBVolume body(s[0], s[1], s[2], s[3], visualize);
        ChVector3d a = body.GetInertiaXX(), b = body.GetInertiaXY(), lengths = VNULL;
        size_t count = body.GetVisualModel() ? body.GetVisualModel()->GetNumShapes() : 0;
        if (count) {
            last = std::dynamic_pointer_cast<ChNVDBShape>(body.GetVisualModel()->GetShape(0));
            lengths = last->GetBoxGeometry().GetLengths();
        }
        fprintf(out, "v");
        for (double x : {s[0], s[1], s[2], s[3], double(visualize), body.GetMass(), a.x(), a.y(), a.z(), b.x(), b.y(), b.z(), double(count), lengths.x(), lengths.y(), lengths.z()})
            fprintf(out, ",%.17g", x);
        fputc('\n', out);
    }
    fclose(out);
    std::stringstream text;
    { ChArchiveOutJSON archive(text); ChNVDBShape& shape = *last; archive << CHNVP(shape); }
    ChNVDBShape shape;
    { std::istringstream in(text.str()); ChArchiveInJSON archive(in); archive >> CHNVP(shape); }
    const ChVector3d lengths = shape.GetBoxGeometry().GetLengths();
    out = fopen(argv[2], "wb");
    fprintf(out, "%.17g,%.17g,%.17g\n%s", lengths.x(), lengths.y(), lengths.z(), text.str().c_str());
    fclose(out);
}
CPP
"$compiler" -std=c++17 -O1 -ffp-contract=off -DCH_API_COMPILE_SENSOR -I"$tmp" -I"$root/src" -I"$build" -I"$eigen" "$tmp/main.cpp" "$sensor/optix/ChNVDBVolume.cpp" \
    -L"$build/lib" -L"$build/bin" -lChrono_core -o "$tmp/main"
"$tmp/main" "$out/scene.csv" "$out/nvdb-shape.txt"
