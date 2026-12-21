#!/usr/bin/env bash
# Chrono Vulkan host BVH, ray directions and closest-hit shader, without a GPU.
# Cases 0,2,3 are instantaneous. Case 1 samples the two OptiX matrix keys
# by interpolating corresponding mesh vertices before each column is traced.
# Columns: case,row,column,time,body (-1 miss),range,intensity,point xyz.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/lidar-occlusion.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
sensor=$root/src/chrono_sensor
host=$sensor/vulkan/ChFilterVulkanRTRender.cpp
mkdir "$tmp/chrono_sensor"
# No optional sensor backends in a Chrono_core-only build.
touch "$tmp/chrono_sensor/ChConfigSensor.h"
# Extract the CPU renderer without any Vulkan, camera or texture loaders.
sed -n '
/^struct ChVulkanRTRenderCache {/,/^};/p
/^constexpr .*CH_VKRT_/p
/^struct RayHit {/,/^};/p
/^inline ChVector3d NormalizeSafe(/,/^}/p
/^inline ChVector3d MinVec(/,/^ChVulkanRTRenderCache::TextureImage LoadTextureRGBA(/ {
    /^ChVulkanRTRenderCache::TextureImage LoadTextureRGBA(/!p
}
/^bool IntersectAABBRange(/,/^ChVector3f BackgroundColor(/ { /^ChVector3f BackgroundColor(/!p; }
/^ChVector3d LidarRayDirection(/,/^}/ { s/ChLidarSensor/Settings/g; p; }
' "$host" > "$tmp/trace.inc"
sed -n '/const RayHit best = TraceRay(cache, m_scene, origin, dir, 1.5 .*lidar->GetMaxDistance/,/m_buffer_di->Buffer/p' "$host" |
    sed '$d' > "$tmp/pixel.inc"
sed -n '/void __raygen__lidar_single()/,/float3 ray_origin/p' "$sensor/optix/shaders/lidar_raygen.cu" |
    sed -n '/const float t_frac =/p;/const float t_traverse =/p' > "$tmp/time.inc"
cat > "$tmp/trace.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_sensor/vulkan/ChVulkanRTScene.h"
#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <unordered_map>
using namespace chrono;
namespace chrono::sensor {
// This scene has flat, texture-free faces.
struct ChVulkanRTRenderCache;
void EnsureTexture(ChVulkanRTRenderCache&, const std::string&) {}
void EnsureEnvironmentTexture(ChVulkanRTRenderCache&, const std::string&) {}
void EnsureMaterialTextures(ChVulkanRTRenderCache&, const ChVulkanRTMaterial&) {}
struct PixelDI { float range, intensity; };
// Getter values supplied to the renderer without constructing a GPU sensor.
struct Settings {
    float near = 0;
    float GetClipNear() const { return near; }
    float GetMaxDistance() const { return 7; }
    float GetHFOV() const { return 1.125f; }
    float GetMinVertAngle() const { return -.140625f; }
    float GetMaxVertAngle() const { return .140625f; }
    unsigned GetSampleRadius() const { return 1; }
    float GetHorizDivAngle() const { return 0; }
    float GetVertDivAngle() const { return 0; }
    LidarBeamShape GetBeamShape() const { return LidarBeamShape::RECTANGULAR; }
};
#include "trace.inc"
ChVector3d ShadingNormal(const ChVulkanRTRenderCache*, const RayHit& hit) {
    if (!hit.material.normal_texture.empty()) throw std::runtime_error("unexpected texture");
    return NormalizeSafe(hit.normal);
}

using Pair = std::array<ChFrame<>, 2>;
void add_panel(ChSystemSMC& system, const Pair& keys, double u, double half_y, double half_z) {
    auto shape = std::make_shared<ChVisualShapeTriangleMesh>();
    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    // Blending positions is equivalent to linearly blending the two 3x4
    // object-to-world matrices, including the slight contraction during yaw.
    for (int k=0;k<3;++k) for (int j=0;j<5;++j) {
        ChVector3d v(0, half_y*(j*.5-1), half_z*(k-1));
        mesh->GetCoordsVertices().push_back(keys[0].TransformPointLocalToParent(v)*(1-u) +
                                           keys[1].TransformPointLocalToParent(v)*u);
    }
    for (int k=0;k<2;++k) for (int j=0;j<4;++j) {
        int i=k*5+j;
        mesh->GetIndicesVertices().emplace_back(i,i+1,i+5);
        mesh->GetIndicesVertices().emplace_back(i+1,i+6,i+5);
    }
    shape->SetMesh(mesh,false);
    shape->SetBackfaceCull(false);
    auto body = std::make_shared<ChBody>();
    body->AddVisualShape(shape);
    system.AddBody(body);
}

void run() {
    ChSystemSMC motion;
    motion.SetGravitationalAcceleration(VNULL);
    motion.SetChTime(.25);
    std::array<Pair,2> keys;
    for (int j=0;j<2;++j) {
        auto body = std::make_shared<ChBody>();
        body->SetPos(j ? ChVector3d(2,-.625,0) : ChVector3d(4.5,.875,0));
        body->SetPosDt(j ? ChVector3d(0,10,0) : ChVector3d(0,-12,0));
        motion.AddBody(body);
        keys[j][0]=body->GetFrameRefToAbs();
    }
    if(!motion.DoStepDynamics(.125)) throw std::runtime_error("step failed");
    for (int j=0;j<2;++j) {
        auto body=motion.GetBodies()[j];
        body->SetRot(QuatFromAngleZ(j?.375:-.5));
        keys[j][1]=body->GetFrameRefToAbs();
    }
    struct {float t0,t1;} sensor{.25f,float(motion.GetChTime())};
    const auto* raygen=&sensor;
    auto lidar=std::make_shared<Settings>();
    auto m_scene=std::make_shared<ChVulkanRTScene>();
    const ChVector3d origin(0,0,0);
    const unsigned height=3;
    struct {unsigned x;} screen{21};
    for(int mode=0;mode<4;++mode) for(unsigned col=0;col<screen.x;++col) {
        struct {unsigned x;} idx{col};
        #include "time.inc"
        const float time=mode==0 ? sensor.t0 : mode==1 ? t_traverse : sensor.t1;
        double u=(time-sensor.t0)/(sensor.t1-sensor.t0);
        ChSystemSMC system;
        ChFrame<> wall({9,0,0});
        add_panel(system,{wall,wall},0,3.5,1.5);
        add_panel(system,keys[0],u,1.0,.75);
        auto box=std::make_shared<ChBodyEasyBox>(.25,.5,1.,1.,true,false);
        box->SetPos({3,1.25,0});
        system.AddBody(box);
        add_panel(system,keys[1],u,.25,.25);
        auto sphere=std::make_shared<ChBodyEasySphere>(.625,1.,true,false);
        sphere->SetPos({5,-2,0});
        system.AddBody(sphere);
        m_scene->SyncFromSystem(&system);
        if (m_scene->GetStats().triangle_meshes != 3) throw std::runtime_error("staging");
        ChVulkanRTRenderCache tree;
        BuildRenderCache(tree,m_scene);
        const auto* cache=&tree;
        lidar->near=mode==3 ? 2.875f : 0.f;
        for (unsigned row=0;row<height;++row) {
            const ChVector3d dir=LidarRayDirection(lidar,col,row,screen.x,height,VECT_X,VECT_Y,VECT_Z);
            #include "pixel.inc"
            int id=-1;
            if (out.range>0) {
                for (int i=0;i<5;++i) if (system.GetBodies()[i]->GetIdentifier()==best.object_id) id=i;
                if (id<0) throw std::runtime_error("unlabeled hit");
            }
            std::cout<<mode<<','<<row<<','<<col<<','<<time<<','<<id<<','<<out.range<<','<<out.intensity
                     <<','<<dir.x()*out.range<<','<<dir.y()*out.range<<','<<dir.z()*out.range<<'\n';
        }
    }
}
}
int main() {
    std::cout<<std::setprecision(17);
    chrono::sensor::run();
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$tmp" -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/trace.cpp" "$sensor/vulkan/ChVulkanRTScene.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lChrono_core -o "$tmp/trace"
"$tmp/trace" > "$out/lidar-occlusion.csv"
awk -F, '
    NF!=10 { exit 1 }
    $1==1 { seen[$5]=1 }
    $1==2 && $5==3 { blockers[$2,$3]=1 }
    $1==3 && $5==-1 && blockers[$2,$3] { ++occluded }
    END {
        if (NR!=252 || occluded!=4) exit 1
        for (i=-1;i<5;++i) if (!seen[i]) exit 1
    }
' "$out/lidar-occlusion.csv"
