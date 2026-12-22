#!/usr/bin/env bash
# Images of the lidar, radar, depth, normal and segmentation shaders of chrono_sensor, compiled for the host.
# optix-host/optix.h replaces the hardware traversal of OptiX with a loop over all objects. No GPU is necessary.
# After the scene rows of optix-host/scene.h:
#   s,sensor,width,height,start pose (7),end pose (7),t0,t1,parameters...    then one r row for each ray.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/optix-sensors.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
source "$(dirname "$0")/optix-build.sh"
cat > "$tmp/main.cpp" <<'CPP'
#include "scene.h"
using namespace host;
extern "C" {
void __raygen__lidar_single();
void __raygen__lidar_multi();
void __raygen__radar();
void __raygen__depth_camera();
void __raygen__normal_camera();
void __raygen__segment_camera();
}
struct Pose { ChVector3d p; ChQuaterniond q; };
RaygenParameters keys(Pose a, Pose b, float t0, float t1) {
    RaygenParameters r;
    memset(&r, 0, sizeof r);
    r.t0 = t0; r.t1 = t1;
    r.pos0 = single(a.p); r.pos1 = single(b.p);
    r.rot0 = single(a.q); r.rot1 = single(b.q);
    return r;
}
void header(int sensor, unsigned w, unsigned h, Pose a, Pose b, const RaygenParameters& r, std::vector<double> values) {
    fprintf(out, "s,%d,%u,%u", sensor, w, h);
    for (double v : {a.p.x(), a.p.y(), a.p.z(), a.q.e0(), a.q.e1(), a.q.e2(), a.q.e3(), b.p.x(), b.p.y(), b.p.z(), b.q.e0(), b.q.e1(), b.q.e2(), b.q.e3(), double(r.t0), double(r.t1)})
        fprintf(out, ",%.17g", v);
    for (double v : values) fprintf(out, ",%.17g", v);
    fputc('\n', out);
}
void lidar(Pose a, Pose b, float t0, float t1, unsigned w, unsigned h, float fov, float low, float high, float near, float max, int radius, LidarBeamShape shape, float divh, float divv) {
    RaygenParameters r = keys(a, b, t0, t1);
    unsigned side = 2 * radius - 1;
    std::vector<float2> image(size_t(w) * h * side * side);
    r.specific.lidar = {high, low, fov, max, near, (unsigned short)radius, shape, divh, divv, image.data()};
    header(radius == 1 ? 0 : 1, w, h, a, b, r, {fov, low, high, near, max, double(radius), double(int(shape)), divh, divv});
    launch(radius == 1 ? __raygen__lidar_single : __raygen__lidar_multi, r, w * side, h * side);
    for (float2 v : image) row("r", {v.x, v.y});
}
void radar(Pose a, Pose b, float t0, float t1, unsigned w, unsigned h, float fov, float vfov, float near, float max, ChVector3d velocity) {
    RaygenParameters r = keys(a, b, t0, t1);
    std::vector<float> image(size_t(w) * h * 8);
    r.specific.radar = {vfov, fov, max, near, 0, 0, single(velocity), image.data()};
    header(2, w, h, a, b, r, {fov, vfov, near, max, velocity.x(), velocity.y(), velocity.z()});
    launch(__raygen__radar, r, w, h);
    for (size_t i = 0; i < image.size(); i += 8) { auto v = &image[i]; row("r", {v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7]}); }
}
// kind: 3 depth, 4 normal, 5 segmentation
void camera(int kind, Pose a, Pose b, float t0, float t1, unsigned w, unsigned h, float fov, CameraLensModelType lens, ChVector3f k, float depth, uint32_t seed) {
    RaygenParameters r = keys(a, b, t0, t1);
    LensParams fit = CalcInvRadialModel(k);
    size_t n = size_t(w) * h;
    std::vector<float> depths(n);
    std::vector<float3> normals(n);
    std::vector<ushort2> labels(n);
    auto states = random_states(seed, unsigned(n));
    curandState_t* rng = t1 > t0 ? states.data() : nullptr;
    header(kind, w, h, a, b, r, {fov, double(int(lens)), k.x(), k.y(), k.z(), depth, double(seed)});
    if (kind == 3) {
        r.specific.depthCamera = {fov, lens, fit, depths.data(), rng, depth};
        launch(__raygen__depth_camera, r, w, h);
        for (float v : depths) row("r", {v});
    } else if (kind == 4) {
        r.specific.normalCamera = {fov, lens, fit, normals.data(), rng};
        launch(__raygen__normal_camera, r, w, h);
        for (float3 v : normals) row("r", {v.x, v.y, v.z});
    } else {
        r.specific.segmentation = {fov, lens, fit, labels.data(), rng};
        launch(__raygen__segment_camera, r, w, h);
        for (ushort2 v : labels) row("r", {double(v.x), double(v.y)});
    }
}
int main(int, char** argv) {
    out = fopen(argv[1], "wb");
    const Pose still{{.2, -.1, .3}, QuatFromAngleZ(.3) * QuatFromAngleY(.05)};
    const Pose turned{{.6, .2, .1}, QuatFromAngleZ(.5) * QuatFromAngleX(-.1)};
    // A static scene, one with motion, and one with a window of 5 ms that ChOptixGeometry extends.
    const float start = .25f, ends[3] = {.25f, .375f, .255f};
    for (int s = 0; s < 3; s++) {
        fprintf(out, "w,%d\n", s);
        World world;
        for (int i = 0; i < 4; i++) {
            MaterialParameters m;
            memset(&m, 0, sizeof m);
            m.lidar_intensity = .5f + .125f * i;
            m.radar_backscatter = .75f + .25f * i;
            m.class_id = (unsigned short)(i + 1);
            m.instance_id = (unsigned short)(1000 * i + 7);
            m.tex_scale = {1, 1};
            world.materials.push_back(m);
            row("m", {m.lidar_intensity, m.radar_backscatter, double(m.class_id), double(m.instance_id)});
        }
        populate(world, s > 0);
        float end = ends[s];
        world.finish(start, end);
        const Pose& b = s ? turned : still;
        const float pi = float(CH_PI);
        lidar(still, b, start, end, 48, 14, 2 * pi, -.4f, .35f, 0, 20, 1, LidarBeamShape::RECTANGULAR, 0, 0);
        lidar(still, b, start, end, 12, 5, 3.f, -.3f, .2f, 3, 4, 2, LidarBeamShape::RECTANGULAR, .05f, .03f);
        lidar(still, b, start, end, 8, 3, 3.f, -.3f, .2f, 0, 20, 3, LidarBeamShape::ELLIPTICAL, .05f, .03f);
        radar(still, b, start, end, 40, 12, 3.f, 1.f, .1f, 20, s ? ChVector3d(1, -2, .5) : VNULL);
        const ChVector3f k(.1f, -.02f, .003f);
        for (int kind = 3; kind < 6; kind++) for (int lens = 0; lens < 3; lens++) {
            if (s && lens != kind - 3) continue;
            camera(kind, still, b, start, end, 28, 18, 1.4f, CameraLensModelType(lens), k, 7, 100u * s + kind);
        }
        // The center row of an odd image has rays with d.y = 0.
        if (!s) camera(3, still, b, start, end, 27, 1, 1.4f, CameraLensModelType::FOV_LENS, k, 7, 1);
    }
    fclose(out);
}
CPP
optix_build "$tmp/main.cpp" "$tmp/main" box.cu sphere.cu cylinder.cu material_shaders.cu miss.cu lidar_raygen.cu radar_raygen.cu depth_cam_raygen.cu normal_cam_raygen.cu segment_cam_raygen.cu
"$tmp/main" "$out/optix-sensors.csv"
