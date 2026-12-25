#!/usr/bin/env bash
# Images of the colour camera shaders of chrono_sensor (camera_raygen.cu, phys_cam_raygen.cu and the programs that they
# call), compiled for the host with optix-host. The buffers keep the full float precision instead of half floats.
# OUT/optix-integrators.csv holds two scenes rendered with VOLUMETRIC, TRANSIENT, TIMEGATED and MITRANSIENT.
# OUT/optix-epsilon.csv holds the last scene with SetSceneEpsilon(2.5), in an additional row e,epsilon.
# OUT/optix-volume.csv holds two scenes with materials of BSDFType::VDBVOL, whose shader is empty without USE_SENSOR_NVDB.
# OUT/optix-phase.csv holds SchlickPhase: cosine,k,value.
# Rows after the scene rows of optix-host/scene.h (m has other columns here):
#   m,Kd (3),Ks (3),Ke (3),power,opacity,roughness,metallic,specular workflow,BSDF,scale (2),Hapke w b c Bs0 hs phi theta,
#     textures Kd Kn Ks metallic roughness opacity weight (index or -1)
#   x,width,height,RGBA bytes...                                       a texture, first row at v = 0
#   q,count                                                            blended materials of the last object
#   h,material,BSDF                                                    a change of a material
#   b,mode,zenith (3),horizon (3),texture,ambient (3),fog color (3),fog scattering
#   l,type,constant,position (3),color (3),range,values...             a light, the values are the ones of its Add function
#   s,sensor,width,height,start pose (7),end pose (7),t0,t1,fov,lens,k (3),factor,gamma,integrator,gi,fog,seed
#   r,r,g,b,a,albedo (3),normal (3)                                    a is the distance for the physical camera (sensor 7)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/optix-camera.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
source "$(dirname "$0")/optix-build.sh"
host_flags=(-DHOST_FULL_HALF)
sed -n '/^static ChOptixLight Make/,/^}/p' "$root/src/chrono_sensor/optix/ChOptixScene.cpp" > "$tmp/lights.inc"
# The body of ComputeEnvironmentCDF, from the sizes of the image to the last loop.
sed -n '/^    const int img_w = img.w;/,/^    CUDA_ERROR_CHECK/p' "$root/src/chrono_sensor/optix/ChOptixScene.cpp" | sed '$d; /printf/d' > "$tmp/cdf.inc"
grep -q host_cdf_lat "$tmp/cdf.inc"
sed -n '/ float SchlickPhase(/,/^}/p' "$root/src/chrono_sensor/optix/shaders/camera_volumetric_shader.cuh" > "$tmp/phase.inc"
test -s "$tmp/phase.inc"
cat > "$tmp/main.cpp" <<'CPP'
#include <array>
#include <functional>
#include "scene.h"
#include "chrono/assets/ChColor.h"
#include "chrono/assets/ChVisualMaterial.h"
using namespace host;
#include "lights.inc"
#include "math_constants.h"
#include "phase.inc"
extern "C" {
void __raygen__camera();
void __raygen__phys_camera();
}
struct Pose { ChVector3d p; ChQuaterniond q; };

// A texture of random bytes. The loader reverses the rows, so row 0 is the bottom of the image.
struct Picture { int w, h, c = 4; std::vector<unsigned char> data; };
struct Textures {
    std::vector<std::unique_ptr<HostTexture>> list;
    std::vector<std::unique_ptr<std::vector<float>>> texels;
    std::vector<std::unique_ptr<Picture>> pictures;
    cudaTextureObject_t add(int w, int h, std::function<std::array<int, 4>(int, int)> color) {
        auto values = std::make_unique<std::vector<float>>();
        auto picture = std::make_unique<Picture>();
        picture->w = w; picture->h = h; picture->data.resize(size_t(w) * h * 4);
        fprintf(out, "x,%d,%d", w, h);
        for (int j = 0; j < h; j++) for (int i = 0; i < w; i++) {
            auto c = color(i, j);
            for (int k = 0; k < 4; k++) {
                fprintf(out, ",%d", c[k]);
                values->push_back(c[k] / 255.f);
                picture->data[4 * ((h - j - 1) * w + i) + k] = (unsigned char)c[k];
            }
        }
        fputc('\n', out);
        list.push_back(std::make_unique<HostTexture>(HostTexture{w, h, 4, true, values->data()}));
        texels.push_back(std::move(values));
        pictures.push_back(std::move(picture));
        return reinterpret_cast<cudaTextureObject_t>(list.back().get());
    }
    int index(cudaTextureObject_t t) const {
        for (size_t i = 0; i < list.size(); i++) if (reinterpret_cast<cudaTextureObject_t>(list[i].get()) == t) return int(i);
        return -1;
    }
};
struct Tables { std::vector<unsigned short> lat, lon; };
Tables tables(const Picture& img) {
    #include "cdf.inc"
    return {host_cdf_lat, host_cdf_lon};
}

struct Studio {
    World world;
    Textures textures;
    std::vector<ChOptixLight> lights;
    std::vector<std::unique_ptr<Tables>> cdfs;
    std::mt19937 random{11};
    int draw(int low, int high) { return low + int(random() % unsigned(high - low + 1)); }

    MaterialParameters material() {
        ChVisualMaterial d;
        MaterialParameters m;
        memset(&m, 0, sizeof m);
        m.Kd = {d.GetDiffuseColor().R, d.GetDiffuseColor().G, d.GetDiffuseColor().B};
        m.Ks = {d.GetSpecularColor().R, d.GetSpecularColor().G, d.GetSpecularColor().B};
        m.transparency = d.GetOpacity();
        m.roughness = d.GetRoughness();
        m.metallic = d.GetMetallic();
        m.use_specular_workflow = d.GetUseSpecularWorkflow();
        m.bsdf_type = d.GetBSDF();
        m.tex_scale = {1, 1};
        return m;
    }
    void add(const MaterialParameters& m) {
        world.materials.push_back(m);
        auto t = [&](cudaTextureObject_t x) { return double(textures.index(x)); };
        row("m", {m.Kd.x, m.Kd.y, m.Kd.z, m.Ks.x, m.Ks.y, m.Ks.z, m.Ke.x, m.Ke.y, m.Ke.z, m.emissive_power, m.transparency, m.roughness, m.metallic,
                  double(m.use_specular_workflow), double(int(m.bsdf_type)), m.tex_scale.x, m.tex_scale.y, m.w, m.b, m.c, m.B_s0, m.h_s, m.phi, m.theta_p,
                  t(m.kd_tex), t(m.kn_tex), t(m.ks_tex), t(m.metallic_tex), t(m.roughness_tex), t(m.opacity_tex), t(m.weight_tex)});
    }
    void light(ChOptixLight l, std::vector<double> values) {
        lights.push_back(l);
        fprintf(out, "l,%d", int(l.light_type));
        for (double v : values) fprintf(out, ",%.17g", v);
        fputc('\n', out);
    }
    void point(ChVector3f p, ChColor c, float range, bool constant) {
        light(MakePointLight(p, c, range, constant), {double(constant), p.x(), p.y(), p.z(), c.R, c.G, c.B, range});
    }
    void spot(ChVector3f p, ChColor c, float range, ChVector3f d, float start, float width, bool constant) {
        light(MakeSpotLight(p, c, range, d, start, width, constant), {double(constant), p.x(), p.y(), p.z(), c.R, c.G, c.B, range, d.x(), d.y(), d.z(), start, width});
    }
    void directional(ChColor c, float elevation, float azimuth) {
        light(MakeDirectionalLight(c, elevation, azimuth), {0, 0, 0, 0, c.R, c.G, c.B, 0, elevation, azimuth});
    }
    void rectangle(ChVector3f p, ChColor c, float range, ChVector3f a, ChVector3f b, bool constant) {
        light(MakeRectangleLight(p, c, range, a, b, constant), {double(constant), p.x(), p.y(), p.z(), c.R, c.G, c.B, range, a.x(), a.y(), a.z(), b.x(), b.y(), b.z()});
    }
    void disk(ChVector3f p, ChColor c, float range, ChVector3f d, float radius, bool constant) {
        light(MakeDiskLight(p, c, range, d, radius, constant), {double(constant), p.x(), p.y(), p.z(), c.R, c.G, c.B, range, d.x(), d.y(), d.z(), radius});
    }
    void environment(cudaTextureObject_t texture, float scale) {
        ChOptixLight l{};
        const Picture& image = *textures.pictures[textures.index(texture)];
        cdfs.push_back(std::make_unique<Tables>(tables(image)));
        l.light_type = LightType::ENVIRONMENT_LIGHT;
        l.delta = false;
        l.specific.environment.intensity_scale = scale;
        l.specific.environment.env_map = texture;
        l.specific.environment.width = image.w;
        l.specific.environment.height = image.h;
        l.specific.environment.dev_cdf_lat = cdfs.back()->lat.data();
        l.specific.environment.dev_cdf_lon = cdfs.back()->lon.data();
        light(l, {0, 0, 0, 0, 0, 0, 0, 0, double(textures.index(texture)), scale});
    }
    void background(BackgroundMode mode, float3 zenith, float3 horizon, cudaTextureObject_t map, float3 ambient, float3 fog, float scattering) {
        world.miss.camera_miss = {mode, zenith, horizon, map};
        params.ambient_light_color = ambient;
        params.fog_color = fog;
        params.fog_scattering = scattering;
        params.lights = lights.data();
        params.num_lights = int(lights.size());
        row("b", {double(int(mode)), zenith.x, zenith.y, zenith.z, horizon.x, horizon.y, horizon.z, double(textures.index(map)), ambient.x, ambient.y, ambient.z, fog.x, fog.y, fog.z, scattering});
    }
};
struct Shot { Pose a, b; float t0, t1; };
struct View { unsigned w = 22, h = 14; float fov = 1.5f; CameraLensModelType lens = CameraLensModelType::PINHOLE; ChVector3f k = {0, 0, 0}; unsigned factor = 1; float gamma = 1; };
void render(int sensor, const Shot& s, const View& v, Integrator integrator, bool gi, bool fog, uint32_t seed) {
    RaygenParameters r;
    memset(&r, 0, sizeof r);
    r.t0 = s.t0; r.t1 = s.t1;
    r.pos0 = single(s.a.p); r.pos1 = single(s.b.p);
    r.rot0 = single(s.a.q); r.rot1 = single(s.b.q);
    const size_t n = size_t(v.w) * v.h;
    std::vector<half4> frame(n), albedo(n), normal(n);
    auto states = random_states(seed, unsigned(n));
    LensParams fit = CalcInvRadialModel(v.k);
    if (sensor == 6) r.specific.camera = {v.fov, v.lens, fit, v.factor, v.gamma, gi, true, fog, frame.data(), albedo.data(), normal.data(), states.data(), integrator};
    else {
        auto& c = r.specific.phys_camera;
        c.hFOV = v.fov; c.lens_model = v.lens; c.lens_parameters = fit; c.super_sample_factor = v.factor; c.gamma = v.gamma;
        c.use_gi = gi; c.use_denoiser = true; c.use_fog = fog;
        c.rgbd_buffer = frame.data(); c.albedo_buffer = albedo.data(); c.normal_buffer = normal.data(); c.rng_buffer = states.data(); c.integrator = integrator;
    }
    fprintf(out, "s,%d,%u,%u", sensor, v.w, v.h);
    for (const Pose& p : {s.a, s.b}) for (double x : {p.p.x(), p.p.y(), p.p.z(), p.q.e0(), p.q.e1(), p.q.e2(), p.q.e3()}) fprintf(out, ",%.17g", x);
    for (double x : {double(s.t0), double(s.t1), double(v.fov), double(int(v.lens)), double(v.k.x()), double(v.k.y()), double(v.k.z()), double(v.factor), double(v.gamma), double(int(integrator)), double(gi), double(fog), double(seed)}) fprintf(out, ",%.17g", x);
    fputc('\n', out);
    launch(sensor == 6 ? __raygen__camera : __raygen__phys_camera, r, v.w, v.h);
    auto f = [](__half x) { return double(__half2float(x)); };
    for (size_t i = 0; i < n; i++) {
        fputs("r", out);
        for (double x : {f(frame[i].x), f(frame[i].y), f(frame[i].z), f(frame[i].w), f(albedo[i].x), f(albedo[i].y), f(albedo[i].z), f(normal[i].x), f(normal[i].y), f(normal[i].z)}) fprintf(out, ",%.8g", x);
        fputc('\n', out);
    }
}
Pose turned_pose(double yaw, double pitch, ChVector3d p) { return {p, QuatFromAngleZ(yaw) * QuatFromAngleY(pitch)}; }
const float3 zero{0, 0, 0}, white{1, 1, 1};

// The four kinds of materials that opaque scenes use: dielectric, metal, rough metal and light source.
void opaque(Studio& s, bool textures) {
    auto noise = [&](int low, int high) { return [&s, low, high](int, int) { return std::array<int, 4>{s.draw(low, high), s.draw(low, high), s.draw(low, high), 255}; }; };
    for (int i = 0; i < 4; i++) {
        MaterialParameters m = s.material();
        m.Kd = {.2f + .2f * i, .8f - .15f * i, .5f};
        m.Ks = {.9f, .5f, .3f + .2f * i};
        m.roughness = .25f + .2f * i;
        if (i == 1) { m.use_specular_workflow = 0; m.metallic = .9f; m.roughness = .1f; }
        if (i == 2) { m.use_specular_workflow = 0; m.metallic = .4f; }
        if (i == 3) { m.Ke = {.3f, .6f, .1f}; m.emissive_power = .8f; m.metallic = 1; m.roughness = .1f; }
        if (textures) {
            m.tex_scale = {1.5f + i, 2.f};
            if (i != 1) m.kd_tex = s.textures.add(5 + i, 4, noise(40, 250));
            if (i == 0) m.ks_tex = s.textures.add(3, 3, noise(0, 255));
            if (i != 3) m.kn_tex = s.textures.add(4, 6, [&](int, int) { return std::array<int, 4>{s.draw(90, 165), s.draw(90, 165), s.draw(200, 255), 255}; });
            if (i == 2) m.roughness_tex = s.textures.add(6, 2, noise(30, 200));
            if (i == 3) m.metallic_tex = s.textures.add(2, 5, noise(100, 255));
        }
        s.add(m);
    }
}
void five_lights(Studio& s) {
    s.point({1, -2, 3}, {.9f, .7f, .8f}, 14, false);
    s.point({-2, 1, 4}, {.2f, .1f, .3f}, 5, true);
    s.spot({0, 0, 5}, {1.5f, 1.4f, 1.2f}, 20, {.6f, .1f, -1}, .5f, 1.6f, false);
    s.spot({-3, -3, 5}, {.5f, .2f, .2f}, 0, {.5f, .5f, -1}, 1.2f, 1.2f, true);
    s.directional({.3f, .4f, .5f}, .9f, 2.1f);
}
int main(int, char** argv) {
    out = fopen(argv[1], "wb");
    const Pose home = turned_pose(.3, .12, {.2, -.1, .3});
    const Pose moved{home.p + ChVector3d(.4, -.2, .1), home.q * QuatFromAngleZ(.15)};
    const Shot still{home, home, 0, 0}, moving{home, moved, 0, .125f};
    const Integrator legacy = Integrator::LEGACY, path = Integrator::PATH;
    int scene = 0;
    auto begin = [&](Studio& s, bool motion, int faces, int materials) {
        populate(s.world, motion, faces, materials, false);
        s.world.finish(0, motion ? .125f : 0);
    };
    // Boxes and spheres only: every light with a shape or a cone, both integrators, fog.
    auto volume = [&](Studio& s, int i) {
        s.world.materials[i].bsdf_type = BSDFType::VDBVOL;
        row("h", {double(i), double(int(BSDFType::VDBVOL))});
    };
    auto simple = [&](float epsilon, bool empty = false) {
        row("w", {double(scene++)});
        Studio s;
        opaque(s, false);
        if (empty) volume(s, 2);
        five_lights(s);
        s.rectangle({1.5f, .5f, 4}, {1.2f, 1, .8f}, 12, {1.5f, 0, 0}, {0, -1, .2f}, false);
        s.disk({4, 1, 2.6f}, {.8f, 1.1f, .9f}, 15, {-1, 0, -.6f}, 1.1f, false);
        populate(s.world, false, 1, 4, false, -1, false);
        s.world.finish(0, 0);
        if (epsilon != params.scene_epsilon) row("e", {params.scene_epsilon = epsilon});
        s.background(BackgroundMode::GRADIENT, {.2f, .3f, .8f}, {.8f, .7f, .6f}, 0, {.1f, .15f, .2f}, {.7f, .7f, .8f}, .06f);
        render(6, still, View(), legacy, true, true, 50);
        render(6, still, View(), path, true, true, 51);
    };
    if (argv[2] && std::string(argv[2]) == "epsilon") {
        simple(2.5f);
        fclose(out);
        return 0;
    }
    if (argv[2] && std::string(argv[2]) == "phase") {
        for (float k : {-.9f, -.35f, 0.f, .6f, .99f}) for (float cosine : {-1.f, -.4f, .3f, .95f, 1.f})
            fprintf(out, "%.9g,%.9g,%.9g\n", cosine, k, SchlickPhase(cosine, k));
        fclose(out);
        return 0;
    }
    if (argv[2] && std::string(argv[2]) == "volume") {
        simple(1e-3f, true);
        // Transparent, below another material, and with an integrator that no surface has.
        row("w", {double(scene++)});
        Studio s;
        for (int i = 0; i < 5; i++) {
            MaterialParameters m = s.material();
            m.Kd = {.9f - .1f * i, .3f + .1f * i, .6f};
            m.Ke = {.2f, .1f, .3f}; m.emissive_power = .5f;
            m.roughness = .3f + .1f * i;
            if (i == 1) m.transparency = .35f;
            s.add(m);
        }
        volume(s, 1);
        volume(s, 3);
        five_lights(s);
        populate(s.world, false, 1, 4, false, 3);
        s.world.finish(0, 0);
        s.background(BackgroundMode::GRADIENT, {.1f, .2f, .5f}, {.9f, .8f, .7f}, 0, {.1f, .1f, .1f}, {.5f, .5f, .5f}, .05f);
        render(6, still, View(), legacy, false, true, 52);
        render(7, still, View(), legacy, true, false, 53);
        render(6, still, View(), Integrator::VOLUMETRIC, false, true, 54);
        fclose(out);
        return 0;
    }
    if (argv[2]) {  // OUT/optix-integrators.csv: the integrators that camera_shader.cuh does not dispatch.
        const Integrator others[] = {Integrator::VOLUMETRIC, Integrator::TRANSIENT, Integrator::TIMEGATED, Integrator::MITRANSIENT};
        {
            row("w", {double(scene++)});
            Studio s;
            opaque(s, false);
            five_lights(s);
            begin(s, false, 2, 3);
            s.background(BackgroundMode::GRADIENT, {.2f, .3f, .8f}, {.8f, .7f, .6f}, 0, {.1f, .15f, .2f}, {.7f, .7f, .8f}, .06f);
            View v;
            v.gamma = 2.2f;
            for (int i = 0; i < 4; i++) render(6, still, v, others[i], i % 2 == 1, i == 2, 60 + i);
            render(7, still, v, others[0], true, false, 64);
        }
        {   // A Hapke surface ignores the integrator.
            row("w", {double(scene++)});
            Studio s;
            MaterialParameters m = s.material();
            m.bsdf_type = BSDFType::HAPKE;
            m.Kd = {.9f, .8f, .7f};
            m.w = .42f; m.b = .24f; m.c = .35f; m.B_s0 = 1.8f; m.h_s = .07f; m.phi = .35f; m.theta_p = float(CH_PI) * 25 / 180;
            s.add(m);
            s.add(s.material());
            s.point({1, -2, 3}, {3, 2.5f, 2}, 14, false);
            begin(s, false, 1, 2);
            s.background(BackgroundMode::SOLID_COLOR, {.02f, .02f, .03f}, zero, 0, zero, zero, 0);
            render(6, still, View(), others[1], false, false, 65);
        }
        fclose(out);
        return 0;
    }
    {   // Materials of the faces of a mesh, all delta lights, a gradient background, every lens, fog, the physical camera.
        row("w", {double(scene++)});
        Studio s;
        opaque(s, false);
        five_lights(s);
        begin(s, false, 2, 3);
        s.background(BackgroundMode::GRADIENT, {.2f, .3f, .8f}, {.8f, .7f, .6f}, 0, {.1f, .15f, .2f}, {.7f, .7f, .8f}, .06f);
        View v;
        render(6, still, v, legacy, false, false, 1);
        // The lens folds the corners of a wider image.
        v.lens = CameraLensModelType::FOV_LENS; v.fov = 1.2f;
        render(6, still, v, legacy, false, true, 2);
        v.fov = 1.5f;
        v.lens = CameraLensModelType::RADIAL; v.k = {.08f, -.02f, .004f}; v.gamma = 2.2f;
        render(6, still, v, legacy, false, true, 3);
        render(7, still, v, legacy, false, false, 4);
        render(6, still, v, path, false, true, 5);
        v = View(); v.w = 12; v.h = 8; v.factor = 3;
        render(6, still, v, legacy, false, false, 6);
    }
    {   // Textures and normal maps on moving objects.
        row("w", {double(scene++)});
        Studio s;
        opaque(s, true);
        five_lights(s);
        begin(s, true, 1, 4);
        s.background(BackgroundMode::SOLID_COLOR, {.4f, .5f, .6f}, zero, 0, {.2f, .2f, .2f}, white, 0);
        render(6, moving, View(), legacy, false, false, 7);
        render(6, moving, View(), legacy, true, false, 8);
        render(7, moving, View(), path, true, false, 9);
    }
    {   // Opacity, cut-out textures, blended materials and coloured shadows.
        row("w", {double(scene++)});
        Studio s;
        for (int i = 0; i < 5; i++) {
            MaterialParameters m = s.material();
            m.Kd = {.9f - .1f * i, .3f + .1f * i, .6f};
            m.roughness = .3f + .1f * i;
            if (i == 1) m.transparency = .35f;
            if (i == 2) m.opacity_tex = s.textures.add(4, 4, [&](int a, int b) { int c = (a + b) % 2 ? 0 : s.draw(120, 255); return std::array<int, 4>{c, c, c, 255}; });
            if (i == 3) m.kd_tex = s.textures.add(6, 6, [&](int a, int b) { return std::array<int, 4>{s.draw(50, 250), 120, 90, (a / 3 + b / 3) % 2 ? 0 : 255}; });
            if (i >= 3) m.weight_tex = s.textures.add(5, 3, [&](int, int) { int c = s.draw(60, 200); return std::array<int, 4>{c, c, c, 255}; });
            s.add(m);
        }
        s.point({1, -2, 3}, {.9f, .7f, .8f}, 14, false);
        s.directional({.5f, .4f, .3f}, .7f, -1.f);
        populate(s.world, false, 1, 4, false, 3);  // the objects of material 3 blend it with material 4
        s.world.finish(0, 0);
        s.background(BackgroundMode::GRADIENT, {.1f, .2f, .5f}, {.9f, .8f, .7f}, 0, {.1f, .1f, .1f}, {.5f, .5f, .5f}, .05f);
        render(6, still, View(), legacy, false, false, 10);
        render(6, still, View(), legacy, false, true, 11);
        render(6, still, View(), legacy, true, false, 12);
    }
    for (int k = 0; k < 4; k++) {  // Area lights and the environment light with the path integrator, a sky map.
        row("w", {double(scene++)});
        Studio s;
        opaque(s, false);
        s.world.materials[2].bsdf_type = BSDFType::DIFFUSE;
        s.world.materials[3].bsdf_type = BSDFType::SPECULAR;
        // The rows of the materials above hold the default BSDF.
        row("h", {2, double(int(BSDFType::DIFFUSE))});
        row("h", {3, double(int(BSDFType::SPECULAR))});
        auto sky = s.textures.add(12, 7, [&](int a, int b) { int c = a == 3 && b == 5 ? 255 : s.draw(10, 120); return std::array<int, 4>{c, c / 2 + 20, 255 - c, 255}; });
        if (k == 0 || k == 3) s.rectangle({1.5f, .5f, 4}, {1.2f, 1, .8f}, 12, {1.5f, 0, 0}, {0, -1, .2f}, k == 3);
        if (k == 1 || k == 3) s.disk({4, 1, 2.6f}, {.8f, 1.1f, .9f}, k == 3 ? 0 : 15, {-1, 0, -.6f}, 1.1f, k == 3);
        if (k == 2) s.environment(sky, .7f);
        begin(s, false, 2, 3);
        s.background(k == 1 ? BackgroundMode::SOLID_COLOR : BackgroundMode::ENVIRONMENT_MAP, {.3f, .3f, .4f}, zero, sky, {.02f, .03f, .04f}, {.6f, .6f, .6f}, .04f);
        render(6, still, View(), path, true, k == 1, 20 + k);
        render(6, still, View(), legacy, k == 0, false, 30 + k);
    }
    {   // The reflectance of Hapke with a point light.
        row("w", {double(scene++)});
        Studio s;
        for (int i = 0; i < 4; i++) {
            MaterialParameters m = s.material();
            m.bsdf_type = BSDFType::HAPKE;
            m.Kd = {.9f, .8f, .7f - .1f * i};
            m.w = .32f + .1f * i; m.b = .24f; m.c = .25f + .1f * i; m.B_s0 = 1.8f; m.h_s = .07f; m.phi = .3f + .05f * i; m.theta_p = float(CH_PI) * (20 + 5 * i) / 180;
            s.add(m);
        }
        s.point({1, -2, 3}, {3, 2.5f, 2}, 14, false);
        begin(s, false, 1, 4);
        s.background(BackgroundMode::SOLID_COLOR, {.02f, .02f, .03f}, zero, 0, zero, zero, 0);
        render(6, still, View(), legacy, false, false, 40);
        render(6, still, View(), path, true, false, 41);
    }
    simple(1e-3f);
    fclose(out);
}
CPP
optix_build "$tmp/main.cpp" "$tmp/main" box.cu sphere.cu cylinder.cu material_shaders.cu miss.cu camera_raygen.cu phys_cam_raygen.cu
"$tmp/main" "$out/optix-camera.csv"
"$tmp/main" "$out/optix-integrators.csv" integrators
"$tmp/main" "$out/optix-epsilon.csv" epsilon
"$tmp/main" "$out/optix-volume.csv" volume
"$tmp/main" "$out/optix-phase.csv" phase
