#!/usr/bin/env bash
# Run the device contact helper and both triangle-loop guards on the host.
# Keep float outputs and an integer radius. Host reciprocal/multiply use nearest rounding.
# Usage: dem-contact-check.sh BUILD OUT. BUILD is unused.
# Rows: law (0 material, 1 coefficient), winding, position, vz, face count,
# grain force xyz, mesh force xyz and torque xyz. Unit scales are one.
set -euo pipefail
mkdir -p "${2:?Provide output directory}"
src=${CHRONO_ROOT:-$(cd "$(dirname "$0")/../../.." && pwd)}/src/chrono_dem/gpu
out=$(mktemp -d)
trap 'rm -rf -- "$out"' EXIT
sed -nE '/^inline __device__ (double3|float3|float|double) (Cross|Dot|Length|operator|face_normal)/,/^}/p' "$src/ChDemGpuMathUtils.cuh" > "$out/math.inc"
sed -n '/bool snap_to_face(/,/^}/p; /bool face_sphere_cd(/,/^}/p' "$src/ChDemCollision.cuh" > "$out/contact.inc"
# Exercise the *actual* ownership checks, stopping just before point conversion.
python3 - "$src/ChDemSMCtrimesh.cu" "$out" <<'PY'
import pathlib, re, sys
text = pathlib.Path(sys.argv[1]).read_text()
blocks = re.findall(r'^[^\n]*\bface_sphere_cd\(node1\[.*?(?=^ +pt1_float = make_float3)', text, re.M | re.S)
assert len(blocks) == 2
for i, block in enumerate(blocks):
    pathlib.Path(sys.argv[2], f'guard{i}.inc').write_text(block)
forces = re.findall(r'^ +float3 delta = -depth \* normal;.*?atomicAdd\([^\n]*torque.z\);', text, re.M | re.S)
assert len(forces) == 2
for i, force in enumerate(forces):
    pathlib.Path(sys.argv[2], f'force{i}.inc').write_text(force)
PY
grep -E '^#define EPSILON ' "$src/ChDemGpuMathUtils.cuh" >> "$out/math.inc"
grep -E '^#define GPU_PI_F ' "$src/../../chrono/gpu/ChGpuRuntime.h" >> "$out/math.inc"
cat > "$out/check.cpp" <<'CPP'
#include <algorithm>
#include <cstdlib>
#include <cassert>
#include <initializer_list>
#include <cmath>
#include <cstdio>
#define __device__
struct double3 { double x,y,z; };
struct float3 { float x,y,z; };
double3 make_double3(double x,double y,double z) { return {x,y,z}; }
float3 make_float3(float x,float y,float z) { return {x,y,z}; }
double chrono_dem_drcp_ru_compat(double v) { return 1./v; }
double chrono_dem_dmul_ru_compat(double x,double y) { return x*y; }
using std::isfinite;
#include "math.inc"
#include "contact.inc"

int owner, lookups;
struct Params { int sphereRadius_SU = 1; };
int pointSDTriplet(double x, double y, double z, Params*) {
    ++lookups;
    assert(isfinite(x) && isfinite(y) && isfinite(z));
    return owner;
}
int SDTripletID(int id, Params*) { return id; }

void guard(int law, double3 sphCntr, int expected_lookups, int expected_conversions) {
    const int thisSD = 1;
    double3 node1[] = {{0,0,0}}, node2[] = {{4,0,0}}, node3[] = {{0,4,0}};
    Params params;
    auto* gran_params = &params;
    int conversions = 0;
    lookups = 0;
    for (int triangleLocalID = 0; triangleLocalID < 1; ++triangleLocalID) {
        double3 pt1{NAN, NAN, NAN};
        float3 normal;
        float depth;
        [[maybe_unused]] bool valid_contact = false;  // Also compile the pre-fix guards.
        if (law == 0) {
            #include "guard0.inc"
        } else {
            #include "guard1.inc"
        }
        ++conversions;
        assert(pt1.x == 1 && pt1.y == 1 && pt1.z == 0);
        assert(normal.z == 1 && depth == -0.5f);
    }
    assert(lookups == expected_lookups && conversions == expected_conversions);
}

// Run the two unmodified frictionless force blocks in simulation units (unit conversions are identity).
namespace chrono { namespace dem { enum class CHDEM_FRICTION_MODE { FRICTIONLESS }; } }
using std::abs;
struct Frame { float pos[3]{}; };
struct ContactParams : Params {
    chrono::dem::CHDEM_FRICTION_MODE friction_mode = chrono::dem::CHDEM_FRICTION_MODE::FRICTIONLESS;
    float sphere_mass_SU = 2, sphereInertia_by_r = 0.8f, E_eff_s2m_SU = 150, COR_s2m_SU = 0.5f;
    float K_n_s2m_SU = 200, Gamma_n_s2m_SU = 4, adhesionAcc_s2m = 0;
    float rolling_coeff_s2m_SU = 0, spinning_coeff_s2m_SU = 0, static_friction_coeff_s2m = 0;
    float G_eff_s2m_SU = 0, K_t_s2m_SU = 0, Gamma_t_s2m_SU = 0;
    Frame fam_frame_broad[1];
};
struct Soup {
    float3 vel[1]{}, omega[1]{};
    float familyMass_SU[1]{6}, generalizedForcesPerFamily[6]{};
    unsigned triangleFamily_ID[2]{};
};
template<class T> void convert_pos_UU2SU(T&, ContactParams*) {}
void atomicAdd(float* slot, float value) { *slot += value; }
float3 computeRollingAngAcc(...) { std::abort(); }
float3 computeFrictionForces(...) { std::abort(); }
float3 computeFrictionForces_matBased(...) { std::abort(); }

void loads(int law, int sign, double3 p, float vz, int faces) {
    ContactParams params;
    auto* mesh_params = &params;
    auto* gran_params = &params;
    Soup soup;
    auto* d_triangleSoup = &soup;
    int sphereIDLocal = 0, sphereIDGlobal = 0, triangleFamilyHistmapOffset = 0, fam = 0;
    int triangleIDs[] = {0,1};
    int* sphere_data = nullptr;
    float3 omega[1]{}, sphere_vel[] = {{0,0,vz}}, sphere_force{}, sphere_AngAcc{};
    double3 a{0,0,0}, b{4,0,0}, c{0,4,0}, d{4,4,0};
    double3 node1[]{a,d}, node2[]{b,c}, node3[]{c,b};
    if (sign < 0)
        for (int i = 0; i < 2; ++i)
            std::swap(node2[i], node3[i]);
    for (int triangleLocalID = 0; triangleLocalID < faces; ++triangleLocalID) {
        float3 normal;
        double3 pt;
        float depth;
        if (!face_sphere_cd(node1[triangleLocalID], node2[triangleLocalID], node3[triangleLocalID],
                            p, 1, normal, depth, pt))
            continue;
        float3 pt1_float = make_float3(pt.x, pt.y, pt.z);
        float3 fromCenter = pt1_float;
        if (law == 0) {
            #include "force0.inc"
        } else {
            #include "force1.inc"
        }
    }
    const float* wrench = soup.generalizedForcesPerFamily;
    assert(sphere_force.x == -wrench[0] && sphere_force.y == -wrench[1] && sphere_force.z == -wrench[2]);
    std::printf("%d,%d,%g,%g,%g,%g,%d,%.9g,%.9g,%.9g", law, sign, p.x, p.y, p.z, vz, faces,
                sphere_force.x, sphere_force.y, sphere_force.z);
    for (int i = 0; i < 6; ++i) {
        assert(isfinite(wrench[i]));
        std::printf(",%.9g", wrench[i]);
    }
    std::puts("");
}

int main() {
    const double3 a{0,0,0}, b{4,0,0}, c{0,4,0};
    for (int sign : {-1,1}) {
        for (double3 p : {a, b, c, double3{1,0,0}, double3{2,2,0}, double3{0,1,0}}) {
            float3 normal;
            float depth;
            double3 point;
            assert(face_sphere_cd(a, sign > 0 ? b : c, sign > 0 ? c : b, p, 1, normal, depth, point));
            assert(normal.x == 0 && normal.y == 0 && normal.z == sign && depth == -1);
            assert(Length(point-p) == 0);
            p.z = sign * 0.125;
            assert(face_sphere_cd(a,b,c,p,1,normal,depth,point));
            assert(normal.z == sign && depth == -0.875f);
            assert(!face_sphere_cd(a,a,c,p,1,normal,depth,point));
        }
    }
    // 15 / 22 * 22 rounds to a different point. Test all edge slots,
    // both orientations and small genuine offsets without a distance cutoff.
    const double3 triangle[] = {a, {22,0,0}, c};
    for (int sign : {-1,1}) {
        for (int i = 0; i < 3; ++i) {
            for (double dz : {0., 1e-25, -1e-25}) {
                float3 n;
                float depth;
                double3 point;
                assert(face_sphere_cd(triangle[i], triangle[(i+3+sign)%3], triangle[(i+3-sign)%3],
                                      {15,0,dz}, 1, n, depth, point));
                assert(n.x == 0 && n.y == 0 && std::abs(n.z - (dz == 0 ? sign : (dz > 0 ? 1 : -1))) < 1e-6);
                assert(point.x == 15 && point.y == 0 && std::abs(point.z) < 1e-30);
            }
        }
    }
    for (int law : {0,1}) {
        owner = 1;
        guard(law, {1,1,2}, 0, 0);       // plane rejection
        guard(law, {-2,1,0}, 0, 0);      // closest-edge rejection
        owner = 2;
        guard(law, {1,1,0.5}, 1, 0);     // different subdomain
        owner = 1;
        guard(law, {1,1,0.5}, 1, 1);
    }
    for (int law : {0,1}) {
        for (int sign : {-1,1}) {
            for (double3 p : {a, b, c, double3{1,0,0}, double3{2,2,0}, double3{0,1,0},
                              double3{1,1,0.75}, double3{1,0,-0.5}, double3{-2,1,0}})
                loads(law, sign, p, 0, 1);
            loads(law, sign, {2,2,0}, 0, 2);
            loads(law, sign, {2,2,0.5}, -0.5, 2);
        }
    }
}
CPP
"${CXX:-c++}" -std=c++17 -O2 -fsanitize=undefined,float-divide-by-zero \
    -fno-sanitize-recover=all "$out/check.cpp" -o "$out/check"
"$out/check" > "$2/cpp.csv"
