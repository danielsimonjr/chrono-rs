#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-smc.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# Calls the exported function_CalcContactForces of ChIterativeSolverMulticoreSMC.cpp
# once per contact and prints its inputs and outputs, one row per call:
# series, bodies, model, adhesion, displacement, material properties, characteristic,
# slip, roll and spin velocities, step, b1, b2, s1, s2, then for each body mass,
# position, rotation (w,x,y,z), velocity and local angular velocity, then friction(3),
# E, G, adhesion(3), cr, kn, kt, gn, gt, pt1, pt2, normal, depth, radius, and the
# outputs bid(2), force(2x3), torque(2x3) and the overflow count after the call.
# Series 0 draws one-step and no-history contacts of every model; series 1-4 replay
# multistep histories over 40 steps; series 5 fills the 20 slots of one body.
set -euo pipefail
build=$(realpath "${1:?Chrono build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
thrust=${THRUST_INCLUDE_DIR:-$(setting THRUST_INCLUDE_DIR)}
module=${CHRONO_MULTICORE_BUILD:-$build/lib}
# Thrust in /usr/include must not become a system directory: -isystem would
# reorder it before the C++ library headers and break #include_next.
thrust_flags=()
[ "$thrust" = /usr/include ] || thrust_flags=(-isystem "$thrust")
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono_multicore/ChDataManager.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <vector>
using namespace chrono;
static_assert(sizeof(real) == 8);

void function_CalcContactForces(int, vec2*, vec2*, ChSystemSMC::ContactForceModel, ChSystemSMC::AdhesionForceModel,
                                ChSystemSMC::TangentialDisplacementModel, bool, real, real, real, real, real, real*, real3*,
                                quaternion*, real*, real3*, real2*, real3*, real*, real4*, real3*, real3*, real3*, real*, real*,
                                vec3*, char*, real3*, real*, real*, uint*, int*, real3*, real3*);

static unsigned long long seed = 12345;
static double rnd(double a, double b) {
    seed = seed * 6364136223846793005ULL + 1442695040888963407ULL;
    return a + (b - a) * double(seed >> 11) / double(1ULL << 53);
}
static real3 rvec(double s) { return real3(rnd(-s, s), rnd(-s, s), rnd(-s, s)); }
static real3 unit() {
    real3 v = rvec(1);
    return v / std::sqrt(Dot(v, v));
}
static quaternion rquat() {
    quaternion q(rnd(-1, 1), rnd(-1, 1), rnd(-1, 1), rnd(-1, 1));
    double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return quaternion(q.w / n, q.x / n, q.y / n, q.z / n);
}

struct Series {
    int n;
    std::vector<real> mass, vel;
    std::vector<real3> pos;
    std::vector<quaternion> rot;
    std::vector<vec3> neigh;
    std::vector<char> touch;
    std::vector<real3> disp;
    std::vector<real> relvel, duration;
    uint overflows = 0;
    explicit Series(int bodies)
        : n(bodies), mass(bodies), vel(6 * bodies), pos(bodies), rot(bodies), neigh(max_shear * bodies, vec3(-1, -1, -1)),
          touch(max_shear * bodies, 0), disp(max_shear * bodies, real3(0)), relvel(max_shear * bodies, 0), duration(max_shear * bodies, 0) {
        for (int i = 0; i < bodies; i++) {
            mass[i] = rnd(0.5, 5);
            pos[i] = rvec(1);
            rot[i] = rquat();
        }
    }
};

struct Material {
    real3 friction, adhesion;
    real2 modulus;
    real cr;
    real4 user;
};

static Material material(double cr) {
    Material m;
    m.friction = real3(rnd(0, 0.8), rnd(0, 0.1), rnd(0, 0.1));
    double e = std::pow(10.0, rnd(5, 7));
    m.modulus = real2(e, e / rnd(2.2, 3));
    m.adhesion = real3(rnd(0, 2), rnd(0, 20), rnd(0, 20));
    m.cr = cr;
    m.user = real4(rnd(1e3, 1e5), rnd(1e3, 1e5), rnd(0, 50), rnd(0, 50));
    return m;
}

static void put(std::ostream& out, real3 v) { out << ',' << v.x << ',' << v.y << ',' << v.z; }

static void call(std::ostream& out, int series, Series& s, int model, int adhesion, int displ, bool props, real dt, vec2 bodies, vec2 shapes,
                 const Material& m, real3 pt1, real3 pt2, real3 normal, real depth, real radius) {
    const real char_vel = 1, slip = 1e-4, roll = 1e-4, spin = 1e-4;
    Material mm = m;
    int bid[2];
    real3 force[2], torque[2];
    function_CalcContactForces(0, &bodies, &shapes, ChSystemSMC::ContactForceModel(model), ChSystemSMC::AdhesionForceModel(adhesion),
                               ChSystemSMC::TangentialDisplacementModel(displ), props, char_vel, slip, roll, spin, dt, s.mass.data(), s.pos.data(),
                               s.rot.data(), s.vel.data(), &mm.friction, &mm.modulus, &mm.adhesion, &mm.cr, &mm.user, &pt1, &pt2, &normal, &depth,
                               &radius, s.neigh.data(), s.touch.data(), s.disp.data(), s.relvel.data(), s.duration.data(), &s.overflows, bid, force,
                               torque);
    out << series << ',' << s.n << ',' << model << ',' << adhesion << ',' << displ << ',' << props << ',' << char_vel << ',' << slip << ',' << roll
        << ',' << spin << ',' << dt << ',' << bodies.x << ',' << bodies.y << ',' << shapes.x << ',' << shapes.y;
    for (int b : {bodies.x, bodies.y}) {
        out << ',' << s.mass[b];
        put(out, s.pos[b]);
        out << ',' << s.rot[b].w << ',' << s.rot[b].x << ',' << s.rot[b].y << ',' << s.rot[b].z;
        for (int k = 0; k < 6; k++)
            out << ',' << s.vel[6 * b + k];
    }
    put(out, m.friction);
    out << ',' << m.modulus.x << ',' << m.modulus.y;
    put(out, m.adhesion);
    out << ',' << m.cr << ',' << m.user.x << ',' << m.user.y << ',' << m.user.z << ',' << m.user.w;
    put(out, pt1);
    put(out, pt2);
    put(out, normal);
    out << ',' << depth << ',' << radius << ',' << bid[0] << ',' << bid[1];
    put(out, force[0]);
    put(out, force[1]);
    put(out, torque[0]);
    put(out, torque[1]);
    out << ',' << s.overflows << '\n';
}

static void kick(Series& s, int b, double v, double w) {
    for (int k = 0; k < 3; k++)
        s.vel[6 * b + k] = rnd(-v, v);
    for (int k = 3; k < 6; k++)
        s.vel[6 * b + k] = rnd(-w, w);
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const double crs[] = {0, 0.3, 0.8, 1};
    {
        Series s(2);
        int draw = 0;
        for (int model = 0; model < 4; model++)
            for (int adhesion = 0; adhesion < 3; adhesion++)
                for (int displ = 0; displ < 2; displ++)
                    for (int props = 0; props < 2; props++)
                        for (int k = 0; k < 3; k++, draw++) {
                            kick(s, 0, 1, 5);
                            kick(s, 1, 1, 5);
                            s.pos[0] = rvec(1);
                            s.pos[1] = rvec(1);
                            s.rot[0] = rquat();
                            s.rot[1] = rquat();
                            real3 n = unit();
                            real3 mid = 0.5 * (s.pos[0] + s.pos[1]) + rvec(0.05);
                            double depth = draw % 9 == 4 ? rnd(0, 0.005) : -rnd(1e-5, 0.02);
                            call(out, 0, s, model, adhesion, displ, props, 1e-3, vec2(0, 1), vec2(3, 7),
                                 material(crs[draw % 4]), mid - 0.5 * depth * n, mid + 0.5 * depth * n, n, depth, rnd(0.02, 0.2));
                        }
    }
    for (int model = 0; model < 4; model++) {
        Series s(3);
        Material m[2] = {material(crs[model]), material(0.5)};
        real3 n[2] = {unit(), unit()};
        vec2 pairs[2] = {vec2(0, 1), vec2(2, 1)};
        vec2 shapes[2] = {vec2(4, 1), vec2(2, 6)};
        for (int step = 0; step < 40; step++) {
            for (int b = 0; b < 3; b++)
                kick(s, b, step < 20 ? 0.05 : 2, 3);
            for (int c = 0; c < 2; c++) {
                n[c] = n[c] + rvec(0.02);
                n[c] = n[c] / std::sqrt(Dot(n[c], n[c]));
                real3 mid = 0.5 * (s.pos[pairs[c].x] + s.pos[pairs[c].y]);
                double depth = step == 30 && c == 1 ? 0.001 : -rnd(1e-4, 0.01);
                call(out, 1 + model, s, model, c, 2, c == 0, 2e-3, pairs[c], shapes[c], m[c], mid - 0.5 * depth * n[c], mid + 0.5 * depth * n[c], n[c],
                     depth, rnd(0.05, 0.1));
            }
        }
    }
    {
        Series s(23);
        Material m = material(0.4);
        for (int step = 0; step < 2; step++)
            for (int b = 0; b < 22; b++) {
                kick(s, b, 0.5, 2);
                kick(s, 22, 0.5, 2);
                real3 n = unit();
                real3 mid = 0.5 * (s.pos[b] + s.pos[22]);
                call(out, 5, s, 1, 0, 2, true, 1e-3, vec2(b, 22), vec2(b, 30 + b), m, mid + 0.002 * n, mid - 0.002 * n, n, -0.004, 0.08);
            }
    }
    out.close();
    return out ? 0 : 1;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" -isystem "$eigen" "${thrust_flags[@]}" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" "$out/multicore-smc.csv"
