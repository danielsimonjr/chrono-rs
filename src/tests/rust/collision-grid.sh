#!/usr/bin/env bash
# bash collision-grid.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/collision-grid.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# ChBroadphase::Process (one-level grid of the multicore collision system)
# on 30 random scenes with the three grid types, then a lattice of touching
# boxes on a fixed grid with four bins in z. Rows of kind 0 are shapes (scene,
# 0, shape, body or -1 for an inactive shape, family bits, mask, AABB min
# and max), kind 1 bodies (scene, 1, body, active, collide) and kind 2 the
# result (scene, 2, grid type, three parameters, bins per axis, bin size,
# grid origin, pair count, then the shape pairs in broadphase order).
# Needs the Thrust headers (libthrust-dev); the CPP backend runs serially.
cat >"$tmp/reference.cpp" <<'CPP'
#include <climits>
#include <iomanip>
#include <iostream>
#define private public
#include "chrono/collision/multicore/ChBroadphase.h"
#undef private
using namespace chrono;

static unsigned long long seed = 0x9E3779B97F4A7C15ull;
static double uniform() {
    seed ^= seed << 13;
    seed ^= seed >> 7;
    seed ^= seed << 17;
    return (seed >> 11) * (1.0 / 9007199254740992.0);
}
static double range(double a, double b) { return a + (b - a) * uniform(); }

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 30; scene++) {
        auto data = std::make_shared<ChCollisionData>(true);
        int bodies = 2 + (int)(uniform() * 14);
        int shapes = bodies + (int)(uniform() * 30);
        std::vector<char> active(bodies), collide(bodies);
        for (int b = 0; b < bodies; b++) {
            active[b] = uniform() < 0.8;
            collide[b] = b == 0 || uniform() < 0.9;
            std::cout << scene << ",1," << b << ',' << (int)active[b] << ',' << (int)collide[b] << '\n';
        }
        double extent = range(2, 10);
        for (int s = 0; s < shapes; s++) {
            uint body = s < bodies ? s : (uint)(uniform() * bodies);
            if (uniform() < 0.05)
                body = UINT_MAX;
            short fam = (short)(1 << (int)(uniform() * 3));
            short mask = uniform() < 0.8 ? (short)0x7fff : (short)(0x7fff & ~(1 << (int)(uniform() * 3)));
            real3 c(range(0, extent), range(0, extent), range(0, extent * 0.5));
            real3 h(range(0.05, 1.2), range(0.05, 1.2), range(0.05, 1.2));
            if (scene % 5 == 4 && s % 4 == 0)
                h.z = 0;  // flat boxes
            real3 lo(c.x - h.x, c.y - h.y, c.z - h.z), hi(c.x + h.x, c.y + h.y, c.z + h.z);
            data->aabb_min.push_back(lo);
            data->aabb_max.push_back(hi);
            data->shape_data.id_rigid.push_back(body);
            data->shape_data.fam_rigid.push_back(short2{fam, mask});
            std::cout << scene << ",0," << s << ',' << (body == UINT_MAX ? -1 : (int)body) << ',' << fam << ','
                      << mask << ',' << lo.x << ',' << lo.y << ',' << lo.z << ',' << hi.x << ',' << hi.y << ','
                      << hi.z << '\n';
        }
        // Two corner shapes of body 0 (always colliding) span the grid: C++ bins the
        // shapes of non-colliding bodies without including them in the grid bounds,
        // which overruns the bin arrays when such a shape lies outside.
        real3 far(extent + 1.3, extent + 1.3, extent * 0.5 + 1.3);
        real3 corners[4] = {real3(-1.3, -1.3, -1.3), real3(-1.25, -1.25, -1.25),
                            real3(far.x - 0.05, far.y - 0.05, far.z - 0.05), far};
        for (int s = 0; s < 2; s++) {
            data->aabb_min.push_back(corners[2 * s]);
            data->aabb_max.push_back(corners[2 * s + 1]);
            data->shape_data.id_rigid.push_back(0);
            data->shape_data.fam_rigid.push_back(short2{1, 0x7fff});
            std::cout << scene << ",0," << shapes + s << ",0,1,32767," << corners[2 * s].x << ',' << corners[2 * s].y
                      << ',' << corners[2 * s].z << ',' << corners[2 * s + 1].x << ',' << corners[2 * s + 1].y << ','
                      << corners[2 * s + 1].z << '\n';
        }
        shapes += 2;
        data->state_data.active_rigid = &active;
        data->state_data.collide_rigid = &collide;
        data->state_data.num_rigid_bodies = bodies;
        data->num_rigid_shapes = shapes;
        ChBroadphase broadphase;
        broadphase.cd_data = data;
        int type = scene % 3;
        real3 param;
        if (type == 0) {
            broadphase.grid_type = ChBroadphase::GridType::FIXED_RESOLUTION;
            broadphase.grid_resolution = vec3(1 + scene % 7, 2 + scene % 5, 1 + scene % 3);
            param = real3(broadphase.grid_resolution.x, broadphase.grid_resolution.y, broadphase.grid_resolution.z);
        } else if (type == 1) {
            broadphase.grid_type = ChBroadphase::GridType::FIXED_BIN_SIZE;
            broadphase.bin_size = real3(range(0.3, 3), range(0.3, 3), range(0.3, 3));
            param = broadphase.bin_size;
        } else {
            broadphase.grid_type = ChBroadphase::GridType::FIXED_DENSITY;
            broadphase.grid_density = range(0.5, 8);
            param = real3(broadphase.grid_density, 0, 0);
        }
        broadphase.Process();
        std::cout << scene << ",2," << type << ',' << param.x << ',' << param.y << ',' << param.z << ','
                  << data->bins_per_axis.x << ',' << data->bins_per_axis.y << ',' << data->bins_per_axis.z << ','
                  << data->bin_size.x << ',' << data->bin_size.y << ',' << data->bin_size.z << ','
                  << data->global_origin.x << ',' << data->global_origin.y << ',' << data->global_origin.z << ','
                  << data->num_rigid_contacts;
        for (uint i = 0; i < data->num_rigid_contacts; i++) {
            long long p = data->pair_shapeIDs[i];
            std::cout << ',' << (int)(p >> 32) << ',' << (int)(p & 0xffffffff);
        }
        std::cout << '\n';
        data->state_data.active_rigid = nullptr;
        data->state_data.collide_rigid = nullptr;
    }
    {
        // Scene 30: fixed resolution with four bins in z and more bins in x than
        // in y. Unit boxes on a 5 x 3 x 4 lattice touch their neighbors on faces,
        // edges and corners; body 7 is inactive and body 11 does not collide.
        const int scene = 30, bodies = 60;
        auto data = std::make_shared<ChCollisionData>(true);
        std::vector<char> active(bodies, 1), collide(bodies, 1);
        active[7] = 0;
        collide[11] = 0;
        for (int b = 0; b < bodies; b++)
            std::cout << scene << ",1," << b << ',' << (int)active[b] << ',' << (int)collide[b] << '\n';
        int s = 0;
        for (int z = 0; z < 4; z++) {
            for (int y = 0; y < 3; y++) {
                for (int x = 0; x < 5; x++, s++) {
                    real3 lo(x, y, z), hi(x + 1, y + 1, z + 1);
                    data->aabb_min.push_back(lo);
                    data->aabb_max.push_back(hi);
                    data->shape_data.id_rigid.push_back(s);
                    data->shape_data.fam_rigid.push_back(short2{1, 0x7fff});
                    std::cout << scene << ",0," << s << ',' << s << ",1,32767," << lo.x << ',' << lo.y << ',' << lo.z
                              << ',' << hi.x << ',' << hi.y << ',' << hi.z << '\n';
                }
            }
        }
        data->state_data.active_rigid = &active;
        data->state_data.collide_rigid = &collide;
        data->state_data.num_rigid_bodies = bodies;
        data->num_rigid_shapes = s;
        ChBroadphase broadphase;
        broadphase.cd_data = data;
        broadphase.grid_type = ChBroadphase::GridType::FIXED_RESOLUTION;
        broadphase.grid_resolution = vec3(5, 3, 4);
        broadphase.Process();
        std::cout << scene << ",2,0,5,3,4," << data->bins_per_axis.x << ',' << data->bins_per_axis.y << ','
                  << data->bins_per_axis.z << ',' << data->bin_size.x << ',' << data->bin_size.y << ','
                  << data->bin_size.z << ',' << data->global_origin.x << ',' << data->global_origin.y << ','
                  << data->global_origin.z << ',' << data->num_rigid_contacts;
        for (uint i = 0; i < data->num_rigid_contacts; i++) {
            long long p = data->pair_shapeIDs[i];
            std::cout << ',' << (int)(p >> 32) << ',' << (int)(p & 0xffffffff);
        }
        std::cout << '\n';
        data->state_data.active_rigid = nullptr;
        data->state_data.collide_rigid = nullptr;
    }
    return 0;
}
CPP
openmp=()
case "$(setting CH_ENABLE_OPENMP)" in ON | TRUE | 1) openmp=(-fopenmp) ;; esac
"$compiler" -std=c++17 -O2 -DNDEBUG -ffp-contract=off "${openmp[@]}" -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_CPP \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_CPP -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono/collision/multicore/"{ChBroadphase,ChCollisionUtilsBroadphase}.cpp \
    "$root/src/chrono/multicore_math/"{real2,real3,real4,matrix,vec3}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" >"$out/collision-grid.csv"
