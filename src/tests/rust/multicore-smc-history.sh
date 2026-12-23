#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-smc-history.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# Calls ChIterativeSolverMulticoreSMC::ProcessContacts on a ChMulticoreDataManager
# filled by hand, once per step, with the multistep displacement model. Each step
# resets the touch flags, computes the forces, releases the history slots of the
# contacts that were not touched and reduces the forces per body. Contacts end,
# start again, separate and overflow the 20 slots of one body. Rows:
#   series,0,model,props,char_vel,slip,roll,spin,dt,bodies,friction(3),E,G,adhesion(3),cr,kn,kt,gn,gt
#   series,1,step,body,mass,position(3),rotation(w,x,y,z),velocity(3),local angular velocity(3)
#   series,2,step,b1,b2,s1,s2,pt1(3),pt2(3),normal(3),depth,radius
#   series,3,step,body,force(3),torque(3)          (each body in contact, increasing order)
#   series,4,step,overflows of the step,total overflows
#   series,5,step,body,slot,neighbor(3),displacement(3),initial speed,duration (each slot in use)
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
#include "chrono_multicore/solver/ChIterativeSolverMulticore.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <vector>
using namespace chrono;
static_assert(sizeof(real) == 8);

static unsigned long long seed = 4242;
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
static void put(std::ostream& out, real3 v) { out << ',' << v.x << ',' << v.y << ',' << v.z; }

struct Pair {
    int b1, b2, s1, s2;
    real3 n;
};

// Contacts of one step: pair index and depth (positive: listed but separated).
static std::vector<std::pair<int, double>> schedule(int step) {
    std::vector<std::pair<int, double>> list;
    // Pair 0 touches for steps 0-4, is listed separated at step 6 and touches again from step 8.
    if (step < 5 || step >= 8)
        list.push_back({0, -rnd(1e-4, 4e-3)});
    if (step == 6)
        list.push_back({0, 1e-3});
    // Pair 1 shares the history body of pair 0 and starts at step 3.
    if (step >= 3)
        list.push_back({1, -rnd(1e-4, 4e-3)});
    // Pairs 2-22: 21 contacts on body 23, then subsets, then all again.
    for (int i = 0; i < 21; i++) {
        bool on = step == 0 || (step == 1 && i < 10) || (step == 2 && i >= 5) || step == 3 || (step >= 5 && step % 2 == 1 && i % 3 != 0);
        if (on)
            list.push_back({2 + i, -rnd(1e-4, 4e-3)});
    }
    return list;
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const int nb = 24, steps = 12;
    const int models[] = {1, 0, 3};
    for (int series = 0; series < 3; series++) {
        ChMulticoreDataManager dm;
        dm.cd_data = chrono_types::make_shared<ChCollisionData>(true);
        dm.num_rigid_bodies = nb;
        auto& sv = dm.settings.solver;
        sv.contact_force_model = ChSystemSMC::ContactForceModel(models[series]);
        sv.adhesion_force_model = ChSystemSMC::AdhesionForceModel::Constant;
        sv.tangential_displ_mode = ChSystemSMC::TangentialDisplacementModel::MultiStep;
        sv.use_material_properties = series != 2 ? true : false;
        sv.characteristic_vel = 0.5;
        sv.min_slip_vel = 1e-4;
        sv.min_roll_vel = 1e-4;
        sv.min_spin_vel = 1e-4;
        dm.settings.step_size = 1e-3;
        auto& hd = dm.host_data;
        hd.mass_rigid.resize(nb);
        hd.pos_rigid.resize(nb);
        hd.rot_rigid.resize(nb);
        hd.v.setZero(6 * nb);
        hd.hf.setZero(6 * nb);
        hd.ct_body_map.resize(nb);
        hd.shear_neigh.assign(max_shear * nb, vec3(-1, -1, -1));
        hd.shear_disp.assign(max_shear * nb, real3(0));
        hd.contact_relvel_init.assign(max_shear * nb, 0);
        hd.contact_duration.assign(max_shear * nb, 0);
        for (int b = 0; b < nb; b++) {
            hd.mass_rigid[b] = rnd(0.5, 5);
            hd.pos_rigid[b] = rvec(1);
            hd.rot_rigid[b] = rquat();
        }
        real3 fric(rnd(0.2, 0.6), rnd(0.01, 0.1), rnd(0.01, 0.1));
        double e = std::pow(10.0, rnd(5, 7));
        real2 modulus(e, e / rnd(2.2, 3));
        real3 adhesion(rnd(0, 2), 0, 0);
        real cr = rnd(0.2, 0.8);
        real4 user(rnd(1e3, 1e5), rnd(1e3, 1e5), rnd(0, 50), rnd(0, 50));
        out << series << ",0," << models[series] << ',' << sv.use_material_properties << ',' << sv.characteristic_vel << ',' << sv.min_slip_vel
            << ',' << sv.min_roll_vel << ',' << sv.min_spin_vel << ',' << dm.settings.step_size << ',' << nb;
        put(out, fric);
        out << ',' << modulus.x << ',' << modulus.y;
        put(out, adhesion);
        out << ',' << cr << ',' << user.x << ',' << user.y << ',' << user.z << ',' << user.w << '\n';

        std::vector<Pair> pairs = {{21, 22, 40, 41, unit()}, {0, 22, 42, 43, unit()}};
        for (int i = 0; i < 21; i++)
            pairs.push_back({i, 23, i, 100 + i, unit()});

        ChIterativeSolverMulticoreSMC solver(&dm);
        for (int step = 0; step < steps; step++) {
            for (int b = 0; b < nb; b++) {
                for (int k = 0; k < 3; k++)
                    hd.v[6 * b + k] = rnd(-0.5, 0.5);
                for (int k = 3; k < 6; k++)
                    hd.v[6 * b + k] = rnd(-3, 3);
                out << series << ",1," << step << ',' << b << ',' << hd.mass_rigid[b];
                put(out, hd.pos_rigid[b]);
                out << ',' << hd.rot_rigid[b].w << ',' << hd.rot_rigid[b].x << ',' << hd.rot_rigid[b].y << ',' << hd.rot_rigid[b].z;
                for (int k = 0; k < 6; k++)
                    out << ',' << hd.v[6 * b + k];
                out << '\n';
            }
            auto list = schedule(step);
            auto& cd = *dm.cd_data;
            cd.num_rigid_contacts = (uint)list.size();
            cd.bids_rigid_rigid.clear();
            cd.contact_shapeIDs.clear();
            cd.cpta_rigid_rigid.clear();
            cd.cptb_rigid_rigid.clear();
            cd.norm_rigid_rigid.clear();
            cd.dpth_rigid_rigid.clear();
            cd.erad_rigid_rigid.clear();
            hd.fric_rigid_rigid.assign(list.size(), fric);
            hd.modulus_rigid_rigid.assign(list.size(), modulus);
            hd.adhesion_rigid_rigid.assign(list.size(), adhesion);
            hd.cr_rigid_rigid.assign(list.size(), cr);
            hd.smc_rigid_rigid.assign(list.size(), user);
            for (auto [p, depth] : list) {
                Pair& c = pairs[p];
                c.n = c.n + rvec(0.02);
                c.n = c.n / std::sqrt(Dot(c.n, c.n));
                real3 mid = 0.5 * (hd.pos_rigid[c.b1] + hd.pos_rigid[c.b2]);
                real3 pa = mid - 0.5 * depth * c.n, pb = mid + 0.5 * depth * c.n;
                double radius = rnd(0.05, 0.1);
                cd.bids_rigid_rigid.push_back(vec2(c.b1, c.b2));
                cd.contact_shapeIDs.push_back(((long long)c.s1 << 32) | (long long)c.s2);
                cd.cpta_rigid_rigid.push_back(pa);
                cd.cptb_rigid_rigid.push_back(pb);
                cd.norm_rigid_rigid.push_back(c.n);
                cd.dpth_rigid_rigid.push_back(depth);
                cd.erad_rigid_rigid.push_back(radius);
                out << series << ",2," << step << ',' << c.b1 << ',' << c.b2 << ',' << c.s1 << ',' << c.s2;
                put(out, pa);
                put(out, pb);
                put(out, c.n);
                out << ',' << depth << ',' << radius << '\n';
            }
            std::fill(hd.ct_body_map.begin(), hd.ct_body_map.end(), -1);
            solver.ProcessContacts();
            for (int b = 0; b < nb; b++) {
                int k = hd.ct_body_map[b];
                if (k < 0)
                    continue;
                out << series << ",3," << step << ',' << b;
                put(out, hd.ct_body_force[k]);
                put(out, hd.ct_body_torque[k]);
                out << '\n';
            }
            out << series << ",4," << step << ',' << dm.num_shear_overflows << ',' << dm.total_shear_overflows << '\n';
            for (int b = 0; b < nb; b++)
                for (int i = 0; i < max_shear; i++) {
                    int k = max_shear * b + i;
                    if (hd.shear_neigh[k].x == -1)
                        continue;
                    out << series << ",5," << step << ',' << b << ',' << i << ',' << hd.shear_neigh[k].x << ',' << hd.shear_neigh[k].y << ','
                        << hd.shear_neigh[k].z;
                    put(out, hd.shear_disp[k]);
                    out << ',' << hd.contact_relvel_init[k] << ',' << hd.contact_duration[k] << '\n';
                }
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" "$out/multicore-smc-history.csv"
