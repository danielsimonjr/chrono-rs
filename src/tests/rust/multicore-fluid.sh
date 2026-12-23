#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-fluid.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# 40 compiled ChSystemMulticoreNSC::DoStepDynamics of 0.001 s of three
# scenes with a ChFluidContainer of 27 particles (a jittered 3 x 3 x 3
# lattice at 0.9 kernel radius, kernel radius 0.032, rho 1000, mass
# rho * 0.8 spacing^3, tau 4 steps, epsilon 1e-3) after
# demo_MCORE_fluidNSC (SLIDING layout, APGD, 40 sliding iterations,
# tolerance 1e-3, alpha 0, recovery speed 1e5, diagonal inertia, envelope
# 0.05 kernel radius, 2 x 2 x 2 bins):
#   0  fluid alone with artificial pressure (k 0.01, dq 0.2 h, n 4)
#   1  fluid alone with viscosity 0.01 (three viscous rows per particle)
#   2  fluid on a fixed floor box under a falling sphere, rigid-particle
#      friction 0.3, with artificial pressure
# (C++ needs one rigid shape: with none, ChNarrowphase.cpp:71 clears
# c_counts_rigid_particle and ProjectRigidParticleBoundary reads it for
# every particle, ChConstraintUtils.cpp:126, which crashes; scenes 0 and 1
# hold a fixed sphere of radius 0.01 at z = -5, far from all.)
# Rows (no header), per scene and step (step 0 holds the initial state):
#   scene,step,0,rigid contacts,rigid-particle contacts,particle contacts
#   (self included),iterations,residual, then 13 values per rigid body
#   (position, rotation wxyz, linear velocity, angular velocity in the body
#   frame), then 6 per particle in insertion order (position, velocity),
#   after the step;
#   scene,step,1,gamma (all constraint impulses of the step in system
#   order: contacts, boundary rows, density rows, viscous rows, after the
#   artificial pressure of PostSolve), for steps 1 and on;
#   scene,step,2,density of every sorted particle (GetFluidDensity), for
#   steps 1 and on;
#   scene,step,3,GetBodyContactForce and GetBodyContactTorque of every body
#   after CalculateContactForces (6 values per body), then GetFluidForce of
#   every sorted particle (3 values each), for steps 1 and on.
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
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono_multicore/physics/Ch3DOFContainer.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <memory>
using namespace chrono;
static_assert(sizeof(real) == 8);

static std::shared_ptr<ChContactMaterialNSC> material(float mu) {
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetFriction(mu);
    return m;
}

static void row(std::ofstream& out, ChSystemMulticoreNSC& sys, int scene, int step) {
    auto* dm = sys.data_manager;
    const uint nc = step ? dm->cd_data->num_rigid_contacts : 0;
    const uint nrp = step ? dm->cd_data->num_rigid_particle_contacts : 0;
    const uint npp = step ? dm->cd_data->num_particle_contacts : 0;
    const size_t iterations = step ? dm->measures.solver.maxd_hist.size() : 0;
    const double residual = step ? dm->measures.solver.residual : 0;
    out << scene << ',' << step << ",0," << nc << ',' << nrp << ',' << npp << ',' << iterations << ',' << residual;
    for (auto& b : sys.GetBodies()) {
        const ChVector3d p = b->GetPos();
        const ChQuaterniond q = b->GetRot();
        const ChVector3d v = b->GetPosDt();
        const ChVector3d w = b->GetAngVelLocal();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
            << v.x() << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z();
    }
    for (uint i = 0; i < dm->num_particles; ++i) {
        const real3 p = dm->host_data.pos_3dof[i];
        const real3 v = dm->host_data.vel_3dof[i];
        out << ',' << p.x << ',' << p.y << ',' << p.z << ',' << v.x << ',' << v.y << ',' << v.z;
    }
    out << '\n';
    if (step) {
        out << scene << ',' << step << ",1";
        const auto& gamma = dm->host_data.gamma;
        for (int i = 0; i < gamma.size(); ++i)
            out << ',' << gamma[i];
        out << '\n';
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const double h = 0.032;
    const double spacing = 0.9 * h;
    for (int scene = 0; scene < 3; ++scene) {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.solver.solver_mode = SolverMode::SLIDING;
        cfg.solver.max_iteration_normal = 0;
        cfg.solver.max_iteration_sliding = 40;
        cfg.solver.max_iteration_spinning = 0;
        cfg.solver.max_iteration_bilateral = 0;
        cfg.solver.tolerance = 1e-3;
        cfg.solver.alpha = 0;
        cfg.solver.use_full_inertia_tensor = false;
        cfg.solver.contact_recovery_speed = 100000;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        cfg.collision.collision_envelope = h * 0.05;
        cfg.collision.bins_per_axis = vec3(2, 2, 2);
        auto fluid = chrono_types::make_shared<ChFluidContainer>();
        sys.Add3DOFContainer(fluid);
        fluid->tau = 0.001 * 4;
        fluid->epsilon = 1e-3;
        fluid->kernel_radius = h;
        fluid->rho = 1000;
        fluid->mass = fluid->rho * (spacing * spacing * spacing * 0.8);
        fluid->collision_envelope = 0;
        fluid->artificial_pressure = scene != 1;
        fluid->artificial_pressure_k = 0.01;
        fluid->artificial_pressure_dq = 0.2 * h;
        fluid->artificial_pressure_n = 4;
        if (scene == 1) {
            fluid->viscosity = 0.01;
            fluid->enable_viscosity = true;
        }
        if (scene < 2) {
            auto anchor = chrono_types::make_shared<ChBody>();
            anchor->SetFixed(true);
            anchor->EnableCollision(true);
            anchor->SetPos({0, 0, -5});
            utils::AddSphereGeometry(anchor.get(), material(0.5f), 0.01);
            sys.AddBody(anchor);
        } else {
            fluid->contact_mu = 0.3;
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            ground->EnableCollision(true);
            utils::AddBoxGeometry(ground.get(), material(0.5f), ChVector3d(0.4, 0.4, 0.04), ChVector3d(0, 0, -0.02));
            sys.AddBody(ground);
            auto ball = chrono_types::make_shared<ChBody>();
            ball->SetMass(0.05);
            ball->SetInertiaXX({2e-5, 2e-5, 2e-5});
            ball->SetPos({0.005, -0.004, 0.13});
            ball->SetPosDt({0, 0, -0.5});
            ball->EnableCollision(true);
            utils::AddSphereGeometry(ball.get(), material(0.2f), 0.03);
            sys.AddBody(ball);
        }
        std::vector<real3> pos;
        std::vector<real3> vel;
        for (int k = 0; k < 3; ++k)
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    const int n = (k * 3 + j) * 3 + i;
                    const double jitter = 0.001 * std::sin(1.7 * n + 0.3);
                    pos.push_back(real3(spacing * (i - 1) + jitter, spacing * (j - 1) - 0.5 * jitter, 0.017 + spacing * k + 0.25 * jitter));
                    vel.push_back(real3(0.05 * std::cos(n), 0.05 * std::sin(2.0 * n), 0));
                }
        fluid->AddBodies(pos, vel);
        row(out, sys, scene, 0);
        for (int k = 1; k <= 40; ++k) {
            sys.DoStepDynamics(0.001);
            row(out, sys, scene, k);
            custom_vector<real> density;
            fluid->GetFluidDensity(density);
            out << scene << ',' << k << ",2";
            for (real d : density)
                out << ',' << d;
            out << '\n';
            fluid->CalculateContactForces();
            out << scene << ',' << k << ",3";
            for (auto& b : sys.GetBodies()) {
                const real3 f = fluid->GetBodyContactForce(b);
                const real3 t = fluid->GetBodyContactTorque(b);
                out << ',' << f.x << ',' << f.y << ',' << f.z << ',' << t.x << ',' << t.y << ',' << t.z;
            }
            custom_vector<real3> force;
            fluid->GetFluidForce(force);
            for (const real3& f : force)
                out << ',' << f.x << ',' << f.y << ',' << f.z;
            out << '\n';
        }
    }
    out.close();
    return out ? 0 : 1;
}
CPP
# A system directory such as /usr/include (distribution Thrust) must not be
# passed with -isystem: it breaks the #include_next of the C++ headers.
system=()
for dir in "$eigen" "$thrust"; do
    case "$dir" in "" | /usr/include | /usr/include/) ;; *) system+=(-isystem "$dir") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" "${system[@]}" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-fluid.csv" >/dev/null
