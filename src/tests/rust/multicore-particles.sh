#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-particles.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# Compiled ChSystemMulticoreNSC::DoStepDynamics (40 steps unless noted) of four scenes with a
# ChParticleContainer of 27 particles (a jittered 3 x 3 x 3 lattice, kernel
# radius 0.1, so neighbours overlap at the start):
#   0  particles alone, frictionless contacts, one particle faster than
#      max_velocity (NORMAL layout, APGD, normal stage only)
#      (C++ needs one rigid shape: with none, ChNarrowphase.cpp:71 clears
#      c_counts_rigid_particle and ProjectRigidParticleBoundary reads it for
#      every particle, ChConstraintUtils.cpp:126, which crashes; scenes 0
#      and 1 hold a fixed sphere of radius 0.01 at z = -5, far from all)
#   1  particles alone with particle friction 0.3, cohesion 0.01, compliance
#      1e-6 and container alpha 0.1
#   2  particles on a fixed floor box with a falling sphere: rigid-particle
#      friction 0.4 against floor 0.5 and sphere 0.2 (composed in float),
#      particle friction 0.2 (SLIDING layout, APGD, sliding stage only)
#   3  scene 2 with a normal stage of 10 iterations before the sliding
#      stage, 3 steps: the normal stage runs below solver_mode, where
#      ChSchurProduct leaves the 3-DOF rows out and SetR keeps 3 nfc +
#      particles of them (ChIterativeSolverMulticoreNSC.cpp:327-330). The
#      third step has 90 such rows for 54 kept; the run aborts with heap
#      corruption in the fourth step if it goes on.
# Scenes 0 to 2 solve with local_solver_mode == solver_mode, where SetR
# keeps the whole right-hand side.
# Rows (no header), per scene and step (step 0 holds the initial state):
#   scene,step,0,rigid contacts,rigid-particle contacts,particle pairs,
#   iterations,residual, then 13 values per rigid body (position, rotation
#   wxyz, linear velocity, angular velocity in the body frame), then 6 per
#   particle in insertion order (position, velocity), after the step;
#   scene,step,1,gamma (all constraint impulses of the step in system
#   order: contacts, 3-DOF rows), for steps 1 and on;
#   scene,step,2,GetBodyContactForce and GetBodyContactTorque of every body
#   after CalculateContactForces (6 values per body), then GetPressureForce
#   of every sorted particle (3 values each), for steps 1 and on.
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
    const uint npp = step ? (dm->cd_data->num_particle_contacts - dm->num_particles) / 2 : 0;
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
    for (int scene = 0; scene < 4; ++scene) {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto& cfg = *sys.GetSettings();
        cfg.collision.collision_envelope = 0.005;
        cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
        cfg.solver.tolerance = 1e-4;
        cfg.solver.max_iteration_bilateral = 0;
        cfg.solver.max_iteration_spinning = 0;
        if (scene < 2) {
            cfg.solver.solver_mode = SolverMode::NORMAL;
            cfg.solver.max_iteration_normal = 40;
            cfg.solver.max_iteration_sliding = 0;
        } else {
            cfg.solver.solver_mode = SolverMode::SLIDING;
            cfg.solver.max_iteration_normal = scene == 3 ? 10 : 0;
            cfg.solver.max_iteration_sliding = 40;
        }
        auto particles = chrono_types::make_shared<ChParticleContainer>();
        sys.Add3DOFContainer(particles);
        particles->kernel_radius = 0.1;
        particles->collision_envelope = 0.001;
        particles->mass = 0.05;
        particles->contact_recovery_speed = 0.5;
        particles->max_velocity = 20;
        if (scene < 2) {
            auto anchor = chrono_types::make_shared<ChBody>();
            anchor->SetFixed(true);
            anchor->EnableCollision(true);
            anchor->SetPos({0, 0, -5});
            utils::AddSphereGeometry(anchor.get(), material(0.5f), 0.01);
            sys.AddBody(anchor);
        }
        if (scene == 0) {
            particles->max_velocity = 2.5;
        } else if (scene == 1) {
            particles->mu = 0.3;
            particles->cohesion = 0.01;
            particles->compliance = 1e-6;
            particles->alpha = 0.1;
        } else {
            particles->mu = 0.2;
            particles->contact_mu = 0.4;
            auto ground = chrono_types::make_shared<ChBody>();
            ground->SetFixed(true);
            ground->EnableCollision(true);
            utils::AddBoxGeometry(ground.get(), material(0.5f), ChVector3d(2, 2, 0.2), ChVector3d(0, 0, -0.1));
            sys.AddBody(ground);
            auto ball = chrono_types::make_shared<ChBody>();
            ball->SetMass(0.4);
            ball->SetInertiaXX({0.0036, 0.0036, 0.0036});
            ball->SetPos({0.03, -0.02, 0.48});
            ball->SetPosDt({0, 0, -1});
            ball->EnableCollision(true);
            utils::AddSphereGeometry(ball.get(), material(0.2f), 0.15);
            sys.AddBody(ball);
        }
        std::vector<real3> pos;
        std::vector<real3> vel;
        for (int k = 0; k < 3; ++k)
            for (int j = 0; j < 3; ++j)
                for (int i = 0; i < 3; ++i) {
                    const int n = (k * 3 + j) * 3 + i;
                    const double jitter = 0.003 * std::sin(1.7 * n + 0.3);
                    pos.push_back(real3(0.097 * (i - 1) + jitter, 0.097 * (j - 1) - 0.5 * jitter, 0.0505 + 0.097 * k + 0.25 * jitter));
                    vel.push_back(real3(0.2 * std::cos(n), 0.1 * std::sin(2.0 * n), 0));
                }
        vel[13] = real3(3, 0, 0);
        particles->AddBodies(pos, vel);
        row(out, sys, scene, 0);
        for (int k = 1; k <= (scene == 3 ? 3 : 40); ++k) {
            sys.DoStepDynamics(0.005);
            row(out, sys, scene, k);
            particles->CalculateContactForces();
            out << scene << ',' << k << ",2";
            for (auto& b : sys.GetBodies()) {
                const real3 f = particles->GetBodyContactForce(b);
                const real3 t = particles->GetBodyContactTorque(b);
                out << ',' << f.x << ',' << f.y << ',' << f.z << ',' << t.x << ',' << t.y << ',' << t.z;
            }
            custom_vector<real3> force;
            particles->GetPressureForce(force);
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-particles.csv" >/dev/null
