#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-container.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# The fields of Ch3DOFContainer that no step reads, and the state setters on
# a container inside a running system. Kind 0 is a ChParticleContainer and
# kind 1 a ChFluidContainer of eight particles on a fixed floor box, beside
# a resting sphere (rigid contacts) and a pendulum body on a
# ChLinkLockSpherical (three bilateral rows). SLIDING, APGD, 30 sliding
# iterations, 40 MINRES stabilization iterations, 20 steps of 0.002 s.
# Before step 6 SetPos and SetPosDt move particle 5 and before step 12
# particle 0.
# Rows (no header):
#   kind,0,nu,youngs_modulus,hardening_coefficient,lame_lambda,lame_mu,
#   theta_s,theta_c,alpha_flip after the constructor (yield_stress has no
#   initializer and is left out);
#   kind,1,step,start_row,unilateral rows,bilateral rows,rigid-particle
#   contacts,particle pairs (0 for a fluid),iterations,residual, then 13
#   values per rigid body (position, rotation wxyz, linear velocity, angular
#   velocity in the body frame) and 6 per particle in insertion order
#   (position, velocity) after the step; step 0 holds the initial state
#   with zero counts (start_row has no initializer either).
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
#include "chrono/physics/ChLinkLock.h"
#include "chrono/utils/ChUtilsCreators.h"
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

static void row(std::ofstream& out, ChSystemMulticoreNSC& sys, const Ch3DOFContainer& c, int kind, int step) {
    auto* dm = sys.data_manager;
    out << kind << ",1," << step;
    if (step) {
        const uint pairs = kind ? 0 : (dm->cd_data->num_particle_contacts - dm->num_particles) / 2;
        out << ',' << c.start_row << ',' << dm->num_unilaterals << ',' << dm->num_bilaterals << ',' << dm->cd_data->num_rigid_particle_contacts
            << ',' << pairs << ',' << dm->measures.solver.maxd_hist.size() << ',' << dm->measures.solver.residual;
    } else {
        out << ",0,0,0,0,0,0,0";
    }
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
}

template <class C>
static void run(std::ofstream& out, int kind) {
    ChSystemMulticoreNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    auto& cfg = *sys.GetSettings();
    cfg.collision.collision_envelope = 0.005;
    cfg.collision.narrowphase_algorithm = ChNarrowphase::Algorithm::HYBRID;
    cfg.solver.tolerance = 1e-4;
    cfg.solver.solver_mode = SolverMode::SLIDING;
    cfg.solver.max_iteration_normal = 0;
    cfg.solver.max_iteration_sliding = 30;
    cfg.solver.max_iteration_spinning = 0;
    cfg.solver.max_iteration_bilateral = 40;
    auto c = chrono_types::make_shared<C>();
    out << kind << ",0," << c->nu << ',' << c->youngs_modulus << ',' << c->hardening_coefficient << ',' << c->lame_lambda << ',' << c->lame_mu << ','
        << c->theta_s << ',' << c->theta_c << ',' << c->alpha_flip << '\n';
    sys.Add3DOFContainer(c);
    c->kernel_radius = 0.1;
    c->collision_envelope = 0.001;
    c->mass = kind ? 0.8 : 0.05;
    c->contact_recovery_speed = 0.5;
    c->contact_mu = 0.4;

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->EnableCollision(true);
    utils::AddBoxGeometry(ground.get(), material(0.5f), ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
    sys.AddBody(ground);
    auto ball = chrono_types::make_shared<ChBody>();
    ball->SetMass(0.4);
    ball->SetInertiaXX({0.0036, 0.0036, 0.0036});
    ball->SetPos({1, 0, 0.15});
    ball->SetPosDt({0.2, 0, 0});
    ball->EnableCollision(true);
    utils::AddSphereGeometry(ball.get(), material(0.2f), 0.15);
    sys.AddBody(ball);
    auto bob = chrono_types::make_shared<ChBody>();
    bob->SetMass(0.7);
    bob->SetInertiaXX({0.01, 0.02, 0.03});
    bob->SetPos({-1, 0, 1});
    bob->EnableCollision(false);
    sys.AddBody(bob);
    auto joint = chrono_types::make_shared<ChLinkLockSpherical>();
    joint->Initialize(bob, ground, ChFrame<>(ChVector3d(-1.5, 0, 1)));
    sys.AddLink(joint);

    std::vector<real3> pos;
    std::vector<real3> vel;
    for (int k = 0; k < 2; ++k)
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 2; ++i) {
                pos.push_back(real3(0.09375 * i, 0.09375 * j, 0.0625 + 0.09375 * k));
                vel.push_back(real3(0.125 * i, 0, 0.0625 * j));
            }
    c->AddBodies(pos, vel);
    row(out, sys, *c, kind, 0);
    for (int step = 1; step <= 20; ++step) {
        if (step == 6) {
            c->SetPos(5, real3(0.25, 0.125, 0.3125));
            c->SetPosDt(5, real3(0, -0.5, -1));
        }
        if (step == 12) {
            c->SetPos(0, real3(-0.125, 0.0625, 0.046875));
            c->SetPosDt(0, real3(1, 0.25, 0));
        }
        sys.DoStepDynamics(0.002);
        row(out, sys, *c, kind, step);
    }
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    run<ChParticleContainer>(out, 0);
    run<ChFluidContainer>(out, 1);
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-container.csv" >/dev/null
