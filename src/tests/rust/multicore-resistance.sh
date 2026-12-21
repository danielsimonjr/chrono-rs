#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-resistance.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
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
#include "chrono_multicore/constraints/ChConstraintUtils.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iomanip>
#include <omp.h>
using namespace chrono;
static_assert(sizeof(real)==8);
static void write(std::ostream& out, const ChVector3d& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
static ChVector3d world(real3 v) {return {v.x,v.y,v.z};}
int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const int workers=omp_get_max_threads();
    constexpr double dt=1./256;
    // Tilt about the translating center, spin about the vertical with
    // two colliding balls, and zero spin coefficient on a static plane.
    for (int scene=0;scene<3;++scene) {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(workers);
        sys.SetGravitationalAcceleration({0,0,-10});
        auto& cfg=*sys.GetSettings();
        cfg.solver.solver_mode=SolverMode::SPINNING;
        cfg.solver.max_iteration_normal=4;
        cfg.solver.max_iteration_sliding=8;
        cfg.solver.max_iteration_spinning=12;
        cfg.solver.tolerance=.001;
        cfg.solver.alpha=0;
        cfg.solver.contact_recovery_speed=10000;
        sys.ChangeSolverType(SolverType::APGD);
        cfg.collision.narrowphase_algorithm=ChNarrowphase::Algorithm::PRIMS;
        cfg.collision.collision_envelope=.01;
        cfg.collision.bins_per_axis=vec3(5,5,5);
        auto mat=chrono_types::make_shared<ChContactMaterialNSC>();
        mat->SetFriction(.45f);
        mat->SetRollingFriction(1.f/32);
        mat->SetSpinningFriction(scene==2 ? 0.f : 1.f/64);
        auto wall=chrono_types::make_shared<ChBody>();
        wall->SetFixed(true);
        wall->EnableCollision(true);
        wall->SetPos({0,0,-.125});
        utils::AddBoxGeometry(wall.get(),mat,{4,4,.25});
        sys.AddBody(wall);
        const int count=scene==1 ? 2 : 1;
        for (int i=0;i<count;++i) {
            auto ball=chrono_types::make_shared<ChBody>();
            double mass=i ? 1.5 : 1.;
            ball->SetMass(mass);
            ball->SetInertiaXX(.1*mass*ChVector3d(1,1,1));
            ball->SetPos({scene==1 ? (i ? .5 : -.5) : -.375,.125,.5});
            if (scene==2) {
                ball->SetAngVelParent({0,0,.75});
            } else {
                ball->SetPosDt({i ? -.125 : .125,-.25,-.125});
                ball->SetAngVelParent({.5,1.,i ? -1. : .75});
            }
            ball->EnableCollision(true);
            utils::AddSphereGeometry(ball.get(),mat,.5);
            sys.AddBody(ball);
        }
        const ChVector3d drift=scene==2 ? VNULL : ChVector3d(.0625,.03125,.125);
        const ChVector3d omega=scene==2 ? VNULL : (scene==1 ? .75*VECT_Z : .75*VECT_Y);
        const auto& bodies=sys.GetBodies();
        for (int step=1;step<=(scene==2 ? 4 : 64);++step) {
            double t=(step-1)*dt;
            auto q=scene==0 ? QuatFromAngleY(.75*t) : QuatFromAngleZ(omega.z()*t);
            wall->SetPos(ChVector3d(0,0,-.125)+t*drift);
            wall->SetRot(q);
            wall->SetPosDt(drift);
            wall->SetAngVelParent(omega);
            sys.DoStepDynamics(dt);
            sys.CalculateContactForces();
            auto& collision=*sys.data_manager->cd_data;
            const auto& lambda=sys.data_manager->host_data.gamma;
            int n=collision.num_rigid_contacts;
            out << scene << ',' << step << ',' << n;
            write(out,world(sys.GetBodyContactForce(wall)));
            write(out,q.Rotate(world(sys.GetBodyContactTorque(wall))));
            for (int i=1;i<=2;++i) {
                if (i>count) {
                    out << ",0,0,0,0,0,0,0,0,0";
                    continue;
                }
                write(out,bodies[i]->GetPos());
                write(out,bodies[i]->GetPosDt());
                write(out,bodies[i]->GetAngVelParent());
            }
            for (int i=0;i<n;++i) {
                auto ids=collision.bids_rigid_rigid[i];
                auto u=collision.norm_rigid_rigid[i];
                real3 v,w;
                Orthogonalize(u,v,w);
                // Normalize pair direction to lower body -> higher body.
                double sign=ids.x<ids.y ? 1. : -1.;
                out << ',' << std::max(ids.x,ids.y)-1 << ',' << int(std::min(ids.x,ids.y))-1
                    << ',' << collision.dpth_rigid_rigid[i];
                write(out,sign*world(u));
                write(out,sign*world(lambda[i]*u+lambda[n+2*i]*v+lambda[n+2*i+1]*w));
                int r=3*(n+i);
                write(out,sign*world(lambda[r]*u+lambda[r+1]*v+lambda[r+2]*w));
            }
            out << '\n';
        }
    }
    out.close();
    return out ? 0 : 1;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$thrust" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" "$out/cpp.csv"
