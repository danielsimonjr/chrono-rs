#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-inertia.sh BUILD OUT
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
    for (int scene=0;scene<3;++scene) {
        // Free gyro motion, a single glancing impact and a coupled
        // three-ball impact with rolling and twisting resistance.
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(workers);
        sys.SetGravitationalAcceleration({0,0,-10});
        auto& cfg=*sys.GetSettings();
        cfg.solver.solver_mode=scene==2 ? SolverMode::SPINNING : SolverMode::SLIDING;
        cfg.solver.max_iteration_normal=4;
        cfg.solver.max_iteration_sliding=8;
        cfg.solver.max_iteration_spinning=scene==2 ? 12 : 0;
        cfg.solver.tolerance=.001;
        cfg.solver.alpha=0;
        cfg.solver.contact_recovery_speed=10000;
        cfg.solver.use_full_inertia_tensor=true;
        sys.ChangeSolverType(SolverType::APGD);
        cfg.collision.narrowphase_algorithm=ChNarrowphase::Algorithm::PRIMS;
        cfg.collision.collision_envelope=.01;
        cfg.collision.bins_per_axis=vec3(5,5,5);
        auto mat=chrono_types::make_shared<ChContactMaterialNSC>();
        mat->SetFriction(.45f);
        mat->SetRollingFriction(1.f/32);
        mat->SetSpinningFriction(1.f/64);
        auto box=chrono_types::make_shared<ChBody>();
        ChQuaterniond initial(9,1,2,-3);
        initial.Normalize();
        box->SetMass(3);
        box->SetInertiaXX({1.25,1.5,1.875});
        box->SetInertiaXY({.09375,-.125,.0625});
        box->SetPos({.125,-.125,.25});
        box->SetPosDt({.125,-.125,.25});
        box->SetRot(initial);
        box->SetAngVelParent({.75,-.375,.625});
        box->EnableCollision(true);
        utils::AddBoxGeometry(box.get(),mat,{2.5,2,.25});
        sys.AddBody(box);

        int count=scene==2 ? 3 : 1;
        for (int i=0;i<count;++i) {
            auto ball=chrono_types::make_shared<ChBody>();
            double mass=1.+.5*i;
            ball->SetMass(mass);
            ball->SetInertiaXX(.1*mass*ChVector3d(1,1,1));
            const ChVector3d local[]={{-.5,.25,scene ? .625 : 3.},{.5,.25,.625},{.25,-.25,-.625}};
            const ChVector3d speed[]={{.25,.125,-1.},{-.25,0,-.75},{0,.125,1.}};
            ball->SetPos(box->GetPos()+initial.Rotate(local[i]));
            ball->SetPosDt(box->GetPosDt()+initial.Rotate(speed[i]));
            ball->SetAngVelParent({.5,1.,i ? -1. : .75});
            ball->EnableCollision(true);
            utils::AddSphereGeometry(ball.get(),mat,.5);
            sys.AddBody(ball);
        }
        const auto& bodies=sys.GetBodies();
        for (int step=1;step<=48;++step) {
            auto incoming=box->GetRot();
            sys.DoStepDynamics(dt);
            sys.CalculateContactForces();
            auto& collision=*sys.data_manager->cd_data;
            const auto& lambda=sys.data_manager->host_data.gamma;
            int n=collision.num_rigid_contacts;
            out << scene << ',' << step << ',' << n;
            write(out,world(sys.GetBodyContactForce(box)));
            write(out,incoming.Rotate(world(sys.GetBodyContactTorque(box))));
            write(out,box->GetPos());
            const auto& q=box->GetRot();
            out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            write(out,box->GetPosDt());
            write(out,box->GetAngVelParent());
            for (int i=1;i<=count;++i) {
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
                if (scene==2) write(out,sign*world(lambda[r]*u+lambda[r+1]*v+lambda[r+2]*w));
                else write(out,VNULL);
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
