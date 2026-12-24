#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-assembly.sh BUILD OUT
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
    for (int scene=0;scene<4;++scene) {
        // In-plane rotation, tilted contact, a three-box squeeze with
        // a falling sphere, and two skew edges approaching one another.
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
        const int boxes=scene==2 ? 3 : 2;
        const int count=scene==2 ? 4 : 2;
        for (int i=0; i<boxes; ++i) {
            auto box=chrono_types::make_shared<ChBody>();
            box->SetMass(3.-.5*i);
            box->SetInertiaXX({1.25+.125*i,1.5,1.875});
            box->SetInertiaXY({.09375,-.125,.0625});
            ChQuaterniond q(1,0,0,0);
            ChVector3d p(0,0,0),v(0,0,0),w(0,0,0),half(1.25,1,.125);
            if (i==0) {
                if (scene==0) half={.5,.5,.125};
                if (scene==2) w={.125,-.25,.5};
                if (scene==3) {
                    half={.875,.125,.125};
                    q={16,3,0,0};
                    w={-.125,0,-.25};
                }
            } else if (i==1) {
                p={.125,-.125,.4375};
                half={.5,.375,.25};
                v={-.25,.125,-1.25};
                if (scene==0) {
                    p={0,0,.265625};
                    half={.5,.5,.125};
                    q={8,0,0,1};
                } else if (scene==1) {
                    q={32,0,1,0};
                    w={0,.5,0};
                } else if (scene==2) {
                    q={64,1,-1,1};
                    p.z()=.40625;
                    w={.25,-.5,.625};
                } else {
                    p={.125,-.0625,.375};
                    half={.125,.875,.125};
                    q={16,0,-3,1};
                    w={.25,-.125,.5};
                }
            } else {
                half={.375,.5,.25};
                p={-.25,.25,-.40625};
                v={.125,0,1.25};
                q={32,0,-1,1};
                w={.375,.25,0};
            }
            q.Normalize();
            box->SetRot(q);
            box->SetPos(p);
            box->SetPosDt(v);
            box->SetAngVelParent(w);
            box->EnableCollision(true);
            utils::AddBoxGeometry(box.get(),mat,2.*half);
            sys.AddBody(box);
        }
        if (count>boxes) {
            auto ball=chrono_types::make_shared<ChBody>();
            ball->SetMass(1);
            ball->SetInertiaXX(.025*ChVector3d(1,1,1));
            ball->SetPos({.125,-.125,.9375});
            ball->SetPosDt({0,.125,-1.875});
            ball->SetAngVelParent({.5,1.,.75});
            ball->EnableCollision(true);
            utils::AddSphereGeometry(ball.get(),mat,.25);
            sys.AddBody(ball);
        }
        const auto& bodies=sys.GetBodies();
        for (int step=1;step<=48;++step) {
            ChQuaterniond incoming[4];
            for (int i=0;i<count;++i) incoming[i]=bodies[i]->GetRot();
            sys.DoStepDynamics(dt);
            sys.CalculateContactForces();
            auto& collision=*sys.data_manager->cd_data;
            const auto& lambda=sys.data_manager->host_data.gamma;
            int n=collision.num_rigid_contacts;
            out << scene << ',' << step << ',' << n;
            for (int i=0;i<count;++i) {
                write(out,world(sys.GetBodyContactForce(bodies[i])));
                write(out,incoming[i].Rotate(world(sys.GetBodyContactTorque(bodies[i]))));
                write(out,bodies[i]->GetPos());
                if (i<boxes) {
                    const auto& q=bodies[i]->GetRot();
                    out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                }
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
                out << ',' << std::min(ids.x,ids.y) << ',' << std::max(ids.x,ids.y)
                    << ',' << collision.dpth_rigid_rigid[i];
                auto a=collision.cpta_rigid_rigid[i];
                auto b=collision.cptb_rigid_rigid[i];
                write(out,world(sign>0 ? a : b));
                write(out,world(sign>0 ? b : a));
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
