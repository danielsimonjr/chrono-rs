#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-bin.sh BUILD OUT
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
demo="$root/src/demos/multicore/demo_MCORE_ballsNSC.cpp"
{
cat <<'CPP'
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iomanip>
#include <omp.h>
using namespace chrono;
static_assert(sizeof(real)==8);
CPP
# Keep the original tilt, material assignments, container walls and grid.
sed -n '/^double tilt_angle = /,/^void AddFallingBalls(/p' "$demo"
sed -n '/^void AddFallingBalls(/,/^}/ { /^void AddFallingBalls(/!p; }' "$demo"
cat <<'CPP'
static void write(std::ostream& out, const ChVector3d& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    constexpr double dt=.001;
    const int workers=omp_get_max_threads();
    for (int scene=0; scene<2; ++scene) {
        ChSystemMulticoreNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
        sys.SetNumThreads(workers);
        sys.SetGravitationalAcceleration({0,0,-9.81});
        auto& cfg=*sys.GetSettings();
        cfg.solver.solver_mode=SolverMode::SLIDING;
        cfg.solver.max_iteration_normal=100;
        cfg.solver.max_iteration_sliding=100;
        cfg.solver.max_iteration_spinning=0;
        cfg.solver.tolerance=.001;
        cfg.solver.alpha=0;
        cfg.solver.contact_recovery_speed=10000;
        // APGD has a strict backtracking comparison, including at a
        // stationary point. The original demo selects APGDREF instead.
        sys.ChangeSolverType(SolverType::APGD);
        cfg.collision.narrowphase_algorithm=ChNarrowphase::Algorithm::HYBRID;
        cfg.collision.collision_envelope=.01;
        cfg.collision.bins_per_axis=vec3(10,10,10);
        if (scene) tilt_angle=0;
        auto bin=AddContainer(&sys);
        if (!scene) {
            AddFallingBalls(&sys);
        } else {
            // Prescribed translation and spin-up from friction on two layers.
            auto mat=chrono_types::make_shared<ChContactMaterialNSC>();
            mat->SetFriction(.4f);
            for (int i=0;i<3;++i) {
                auto ball=chrono_types::make_shared<ChBody>();
                double mass=i==1 ? 1.5 : 1.;
                ball->SetMass(mass);
                ball->SetInertiaXX(.4*mass*.15*.15*ChVector3d(1,1,1));
                ball->SetPos({i==2 ? 1.85 : 0.,0.,i==1 ? .45 : .15});
                ball->SetPosDt({i==2 ? .75 : 0.,0.,0.});
                ball->SetAngVelParent({0.,i==0 ? .5 : 0.,0.});
                ball->EnableCollision(true);
                utils::AddSphereGeometry(ball.get(),mat,.15);
                sys.AddBody(ball);
            }
        }
        const auto& bodies=sys.GetBodies();
        ChVector3d belt(.5,.125,.0625);
        for (int step=1;step<=(scene ? 128 : 512);++step) {
            if (scene) {
                bin->SetPos((step-1)*dt*belt);
                bin->SetPosDt(belt);
            }
            sys.DoStepDynamics(dt);
            if (!scene && step<376 && step!=1 && step%64) continue;
            sys.CalculateContactForces();
            auto force=sys.GetBodyContactForce(bin);
            auto torque=sys.GetBodyContactTorque(bin);
            out << scene << ',' << step << ',' << sys.data_manager->cd_data->num_rigid_contacts;
            write(out,{force.x,force.y,force.z});
            write(out,bin->GetRot().Rotate({torque.x,torque.y,torque.z}));
            for (size_t i:{size_t(1),bodies.size()/2,bodies.size()-1}) {
                write(out,bodies[i]->GetPos());
                write(out,bodies[i]->GetPosDt());
                write(out,bodies[i]->GetAngVelParent());
            }
            out << '\n';
        }
    }
    out.close();
    return out ? 0 : 1;
}
CPP
} >"$tmp/reference.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$thrust" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" "$out/cpp.csv"
