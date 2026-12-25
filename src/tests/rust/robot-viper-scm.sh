#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-viper-scm.sh BUILD OUT [ITERATIONS] (shared Chrono_core)
# Headerless cpp.csv of the real Viper with its real wheel meshes on the real SCMTerrain, as demo_ROBOT_Viper_SCM sets
# them up: ChSystemSMC with Bullet collision and gravity -9.81 m/s^2 along Z, the rover at (0, 0, 0.5) turned by
# 0.004 rad about X, then 0.003 rad about Y, ViperSpeedDriver(0, 2), steering 0.25 rad from step 10, an SCM patch of
# 3 m x 3 m with a spacing of 0.02 m at (0.01, 0, 0.244) m turned by 0.25 rad about Z, the soil of the demo, one active
# domain of 0.6 m x 0.4 m x 0.6 m on each wheel and bulldozing with 55 degrees, factor 1, 5 iterations and
# 6 propagations. ChSolverBB with ITERATIONS iterations (default 20000) and tolerance zero. Each step calls
# Viper::Update and DoStepDynamics(1e-3); 40 steps in variants 0 and 1.
#   variant 0: the rays of the Bullet collision system.
#   variant 1: EnableRaycastGpuReference(true), whose rays are in double precision.
#   variant 2: as 1 on a soft soil whose pressure depends on the patch shape (Kphi 2e5, Kc 3e5, elastic 3e6, damping 1e3)
#     with an erosion angle of 10 degrees, 3 iterations and no propagation, the wheels at 12 rad/s and 60 steps.
#   kind 0, one row per step: 0, variant, step, chassis reference frame (position xyz, rotation wxyz, linear and
#     angular velocity xyz in the world), then for V_LF, V_RF, V_LB, V_RB the wheel angular velocity xyz and
#     GetContactForceBody force xyz and torque xyz.
#   kind 1, one row per step: 1, variant, step, GetNumRayCasts, GetNumRayHits, GetNumContactPatches, GetNumErosionNodes.
#   kind 2, after the last step, every seventh recorded node by row, then column: 2, variant, column, row, level, sinkage,
#     plastic sinkage, yield pressure, shear displacement.
# As in terrain-scm.sh the node records use double storage, and the erosion sweep visits the nodes by row, then column,
# in place of the bucket order of an unordered set.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
iterations=${3:-20000}
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
data=$(cygpath -m "$root/data" 2>/dev/null || echo "$root/data")
mkdir -p "$out/chrono_vehicle/terrain"
sed -e 's/@CHRONO_SCM_USE_DOUBLE@/#define CHRONO_SCM_USE_DOUBLE/' -e 's/^@\(CHRONO_[A-Z_]*\)@$/#undef \1/' \
    "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
sweep='            for (const auto& ij : erosion_domain) {'
[ "$(grep -cxF -- "$sweep" "$root/src/chrono_vehicle/terrain/SCMTerrain.cpp")" = 1 ] || {
    echo "robot-viper-scm.sh: the erosion sweep of SCMTerrain.cpp changed" >&2
    exit 1
}
awk -v sweep="$sweep" '$0 == sweep { print "            for (const auto& ij : ErosionSweep(erosion_domain)) {"; next } { print }' \
    "$root/src/chrono_vehicle/terrain/SCMTerrain.cpp" > "$out/chrono_vehicle/terrain/SCMTerrain.cpp"
cat > "$out/viper_scm.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_models/robot/viper/Viper.h"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"

template <class Set>
std::vector<chrono::ChVector2i> ErosionSweep(const Set& nodes) {
    std::vector<chrono::ChVector2i> order(nodes.begin(), nodes.end());
    std::sort(order.begin(), order.end(),
              [](const chrono::ChVector2i& a, const chrono::ChVector2i& b) { return a.y() != b.y() ? a.y() < b.y() : a.x() < b.x(); });
    return order;
}

#include "chrono_vehicle/terrain/SCMTerrain.cpp"
#include "chrono_vehicle/terrain/SCMTerrainGpu.cpp"
#include "chrono_vehicle/terrain/SCMTerrainRaycastGpu.cpp"

using namespace chrono;
using namespace chrono::viper;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

void Run(int variant, int iterations) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(iterations);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    Viper viper(&sys, ViperWheelType::RealWheel);
    auto driver = chrono_types::make_shared<ViperSpeedDriver>(0, variant < 2 ? 2 : 12);
    viper.SetDriver(driver);
    viper.Initialize(ChFrame<>(ChVector3d(0, 0, 0.5), QuatFromAngleX(0.004) * QuatFromAngleY(0.003)));

    const double delta = 0.02;
    const ChCoordsysd frame(ChVector3d(0.01, 0, 0.244), QuatFromAngleZ(0.25));
    vehicle::SCMTerrain terrain(&sys);
    terrain.SetReferenceFrame(frame);
    terrain.EnableRaycastGpuReference(variant >= 1);
    std::vector<std::shared_ptr<ChBodyAuxRef>> wheels;
    for (int w = 0; w < 4; ++w) {
        wheels.push_back(viper.GetWheel(static_cast<ViperWheelID>(w))->GetBody());
        terrain.AddActiveDomain(wheels[w], VNULL, ChVector3d(0.6, 0.4, 0.6));
    }
    terrain.Initialize(3, 3, delta);
    if (variant < 2)
        terrain.SetSoilParameters(2e6, 0, 1.1, 0, 30, 0.01, 2e8, 3e4);
    else
        terrain.SetSoilParameters(2e5, 3e5, 1.1, 0, 30, 0.01, 3e6, 1e3);
    terrain.EnableBulldozing(true);
    if (variant < 2)
        terrain.SetBulldozingParameters(55, 1, 5, 6);
    else
        terrain.SetBulldozingParameters(10, 1, 3, 0);

    for (int step = 0; step < (variant < 2 ? 40 : 60); ++step) {
        if (step >= 10)
            driver->SetSteering(0.25);
        viper.Update();
        sys.DoStepDynamics(1e-3);
        const auto& f = viper.GetChassis()->GetBody()->GetFrameRefToAbs();
        std::cout << "0," << variant << ',' << step;
        Put(f.GetPos());
        Put(f.GetRot());
        Put(f.GetPosDt());
        Put(f.GetAngVelParent());
        for (int w = 0; w < 4; ++w) {
            ChVector3d force, torque;
            terrain.GetContactForceBody(wheels[w], force, torque);
            Put(viper.GetWheelAngVel(static_cast<ViperWheelID>(w)));
            Put(force);
            Put(torque);
        }
        std::cout << "\n1," << variant << ',' << step << ',' << terrain.GetNumRayCasts() << ',' << terrain.GetNumRayHits() << ','
                  << terrain.GetNumContactPatches() << ',' << terrain.GetNumErosionNodes() << '\n';
    }
    auto nodes = terrain.GetModifiedNodes(true);
    std::sort(nodes.begin(), nodes.end(), [](const vehicle::SCMTerrain::NodeLevel& a, const vehicle::SCMTerrain::NodeLevel& b) {
        return a.first.y() != b.first.y() ? a.first.y() < b.first.y() : a.first.x() < b.first.x();
    });
    for (size_t i = 0; i < nodes.size(); i += 7) {
        auto& ij = nodes[i].first;
        auto info = terrain.GetNodeInfo(frame.TransformPointLocalToParent(ChVector3d(ij.x() * delta, ij.y() * delta, 0)));
        std::cout << "2," << variant << ',' << ij.x() << ',' << ij.y() << ',' << nodes[i].second << ',' << info.sinkage << ',' << info.sinkage_plastic
                  << ',' << info.sigma_yield << ',' << info.kshear << '\n';
    }
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    std::cout << std::setprecision(17);
    for (int variant = 0; variant < 3; ++variant)
        Run(variant, std::atoi(argv[2]));
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -ffunction-sections -fdata-sections \
    -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/viper_scm.cpp" "$root/src/chrono_models/robot/viper/Viper.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/viper_scm"
"$out/viper_scm" "$data" "$iterations" > "$out/cpp.csv"
