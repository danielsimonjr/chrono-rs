#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-fea.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-fea.csv from FEATerrain.cpp. Each row starts with the scene
# and a kind:
#   0: the seven soil parameters (density, Young's modulus, Poisson's ratio,
#      yield stress, hardening slope, friction and dilatancy angles);
#   1: corner node, index, x, y, z, fixed flag;
#   2: element, index, its nine node indices, then dx, dy, dz;
#   3: query, location xyz, GetHeight, GetPoint xyz, GetNormal xyz, friction;
#   4: step, node, x, y, z (corner nodes) after the step;
#   5: step, node, the nine curvature coordinates (central nodes) after the step.
# Scene 0 keeps the default soil, with 4 x 2 x 1 elements: N_x != N_y, so the
# second loop of side nodes fixes the nodes of its compiled indices
# (FEATerrain.cpp:147 and :151). It falls under gravity for 5 steps.
# Scene 1 sets the soil with SetSoilParametersFEA, uses 2 x 2 x 2 elements and a
# friction functor, and pushes the top centre node down with 3 kN for 10 steps.
# With the Drucker-Prager plasticity that Initialize sets, the linear solve of
# every step of scenes 0 and 1 has a NaN residual and the nodes stay put.
# Scene 2 is scene 1 with SetPlasticity(false) on every element after
# Initialize: elastic Hencky bricks that move.
# Scene 3 keeps the default soil with 4 x 2 x 2 elements and elastic bricks:
# N_x != N_y below the top layer, so the compiled y-side indices fix interior
# node 22 and leave side nodes 20 and 24 free; it falls under gravity for 5
# steps.
# Steps are ChTimestepperEulerImplicitLinearized of 2 ms with ChSolverSparseQR.
set -euo pipefail
if (( $# != 2 )); then
    echo "usage: $0 BUILD OUT" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
cat > "$out/terrain-fea.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <memory>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"
#include "chrono/fea/ChElementHexaANCF_3813_9.h"
#include "chrono/fea/ChNodeFEAcurv.h"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
// The soil parameters have no getters: read them through the class layout.
#define private public
#include "chrono_vehicle/terrain/FEATerrain.h"
#undef private
#include "chrono_vehicle/terrain/FEATerrain.cpp"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vehicle;

std::ofstream out;

struct Friction : public ChTerrain::FrictionFunctor {
    float operator()(const ChVector3d& loc) override { return float(0.5 + 0.1 * loc.x() - 0.2 * loc.y()); }
};

void Run(int scene) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetTimestepper(chrono_types::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
    FEATerrain terrain(&sys);
    ChVector3d start(-0.4, -0.2, -0.2), dims(0.8, 0.4, 0.2);
    ChVector3i divs(4, 2, 1);
    if (scene == 3) {
        start = ChVector3d(-0.4, -0.2, -0.4);
        dims = ChVector3d(0.8, 0.4, 0.4);
        divs = ChVector3i(4, 2, 2);
    } else if (scene >= 1) {
        terrain.SetSoilParametersFEA(1800, 2e6, 0.25, 2000, 1000, 20, 5);
        terrain.RegisterFrictionFunctor(chrono_types::make_shared<Friction>());
        start = ChVector3d(0, 0, 0);
        dims = ChVector3d(0.4, 0.4, 0.4);
        divs = ChVector3i(2, 2, 2);
    }
    out << scene << ",0," << terrain.m_rho << ',' << terrain.m_E << ',' << terrain.m_nu << ',' << terrain.m_yield_stress
        << ',' << terrain.m_hardening_slope << ',' << terrain.m_friction_angle << ',' << terrain.m_dilatancy_angle << '\n';
    terrain.Initialize(start, dims, divs);
    auto mesh = terrain.GetMesh();
    if (scene >= 2)
        for (unsigned int e = 0; e < mesh->GetNumElements(); e++)
            std::dynamic_pointer_cast<ChElementHexaANCF_3813_9>(mesh->GetElement(e))->SetPlasticity(false);
    int corners = (divs.x() + 1) * (divs.y() + 1) * (divs.z() + 1);
    for (int i = 0; i < corners; i++) {
        auto n = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i));
        out << scene << ",1," << i << ',' << n->GetPos().x() << ',' << n->GetPos().y() << ',' << n->GetPos().z() << ','
            << n->IsFixed() << '\n';
    }
    for (unsigned int e = 0; e < mesh->GetNumElements(); e++) {
        auto el = std::dynamic_pointer_cast<ChElementHexaANCF_3813_9>(mesh->GetElement(e));
        out << scene << ",2," << e;
        for (unsigned int k = 0; k < 9; k++) {
            auto node = el->GetNode(k);
            unsigned int index = 0;
            while (mesh->GetNode(index) != node)
                index++;
            out << ',' << index;
        }
        auto d = el->GetDimensions();
        out << ',' << d.x() << ',' << d.y() << ',' << d.z() << '\n';
    }
    for (auto loc : {ChVector3d(0.1, -0.05, 0.3), ChVector3d(-2, 3, -1), ChVector3d(0.25, 0.15, 0)}) {
        auto p = terrain.GetPoint(loc);
        auto n = terrain.GetNormal(loc);
        out << scene << ",3," << loc.x() << ',' << loc.y() << ',' << loc.z() << ',' << terrain.GetHeight(loc) << ','
            << p.x() << ',' << p.y() << ',' << p.z() << ',' << n.x() << ',' << n.y() << ',' << n.z() << ','
            << double(terrain.GetCoefficientFriction(loc)) << '\n';
    }
    int steps = 5;
    if (scene == 1 || scene == 2) {
        int top = 2 * 9 + 4;  // centre of the top layer
        std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(top))->SetForce(ChVector3d(0, 0, -3000));
        steps = 10;
    }
    for (int s = 1; s <= steps; s++) {
        if (!sys.DoStepDynamics(0.002))
            throw std::runtime_error("step failed");
        for (unsigned int i = 0; i < mesh->GetNumNodes(); i++) {
            if (auto n = std::dynamic_pointer_cast<ChNodeFEAcurv>(mesh->GetNode(i))) {
                out << scene << ",5," << s << ',' << i;
                for (auto v : {n->GetCurvatureXX(), n->GetCurvatureYY(), n->GetCurvatureZZ()})
                    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
                out << '\n';
            } else {
                auto c = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i));
                out << scene << ",4," << s << ',' << i << ',' << c->GetPos().x() << ',' << c->GetPos().y() << ','
                    << c->GetPos().z() << '\n';
            }
        }
    }
}

int main() {
    out.open("terrain-fea.csv");
    out << std::setprecision(17);
    Run(0);
    Run(1);
    Run(2);
    Run(3);
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
"${CXX:-$compiler}" "${flags[@]}" "$out/terrain-fea.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/terrain-fea"
(cd "$out" && timeout 300 "$out/terrain-fea")
