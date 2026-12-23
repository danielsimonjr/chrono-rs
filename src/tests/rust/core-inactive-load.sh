#!/usr/bin/env bash
# Usage: bash core-inactive-load.sh BUILD OUT
# A load reads the stored velocity of an inactive body (ChLoadable::LoadableGetStateBlockVelLevel), while the solver
# keeps that body at rest. Body 0 is fixed at the origin and stores a velocity and an angular velocity in world axes;
# body 1 (mass 1 kg, unit inertia) is free at (1, 0, 0) m and at rest. A ChLoadBodyBodyBushingGeneric joins them at
# the world frame (1, 0, 0): stiffness 10 N/m and damping 4 N s/m on the three translations, nothing on the
# rotations. No gravity, ChSolverSparseQR, 300 steps of 1e-3 s.
# Scenes: 0 stored velocity (0.5, 0, 0) m/s and angular velocity (0, 0, 1) rad/s; 1 velocity (0.5, 0, 0) only;
# 2 angular velocity (0, 0, 1) only; 3 nothing stored (body 1 starts at (0, 0.2, 0) m/s instead).
# Headerless out/cpp.csv: scene, step, then for body 1 the position, velocity and angular velocity in world axes and
# the rotation (e0, e1, e2, e3), 17 significant digits. Step 0 is the initial state.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-inactive-load.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, 0, 0});
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    auto a = chrono_types::make_shared<ChBody>();
    a->SetFixed(true);
    sys.AddBody(a);
    auto b = chrono_types::make_shared<ChBody>();
    b->SetMass(1);
    b->SetInertiaXX({1, 1, 1});
    b->SetPos({1, 0, 0});
    sys.AddBody(b);
    if (scene == 0 || scene == 1)
        a->SetPosDt({0.5, 0, 0});
    if (scene == 0 || scene == 2)
        a->SetAngVelParent({0, 0, 1});
    if (scene == 3)
        b->SetPosDt({0, 0.2, 0});
    ChMatrix66d K, R;
    K.setZero();
    R.setZero();
    for (int i = 0; i < 3; i++) {
        K(i, i) = 10;
        R(i, i) = 4;
    }
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    loads->Add(chrono_types::make_shared<ChLoadBodyBodyBushingGeneric>(a, b, ChFrame<>({1, 0, 0}, QUNIT), K, R));
    auto print = [&](int step) {
        std::cout << scene << ',' << step;
        for (const auto& v : {b->GetPos(), b->GetPosDt(), b->GetAngVelParent()})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        const auto& q = b->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << '\n';
    };
    print(0);
    for (int step = 1; step <= 300; step++) {
        sys.DoStepDynamics(1e-3);
        print(step);
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; scene++)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
