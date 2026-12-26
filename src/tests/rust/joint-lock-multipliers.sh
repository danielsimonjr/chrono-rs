#!/usr/bin/env bash
# Usage: bash joint-lock-multipliers.sh BUILD OUT
# Multipliers and reactions of ChLinkLockRevolute after each step. Linearized implicit Euler, 1 ms, PSOR solver with
# 2000 sweeps and tolerance zero. Scene 0: body 1 on a hinge to a fixed truss, tilted against both bodies. Scene 1: a
# double pendulum, whose second hinge joins two free bodies. Scene 2: scene 1 with body 2 moved by 0.5 mm after the
# hinge is set up, so the residual of the second hinge is not zero. 60 steps each.
# Columns: scene, step, hinge, the five multipliers of IntStateGatherReactions (X, Y, Z, E1, E2), then in world axes
# force[3] and torque[3] on body 1 about the origin of frame 1 and force[3] and torque[3] on body 2 about the origin of
# frame 2.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-lock-multipliers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

struct Hinge : ChLinkLockRevolute {
    using ChLinkLockRevolute::IntStateGatherReactions;
};

void run(int scene) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0.5, 0.3, -9.81));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto truss = chrono_types::make_shared<ChBody>();
    truss->SetFixed(true);
    sys.AddBody(truss);
    const ChFramed frame(ChVector3d(0.1, 0, 0.2), QuatFromAngleAxis(0.7, ChVector3d(0.6, 0.8, 0)));
    const ChFramed second(ChVector3d(0.7, 0.1, 0.2), QuatFromAngleAxis(-1.1, ChVector3d(0.8, 0, 0.6)));
    auto b1 = chrono_types::make_shared<ChBody>();
    b1->SetMass(1.5);
    b1->SetInertiaXX({0.02, 0.03, 0.04});
    b1->SetPos({0.4, 0.1, 0.1});
    b1->SetRot(QuatFromAngleY(0.5));
    sys.AddBody(b1);
    std::vector<std::shared_ptr<Hinge>> hinges;
    hinges.push_back(chrono_types::make_shared<Hinge>());
    hinges[0]->Initialize(b1, truss, frame);
    sys.AddLink(hinges[0]);
    if (scene > 0) {
        auto b2 = chrono_types::make_shared<ChBody>();
        b2->SetMass(3);
        b2->SetInertiaXX({0.2, 0.25, 0.3});
        b2->SetPos({0.9, 0.2, 0});
        b2->SetRot(QuatFromAngleX(0.3));
        sys.AddBody(b2);
        hinges.push_back(chrono_types::make_shared<Hinge>());
        hinges[1]->Initialize(b2, b1, second);
        sys.AddLink(hinges[1]);
        if (scene == 2)
            b2->SetPos({0.9003, 0.1996, 0});
    }
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int step = 1; step <= 60; ++step) {
        if (!sys.DoStepDynamics(1e-3))
            throw std::runtime_error("integration failed");
        for (size_t i = 0; i < hinges.size(); i++) {
            auto& joint = hinges[i];
            std::cout << scene << ',' << step << ',' << i;
            ChVectorDynamic<> L(joint->GetNumConstraints());
            joint->IntStateGatherReactions(0, L);
            for (double l : L)
                std::cout << ',' << l;
            const auto f1 = joint->GetFrame1Abs();
            const auto f2 = joint->GetFrame2Abs();
            const auto r1 = joint->GetReaction1();
            const auto r2 = joint->GetReaction2();
            vec(f1.TransformDirectionLocalToParent(r1.force));
            vec(f1.TransformDirectionLocalToParent(r1.torque));
            vec(f2.TransformDirectionLocalToParent(r2.force));
            vec(f2.TransformDirectionLocalToParent(r2.torque));
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 3; i++)
        run(i);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
