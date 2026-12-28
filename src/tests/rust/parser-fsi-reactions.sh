#!/usr/bin/env bash
# Usage: bash src/tests/rust/parser-fsi-reactions.sh BUILD OUT (shared Chrono_core)
# Independent multibody solve for the six TDPF wrapper cases in parser_fsi_yaml.rs.
# SEA-Stack is not required. parser-fsi-loads.txt freezes the sphere's unshifted
# 6x6 added mass (row major), then 20 world force and torque samples per case
# from FloatingSystem::step on the existing sphere.h5 regular-wave scene.
# The inputs contain no joint reactions, velocities or constraint multipliers.
# Rows: case, step, F1, F2, T1, T2 in marker axes and up to six violations.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLoadHydrodynamics.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;

int main() {
    ChMatrixDynamic<> am(6, 6);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            std::cin >> am(i, j);
    std::cout << std::setprecision(17);
    for (int test = 0; test < 6; test++) {
        ChSystemNSC sys;
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetGravitationalAcceleration({0, 0, -9.8});
        auto ball = chrono_types::make_shared<ChBody>();
        auto floor = chrono_types::make_shared<ChBody>();
        floor->SetFixed(true);
        floor->SetPos({0, 0, -5});
        ball->SetPos({0.05, 0, 0.3});
        ball->SetRot(QuatFromAngleX(CH_PI / 6));
        ball->SetPosDt({0.1, 0, -0.2});
        ball->SetAngVelLocal({0, 0, 1});
        ball->SetMass(3.5);
        ball->SetInertiaXX({0.02, 0.03, 0.04});
        sys.AddBody(ball);
        sys.AddBody(floor);
        auto index = ball->AddAccumulator();
        std::shared_ptr<ChLinkLock> joint;
        switch (test % 3) {
            case 0: joint = chrono_types::make_shared<ChLinkLockLock>(); break;
            case 1: joint = chrono_types::make_shared<ChLinkLockRevolute>(); break;
            case 2: joint = chrono_types::make_shared<ChLinkLockPrismatic>(); break;
        }
        joint->Initialize(test < 3 ? ball : floor, test < 3 ? floor : ball, ChFramed({0.1, 0, 0.3}, QUNIT));
        sys.AddLink(joint);
        using Load = ChLoadHydrodynamics;
        std::vector<ChMatrixDynamic<>> blocks{am};
        auto shift = Load::ComputeShiftTransformation(*ball, {0, 0, 0.25}, Load::AddedMassFrame::INERTIAL);
        Load::ShiftBlocks(blocks, {shift});
        sys.Add(chrono_types::make_shared<Load>(ChBodyAddedMassBlocks{{ball, blocks[0]}}));
        for (int step = 1; step <= 20; step++) {
            ChVector3d f, t;
            if (!(std::cin >> f.x() >> f.y() >> f.z() >> t.x() >> t.y() >> t.z()))
                return 1;
            ball->EmptyAccumulator(index);
            ball->AccumulateForce(index, f, ball->GetPos(), false);
            ball->AccumulateTorque(index, t, false);
            sys.DoStepDynamics(0.002);
            auto a = joint->GetReaction1(), b = joint->GetReaction2();
            std::cout << test << ',' << step;
            for (auto v : {a.force, b.force, a.torque, b.torque})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            auto c = joint->GetConstraintViolation();
            for (int i = 0; i < 6; ++i)
                std::cout << ',' << (i < c.size() ? c(i) : 0.);
            std::cout << '\n';
        }
    }
}
CPP
compiler=$(sed -n 's/^CMAKE_CXX_COMPILER:[^=]*=//p' "$build/CMakeCache.txt")
eigen=$(sed -n 's/^EIGEN3_INCLUDE_DIR:[^=]*=//p' "$build/CMakeCache.txt")
"${CXX:-$compiler}" -std=c++20 -DNDEBUG -I"$build" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "${EIGEN3_INCLUDE_DIR:-$eigen}" reference.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o reference
./reference < "$root/rust/tests/parser-fsi-loads.txt" > "$out/parser-fsi-reactions.csv"
awk -F, 'NF != 20 || /nan|inf/ { exit 1 } END { if (NR != 120) exit 1 }' "$out/parser-fsi-reactions.csv"
