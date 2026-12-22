#!/usr/bin/env bash
# Usage: bash joint-screw.sh BUILD OUT
# ChLinkLockScrew between a fixed base (body 2) and a free body (body 1) whose
# center lies on the screw axis. Gravity drives the body along the thread.
# Scene 0 starts at rest with a right-handed 0.4 m lead on world Z. Scene 1
# has a left-handed lead and spins backwards. Scene 2 tilts the axis and
# spins fast enough to cross both quaternion branches of UpdateState several
# times. Scene 3 twists the nut 2 mrad about the axis after Initialize, so
# the coupling row starts with an error of lead * 2e-3 / 2 pi that the
# solver removes. Headerless cpp.csv: scene,step,time,position[3],rotation[wxyz],
# velocity[3],angular velocity[3], all in world axes.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-screw.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLockScrew.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
using namespace chrono;
void run(int scene, const ChQuaterniond& rotation, ChVector3d point, double lead, double spin, double twist = 0) {
    constexpr double dt = 5e-4;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, 0, -9.80665});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->SetTolerance(dt * 1e-4);
    auto base = chrono_types::make_shared<ChBody>();
    sys.AddBody(base);
    base->SetFixed(true);
    auto nut = chrono_types::make_shared<ChBody>();
    sys.AddBody(nut);
    auto axis = rotation.GetAxisZ();
    nut->SetPos(point);
    nut->SetRot(rotation);
    nut->SetMass(2);
    nut->SetInertiaXX({.1, .1, .04});
    nut->SetAngVelParent(spin * axis);
    nut->SetPosDt(lead / CH_2PI * spin * axis);
    auto screw = chrono_types::make_shared<ChLinkLockScrew>();
    screw->SetThread(lead);
    screw->Initialize(nut, base, ChFramed(point, rotation));
    sys.AddLink(screw);
    // SetRot keeps the stored quaternion derivative, which then no longer
    // means the same angular velocity. Set the angular velocity again.
    if (twist != 0) {
        nut->SetRot(QuatFromAngleAxis(twist, axis) * rotation);
        nut->SetAngVelParent(spin * axis);
    }
    for (int step = 1; step <= 1000; ++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (step != 1 && step % 20 != 0) continue;
        auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        const auto& q = nut->GetRot();
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        vec(nut->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(nut->GetPosDt());
        vec(nut->GetAngVelParent());
        std::cout << '\n';
    }
}
int main() {
    std::cout << std::setprecision(17);
    run(0, QUNIT, VNULL, 0.4, 0);
    run(1, QUNIT, ChVector3d(0.5, -1, 2), -0.4, -3);
    run(2, QuatFromAngleX(CH_PI / 6), ChVector3d(1, 2, 3), 0.25, 20);
    run(3, QuatFromAngleY(CH_PI / 4), ChVector3d(-1, 0.5, 0), 0.3, 2, 2e-3);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
