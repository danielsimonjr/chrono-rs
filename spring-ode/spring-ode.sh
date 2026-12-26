#!/usr/bin/env bash
# Usage: bash spring-ode.sh BUILD OUT (shared Chrono_core)
# ChLinkTSDA with a force functor and an ODE of two states in ChSystemNSC::DoStepDynamics, 400 steps of 1 ms with gravity
# (0, 0, -9.81). A body of 2 kg with the inertia (0.02, 0.03, 0.04) kg m^2 at (0.3, 0.1, -0.8) m, turned by 0.4 rad about Y,
# moving at (0.5, 0.2, -0.3) m/s with the angular velocity (1, -2, 0.5) rad/s in its axes, hangs from the point (0, 0, 0)
# of a fixed body on its point (0.05, -0.02, 0.1) m. Rest length 0.6 m.
#   force = -400 (l - l0) - y1 + 5 sin(20 t) N
#   y0' = (v - y0) / 0.04 1/s, y1' = (60 y0 + 30 min(v, y0) + 20 l - y1) / 0.004
# OUT/spring-ode.csv, headerless, 17 significant digits, every 20 steps: step, position, rotation (e0 e1 e2 e3), velocity,
#   angular velocity in world axes, length, its rate, force, the two states.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory }")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/spring-ode.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdio>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

struct Force : public ChLinkTSDA::ForceFunctor {
    double evaluate(double time, double rest_length, double length, double vel, const ChLinkTSDA& link) override {
        return -400 * (length - rest_length) - link.GetStates()(1) + 5 * std::sin(20 * time);
    }
};

struct Ode : public ChLinkTSDA::ODE {
    unsigned int GetNumStates() const override { return 2; }
    void SetInitialConditions(ChVectorDynamic<>& states, const ChLinkTSDA& link) override {
        states(0) = 0.1;
        states(1) = -2;
    }
    void CalculateRHS(double time, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs, const ChLinkTSDA& link) override {
        double v = link.GetVelocity();
        rhs(0) = (v - y(0)) / 0.04;
        rhs(1) = (60 * y(0) + 30 * std::min(v, y(0)) + 20 * link.GetLength() - y(1)) / 0.004;
    }
};

int main() {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX(ChVector3d(0.02, 0.03, 0.04));
    body->SetPos(ChVector3d(0.3, 0.1, -0.8));
    body->SetRot(QuatFromAngleY(0.4));
    body->SetPosDt(ChVector3d(0.5, 0.2, -0.3));
    body->SetAngVelLocal(ChVector3d(1, -2, 0.5));
    sys.AddBody(body);
    auto link = chrono_types::make_shared<ChLinkTSDA>();
    link->Initialize(ground, body, true, ChVector3d(0, 0, 0), ChVector3d(0.05, -0.02, 0.1));
    link->SetRestLength(0.6);
    auto force = chrono_types::make_shared<Force>();
    auto ode = chrono_types::make_shared<Ode>();
    link->RegisterForceFunctor(force);
    link->RegisterODE(ode.get());
    sys.AddLink(link);
    for (int i = 0; i <= 400; i++) {
        if (i)
            sys.DoStepDynamics(1e-3);
        else
            sys.Update(UpdateFlags::UPDATE_ALL);
        if (i % 20)
            continue;
        const auto p = body->GetPos(), v = body->GetPosDt(), w = body->GetAngVelParent();
        const auto q = body->GetRot();
        std::printf("%d", i);
        for (double x : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z(),
                         link->GetLength(), link->GetVelocity(), link->GetForce(), link->GetStates()(0),
                         link->GetStates()(1)})
            std::printf(",%.17g", x);
        std::printf("\n");
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/spring"
"$tmp/spring" > "$out/spring-ode.csv"
