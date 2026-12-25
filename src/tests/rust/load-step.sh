#!/usr/bin/env bash
# Usage: bash src/tests/rust/load-step.sh BUILD OUT (shared Chrono_core)
# ChLoadBodyInertia and stiff ChLoadCustom / ChLoadCustomMultiple loads in the steps of a ChSystemNSC: their Q, and
# their mass, damping and stiffness blocks in the system matrix of EULER_IMPLICIT_LINEARIZED (ChSolverSparseLU,
# gravity -9.81 z, 40 steps of 0.01 s). SI units. Bodies: 0 and 1 free, 2 fixed. Loads, in one ChLoadContainer:
#   0 ChLoadBodyInertia on body 0: offset (0.05, -0.1, 0.2), mass 0.7, inertia xx (0.02, 0.03, 0.04) and
#     xy (0.002, -0.001, 0.003) (analytic K, R and M).
#   1 ChLoadBodyInertia on the fixed body 2 (no effect).
#   2 ChLoadCustom on body 1, stiff (finite differences): Q = -k d - k3 |d|^2 d - c v on the center (d = x - rest,
#     rest (0.3, -0.1, 0.05), k 40, k3 900, c 3) and -kr q_v - cr w on the rotation (kr 5, cr 0.2).
#   3 ChLoadCustomMultiple on bodies 0 and 1, stiff: f = -k (xA - xB - l) - c (vA - vB) on A and -f on B with
#     l = (0.2, 0, 0), k 25, c 1.5.
# Variants: 0 all loads; 1 load 0 only; 2 loads 2 and 3 only.
# Rows (headerless, 17 significant digits): variant, step, time, then bodies 0 and 1: position, quaternion, velocity, angular
# velocity, acceleration and angular acceleration, in world axes (19 each). Step 0 is the initial state.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/step.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;
using V = ChVector3d;

class Spring : public ChLoadCustom {
  public:
    Spring(std::shared_ptr<ChBody> b) : ChLoadCustom(b) {}
    virtual Spring* Clone() const override { return new Spring(*this); }
    virtual void ComputeQ(ChState* x, ChStateDelta* w) override {
        const V d = V(x->segment(0, 3)) - V(0.3, -0.1, 0.05);
        const V v(w->segment(0, 3)), om(w->segment(3, 3));
        const V f = -40.0 * d - 900.0 * d.Length2() * d - 3.0 * v;
        const V t = -5.0 * V((*x)(4), (*x)(5), (*x)(6)) - 0.2 * om;
        load_Q.segment(0, 3) = f.eigen();
        load_Q.segment(3, 3) = t.eigen();
    }
    virtual bool IsStiff() override { return true; }
};

class Pair : public ChLoadCustomMultiple {
  public:
    Pair(std::shared_ptr<ChBody> a, std::shared_ptr<ChBody> b) : ChLoadCustomMultiple(a, b) {}
    virtual Pair* Clone() const override { return new Pair(*this); }
    virtual void ComputeQ(ChState* x, ChStateDelta* w) override {
        const V d = V(x->segment(0, 3)) - V(x->segment(7, 3)) - V(0.2, 0, 0);
        const V v = V(w->segment(0, 3)) - V(w->segment(6, 3));
        const V f = -25.0 * d - 1.5 * v;
        load_Q.setZero();
        load_Q.segment(0, 3) = f.eigen();
        load_Q.segment(6, 3) = (-f).eigen();
    }
    virtual bool IsStiff() override { return true; }
};

void Run(int variant) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(V(0, 0, -9.81));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    std::shared_ptr<ChBody> b[3];
    for (int i = 0; i < 3; i++) {
        b[i] = chrono_types::make_shared<ChBody>();
        sys.AddBody(b[i]);
    }
    b[0]->SetMass(2.0);
    b[0]->SetInertiaXX(V(0.1, 0.2, 0.3));
    b[0]->SetRot(QuatFromAngleAxis(0.3, V(1, 1, 0).GetNormalized()));
    b[0]->SetPosDt(V(0.1, 0, 0.2));
    b[0]->SetAngVelParent(V(1.2, -0.7, 2.5));
    b[1]->SetMass(1.5);
    b[1]->SetInertiaXX(V(0.05, 0.06, 0.07));
    b[1]->SetPos(V(0.25, -0.05, 0.1));
    b[1]->SetRot(QuatFromAngleZ(-0.4));
    b[1]->SetPosDt(V(0, -0.2, 0.1));
    b[1]->SetAngVelParent(V(0, 0.5, 0.3));
    b[2]->SetPos(V(1, 0, 0));
    b[2]->SetFixed(true);
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    if (variant != 2) {
        container->Add(chrono_types::make_shared<ChLoadBodyInertia>(b[0], V(0.05, -0.1, 0.2), 0.7, V(0.02, 0.03, 0.04),
                                                                    V(0.002, -0.001, 0.003)));
    }
    if (variant == 0)
        container->Add(chrono_types::make_shared<ChLoadBodyInertia>(b[2], V(0.1, 0, 0), 3.0, V(1, 1, 1)));
    if (variant != 1) {
        container->Add(chrono_types::make_shared<Spring>(b[1]));
        container->Add(chrono_types::make_shared<Pair>(b[0], b[1]));
    }
    std::cout << std::setprecision(17);
    for (int step = 0; step <= 40; step++) {
        if (step > 0)
            sys.DoStepDynamics(0.01);
        std::cout << variant << ',' << step << ',' << sys.GetChTime();
        for (int i = 0; i < 2; i++) {
            const V p = b[i]->GetPos(), v = b[i]->GetPosDt(), w = b[i]->GetAngVelParent(), a = b[i]->GetPosDt2(),
                    al = b[i]->GetAngAccParent();
            const ChQuaternion<> q = b[i]->GetRot();
            for (double x : {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(),
                             w.z(), a.x(), a.y(), a.z(), al.x(), al.y(), al.z()})
                std::cout << ',' << x;
        }
        std::cout << '\n';
    }
}

int main() {
    for (int variant = 0; variant < 3; variant++)
        Run(variant);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/step.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/step"
"$tmp/step" > "$out/cpp.csv"
