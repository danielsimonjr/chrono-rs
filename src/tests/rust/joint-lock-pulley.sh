#!/usr/bin/env bash
# Usage: bash joint-lock-pulley.sh BUILD OUT
# ChLinkLockPulley with the belt length held. The stock class resets deltaC.pos to zero inside
# ChLinkLockLock::UpdateTime (after Update set it to minus the belt length), so the compiled link
# pulls the belt tangent points together at the recovery speed. PulleyHeld restores the belt length
# in UpdateTime and nothing else, so cpp.csv holds the documented constraint. The stock class runs
# on the first scene for six steps and its multiplier goes to the error stream, for the defect report.
# sys.Update() runs before the first step because DoStepDynamics skips the visual-asset update that
# places the belt markers, so step 1 would otherwise use the markers of Initialize.
# Headerless cpp.csv: scene,step,time, then for body 1 and body 2: position[3], rotation[wxyz],
# velocity[3], world angular velocity[3]; then the multiplier read through IntStateGatherReactions;
# then for each body the constraint force[3] in world axes (m dv/dt - m g) and the constraint torque[3]
# in body axes (I dw_local/dt, isotropic inertia). A fixed body reports zero loads.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-lock-pulley.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLockPulley.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <type_traits>

using namespace chrono;

class PulleyHeld : public ChLinkLockPulley {
  public:
    virtual void UpdateTime(double time) override {
        ChLinkLockLock::UpdateTime(time);
        deltaC.pos.x() = -(belt_up2 - belt_up1).Length();
    }
};

struct Scene {
    ChQuaterniond q1, q2;
    ChVector3d x1, x2;
    ChVector3d shaft1, shaft2;          // shaft points in body axes
    ChQuaterniond shaft_rot1, shaft_rot2;  // shaft frame rotations in body axes
    double r1, r2;
    bool fixed_second;
    ChVector3d v1, w1, v2, w2;
};

template <class J>
void run(int scene, const Scene& s) {
    constexpr double dt = 5e-4;
    constexpr bool stock = std::is_same<J, ChLinkLockPulley>::value;
    const ChVector3d g(0, 0, -9.80665);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(g);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->SetTolerance(dt * 1e-4);

    const double mass[2] = {2, 1}, inertia[2] = {.15, .08};
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    b2->SetFixed(s.fixed_second);
    for (int i = 0; i < 2; i++) {
        auto b = i == 0 ? b1 : b2;
        b->SetMass(mass[i]);
        b->SetInertiaXX({inertia[i], inertia[i], inertia[i]});
    }
    b1->SetPos(s.x1);
    b1->SetRot(s.q1);
    b2->SetPos(s.x2);
    b2->SetRot(s.q2);
    b1->SetPosDt(s.v1);
    b1->SetAngVelParent(s.w1);
    if (!s.fixed_second) {
        b2->SetPosDt(s.v2);
        b2->SetAngVelParent(s.w2);
    }
    auto joint = chrono_types::make_shared<J>();
    joint->Initialize(b1, b2, ChFramed(s.x1));
    joint->SetFrameShaft1(ChFramed(s.shaft1, s.shaft_rot1));
    joint->SetFrameShaft2(ChFramed(s.shaft2, s.shaft_rot2));
    joint->SetRadius1(s.r1);
    joint->SetRadius2(s.r2);
    sys.AddLink(joint);
    sys.Update();

    ChPhysicsItem& item = *joint;
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (int step = 1; step <= 300; ++step) {
        ChVector3d v_old[2] = {b1->GetPosDt(), b2->GetPosDt()};
        ChVector3d w_old[2] = {b1->GetAngVelLocal(), b2->GetAngVelLocal()};
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        ChVectorDynamic<> L(1);
        L.setZero();
        item.IntStateGatherReactions(0, L);
        if (stock) {
            if (step == 1 || step == 6) std::cerr << "stock pulley scene " << scene << " step " << step << " multiplier " << L(0) << '\n';
            if (step == 6) return;
            continue;
        }
        if (step != 1 && step % 6 != 0) continue;
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        std::shared_ptr<ChBody> body[2] = {b1, b2};
        for (auto& b : body) {
            vec(b->GetPos());
            quat(b->GetRot());
            vec(b->GetPosDt());
            vec(b->GetAngVelParent());
        }
        std::cout << ',' << L(0);
        for (int i = 0; i < 2; i++) {
            if (i == 1 && s.fixed_second) {
                vec(VNULL);
                vec(VNULL);
                continue;
            }
            vec(mass[i] * (body[i]->GetPosDt() - v_old[i]) / dt - mass[i] * g);
            vec(inertia[i] * (body[i]->GetAngVelLocal() - w_old[i]) / dt);
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    auto n = [](double x, double y, double z) { return ChVector3d(x, y, z).GetNormalized(); };
    const ChQuaterniond id = QUNIT;
    const Scene scenes[3] = {
        {QuatFromAngleX(0.05), QuatFromAngleX(0.05), {0, 0, 0}, {1.0, 0.1, 0.05}, {0.02, 0, 0.01}, {0, -0.03, 0}, id, id,
         0.3, 0.2, false, {0.1, 0, 0}, {0, 0, 2}, {0, 0.05, 0}, {0, 0, -1}},
        {id, QuatFromAngleY(0.4), {0, 0, 0}, {0.9, 0.2, 0.1}, {0, 0, 0}, {0.01, 0, 0.02}, id, id, 0.25, 0.4, true,
         {0, 0, 0.1}, {0.1, 0.2, 1.5}, {}, {}},
        {QuatFromAngleAxis(0.7, n(1, 2, 3)), QuatFromAngleAxis(-0.5, n(0, 1, 1)), {0.1, 0, 0.2}, {0.8, -0.4, 0.3},
         {0, 0.02, 0}, {0.03, 0, 0}, QuatFromAngleX(0.3), QuatFromAngleY(-0.2), 0.3, 0.3, false, {0, 0.1, 0},
         {0.5, 0, 1.0}, {0.05, 0, 0}, {0, 0.3, -0.5}}};
    run<ChLinkLockPulley>(0, scenes[0]);
    for (int i = 0; i < 3; i++) run<PulleyHeld>(i, scenes[i]);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
