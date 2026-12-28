#!/usr/bin/env bash
# Usage: bash joint-clearance.sh BUILD OUT
# ChLinkLockClearance in three scenes: a pin that falls from the center of a fixed hole and
# rolls on its wall, two free bodies that spin about a tilted axis and strike the wall, and a
# pin that starts outside the wall with its axis 3 degrees off, so that the limit row and the
# rotation rows exceed the 0.6 recovery clamp or need several steps.
# Headerless joint-clearance.csv: scene,step,time, then for body 1 and body 2: position[3],
# rotation[wxyz], velocity[3], world angular velocity[3]; then the multipliers of E1 and E2
# and the upper X limit (IntStateGatherReactions), then for each body the constraint force[3] in
# world axes (m dv/dt - m g) and torque[3] in body axes (I dw_local/dt, isotropic inertia).
# A fixed body reports zero loads.
# The last rows start with scene 3 and have another layout, one per step in which the wall becomes
# active: 3, step, source scene; the state at the start of the step: both bodies as above, then the
# world position and rotation[wxyz] of marker 1 and marker 2; the result of the step: velocity[3]
# and world angular velocity[3] of both bodies, and the wall force.
# Standard error reports three properties of the C++ class: the effect of the friction and
# restitution coefficients on scene 1, and the direction of marker 2 after an exactly centered
# start for four directions of the hole axis. Centered runs are frictionless and inelastic.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-clearance.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLockClearance.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

struct Scene {
    ChQuaterniond q1, q2;        // body rotations
    ChVector3d x2;               // center of body 2
    ChVector3d p1_local, p2_local;
    ChQuaterniond pin, hole;     // world rotations of the two marker frames
    ChVector3d offset;           // pin center minus hole center
    double clearance;
    bool fixed_second;
    ChVector3d v1, w1, v2, w2;
};

static std::ostringstream impacts;

static std::vector<ChVector3d> run(int scene, const Scene& s, double friction, double restitution, bool print) {
    constexpr double dt = 5e-4;
    const ChVector3d g(0, 0, -9.80665);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(g);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->SetTolerance(dt * 1e-4);
    const double mass[2] = {2, 1}, inertia[2] = {.15, .08};
    std::shared_ptr<ChBody> body[2];
    for (int i = 0; i < 2; i++) {
        body[i] = chrono_types::make_shared<ChBody>();
        sys.AddBody(body[i]);
        body[i]->SetMass(mass[i]);
        body[i]->SetInertiaXX({inertia[i], inertia[i], inertia[i]});
    }
    auto b1 = body[0], b2 = body[1];
    b2->SetFixed(s.fixed_second);
    ChVector3d hole = s.x2 + s.q2.Rotate(s.p2_local);
    ChVector3d pin = hole + s.offset;
    b2->SetPos(s.x2);
    b2->SetRot(s.q2);
    b1->SetPos(pin - s.q1.Rotate(s.p1_local));
    b1->SetRot(s.q1);
    b1->SetPosDt(s.v1);
    b1->SetAngVelParent(s.w1);
    if (!s.fixed_second) {
        b2->SetPosDt(s.v2);
        b2->SetAngVelParent(s.w2);
    }
    auto joint = chrono_types::make_shared<ChLinkLockClearance>();
    joint->Initialize(b1, b2, false, ChFramed(pin, s.pin), ChFramed(hole, s.hole));
    joint->SetClearance(s.clearance);
    joint->SetFriction(friction);
    joint->SetRestitution(restitution);
    sys.AddLink(joint);

    ChPhysicsItem& item = *joint;
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    // One row per step in which the wall becomes active: the state at the start of that step, and its result.
    std::ostringstream state;
    state << std::setprecision(17);
    auto put = [&](const ChVector3d& v) { state << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto putq = [&](const ChQuaterniond& q) { state << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    double wall_before = -1;
    std::vector<ChVector3d> path;
    double lower = 0, tilt = 0, wall = 0;
    for (int step = 1; step <= 800; ++step) {
        ChVector3d v_old[2] = {b1->GetPosDt(), b2->GetPosDt()};
        ChVector3d w_old[2] = {b1->GetAngVelLocal(), b2->GetAngVelLocal()};
        state.str("");
        for (auto& b : body) {
            put(b->GetPos());
            putq(b->GetRot());
            put(b->GetPosDt());
            put(b->GetAngVelParent());
        }
        for (auto marker : {joint->GetMarker1(), joint->GetMarker2()}) {
            put(marker->GetAbsCoordsys().pos);
            putq(marker->GetAbsCoordsys().rot);
        }
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        const double wall_now = joint->GetReaction2().force.x();
        if (print && wall_before == 0 && wall_now != 0) {
            for (auto& b : body) {
                put(b->GetPosDt());
                put(b->GetAngVelParent());
            }
            impacts << "3," << step << ',' << scene << state.str() << ',' << wall_now << '\n';
        }
        wall_before = wall_now;
        path.push_back(b1->GetPos());
        path.push_back(b1->GetPosDt());
        if (scene > 2) {
            // Both bodies start at the origin without rotation, so the start distance is exactly zero.
            const ChVector3d axis = s.hole.GetAxisZ();
            const ChVector3d z = joint->GetMarker2()->GetCoordsys().rot.GetAxisZ();
            const ChVector3d p = b1->GetPos();
            tilt = std::max(tilt, std::acos(std::min(1., Vdot(z, axis))) * CH_RAD_TO_DEG);
            wall = std::max(wall, (p - Vdot(p, axis) * axis).Length());
        }
        ChVectorDynamic<> L(4);
        L.setZero();
        if (item.GetNumConstraints() != 4) throw std::runtime_error("unexpected rows");
        item.IntStateGatherReactions(0, L);
        if (std::abs(L(3) - L(2) - joint->GetReaction2().force.x()) > 1e-10)
            throw std::runtime_error("gathered stops disagree with radial reaction");
        lower = std::max(lower, std::abs(joint->LimitX().constr_lower.GetLagrangeMultiplier()));
        if (!print || (step != 1 && step % 8 != 0)) continue;
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        for (auto& b : body) {
            vec(b->GetPos());
            quat(b->GetRot());
            vec(b->GetPosDt());
            vec(b->GetAngVelParent());
        }
        std::cout << ',' << L(0) << ',' << L(1) << ',' << L(3);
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
    if (lower != 0) throw std::runtime_error("the lower limit acts");
    if (scene > 2)
        std::cerr << "centered start, hole axis " << s.hole.GetAxisZ() << ": marker 2 turns away by " << tilt
                  << " degrees, pin leaves the axis by " << wall << " m, clearance " << s.clearance << " m\n";
    if (scene > 2 && !(tilt < 1e-4 && wall < s.clearance + 1e-3))
        throw std::runtime_error("centered pin corrupted the marker or left the clearance circle");
    return path;
}

static double gap(const std::vector<ChVector3d>& a, const std::vector<ChVector3d>& b) {
    double worst = 0;
    for (size_t i = 0; i < a.size(); i++)
        worst = std::max(worst, (a[i] - b[i]).Length());
    return worst;
}

int main() {
    std::cout << std::setprecision(17);
    impacts << std::setprecision(17);
    // Marker Z axes: world Y in scene 0, a tilted axis in scenes 1 and 2.
    const ChQuaterniond along_y = QuatFromAngleX(-CH_PI_2);
    const ChQuaterniond tilted = QuatFromAngleAxis(0.6, ChVector3d(1, 2, 0).GetNormalized());
    const Scene scenes[3] = {
        {QuatFromAngleY(0.3), QUNIT, {0.2, -0.1, 0.3}, {0.05, 0.1, 0.12}, {0, 0, 0}, along_y, along_y, {0, 0, 0}, 0.05,
         true, {0.15, 0.02, 0}, {0, 1.5, 0}, {}, {}},
        {QuatFromAngleY(0.4), QuatFromAngleAxis(-0.3, ChVector3d(1, 1, 0).GetNormalized()), {-0.5, 0.4, 1.0},
         {-0.08, 0.03, 0.12}, {0.1, -0.05, 0.02}, tilted, tilted, tilted.Rotate({0.03, -0.02, 0.01}), 0.1, false,
         {0.6, 0.1, 0}, {0.3, 0, -0.2}, {-0.4, 0, 0.2}, {0, 0.4, 0.1}},
        {QuatFromAngleX(0.2), QUNIT, {0, 0, 0}, {0.02, -0.05, 0.03}, {0, 0, 0},
         tilted * QuatFromAngleX(3 * CH_DEG_TO_RAD), tilted, tilted.Rotate({0.09, 0.08, 0}), 0.1, true, {},
         {0, 0, 0.5}, {}, {}}};
    // The System::Joint::Clearance fixture models inelastic, frictionless contact. Older C++
    // ignored both coefficients, so set them explicitly to zero for the same table.
    for (int i = 0; i < 3; i++)
        run(i, scenes[i], 0, 0, true);
    std::cout << impacts.str();
    // Test each coefficient in isolation. A rebounding pin can leave the wall before
    // the next step, so use an inelastic contact to measure sustained sliding.
    auto base = run(1, scenes[1], 0, 0, false);
    const double sliding = gap(base, run(1, scenes[1], 0.8, 0, false));
    const double rebound = gap(base, run(1, scenes[1], 0, 0.9, false));
    std::cerr << "scene 1, friction 0.8 instead of 0: largest change " << sliding << '\n';
    std::cerr << "scene 1, restitution 0.9 instead of 0: largest change " << rebound << '\n';
    if (!(sliding > 1e-8 && rebound > 1e-8))
        throw std::runtime_error("wall coefficients have no measurable effect");
    for (auto q : {QuatFromAngleX(-CH_PI_2), QuatFromAngleY(CH_PI_2), QUNIT, QuatFromAngleY(0.7)}) {
        Scene centered = {QUNIT, QUNIT, VNULL, VNULL, VNULL, q, q, VNULL, 0.05, true, q.Rotate({0.1, 0.2, 0}), VNULL, {}, {}};
        run(3, centered, 0, 0, false);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/joint-clearance.csv"
