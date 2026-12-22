#!/usr/bin/env bash
# Usage: bash bushing-contact.sh BUILD OUT
# Bodies on stiff bushings that land on a fixed floor with NSC contact. ChSolverADMM is the only contact solver of Chrono that
# keeps the stiffness and damping blocks of ChLoadBodyBodyBushingGeneric in the system matrix, so it makes the reference:
# PSOR, PJACOBI, APGD and BARZILAIBORWEIN throw an exception when the system has such blocks.
# Tight ADMM tolerances and exact sphere-plane witnesses remove solver and Bullet rounding. Output: OUT/bushing-contact.csv.
# Every row: case, step, time, floor height, then 13 values per body (position, quaternion wxyz, velocity, angular velocity in
# parent axes), then the contact force on each ball in parent axes.
#  case 0: table on three feet, friction 0.5, moves and spins when it lands, one bushing with an unsymmetric stiffness matrix
#  case 1: the same table without friction
#  case 2: HMMWV front axle with bushed arms and one rigid ball per wheel, under a chassis on a vertical guide, friction 0.8.
#          Bodies: chassis, left and right spindle
#  case 3: two bodies on a plastic bushing in free flight: it yields, then returns to the elastic range. No balls
# Steps of 1 ms. The table covers steps 1 to 40, then every tenth step. The axle covers every tenth step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/bushing-contact.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSolverADMM.h"
#include "chrono/utils/ChUtilsCreators.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChSuspension.h"

using namespace chrono;
using namespace chrono::vehicle;
using V = ChVector3d;
// A resting ball has a gap of rounding size. The envelope keeps its contact row active on both sides of zero.
constexpr double envelope = 0.005;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

// Exact witnesses of a ball on the horizontal floor.
struct Exact : ChCollisionSystem::NarrowphaseCallback {
    std::map<ChContactable*, std::pair<ChBody*, double>> balls;
    double top = 0;
    bool OnNarrowphase(ChCollisionInfo& c) override {
        const bool onB = balls.count(c.modelB->GetContactable()) > 0;
        const auto& [body, radius] = balls.at(onB ? c.modelB->GetContactable() : c.modelA->GetContactable());
        const V p = body->GetPos();
        c.distance = p.z() - radius - top;
        const V ball(p.x(), p.y(), p.z() - radius), plane(p.x(), p.y(), top);
        c.vpA = onB ? plane : ball;
        c.vpB = onB ? ball : plane;
        c.vN = V(0, 0, onB ? 1 : -1);
        return c.distance < 2 * envelope;
    }
};

struct Scene {
    ChSystemNSC& sys = *new ChSystemNSC;
    std::shared_ptr<Exact> exact = std::make_shared<Exact>();
    std::shared_ptr<ChContactMaterialNSC> material = std::make_shared<ChContactMaterialNSC>();
    std::shared_ptr<ChSolverADMM> admm;
    std::shared_ptr<ChBody> floor = std::make_shared<ChBody>();
    std::vector<std::shared_ptr<ChBody>> bodies, balls;
    double worst = 0;

    explicit Scene(float friction) {
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        ChCollisionModel::SetDefaultSuggestedEnvelope(envelope);
        sys.SetGravitationalAcceleration(V(0, 0, -9.81));
        sys.SetMaxPenetrationRecoverySpeed(0.6);
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        admm = std::make_shared<ChSolverADMM>(std::make_shared<ChSolverSparseLU>());
        admm->SetMaxIterations(5000);
        admm->SetTolerancePrimal(1e-9);
        admm->SetToleranceDual(1e-9);
        sys.SetSolver(admm);
        material->SetFriction(friction);
        material->SetRestitution(0);
        sys.GetCollisionSystem()->RegisterNarrowphaseCallback(exact);
    }
    void add_floor(double top) {
        exact->top = top;
        floor->SetPos(V(0, 0, top - 0.5));
        floor->SetFixed(true);
        floor->EnableCollision(true);
        utils::AddBoxGeometry(floor.get(), material, V(40, 40, 1), VNULL, QUNIT, false);
        sys.AddBody(floor);
    }
    void add_ball(std::shared_ptr<ChBody> body, double radius) {
        body->EnableCollision(true);
        utils::AddSphereGeometry(body.get(), material, radius, VNULL, QUNIT, false);
        exact->balls[body.get()] = {body.get(), radius};
        balls.push_back(body);
    }
    void row(int id, int step) {
        std::cout << id << ',' << step << ',' << sys.GetChTime() << ',' << exact->top;
        auto v3 = [](const V& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        for (auto& b : bodies) {
            v3(b->GetPos());
            const auto q = b->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            v3(b->GetPosDt());
            v3(b->GetAngVelParent());
        }
        for (auto& b : balls) v3(b->GetContactForce());
        std::cout << '\n';
    }
    void run(int id, int steps, int dense) {
        for (int i = 1; i <= steps; ++i) {
            sys.DoStepDynamics(1e-3);
            worst = std::max({worst, admm->GetErrorPrimal(), admm->GetErrorDual()});
            if (i <= dense || i % 10 == 0) row(id, i);
        }
        std::cerr << "case " << id << ": largest ADMM residual " << worst << std::endl;
    }
};

static void table(int id, float friction) {
    Scene s(friction);
    s.add_floor(0);
    auto top = std::make_shared<ChBody>();
    top->SetMass(40);
    top->SetInertiaXX(V(1.2, 1.7, 2.6));
    top->SetPos(V(0.1, -0.05, 0.402));
    top->SetRot(QuatFromAngleZ(0.3));
    top->SetPosDt(V(0.6, -0.2, -0.3));
    top->SetAngVelParent(V(0.1, -0.2, 0.8));
    s.sys.AddBody(top);
    s.bodies.push_back(top);
    auto container = std::make_shared<ChLoadContainer>();
    s.sys.Add(container);
    const V offsets[3] = {V(0.4, 0.05, -0.3), V(-0.3, 0.3, -0.3), V(-0.25, -0.35, -0.3)};
    for (int k = 0; k < 3; ++k) {
        auto foot = std::make_shared<ChBody>();
        foot->SetMass(2);
        foot->SetInertiaXX(V(0.008, 0.009, 0.01));
        foot->SetPos(top->TransformPointLocalToParent(offsets[k]));
        foot->SetRot(top->GetRot());
        foot->SetPosDt(top->PointSpeedLocalToParent(offsets[k]));
        foot->SetAngVelParent(top->GetAngVelParent());
        s.sys.AddBody(foot);
        s.bodies.push_back(foot);
        s.add_ball(foot, 0.1);
        // Mount between the table and the foot, on tilted axes.
        const ChFramed mount(top->TransformPointLocalToParent(offsets[k] + V(0.02, -0.01, 0.12)),
                             top->GetRot() * QuatFromAngleX(0.2 * k) * QuatFromAngleY(0.1));
        ChMatrix66d K, R;
        K.setZero();
        R.setZero();
        for (int i = 0; i < 3; ++i) {
            K(i, i) = (3 + i + k) * 1e7;
            R(i, i) = 2e4;
            K(i + 3, i + 3) = (2 + i) * 1e4;
            R(i + 3, i + 3) = 60;
        }
        if (k == 1) {
            K(0, 4) = 2e5;
            K(4, 0) = -1e5;
            R(1, 3) = 40;
        }
        container->Add(std::make_shared<ChLoadBodyBodyBushingGeneric>(top, foot, mount, K, R));
    }
    s.run(id, 400, 40);
}

static void axle(int id, const char* chassis_file, const char* file) {
    Scene s(0.8f);
    auto& bench = *new Bench(&s.sys);
    auto chassis = ReadChassisJSON(chassis_file);
    new std::shared_ptr<ChChassis>(chassis);
    chassis->Initialize(&bench, ChCoordsys<>(V(0, 0, 1), QUNIT), 0.0);
    auto frame = chassis->GetBody();
    frame->SetFrameCOMToRef(ChFramed());
    frame->SetPos(V(0, 0, 1));
    frame->SetMass(1200);
    frame->SetInertiaXX(V(400, 900, 1000));
    frame->SetInertiaXY(VNULL);
    auto susp = ReadSuspensionJSON(file);
    new std::shared_ptr<ChSuspension>(susp);
    susp->Initialize(chassis, nullptr, nullptr, V(1.3, 0, 0.05), 4.0, -6.0);
    s.bodies = {frame, susp->GetSpindle(LEFT), susp->GetSpindle(RIGHT)};
    s.add_floor(susp->GetSpindle(LEFT)->GetPos().z() - 0.47 - 0.005);
    auto guide = std::make_shared<ChLinkLockPrismatic>();
    guide->Initialize(frame, s.floor, ChFramed(V(0, 0, 1), QUNIT));
    s.sys.AddLink(guide);
    for (auto side : {LEFT, RIGHT}) s.add_ball(susp->GetSpindle(side), 0.47);
    s.run(id, 400, 0);
}

static void plastic(int id) {
    Scene s(0.5f);
    s.add_floor(-10);
    auto container = std::make_shared<ChLoadContainer>();
    s.sys.Add(container);
    for (int k = 0; k < 2; ++k) {
        auto body = std::make_shared<ChBody>();
        body->SetMass(k ? 3 : 2);
        body->SetInertiaXX(k ? V(0.02, 0.03, 0.04) : V(0.01, 0.012, 0.014));
        body->SetPos(V(0.2 * k, 0, 0));
        body->SetPosDt(k ? VNULL : V(0.4, -0.3, 0.05));
        s.sys.AddBody(body);
        s.bodies.push_back(body);
    }
    container->Add(std::make_shared<ChLoadBodyBodyBushingPlastic>(
        s.bodies[0], s.bodies[1], ChFramed(V(0.1, 0.02, 0), QuatFromAngleZ(0.4)), V(3e7, 2e7, 4e7), V(100, 200, 150),
        V(120, 90, 200)));
    s.run(id, 200, 40);
}

int main(int, char** argv) {
    std::cout << std::setprecision(17) << std::unitbuf;
    table(0, 0.5f);
    table(1, 0.f);
    axle(2, argv[1], argv[2]);
    plastic(3);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -Wl,-rpath,"$build/lib" -o "$tmp/reference"
"$tmp/reference" "$data/generic/chassis/Chassis.json" "$data/hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json" \
    > "$out/bushing-contact.csv"
