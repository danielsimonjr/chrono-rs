#!/usr/bin/env bash
# Usage: bash src/tests/rust/moving-emitter.sh BUILD OUT (shared Chrono_core)
# cpp.csv: case, step, owner pose (xyz wxyz), owner world v/w, created count,
# created kg, crossings, then each post-step particle's position, v, q and w.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/moving-emitter.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/particlefactory/ChParticleEmitter.h"
#include "chrono/particlefactory/ChParticleProcessor.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using namespace chrono::particlefactory;

class Outlet : public ChRandomParticlePosition {
    ChVector3d RandomPosition() override { return {.25, -.125, .0625}; }
};

class Speed : public ChRandomParticleVelocity {
  public:
    explicit Speed(ChVector3d v) : velocity(v) {}
    ChVector3d RandomVelocity() override { return velocity; }
    ChVector3d velocity;
};

void Write(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void Write(ChQuaternion<> q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

int main() {
    std::cout << std::setprecision(17);
    constexpr double dt = 1. / 16;
    for (int id = 0; id < 4; ++id) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(VNULL);
        ChParticleEmitter emitter;
        emitter.SetJitterDeclustering(false);
        emitter.SetInheritSpeed(id < 2);
        bool mass = id % 2;
        emitter.SetFlowControlMode(mass ? ChParticleEmitter::FLOW_MASSPERSECOND : ChParticleEmitter::FLOW_PARTICLESPERSECOND);
        emitter.ParticlesPerSecond() = 8;
        emitter.MassPerSecond() = 6;
        emitter.SetUseParticleReservoir(true);
        emitter.SetUseMassReservoir(true);
        emitter.ParticleReservoirAmount() = mass ? 8 : 6;
        emitter.MassReservoirAmount() = mass ? 2.625 : 5;
        auto cubes = std::make_shared<ChRandomShapeCreatorBoxes>();
        cubes->SetXsizeDistribution(std::make_shared<ChConstantDistribution>(.03125));
        cubes->SetDensityDistribution(std::make_shared<ChConstantDistribution>(16384));
        cubes->SetAddCollisionShape(false);
        cubes->SetAddVisualizationAsset(false);
        emitter.SetParticleCreator(cubes);
        emitter.SetParticlePositioner(std::make_shared<Outlet>());
        emitter.SetParticleAligner(std::make_shared<ChRandomParticleAlignment>());
        emitter.SetParticleVelocity(std::make_shared<Speed>(ChVector3d(.125, -.25, -2)));
        emitter.SetParticleAngularVelocity(std::make_shared<Speed>(ChVector3d(.25, .375, -.125)));
        auto rectangle = std::make_shared<ChParticleEventFlowInRectangle>(4, 4);
        rectangle->margin = 2;
        auto counter = std::make_shared<ChParticleProcessEventCount>();
        ChParticleProcessor processor;
        processor.SetEventTrigger(rectangle);
        processor.SetParticleEventProcessor(counter);
        for (int step = 1; step <= 20; ++step) {
            const double t = dt * (step - 1);
            ChFrameMoving<> owner(ChVector3d(-2 + 4*t, t*t, .625 - t/8), QuatFromAngleZ(2*t) * QuatFromAngleX(.25));
            owner.SetPosDt(ChVector3d(4, 2*t, -.125));
            owner.SetAngVelParent(ChVector3d(0, 0, 2));
            emitter.EmitParticles(sys, dt, owner);
            sys.FlushBatch();
            sys.DoStepDynamics(dt);
            processor.ProcessParticles(sys);
            std::cout << id << ',' << step;
            Write(owner.GetPos());
            Write(owner.GetRot());
            Write(owner.GetPosDt());
            Write(owner.GetAngVelParent());
            std::cout << ',' << emitter.GetTotCreatedParticles() << ',' << emitter.GetTotCreatedMass() << ',' << counter->counter;
            for (const auto& body : sys.GetBodies()) {
                Write(body->GetPos());
                Write(body->GetPosDt());
                Write(body->GetRot());
                Write(body->GetAngVelParent());
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/moving-emitter.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/moving-emitter"
"$out/moving-emitter" > "$out/cpp.csv"
