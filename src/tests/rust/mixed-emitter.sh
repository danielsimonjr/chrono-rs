#!/usr/bin/env bash
# Usage: bash src/tests/rust/mixed-emitter.sh BUILD OUT (shared Chrono_core)
# Linux GCC/libstdc++ evaluates the position, quaternion and direction
# constructor arguments right-to-left. The C++ standard does not fix this.
# cpp.csv: case, seed, step, cumulative count and kg, then each new body's
# original xyz, mass, jittered xyz, velocity, world spin and post-step wxyz.
# detector.csv: case, step, cumulative births, crossings and removals (each
# count and kg), then active count and each survivor's mass and position.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/mixed-emitter.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/particlefactory/ChParticleEmitter.h"
#include <vector>
#include "chrono/particlefactory/ChParticleRemover.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using namespace chrono::particlefactory;


class Births : public ChRandomShapeCreator::AddBodyCallback {
  public:
    void OnAddBody(std::shared_ptr<ChBody> body, ChCoordsysd pose, ChRandomShapeCreator&) override {
        raw.push_back(pose.pos);
        jittered.push_back(body->GetPos());
    }
    std::vector<ChVector3d> raw, jittered;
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

// demo_MBS_emit_processor order: new bodies stay in the pending batch until
// after both processors have visited surviving particles from earlier steps.
void Detector(ChSystemNSC& sys, ChParticleEmitter& emitter, int id) {
    sys.SetGravitationalAcceleration(ChVector3d(0, -9.8, 0));
    emitter.ParticleReservoirAmount() = 48;
    auto outlet = std::make_shared<ChRandomParticlePositionRectangleOutlet>();
    outlet->OutletWidth() = 8;
    outlet->OutletHeight() = 4;
    auto rotation = QuatFromAngleX(-CH_PI_2);
    outlet->Outlet() = ChCoordsysd(ChVector3d(0, .75, 0), rotation);
    emitter.SetParticlePositioner(outlet);
    emitter.SetParticleVelocity(std::make_shared<Speed>(ChVector3d(.5, -4, 0)));
    ChParticleRemoverBox remover;
    remover.SetRemoveOutside(true);
    remover.SetBox(ChVector3d(6, 2, 3), ChFrame<>());
    auto rectangle = std::make_shared<ChParticleEventFlowInRectangle>(5, 2);
    rectangle->rectangle_csys = ChCoordsysd(VNULL, rotation);
    rectangle->margin = id == 0 ? .5 : .1;
    auto mass = std::make_shared<ChParticleProcessEventMassCount>();
    ChParticleProcessor processor;
    processor.SetEventTrigger(rectangle);
    processor.SetParticleEventProcessor(mass);
    int removed = 0;
    int crossed = 0;
    for (int step = 1; step <= 64; ++step) {
        emitter.EmitParticles(sys, 1. / 32);
        removed += remover.ProcessParticles(sys);
        crossed += processor.ProcessParticles(sys);
        sys.DoStepDynamics(1. / 32);
        double remaining = 0;
        for (const auto& body : sys.GetBodies())
            remaining += body->GetMass();
        std::cout << id << ',' << step << ',' << emitter.GetTotCreatedParticles() << ',' << emitter.GetTotCreatedMass() << ',' << crossed
                  << ',' << mass->counted_mass << ',' << removed << ',' << emitter.GetTotCreatedMass() - remaining << ',' << sys.GetBodies().size();
        for (const auto& body : sys.GetBodies()) {
            std::cout << ',' << body->GetMass();
            Write(body->GetPos());
        }
        std::cout << '\n';
    }
}

int main(int argc, char**) {
    const bool detector = argc > 1;
    std::cout << std::setprecision(17);

    constexpr double dt = 1. / 32;
    for (int id = 0; id < (detector ? 2 : 4); ++id) {
        const unsigned seed = id < 2 ? 19 : 314159;
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(VNULL);
        ChParticleEmitter emitter;
        emitter.SetJitterDeclustering(true);
        emitter.SetInheritSpeed(id < 2);
        bool mass = !detector && id % 2;
        emitter.SetFlowControlMode(mass ? ChParticleEmitter::FLOW_MASSPERSECOND : ChParticleEmitter::FLOW_PARTICLESPERSECOND);
        emitter.ParticlesPerSecond() = 32;
        emitter.MassPerSecond() = 12;
        emitter.SetUseParticleReservoir(true);
        emitter.ParticleReservoirAmount() = 32;
        using Mixture = ChRandomShapeCreatorFromFamilies;
        auto mixture = std::make_shared<Mixture>();
        auto sphere = std::make_shared<ChRandomShapeCreatorSpheres>();
        sphere->SetDiameterDistribution(std::make_shared<ChConstantDistribution>(1. / 32));
        sphere->SetDensityDistribution(std::make_shared<ChConstantDistribution>(32768));
        sphere->SetAddCollisionShape(false);
        sphere->SetAddVisualizationAsset(false);
        mixture->AddFamily(sphere, 1);
        for (double density : {8192., 32768.}) {
            auto cube = std::make_shared<ChRandomShapeCreatorBoxes>();
            cube->SetXsizeDistribution(std::make_shared<ChConstantDistribution>(1. / 32));
            cube->SetDensityDistribution(std::make_shared<ChConstantDistribution>(density));
            cube->SetAddCollisionShape(false);
            cube->SetAddVisualizationAsset(false);
            mixture->AddFamily(cube, density == 8192 ? 2 : 1);
        }
        mixture->Setup();
        mixture->SetProbabilityMode(mass ? Mixture::MASS_PROBABILITY : Mixture::PARTICLE_PROBABILITY);
        emitter.SetParticleCreator(mixture);
        if (detector) {
            ChRandom::SetSeed(seed);
            Detector(sys, emitter, id);
            continue;
        }
        auto outlet = std::make_shared<ChRandomParticlePositionRectangleOutlet>();
        outlet->OutletWidth() = 16;
        outlet->OutletHeight() = 8;
        emitter.SetParticlePositioner(outlet);
        emitter.SetParticleAligner(std::make_shared<ChRandomParticleAlignmentUniform>());
        auto speed = std::make_shared<ChRandomParticleVelocityAnyDirection>();
        speed->SetModulusDistribution(2.);
        emitter.SetParticleVelocity(speed);
        emitter.SetParticleAngularVelocity(std::make_shared<Speed>(ChVector3d(.25, .375, -.125)));
        auto births = std::make_shared<Births>();
        emitter.RegisterAddBodyCallback(births);
        ChRandom::SetSeed(seed);
        for (int step = 1; step <= 32; ++step) {
            const double t = dt * (step - 1);
            ChFrameMoving<> owner(ChVector3d(4*t, t*t, .625), QuatFromAngleZ(t));
            owner.SetPosDt(ChVector3d(4, 2*t, 0));
            owner.SetAngVelParent(ChVector3d(0, 0, 1));
            auto first = sys.GetBodies().size();
            emitter.EmitParticles(sys, dt, owner);
            sys.FlushBatch();
            sys.DoStepDynamics(dt);
            std::cout << id << ',' << seed << ',' << step << ',' << emitter.GetTotCreatedParticles() << ',' << emitter.GetTotCreatedMass();
            for (auto i = first; i < sys.GetBodies().size(); ++i) {
                const auto& body = sys.GetBodies()[i];
                Write(births->raw.at(i));
                std::cout << ',' << body->GetMass();
                Write(births->jittered.at(i));
                Write(body->GetPosDt());
                Write(body->GetAngVelParent());
                Write(body->GetRot());
            }
            std::cout << '\n';
        }
    }
}

CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/mixed-emitter.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mixed-emitter"
"$out/mixed-emitter" > "$out/cpp.csv"
"$out/mixed-emitter" --detector > "$out/detector.csv"
