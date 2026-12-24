#!/usr/bin/env bash
# Usage: bash emitter-collector.sh BUILD OUT
# Dynamic collection tray, two sphere families and staged removal/detection.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/collector.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/probe.cpp" <<'CPP'
#include "chrono/particlefactory/ChParticleEmitter.h"
#include "chrono/particlefactory/ChParticleRemover.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include <iomanip>
#include <iostream>
using namespace chrono;
using namespace chrono::particlefactory;
using V = ChVector3d;
using Mixture = ChRandomShapeCreatorFromFamilies;

struct Births : ChRandomShapeCreator::AddBodyCallback {
    ChCollisionSystem* collision;
    int count[2] = {};
    double mass[2] = {};
    void OnAddBody(std::shared_ptr<ChBody> body,ChCoordsysd,ChRandomShapeCreator&) override {
        auto material=body->GetCollisionModel()->GetShapeInstance(0).shape->GetMaterial();
        material->SetFriction(0);
        material->SetRestitution(.5);
        // AddBatch defers the body list update. Bind collision now as in demo_MBS_emit_processor.
        collision->Add(body->GetCollisionModel());
        int family=body->GetMass()>.5;
        count[family]++;
        mass[family]+=body->GetMass();
    }
};

struct Speed : ChRandomParticleVelocity {
    V RandomVelocity() override {return V(0,0,-2);}
};
void xyz(V v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();}

void run(int id) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    ChCollisionModel::SetDefaultSuggestedMargin(1./128);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(.6);
    sys.SetSolverType(ChSolver::Type::PSOR);
    auto solver=sys.GetSolver()->AsIterative();
    solver->SetMaxIterations(50);
    solver->SetTolerance(0);
    auto mat=chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0);
    mat->SetRestitution(.5);
    auto tray=chrono_types::make_shared<ChBodyEasyBox>(2,1,.25,128,false,true,mat);
    tray->SetPos(V(0,0,-.125));
    tray->SetPosDt(V(0,0,.125));
    sys.AddBody(tray);
    // Register the tray before the first birth so Bullet sees it as proxy zero.
    sys.GetCollisionSystem()->Initialize();

    ChParticleEmitter emitter;
    emitter.SetJitterDeclustering(false);
    emitter.ParticlesPerSecond()=4;
    emitter.SetUseParticleReservoir(true);
    emitter.ParticleReservoirAmount()=8;
    emitter.SetParticlePositioner(std::make_shared<ChRandomParticlePosition>());
    emitter.SetParticleAligner(std::make_shared<ChRandomParticleAlignment>());
    emitter.SetParticleVelocity(std::make_shared<Speed>());
    auto births=std::make_shared<Births>();
    births->collision=sys.GetCollisionSystem().get();
    emitter.RegisterAddBodyCallback(births);
    auto mix=std::make_shared<Mixture>();
    for(int i:{0,1}){
        auto sphere=std::make_shared<ChRandomShapeCreatorSpheres>();
        sphere->SetDiameterDistribution(std::make_shared<ChConstantDistribution>((i+2.)/32));
        sphere->SetDensityDistribution(std::make_shared<ChConstantDistribution>(2048));
        sphere->SetAddCollisionShape(true);
        sphere->SetAddVisualizationAsset(false);
        mix->AddFamily(sphere,1);
    }
    mix->Setup();
    mix->SetProbabilityMode(id?Mixture::MASS_PROBABILITY:Mixture::PARTICLE_PROBABILITY);
    emitter.SetParticleCreator(mix);
    ChParticleRemoverBox remover;
    remover.SetRemoveOutside(true);
    remover.SetBox(V(4,2,1),ChFrame<>());
    auto detector=std::make_shared<ChParticleEventFlowInRectangle>(2,1);
    detector->rectangle_csys=ChCoordsysd(V(0,0,.25),QUNIT);
    detector->margin=.125;
    auto traffic=std::make_shared<ChParticleProcessEventMassCount>();
    ChParticleProcessor processor;
    processor.SetEventTrigger(detector);
    processor.SetParticleEventProcessor(traffic);
    ChRandom::SetSeed(19);
    int removed=0,crossed=0;
    const double x[]={.5,-.5,1.375,.25,-.25,-1.375,.75,-.75};
    constexpr double dt=1./64;
    for(int step=1;step<=160;++step){
        emitter.EmitParticles(sys,dt,ChFrameMoving<>(V(x[emitter.GetTotCreatedParticles()%8],0,.375)));
        removed+=remover.ProcessParticles(sys);
        crossed+=processor.ProcessParticles(sys);
        sys.DoStepDynamics(dt);
        int count[2]={};
        double mass[2]={};
        for(auto body:sys.GetBodies()){
            if(body==tray) continue;
            int family=body->GetMass()>.5;
            ++count[family];
            mass[family]+=body->GetMass();
        }
        std::cout<<id<<','<<step<<','<<emitter.GetTotCreatedParticles()<<','<<emitter.GetTotCreatedMass()
                 <<','<<crossed<<','<<traffic->counted_mass<<','<<removed;
        for(int i:{0,1})std::cout<<','<<births->count[i]<<','<<births->mass[i]<<','<<count[i]<<','<<mass[i];
        xyz(tray->GetPos());xyz(tray->GetPosDt());xyz(tray->GetAngVelParent());
        xyz(tray->GetContactForce());xyz(tray->GetContactTorque());
        std::cout<<'\n';
    }
}
int main(){
    std::cout<<std::setprecision(17);
    run(0);
    run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/probe.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" >"$out/emitter-collector.csv"
