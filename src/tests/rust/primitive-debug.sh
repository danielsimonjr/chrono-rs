#!/usr/bin/env bash
# bash primitive-debug.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/primitive-debug.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Capture every line emitted by ChCollisionSystemBullet's primitive wireframes.
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include <iostream>
#include <iomanip>
using namespace chrono;
using V=ChVector3d;
struct Draw : ChCollisionSystem::VisualizationCallback {
    std::vector<double> lines;
    void DrawLine(const V& a,const V& b,const ChColor& c) override {
        lines.insert(lines.end(),{a.x(),a.y(),a.z(),b.x(),b.y(),b.z(),c.R,c.G,c.B});
    }
    double GetNormalScale() const override {return .25;}
};
void run(int kind, bool rotated) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto b=std::make_shared<ChBody>();
    b->SetFixed(rotated);
    if(rotated) {
        b->SetPos({1.25,-.75,2.5});
        b->SetRot({.8,.36,.48,0.});
    }
    auto m=std::make_shared<ChContactMaterialNSC>();
    switch(kind) {
        case 0: b->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(m,.37)); break;
        case 1: b->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(m,.74,.52,1.24)); break;
        case 2: b->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(m,.37,1.24)); break;
        case 3: b->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(m,.37,1.24)); break;
    }
    b->GetCollisionModel()->SetEnvelope(rotated?.015:0.);
    b->GetCollisionModel()->SetSafeMargin(.005);
    b->EnableCollision(true);
    sys.AddBody(b);
    auto draw=std::make_shared<Draw>();
    sys.GetCollisionSystem()->RegisterVisualizationCallback(draw);
    sys.ComputeCollisions();
    sys.GetCollisionSystem()->Visualize(ChCollisionSystem::VIS_Shapes);
    std::cout<<kind<<','<<rotated<<','<<draw->lines.size()/9;
    for(double x:draw->lines) std::cout<<','<<x;
    std::cout<<'\n';
}
int main(){
    std::cout<<std::setprecision(17);
    for(int kind=0;kind<4;++kind) for(bool rotated:{false,true}) run(kind,rotated);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/primitive-debug.csv"
