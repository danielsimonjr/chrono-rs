#!/usr/bin/env bash
# bash primitive-ray.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/primitive-ray.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Rows: shape pose envelope margin position3 rotation4 ray from3 to3
#       hit fraction physical-point3 normal3. Misses use zero padding.
cat >"$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/physics/ChSystemNSC.h"
using namespace chrono;
using V=ChVector3d;
void xyz(V v){ std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

void scene(int kind,int pose,double envelope){
    ChSystemNSC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto body=chrono_types::make_shared<ChBody>();
    auto material=chrono_types::make_shared<ChContactMaterialNSC>();
    auto model=chrono_types::make_shared<ChCollisionModel>();
    const double margin=pose==0?0.:1./128.;
    model->SetEnvelope(envelope);
    model->SetSafeMargin(margin);
    switch(kind){
        case 0: model->AddShape(chrono_types::make_shared<ChCollisionShapeSphere>(material,.25)); break;
        case 1: model->AddShape(chrono_types::make_shared<ChCollisionShapeBox>(material,V(.5,.375,.625))); break;
        case 2: model->AddShape(chrono_types::make_shared<ChCollisionShapeCapsule>(material,.25,.375)); break;
        case 3: model->AddShape(chrono_types::make_shared<ChCollisionShapeCylinder>(material,.25,.625)); break;
    }
    body->SetFixed(true);
    body->SetPos(pose==0?VNULL:V(.625,-.375,.25));
    if(pose==1) body->SetRot(QuatFromAngleZ(.7)*QuatFromAngleY(.35));
    body->AddCollisionModel(model);
    body->EnableCollision(true);
    system.AddBody(body);
    system.DoStepDynamics(.001);
    const auto q=body->GetRot();
    int index=0;
    auto ray=[&](V a,V b){
        const auto from=body->TransformPointLocalToParent(a);
        const auto to=body->TransformPointLocalToParent(b);
        ChCollisionSystem::ChRayhitResult r;
        bool found=system.GetCollisionSystem()->RayHit(from,to,r);
        std::cout << kind << ',' << pose << ',' << envelope << ',' << margin;
        xyz(body->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << index++;
        xyz(from); xyz(to);
        if (found) {
            if(r.hitModel!=model.get()) throw std::runtime_error("Unexpected body");
            std::cout << ",1," << r.dist_factor;
            xyz(r.abs_hitPoint); xyz(r.abs_hitNormal);
        } else std::cout << ",0,0,0,0,0,0,0,0";
        std::cout << '\n';
    };
    ray(-VECT_X,VECT_X);
    ray(VECT_X,-VECT_X);
    ray(VECT_Z,-VECT_Z);
    ray(VNULL,VECT_Z);
    ray(VECT_X,VECT_X*.25);
    ray(VECT_X*.25,VNULL);
    ray(VECT_X*.25,VECT_X);
    ray(V(.75,.5,1.),V(-.25,-.25,-.5));
    ray(V(-.25,-.25,-.5),V(.75,.5,1.));
    ray(V(.25,.25,.25),V(.75,.75,.75));
    for(int j=-8;j<=8;++j){
        const double x=j/32.;
        ray(V(x,.0625,-1.),V(x,-.03125,1.));
    }
    for(double y:{.1875,.249,.25,.251,.26,.35})
        ray(V(-1.,y,0),V(1.,y,0));
}
int main(){
    std::cout << std::setprecision(17);
    for (int k=0;k<4;++k)
        for (int pose=0;pose<2;++pose)
            for(double e:{0.,1./64.}) scene(k,pose,e);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/primitive-ray.csv"
