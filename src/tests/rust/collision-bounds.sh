#!/usr/bin/env bash
# bash collision-bounds.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/collision-bounds.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Each scene has six independently placed bodies in a fresh Bullet tree.
# scene, shape, envelope, safe margin, sweep, REF pose, local model bounds,
# Bullet world model bounds, complete broadphase bounds (min XYZ, max XYZ).
cat >"$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChSystemNSC.h"
using namespace chrono;
using V=ChVector3d;
void xyz(V v){ std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void box(ChAABB b){ xyz(b.min); xyz(b.max); }

void scene(int scene){
    ChSystemNSC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto mat=chrono_types::make_shared<ChContactMaterialNSC>();
    std::vector<std::shared_ptr<ChBody>> bodies;
    const double e[]={0.,1./64.,.0123,0.};
    const double m[]={0.,1./128.,.007,0.};
    const double s[]={0.,1./32.,.022,.04};
    for(int kind=0;kind<6;++kind){
        auto body=chrono_types::make_shared<ChBody>();
        auto model=chrono_types::make_shared<ChCollisionModel>();
        model->SetEnvelope(e[scene]);
        model->SetSafeMargin(m[scene]);
        model->SetFamily(3);
        model->DisallowCollisionsWith(3);
        switch(kind){
            case 0: model->AddShape(chrono_types::make_shared<ChCollisionShapeSphere>(mat,.31)); break;
            case 1: model->AddShape(chrono_types::make_shared<ChCollisionShapeBox>(mat,V(.53,.375,.628))); break;
            case 2: model->AddShape(chrono_types::make_shared<ChCollisionShapeCapsule>(mat,.21,.376)); break;
            case 3: model->AddShape(chrono_types::make_shared<ChCollisionShapeCylinder>(mat,.221,.628)); break;
            default: {
                auto mesh=chrono_types::make_shared<ChTriangleMeshConnected>();
                mesh->GetCoordsVertices()={V(-.75,.125,.25),V(.32,-.45,.39),V(.75,.125,-.4),V(.2,.55,.5),V(-3,4,9)};
                mesh->GetIndicesVertices().emplace_back(0,1,2);
                if(kind==5) mesh->GetIndicesVertices().emplace_back(0,2,3);
                model->AddShape(chrono_types::make_shared<ChCollisionShapeTriangleMesh>(mat,mesh,false,false,s[scene]));
                break;
            }
        }
        body->SetFixed(true);
        V p(0,0,0);
        p[kind/2]=(kind%2==0?-1:1)*2.;
        if(scene>=2) p=p*.1+V(.13,-.05,.41);
        body->SetPos(p);
        if(scene!=0) body->SetRot(QuatFromAngleZ(.2*(kind+1))*QuatFromAngleY(.43*scene));
        body->AddCollisionModel(model);
        body->EnableCollision(true);
        system.AddBody(body);
        bodies.push_back(body);
    }
    system.DoStepDynamics(.001);
    const auto world=system.GetCollisionSystem()->GetBoundingBox();
    for(int kind=0;kind<6;++kind){
        const auto& body=bodies[kind];
        const auto& model=body->GetCollisionModel();
        auto q=body->GetRot();
        std::cout << scene << ',' << kind << ',' << e[scene] << ',' << m[scene] << ',' << s[scene];
        xyz(body->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        box(model->GetBoundingBox(true)); box(model->GetBoundingBox(false)); box(world);
        std::cout << '\n';
    }
}

int main(){
    std::cout << std::setprecision(17);
    for(int i=0;i<4;i++) scene(i);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/collision-bounds.csv"
