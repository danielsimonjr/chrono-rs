#!/usr/bin/env bash
# bash mesh-vehicle-impact.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Supply a Chrono_core shared build directory}")
mkdir -p "${2:?Supply an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/impact.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/physics/ChSystemNSC.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace chrono;
using V=ChVector3d;

void print(V v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main(){
    int id=0;
    std::string path;
    std::cout << std::setprecision(17);
    while(std::getline(std::cin,path)) {
        auto mesh=ChTriangleMeshConnected::CreateFromWavefrontFile(path,true,true);
        if(!mesh) throw std::runtime_error("Could not open " + path);
        const auto& points=mesh->GetCoordsVertices();
        const auto& faces=mesh->GetIndicesVertices();
        auto area=[&](const auto& f){return ChTriangle::CalcArea(points[f[0]],points[f[1]],points[f[2]]);};
        auto big=std::max_element(faces.begin(),faces.end(),[&](auto a,auto b){return area(a)<area(b);});
        const auto& f=*big;
        V a=points[f[0]], b=points[f[1]], c=points[f[2]];
        V center=(a+b+c)/3;
        double radius=std::min(0.001,0.003*std::sqrt(area(f)));
        for(int k=0;k<4;++k) {
            ChSystemNSC sys;
            sys.SetMaxPenetrationRecoverySpeed(.01);
            sys.SetSolverType(ChSolver::Type::PSOR);
            sys.GetSolver()->AsIterative()->SetMaxIterations(50);
            sys.GetSolver()->AsIterative()->SetTolerance(0);
            sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            sys.SetGravitationalAcceleration(VNULL);
            auto material=std::make_shared<ChContactMaterialNSC>();
            material->SetFriction(.125f);
            material->SetRestitution(0);
            auto make=[&](auto surface,bool fixed) {
                auto body=std::make_shared<ChBody>();
                body->SetMass(2);
                body->SetInertiaXX({1,1,1});
                body->SetFixed(fixed);
                body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,surface,false,false,radius));
                body->GetCollisionModel()->SetEnvelope(0);
                body->EnableCollision(true);
                return body;
            };
            const V n=(b-a).Cross(c-a).GetNormalized()*(k%2?-1.:1.);
            const V x=(b-a).GetNormalized();
            const V y=n.Cross(x);
            const V p1=(x+4*n)*radius, p2=(y+4*n)*radius;
            auto probe=std::make_shared<ChTriangleMeshConnected>();
            probe->GetCoordsVertices()={VNULL,p1,p2};
            probe->GetIndicesVertices()={{0,1,2}};
            auto plate=make(mesh,true), tip=make(probe,false);
            const V pos=center+n*((k==3?2.5:1.5)*radius);
            const V vel=-n*.3+x*.02;
            tip->SetPos(pos); tip->SetPosDt(vel);
            sys.AddBody(k>=2?tip:plate);
            sys.AddBody(k>=2?plate:tip);
            const double dt=1./2048;
            if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
            std::cout<<id<<','<<k<<','<<(big-faces.begin())<<','<<radius;
            print(p1);print(p2);print(pos);print(vel);
            std::cout<<','<<sys.GetContactContainer()->GetNumContacts();
            print(tip->GetPos());print(tip->GetPosDt());print(tip->GetAngVelParent());
            print(tip->GetContactForce());
            std::cout << '\n';
        }
        ++id;
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/impact.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/impact"
cd "$root"
"$out/impact" < rust/tests/mesh-vehicles.txt > "$out/cpp.csv"
