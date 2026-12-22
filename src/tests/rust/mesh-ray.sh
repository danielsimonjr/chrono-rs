#!/usr/bin/env bash
# bash mesh-ray.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Supply a Chrono_core shared build directory}")
mkdir -p "${2:?Supply an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Use the actual rotated cube and diagonal strip from the three original tests.
unit="$root/src/tests/unit_tests/collision/utest_COLL_bullet_rayhit.cpp"
{
sed '/^#include "gtest/d; /Lowest crossing/,$d' "$unit"
cat <<'CPP'
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include <iomanip>
#include <iostream>
using V=ChVector3d;
// Expose the protected overloads for the custom family filter cases.
struct FilterWorld : ChCollisionSystemBullet {
    using ChCollisionSystemBullet::RayHit;
};

void cast(ChSystemSMC& sys, int scene, V a, V b, int target=-1, short group=1, short mask=-1) {
    auto world=std::static_pointer_cast<ChCollisionSystemBullet>(sys.GetCollisionSystem());
    const auto& bodies=sys.GetBodies();
    ChCollisionSystem::ChRayhitResult r{};
    bool hit;
    if(scene==3) {
        auto filter=std::static_pointer_cast<FilterWorld>(world);
        hit=target<0 ? filter->RayHit(a,b,r,group,mask)
                     : filter->RayHit(a,b,bodies.at(target)->GetCollisionModel().get(),r,group,mask);
    } else {
        hit=target<0 ? world->RayHit(a,b,r)
                     : world->RayHit(a,b,bodies.at(target)->GetCollisionModel().get(),r);
    }
    auto print=[](V v) { std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z(); };
    std::cout<<scene<<','<<target<<','<<group<<','<<static_cast<unsigned short>(mask);
    print(a);
    print(b);
    if(hit) {
        auto it=std::find_if(bodies.begin(),bodies.end(),[&](auto body){return r.hitModel==body->GetCollisionModel().get();});
        if(it==bodies.end()) throw std::runtime_error("Unknown hit model");
        std::cout<<','<<(it-bodies.begin())<<','<<r.dist_factor;
        print(r.abs_hitPoint);
        print(r.abs_hitNormal);
    } else {
        std::cout<<",-1,0,0,0,0,0,0,0";
    }
    std::cout<<'\n';
}

void strip() {
CPP
sed -n '/^TEST(.*RayHitConnectedMeshSharedEdges)/,/^    sys.DoStepDynamics/{ /^TEST/d; p; }' "$unit"
cat <<'CPP'
    for(int i=0;i<=200;++i) {
        double x=-0.995+1.99*i/200;
        cast(sys,2,{x,x,1},{x,x,-1});
    }
}

int main() {
    std::cout<<std::setprecision(17);
    for(int k=0;k<2;++k){
        ChSystemSMC sys;
        AddCube(sys,k?.02:0,k?.005:0);
        for(int i=0;i<=160;++i){
            double x=-.2+.4*i/160;
            cast(sys,k,{x,.01,-.5},{x,.01,.5});
            cast(sys,k,{x,.01,-.5},{x,.01,.5},0);
        }
    }
    strip();
    ChSystemSMC sys;
    sys.SetCollisionSystem(std::make_shared<FilterWorld>());
    auto mat=std::make_shared<ChContactMaterialSMC>();
    for(int i=0;i<2;++i) {
        auto mesh=std::make_shared<ChTriangleMeshConnected>();
        mesh->GetCoordsVertices()={{0,0,0},{1,0,0},{0,1,0}};
        mesh->GetIndicesVertices()={{0,1,2}};
        auto model=std::make_shared<ChCollisionModel>();
        model->SetEnvelope(i?0:.03125);
        model->SetFamily(i);
        model->SetFamilyMask(i?3:1);
        model->AddShape(std::make_shared<ChCollisionShapeTriangleMesh>(mat,mesh,false,false,i?.125:.03125));
        auto body=std::make_shared<ChBody>();
        body->SetFixed(true);
        body->SetPos({0,0,double(i)});
        body->AddCollisionModel(model);
        body->EnableCollision(true);
        sys.AddBody(body);
    }
    sys.DoStepDynamics(.001);
    for(int target : {-1,0,1})
        for(short group : {1,2,4})
            for(short mask : {1,2,3})
                for(double x : {-.09375,-.03125,.25,1.04}) {
                    cast(sys,3,{x,.25,2},{x,.25,-1},target,group,mask);
                    cast(sys,3,{x,-.02,-1},{x,-.02,2},target,group,mask);
                }
    for(double x : {-.2,-.1,0.,.25,.75,1.04}){
        cast(sys,3,{x,.25,1},{x,.25,-1}); // origin within one layer
        cast(sys,3,{x,.25,2},{x,.25,1.125}); // endpoint
        cast(sys,3,{-1,x,1.0625},{2,x,1.0625}); // parallel
        cast(sys,3,{x,.25,2},{.25,x,-1}); // oblique
    }
}
CPP
} > "$out/ray.cpp"
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$out/ray.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/ray"
"$out/ray" > "$out/mesh-ray.csv"
