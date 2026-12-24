#!/usr/bin/env bash
# bash collision-proximities.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/collision-proximities.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Retained and freshly populated trees at identical poses.
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChProximityContainer.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <iostream>
#include <map>
#include <stdexcept>
using namespace chrono;
using V=ChVector3d;
using Pair=std::pair<ChCollisionModel*,ChCollisionModel*>;
struct Watch : ChProximityContainer::AddProximityCallback, ChProximityContainer::ReportProximityCallback {
    std::vector<std::pair<const ChCollisionModel*,const ChCollisionModel*>> added;
    size_t visited=0;
    void OnAddProximity(const ChCollisionModel& a,const ChCollisionModel& b) override {
        added.emplace_back(&a,&b);
    }
    bool OnReportProximity(ChCollisionModel* a,ChCollisionModel* b) override {
        auto [first,second]=added.at(visited++);
        if(first!=a||second!=b) throw std::runtime_error("Different callback order");
        return visited<2;
    }
};
struct Pairs : ChProximityContainer {
    std::vector<Pair> models;
    Watch watch;
    Pairs(){RegisterAddProximityCallback(&watch);}
    std::map<ChCollisionModel*,int> ids;
    std::vector<std::pair<int,int>> pairs;
    void RemoveAllProximities() override { pairs.clear();models.clear();watch.added.clear();watch.visited=0; }
    int GetNproximities() const override {return int(pairs.size());}
    void AddProximity(ChCollisionModel* a,ChCollisionModel* b) override {
        if(add_proximity_callback) add_proximity_callback->OnAddProximity(*a,*b);
        models.emplace_back(a,b);
        pairs.emplace_back(ids.at(a),ids.at(b));
    }
    void ReportAllProximities(ReportProximityCallback* f) override {
        for(auto [a,b]:models) if(!f->OnReportProximity(a,b)) break;
    }
};
struct Scene {
    ChSystemNSC sys;
    Pairs found;
    Scene(int mask,int step){
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        auto mat=std::make_shared<ChContactMaterialNSC>();
        for(int i=0;i<8;++i){
            auto b=std::make_shared<ChBody>();
            b->SetFixed(i%3!=0);
            if(i==2){sys.AddBody(b);continue;}
            auto m=std::make_shared<ChCollisionModel>();
            m->SetSafeMargin(0);
            m->SetEnvelope(i%2?.015625:0);
            m->SetFamily(i%3);
            m->SetFamilyMask(i==4 ? mask : i==7 ? 5 : 7);
            if(i==0||i==6){
                auto mesh=std::make_shared<ChTriangleMeshConnected>();
                mesh->GetCoordsVertices()={{-.5,-.25,0},{.5,-.25,0},{.5,.25,0},{-.5,.25,0}};
                mesh->GetIndicesVertices()={{0,1,2},{0,2,3}};
                m->AddShape(std::make_shared<ChCollisionShapeTriangleMesh>(mat,mesh,false,false,.0625));
            }else if(i==1) m->AddShape(std::make_shared<ChCollisionShapeBox>(mat,V(.75,.5,.5)));
            else if(i==3) m->AddShape(std::make_shared<ChCollisionShapeCapsule>(mat,.1875,.625));
            else if(i==5) m->AddShape(std::make_shared<ChCollisionShapeCylinder>(mat,.3125,.5));
            else m->AddShape(std::make_shared<ChCollisionShapeSphere>(mat,.375));
            found.ids.emplace(m.get(),i);
            b->SetPos(pos(i,step));
            b->AddCollisionModel(m);
            b->EnableCollision(true);
            sys.AddBody(b);
        }
    }
    static V pos(int i,int k) {
        double x=-1.+(k<=16?k:32-k)*.125;
        switch(i){
            case 0:return {x,0,0};
            case 1:return {-.5,0,.125};
            case 3:return {.125,-.25,.25};
            case 4:return {0,.25,.125};
            case 5:return {.625,.25,0};
            case 6:return {-.5*x,0,.25};
            default:return {.75,-.375,.125};
        }
    }
    void sample(int mode,int k,int mask){
        if(mode==1){
            for(int i:{0,6}) sys.GetBodies().at(i)->SetPos(pos(i,k));
            auto model=sys.GetBodies().at(4)->GetCollisionModel();
            if(model->GetFamilyMask()!=mask) model->SetFamilyMask(mask);
        }
        sys.ComputeCollisions();
        sys.GetCollisionSystem()->ReportProximities(&found);
        found.ReportAllProximities(&found.watch);
        if(found.watch.added.size()!=found.pairs.size()||found.watch.visited!=std::min<size_t>(2,found.pairs.size()))
            throw std::runtime_error("Unexpected callback count");
        std::cout<<mode<<','<<k<<','<<mask<<','<<found.GetNproximities();
        for(auto [i,j]:found.pairs) std::cout<<','<<i<<','<<j;
        std::cout<<'\n';
    }
};
int main(){
    Scene retained(7,0);
    for(int k=0;k<=32;++k){
        const int mask=k<6?7:k<12?1:k<19?0:k<25?5:7;
        Scene fresh(mask,k);
        fresh.sample(0,k,mask);
        retained.sample(1,k,mask);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/collision-proximities.csv"
