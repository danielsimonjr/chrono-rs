#!/usr/bin/env bash
# bash mesh-manifolds.sh BUILD OUT [--debug]
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-manifolds.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# Manifold callback order, including child triangles and empty slots.
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <iostream>
#include <iomanip>
#include <map>
#include <stdexcept>
using namespace chrono;
using V=ChVector3d;

struct Events : ChCollisionSystem::BroadphaseCallback, ChCollisionSystem::NarrowphaseCallback {
    std::map<ChCollisionModel*,int> ids;
    struct Record { int a,b,points; };
    std::vector<Record> records;
    bool OnBroadphase(ChCollisionModel* a, ChCollisionModel* b) override {
        records.push_back({ids.at(a),ids.at(b),0});
        return true;
    }
    bool OnNarrowphase(ChCollisionInfo& c) override {
        auto& slot=records.back();
        if(slot.a!=ids.at(c.modelA)||slot.b!=ids.at(c.modelB)) throw std::runtime_error("callback order");
        ++slot.points;
        return false;
    }
};

struct Draw : ChCollisionSystem::VisualizationCallback {
    std::vector<double> lines;
    void DrawLine(const V& a,const V& b,const ChColor& c) override {
        lines.insert(lines.end(),{a.x(),a.y(),a.z(),b.x(),b.y(),b.z(),c.R,c.G,c.B});
    }
    double GetNormalScale() const override {return .25;}
};
void run(int mode, bool reverse, bool debug) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto events=std::make_shared<Events>();
    sys.GetCollisionSystem()->RegisterBroadphaseCallback(events);
    sys.GetCollisionSystem()->RegisterNarrowphaseCallback(events);
    auto mat=std::make_shared<ChContactMaterialNSC>();
    std::shared_ptr<ChBody> bodies[3];
    for (int i=0;i<3;++i) {
        const int role=reverse?2-i:i;
        auto b=bodies[role]=std::make_shared<ChBody>();
        b->SetFixed(role==0);
        if(mode==3 && role) {
            b->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(mat,.0625));
        } else {
            auto mesh=std::make_shared<ChTriangleMeshConnected>();
            if(role) {
                mesh->GetCoordsVertices()={{0,-.125,0},{0,.125,0},{.25,0,.25}};
                if(mode==2) mesh->GetCoordsVertices().push_back({-.25,0,.25});
            } else {
                mesh->GetCoordsVertices()={{-2,-2,0},{2,-2,0},{0,2,0}};
                if(mode>0) mesh->GetCoordsVertices()={{-2,-2,0},{2,-2,0},{2,2,0},{-2,2,0}};
            }
            mesh->GetIndicesVertices()={{0,1,2}};
            if(!role && mode>0) mesh->GetIndicesVertices().push_back({0,2,3});
            if(role && mode==2) mesh->GetIndicesVertices().push_back({1,0,3});
            b->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(mat,mesh,false,false,.0625));
        }
        b->GetCollisionModel()->SetEnvelope(0);
        b->EnableCollision(true);
        events->ids[b->GetCollisionModel().get()]=i;
        sys.AddBody(b);
    }
    auto draw=std::make_shared<Draw>();
    if(debug) sys.GetCollisionSystem()->RegisterVisualizationCallback(draw);
    for(int k=0;k<=(debug?4:32);++k){
        double x=(k<=16?k:32-k)*.125-1.;
        const double z[]={.1171875,.125,.12890625,.140625,.1875,.5,.125,.1171875};
        bodies[1]->SetPos({x,-.625,z[k%8]});
        bodies[2]->SetPos({-x,.625,z[(k+3)%8]});
        events->records.clear();
        sys.ComputeCollisions();
        if(debug){
            // The debug drawer ORs new nonzero flags into its mode.
            const int flags[]={4,2,0,1,4};
            draw->lines.clear();
            sys.GetCollisionSystem()->Visualize(flags[k]);
            std::cout<<mode<<','<<reverse<<','<<k<<','<<flags[k]<<','<<draw->lines.size()/9;
            for(double x:draw->lines) std::cout<<','<<x;
            std::cout<<'\n';
            continue;
        }
        std::cout<<mode<<','<<reverse<<','<<k<<','<<events->records.size();
        for(auto r:events->records) std::cout<<','<<r.a<<','<<r.b<<','<<r.points;
        std::cout<<'\n';
    }
}
int main(int argc,char** argv){
    std::cout<<std::setprecision(17);
    for(int mode=0;mode<(argc==2?3:4);++mode) for(bool reverse:{false,true}) run(mode,reverse,argc==2);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
case ${3:-} in
    '') "$tmp/reference" > "$out/mesh-manifolds.csv" ;;
    --debug) "$tmp/reference" --debug > "$out/mesh-debug.csv" ;;
    *) exit 2 ;;
esac
