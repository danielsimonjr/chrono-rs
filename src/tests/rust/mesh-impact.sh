#!/usr/bin/env bash
# bash mesh-impact.sh BUILD OUT
# Prescribed ChBodyAuxRef motion, not a call to a Bullet time-of-impact solver.
# CSV trial, dt, two bodies (fixed, radius, COM xyz wxyz, v, omega, REF xyz wxyz),
# elapsed time, two face IDs, two COM poses at impact, A and B witnesses, A->B
# normal and vB-vA. On a miss time and IDs are -1, with zero output vectors.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-impact.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <random>
#include "sweep-motion.h"

#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystemNSC.h"

constexpr double dt=.25;
using V=ChVector3d;
using Q=ChQuaterniond;

struct Part {
    std::shared_ptr<ChBodyAuxRef> body;
    std::shared_ptr<ChTriangleMeshConnected> mesh;
    double radius;

    Motion motion(int id) const {
        Motion m;
        const auto& face=mesh->GetIndicesVertices()[id];
        for (int k=0;k<3;++k) {
            const V p=mesh->GetCoordsVertices()[face[k]];
            m.local[k]=body->GetFrameRefToCOM().TransformPointLocalToParent(p);
        }
        m.origin=body->GetPos();
        m.rotation=body->GetRot();
        m.travel=body->IsFixed()?VNULL:body->GetPosDt()*dt;
        m.spin=body->IsFixed()?VNULL:body->GetAngVelParent()*dt;
        return m;
    }
};

void print(V p){ std::cout<<','<<p.x()<<','<<p.y()<<','<<p.z(); }
void print(Q q){ std::cout<<','<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3(); }

V report(ChBodyAuxRef& body,const Motion& m,double t,const V& point){
    Q dq;
    dq.SetFromAngleAxis(m.spin.Length()*t,m.spin.GetNormalized());
    body.SetFrameCOMToAbs(ChFramed(m.origin+m.travel*t,dq*m.rotation));
    body.SetPosDt(m.travel/dt);
    body.SetAngVelParent(m.spin/dt);
    print(body.GetPos());
    print(body.GetRot());
    return body.PointSpeedLocalToParent(body.TransformPointParentToLocal(point));
}

int main() {
    std::cout<<std::setprecision(17);
    std::mt19937 rng(249);
    auto draw=[&](){return (int(rng()%513)-256)/256.;};
    auto vector=[&](){return V{draw(),draw(),draw()};};
    auto rotation=[&](){
        const V axis=vector().GetNormalized();
        Q q;
        q.SetFromAngleAxis(draw()*2.,axis);
        return q;
    };
    for (int trial=0;trial<48;) {
        ChSystemNSC system;
        auto part=[&](bool upper){
            auto body=std::make_shared<ChBodyAuxRef>();
            auto mesh=std::make_shared<ChTriangleMeshConnected>();
            mesh->GetCoordsVertices()={{-.5,-.25,.125},{.75,-.25,0},{-.5,.75,-.25},{.75,.75,.25}};
            mesh->GetIndicesVertices()={{0,1,2},{1,3,2}};
            const double radius=upper?1./16:1./32;
            const V ref=vector()*.25;
            body->SetFrameRefToCOM(ChFramed(ref,rotation()));
            const V origin{draw()/4,draw()/4,upper?2.:0.};
            body->SetFrameCOMToAbs(ChFramed(origin,rotation()));
            body->SetFixed(!upper && trial%3==0);
            body->SetPosDt({draw()*4,draw()*4,upper?-16.:draw()*2});
            body->SetAngVelParent(vector()*16.);
            auto mat=std::make_shared<ChContactMaterialNSC>();
            body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(mat,mesh,false,false,radius));
            body->EnableCollision(true);
            system.AddBody(body);
            return Part{body,mesh,radius};
        };
        const Part a=part(false),b=part(true);
        double earliest=2.,next=2.;
        int ia=-1,ib=-1;
        for(int i=0;i<2;++i) for(int j=0;j<2;++j){
            const double t=first(a.motion(i),b.motion(j),a.radius+b.radius);
            if (t<0) continue;
            if (t<earliest) {
                next=earliest;
                earliest=t;
                ia=i;
                ib=j;
            } else next=std::min(next,t);
        }
        // Keep isolated entrances from separated poses. Initial overlap and
        // ties have separate analytic regressions.
        if (earliest==0. || (ia>=0 && next-earliest<1e-8)) continue;
        std::cout<<trial++<<','<<dt;
        for (auto p : {a,b}) {
            const auto& body=*p.body;
            std::cout<<','<<body.IsFixed()<<','<<p.radius;
            print(body.GetPos());
            print(body.GetRot());
            print(body.GetPosDt());
            print(body.GetAngVelParent());
            print(body.GetFrameRefToCOM().GetPos());
            print(body.GetFrameRefToCOM().GetRot());
        }
        std::cout<<','<<(ia<0?-1.:earliest*dt)<<','<<ia<<','<<ib;
        if (ia<0) {
            for(int k=0;k<26;++k) std::cout<<",0";
        } else {
            auto ma=a.motion(ia),mb=b.motion(ib);
            V pa,pb;
            const double d=distance(ma.at(earliest),mb.at(earliest),&pa,&pb);
            if (std::abs(d-a.radius-b.radius)>1e-10) throw std::runtime_error("witness gap "+std::to_string(d)+" at "+std::to_string(earliest));
            const auto normal=(pb-pa)/d;
            pa+=normal*a.radius;
            pb-=normal*b.radius;
            const auto va=report(*a.body,ma,earliest,pa);
            const auto vb=report(*b.body,mb,earliest,pb);
            print(pa); print(pb); print(normal); print(vb-va);
        }
        std::cout<<'\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$(dirname "$0")" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/mesh-impact.csv"
