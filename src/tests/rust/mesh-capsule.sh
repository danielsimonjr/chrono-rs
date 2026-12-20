#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash mesh-capsule.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Append --measure to quantify an older runtime without requiring parity.
# Isolated one-step NSC contacts. Report per-triangle Bullet manifolds,
# analytic segment witnesses, and impulse differences for parallel capsules.
# With Wasm, check the analytic and scalar modes independently against C++.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
if [[ ! -r "$build/lib/libChrono_core.so" || ! -r "$cache" ]]; then
    echo "Expected a shared Chrono_core build with CMakeCache.txt under $build" >&2
    exit 1
fi
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ -z "$eigen" ]]; then
    for inc in /usr/include/eigen3 /usr/local/include/eigen3; do
        if [[ -r "$inc/Eigen/Core" ]]; then eigen=$inc; break; fi
    done
fi
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    echo "Set EIGEN3_INCLUDE_DIR to the Eigen include directory used by Chrono_core" >&2
    exit 1
fi
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/mesh-capsule.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using V = ChVector3d;
constexpr double dt=1./64, radius=.25, half=.25;
struct Hit {double x, gap, effective; V meshPoint, capsulePoint, normal;};
struct Report : ChContactContainer::ReportContactCallback {
    ChBody* body;
    V center,axis;
    std::vector<Hit> hits;
    Report(ChBody* b,V p,V d):body(b),center(p),axis(d){}
    bool OnReportContact(const V& a,const V& b,const ChMatrix33<>& plane,
                         double distance,double curvature,const V&,const V&,
                         ChContactable* A,ChContactable* B,int) override {
        if(A!=body&&B!=body) throw std::runtime_error("wrong body");
        auto n=(B==body?1.:-1.)*plane.GetAxisX();
        auto p=B==body?a:b, q=B==body?b:a;
        hits.push_back({(q+radius*n-center).Dot(axis),distance,curvature,p,q,n});
        return true;
    }
};

struct Pose {const char* name; V point,normal; ChQuaternion<> rot; bool seam=false;};
void trial(const Pose& pose,bool reverse,double sweep,double em,double ec,double bare) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(8.);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver=sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material=std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0);
    auto mesh=std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices()={{0,0,0},{2,0,0},{0,2,0},{2,2,0}};
    mesh->GetIndicesVertices()={{0,1,2}};
    if(pose.seam) mesh->GetIndicesVertices().push_back({1,3,2});
    auto floor=std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,true,false,sweep));
    floor->GetCollisionModel()->SetEnvelope(em);
    floor->EnableCollision(true);
    auto body=std::make_shared<ChBody>();
    body->SetMass(2.);
    body->SetInertiaXX({1,1,1});
    const V axis=pose.rot.Rotate(VECT_Z);
    const double end=axis.Dot(pose.normal)*half;
    const V center=pose.point+(radius+bare)*pose.normal+end*axis;
    body->SetPos(center);
    body->SetRot(pose.rot);
    body->SetPosDt(-2*pose.normal);
    body->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(material,radius,2*half));
    body->GetCollisionModel()->SetEnvelope(ec);
    body->EnableCollision(true);
    sys.AddBody(reverse?body:floor);
    sys.AddBody(reverse?floor:body);
    if(!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
    auto report=std::make_shared<Report>(body.get(),center,axis);
    sys.GetContactContainer()->ReportAllContacts(report);
    auto& hits=report->hits;
    std::sort(hits.begin(),hits.end(),[](const Hit& a,const Hit& b){return a.x<b.x;});
    auto xyz=[](V v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
    std::cout<<pose.name<<','<<reverse<<','<<sweep<<','<<em<<','<<ec<<','<<bare<<','<<pose.seam;
    xyz(center); xyz(pose.normal); xyz(axis);
    std::cout<<','<<pose.rot.e0()<<','<<pose.rot.e1()<<','<<pose.rot.e2()<<','<<pose.rot.e3();
    std::cout<<','<<dt*body->GetContactForce().Dot(pose.normal)<<','<<body->GetPosDt().Dot(pose.normal);
    xyz(body->GetAngVelParent());
    std::cout<<','<<hits.size();
    for(const auto& hit:hits){
        std::cout<<','<<hit.x<<','<<hit.gap<<','<<hit.effective;
        xyz(hit.meshPoint); xyz(hit.capsulePoint); xyz(hit.normal);
    }
    std::cout<<'\n';
}

int main() {
    const ChQuaternion<> alongX(.5,.5,.5,.5),alongY(.5,-.5,-.5,-.5);
    std::cout<<std::setprecision(17)
        <<"pose,reverse,sweep,em,ec,bare,seam,cx,cy,cz,nx,ny,nz,ux,uy,uz,qw,qx,qy,qz,J,v,wx,wy,wz,count"
          ",repeatedPerHit(axial depth effective meshXYZ capsuleXYZ normalXYZ)\n";
    for(const auto& p:{
        Pose{"end",{.5,.5,0},VECT_Z,QUNIT},
        Pose{"back",{.5,.5,0},-VECT_Z,QUNIT},
        Pose{"end-seam",{1,1,0},VECT_Z,QUNIT,true},
        Pose{"parallel",{.5,.5,0},VECT_Z,alongX},
        Pose{"parallel-seam",{1,1,0},VECT_Z,alongX,true},
        Pose{"parallel-edge",{1,0,0},-VECT_Y,alongX},
        Pose{"overhang",{1,0,0},VECT_Z,alongY}
    }) for(bool reverse:{false,true})
        for(double sweep:{0.,1./32})
            for(int mode=0;mode<4;++mode)
                for(int k:{-5,-2,0,1,2,3,4,5,6,8})
                    trial(p,reverse,sweep,mode==1?1./64:mode==3?1./256:0.,
                          mode==2?1./64:mode==3?3./256:0.,k/128.);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/mesh-capsule.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-capsule"
"$out/mesh-capsule" > "$out/mesh-capsule.csv"
runtime=${3:-}
if [[ "$runtime" == --checkout ]]; then
    js=$root/rust/web/chrono.mjs
    wasm=$root/target/wasm32-unknown-unknown/release/chrono_rs.wasm
elif [[ -n "$runtime" ]]; then
    js=$runtime/chrono.mjs
    wasm=$runtime/chrono_rs.wasm
else
    js=
    wasm=
fi
node --input-type=module - "$out" "$js" "$wasm" "${4:-}" <<'JS' | tee "$out/mesh-capsule-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [out,js,wasm,mode]=process.argv.slice(2);
assert.ok(!mode||mode==="--measure");
const world=js && await (await import(pathToFileURL(js))).createSystem(await readFile(wasm));
const dt=1/64, radius=.25, half=.25;
const plus=(p,n,t)=>p.map((x,i)=>x+t*n[i]);
const dot=(p,n)=>p.reduce((s,x,i)=>s+x*n[i],0);
const distance=(a,b)=>Math.hypot(...plus(a,b,-1));
const cross=([x,y,z],[u,v,w])=>[y*w-z*v,z*u-x*w,x*v-y*u];
const lines=(await readFile(out+"/mesh-capsule.csv","utf8")).trim().split(/\r?\n/).slice(1);
const results=["pose,reverse,sweep,em,ec,bare,cppCount,wasmCount,cppAxial,wasmAxial,cppDepth,wasmDepth,cppJ,wasmJ,angularDifference"];
const scalarResults=["pose,reverse,sweep,em,ec,bare,cppCount,scalarCount,cppAxial,scalarAxial,cppDepth,scalarDepth,cppJ,scalarJ,speedDifference,angularDifference"];
const stats={}, max={}, failures={};
let scalarHits=0;
function check(key,value,tolerance,pose) {
    max[key]=Math.max(max[key]??0,value);
    if (!(value<=tolerance)) {
        failures[key]=(failures[key]??0)+1;
        if (!mode || key.startsWith("cpp")) assert.fail(key+" error "+value+" for "+pose);
    }
}
for(const line of lines){
    const [pose,...rest]=line.split(",");
    const x=rest.map(Number);
    assert.ok(x.every(Number.isFinite));
    const [reverse,sweep,em,ec,bare,seam]=x;
    const center=x.slice(6,9), n=x.slice(9,12), axis=x.slice(12,15), q=x.slice(15,19);
    const [J,speed]=x.slice(19,21), omega=x.slice(21,24), count=x[24];
    assert.equal(x.length,25+12*count);
    const gap=bare-sweep;
    const end=dot(axis,n);
    const active=gap<=em+ec;
    const key=stats[pose]??={cases:0,cpp:0,wasm:0,presence:0,multiplicity:0,maxImpulse:0,maxAngular:0};
    key.cases++;
    key.cpp+=count;
    assert.equal(count,active?1+seam:0,pose+" C++ triangle count");
    const ref=[];
    for(let i=25;i<x.length;i+=12){
        ref.push({t:x[i],depth:x[i+1],effectiveRadius:x[i+2],a:x.slice(i+3,i+6),b:x.slice(i+6,i+9),normal:x.slice(i+9,i+12)});
    }
    function validate(tag,hits,impulse,velocity,spin,tolerance) {
        for (const h of hits) {
            check(tag+"Gap",Math.abs(h.depth-gap),tolerance,pose);
            check(tag+"Radius",Math.abs(h.effectiveRadius-.1),1e-12,pose);
            check(tag+"Normal",distance(h.normal,n),tolerance,pose);
            check(tag+"Axis",end?Math.abs(h.t+end*half):Math.max(0,Math.abs(h.t)-half),tolerance,pose);
            const b=plus(plus(center,axis,h.t),n,-radius);
            check(tag+"Capsule",distance(h.b,b),tolerance,pose);
            check(tag+"Mesh",distance(h.a,plus(b,n,-gap)),tolerance,pose);
        }
        // Unit inertia and normal approach. The active contact or weighted
        // pair with smallest axial lever sets the effective inverse mass.
        const ts=hits.map(h=>h.t);
        const lever=ts.length?Math.max(Math.min(...ts),Math.min(0,Math.max(...ts))):0;
        const torque=plus([0,0,0],cross(axis,n),lever);
        const expected=ts.length?Math.max(0,2-gap/dt)/(.5+dot(torque,torque)):0;
        check(tag+"Impulse",Math.abs(impulse-expected),128*tolerance,pose);
        check(tag+"Speed",Math.abs(velocity+2-expected/2),128*tolerance,pose);
        check(tag+"Spin",distance(spin,torque.map(x=>x*expected)),128*tolerance,pose);
    }
    validate("cpp",ref,J,speed,omega,2e-6);
    if(!world) continue;
    function run(scalar) {
        world.reset();
        if(scalar) world.setMeshContactMode("scalar");
        world.setJointSolver("bb-contact");
        world.setNsc({friction:0,restitution:0,recovery:1,maxRecoverySpeed:8});
        const mesh={vertices:[[0,0,0],[2,0,0],[0,2,0],[2,2,0]],
            triangles:seam?[[0,1,2],[1,3,2]]:[[0,1,2]],sweepRadius:sweep};
        const floor=()=>world.addBody({fixed:true,mesh});
        const capsule=()=>world.addBody({mass:2,capsule:[radius,2*half],position:center});
        const [m,c]=reverse?[capsule(),floor()].reverse():[floor(),capsule()];
        world.setCollisionEnvelope(m,em);
        world.setCollisionEnvelope(c,ec);
        world.setOrientation(c,q);
        world.setInertia(c,[1,1,1]);
        world.setVelocity(c,n.map(x=>-2*x));
        const hits=world.contacts().map(h=>{
            const forward=h.b===c;
            const [a,b]=forward?[h.pointA,h.pointB]:[h.pointB,h.pointA];
            const normal=h.normal.map(v=>forward?v:-v);
            return {...h,normal,a,b,t:dot(plus(plus(b,normal,radius),center,-1),axis)};
        }).sort((a,b)=>a.t-b.t);
        world.step(dt);
        const state=world.state(c);
        const j=dt*dot(world.contactLoad(c).force,n);
        return {hits,state,j,floorImpulse:dt*dot(world.contactLoad(m).force,n)};
    }
    const {hits,state,j}=run(false);
    const w=distance(omega,state.angularVelocity);
    key.wasm+=hits.length;
    if (!!hits.length !== !!count) key.presence++;
    else if (hits.length!==count) key.multiplicity++;
    key.maxImpulse=Math.max(key.maxImpulse,Math.abs(j-J));
    key.maxAngular=Math.max(key.maxAngular,w);
    check("detection",Number(!!hits.length!==!!count),0,pose);
    validate("wasm",hits,j,dot(state.velocity,n),state.angularVelocity,1e-9);
    // Parallel contact has many valid witnesses. The coupled solver
    // must also match the one selected by Bullet for this body order.
    check("count",Math.abs(hits.length-count),0,pose);
    check("impulse",Math.abs(j-J),1e-5,pose);
    check("angularVelocity",w,1e-5,pose);
    for(let i=0;i<Math.min(ref.length,hits.length);i++) {
        check("meshWitness",distance(ref[i].a,hits[i].a),1e-6,pose);
        check("capsuleWitness",distance(ref[i].b,hits[i].b),1e-6,pose);
    }
    const axial=list=>list.map(h=>h.t).join(";");
    results.push([pose,reverse,sweep,em,ec,bare,count,hits.length,axial(ref),axial(hits),
        ref[0]?.depth??0,hits[0]?.depth??0,J,j,w].join(","));

    // Both runs use fresh bodies. Compare sorted axial witnesses because
    // seam contacts can come from either triangle in the dispatcher.
    if(mode && !world.setMeshContactMode) continue;
    const scalar=run(true);
    const label=[pose,reverse,sweep,em,ec,bare].join(",");
    scalarHits+=scalar.hits.length;
    check("scalarCount",Math.abs(scalar.hits.length-count),0,label);
    for(let i=0;i<Math.min(ref.length,scalar.hits.length);i++) {
        const a=ref[i], b=scalar.hits[i];
        check("scalarDepth",Math.abs(a.depth-b.depth),1e-12,label);
        check("scalarRadius",Math.abs(a.effectiveRadius-b.effectiveRadius),1e-12,label);
        check("scalarAxial",Math.abs(a.t-b.t),1e-12,label);
        check("scalarMesh",distance(a.a,b.a),1e-12,label);
        check("scalarCapsule",distance(a.b,b.b),1e-12,label);
        check("scalarNormal",distance(a.normal,b.normal),1e-12,label);
    }
    const dv=Math.abs(dot(scalar.state.velocity,n)-speed);
    const dw=distance(omega,scalar.state.angularVelocity);
    check("scalarImpulse",Math.abs(scalar.j-J),1e-9,label);
    check("scalarBalance",Math.abs(scalar.j+scalar.floorImpulse),1e-12,label);
    check("scalarSpeed",dv,1e-9,label);
    check("scalarSpin",dw,1e-9,label);
    scalarResults.push([pose,reverse,sweep,em,ec,bare,count,scalar.hits.length,
        axial(ref),axial(scalar.hits),ref[0]?.depth??0,scalar.hits[0]?.depth??0,
        J,scalar.j,dv,dw].join(","));
}
assert.equal(lines.length,1120);
if(world) await writeFile(out+"/mesh-capsule-comparison.csv",results.join("\n")+"\n");
if(scalarResults.length>1) {
    assert.equal(scalarResults.length,lines.length+1);
    await writeFile(out+"/mesh-capsule-scalar.csv",scalarResults.join("\n")+"\n");
    console.log({scalarCases:lines.length,scalarHits});
}
console.table(stats);
console.log({max,failures});
JS
