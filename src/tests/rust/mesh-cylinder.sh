#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash mesh-cylinder.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Use --checkout as the runtime directory for a release build under target.
# Append --measure to collect Wasm failures on an older runtime.
#
# One 2 kg cylinder against one or two fixed connected triangles. Compare
# sharp edges with a 0.01 m safe margin that rounds the edges. Older
# runtimes without setMeshCylinderMargin use a sharp cylinder for both runs.
# Check each model against analytic geometry. Bullet GJK/EPA can miss
# contacts, and changing the support point on a flat face changes the
# angular impulse. Report these differences by C++ safe margin.
# The reference solver can approximate a curved witness or produce an
# ambiguous normal where cores touch. Record those deviations separately
# from the geometric and momentum invariants of the actual contact.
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
cat > "$out/mesh-cylinder.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using V = ChVector3d;
constexpr double dt=1./64;
constexpr double radius=.1875, half=.25;
struct Hit {double gap, effective; V meshPoint, cylinderPoint, normal;};
struct Report : ChContactContainer::ReportContactCallback {
    ChBody* body;
    std::vector<Hit> hits;
    explicit Report(ChBody* b):body(b){}
    bool OnReportContact(const V& a,const V& b,const ChMatrix33<>& plane,
                         double distance,double curvature,const V&,const V&,
                         ChContactable* A,ChContactable* B,int) override {
        if(A!=body&&B!=body) throw std::runtime_error("wrong body");
        auto n=(B==body?1.:-1.)*plane.GetAxisX();
        auto p=B==body?a:b, q=B==body?b:a;
        hits.push_back({distance,curvature,p,q,n});
        return true;
    }
};

struct Pose {const char* name; V point,normal; ChQuaternion<> rot; bool seam=false;};
void trial(const Pose& pose,bool reverse,double sweep,double em,double ec,double bare,double margin) {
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
    const V d=pose.rot.RotateBack(pose.normal);
    const double support=std::hypot(d.x(),d.y())*radius+std::abs(d.z())*half;
    const V center=pose.point+(support+bare)*pose.normal;
    body->SetPos(center);
    body->SetRot(pose.rot);
    body->SetPosDt(-2*pose.normal);
    body->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material,radius,2*half));
    body->GetCollisionModel()->SetSafeMargin(margin);
    body->GetCollisionModel()->SetEnvelope(ec);
    body->EnableCollision(true);
    sys.AddBody(reverse?body:floor);
    sys.AddBody(reverse?floor:body);
    if(!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
    auto report=std::make_shared<Report>(body.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    const auto& hits=report->hits;
    auto xyz=[](V v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
    std::cout<<pose.name<<','<<reverse<<','<<sweep<<','<<em<<','<<ec<<','<<bare<<','<<pose.seam<<','<<margin;
    xyz(center); xyz(pose.normal);
    std::cout<<','<<pose.rot.e0()<<','<<pose.rot.e1()<<','<<pose.rot.e2()<<','<<pose.rot.e3();
    std::cout<<','<<dt*body->GetContactForce().Dot(pose.normal)<<','<<body->GetPosDt().Dot(pose.normal);
    xyz(body->GetAngVelParent());
    std::cout<<','<<hits.size();
    for(const auto& hit:hits){
        std::cout<<','<<hit.gap<<','<<hit.effective;
        xyz(hit.meshPoint); xyz(hit.cylinderPoint); xyz(hit.normal);
    }
    std::cout<<'\n';
}

int main() {
    const ChQuaternion<> alongX(.5,.5,.5,.5);
    const auto tilt=QuatFromAngleY(.52);
    const auto tip=QuatFromAngleZ(.27)*QuatFromAngleY(.42)*QuatFromAngleX(.31);
    std::cout<<std::setprecision(17)
        <<"pose,reverse,sweep,em,ec,bare,seam,margin,cx,cy,cz,nx,ny,nz,qw,qx,qy,qz,J,v,wx,wy,wz,count"
          ",repeatedPerHit(depth effective meshXYZ cylinderXYZ normalXYZ)\n";
    for(const auto& p:{
        Pose{"flat",{.5,.5,0},VECT_Z,QUNIT},
        Pose{"back",{.5,.5,0},-VECT_Z,QUNIT},
        Pose{"seam",{1,1,0},VECT_Z,QUNIT,true},
        Pose{"parallel",{.5,.5,0},VECT_Z,alongX},
        Pose{"parallel-seam",{1,1,0},VECT_Z,alongX,true},
        Pose{"tilt",{.5,.5,0},VECT_Z,tilt},
        Pose{"oblique",{.5,.5,0},VECT_Z,tip},
        Pose{"parallel-edge",{1,0,0},-VECT_Y,alongX},
        Pose{"overhang",{1,0,0},VECT_Z,QUNIT}
    }) for(bool reverse:{false,true})
        for(double sweep:{0.,1./32}) for(double margin:{0.,.01})
            for(int mode=0;mode<4;++mode)
                for(int k:{-5,-2,0,1,2,3,4,5,6,8})
                    trial(p,reverse,sweep,mode==1?1./64:mode==3?1./256:0.,
                          mode==2?1./64:mode==3?3./256:0.,k/128.,margin);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/mesh-cylinder.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-cylinder"
"$out/mesh-cylinder" > "$out/mesh-cylinder.csv"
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
node --input-type=module - "$out" "$js" "$wasm" "${4:-}" <<'JS' | tee "$out/mesh-cylinder-summary.txt"
import assert from "node:assert/strict";
import {readFile,writeFile} from "node:fs/promises";
import {pathToFileURL} from "node:url";
const [out,js,wasm,mode]=process.argv.slice(2);
assert.ok(!mode||mode==="--measure");
const world=js && await (await import(pathToFileURL(js))).createSystem(await readFile(wasm));
const canRound=typeof world?.setMeshCylinderMargin==="function";
const dt=1/64, radius=.1875, half=.25;
const plus=(a,b,s=1)=>a.map((v,i)=>v+s*b[i]);
const dot=(a,b)=>a.reduce((v,t,i)=>v+t*b[i],0);
const cross=([a,b,c],[u,v,w])=>[b*w-c*v,c*u-a*w,a*v-b*u];
const norm=a=>Math.hypot(...a);
const distance=(a,b)=>norm(plus(a,b,-1));
function unrotate(q,n) {
    const u=q.slice(1), t=cross(u,n);
    return plus(plus(n,t,-2*q[0]),cross(u,t),2);
}
const rows=(await readFile(out+"/mesh-cylinder.csv","utf8")).trim().split(/\r?\n/).slice(1);
assert.equal(rows.length,2880);
const csv=["pose,reverse,sweep,em,ec,bare,cppMargin,wasmMargin,cppTarget,wasmTarget,cppCount,wasmCount,cppGap,wasmGap,cppJ,wasmJ,deltaJ,deltaSpeed,deltaSpin,deltaNormal,deltaGap,cppMesh,wasmMesh,cppCylinder,wasmCylinder,cppNormals,wasmNormals,cppSpin,wasmSpin"];
const margins={},poses={},order={},previous=new Map(),max={},failures={};
const checked={offCutoff:0,thresholdBand:0,parallelWitnesses:0,rimWitnesses:0};
const bulletDeviations={};
function compareReference(key,error,threshold) {
    const s=bulletDeviations[key]??={samples:0,above:0,threshold,max:0};
    s.samples++;
    if(error>threshold) s.above++;
    s.max=Math.max(s.max,error);
}
function check(key,value,tolerance,label) {
    max[key]=Math.max(max[key]??0,value);
    if(!(value<=tolerance)) {
        failures[key]=(failures[key]??0)+1;
        if(!mode||key.startsWith("cpp")) assert.fail(label+" "+key+" error "+value);
    }
}
for(const line of rows){
    const [pose,...rest]=line.split(",");
    const x=rest.map(Number);
    assert.ok(x.every(Number.isFinite));
    const [reverse,sweep,em,ec,bare,seam,margin]=x;
    const center=x.slice(7,10), n=x.slice(10,13), q=x.slice(13,17);
    const [J,speed]=x.slice(17,19), omega=x.slice(19,22), count=x[22];
    assert.equal(x.length,23+11*count);
    assert.ok(count<=1+seam);
    const label=[pose,reverse,sweep,em,ec,bare,margin].join("/");
    // Independently check the C++ placement using the cylinder support in
    // direction n. Bullet shrinks both the radius and the half-height
    // by the safe margin then adds that radius back isotropically.
    const [dx,dy,dz]=unrotate(q,n);
    const radial=Math.hypot(dx,dy), axial=Math.abs(dz);
    const parallel=Math.max(radial,axial)>1-1e-12;
    const gap=bare-sweep, cutoff=em+ec;
    check("cppPlacement",Math.abs(dot(center,n)-radial*radius-axial*half-bare),1e-12,label);
    const wasmMargin=canRound?margin:0;
    const rounding=radial+axial-1;
    const cppTarget=gap+margin*rounding;
    const wasmTarget=gap+wasmMargin*rounding;
    const ref=[];
    for(let i=23;i<x.length;i+=11) {
        ref.push({depth:x[i],effectiveRadius:x[i+1],a:x.slice(i+2,i+5),b:x.slice(i+5,i+8),normal:x.slice(i+8,i+11)});
    }
    ref.sort((a,b)=>a.depth-b.depth);
    function validate(tag,hits,impulse,velocity,spin) {
        const cpp=tag==="cpp";
        const m=cpp?margin:wasmMargin;
        check(tag+"Momentum",Math.abs(velocity+2-impulse/2),1e-8,label);
        for(const h of hits) {
            if(cpp) compareReference("gap",Math.abs(h.depth-cppTarget),1e-4);
            else check("wasmGap",Math.abs(h.depth-wasmTarget),1e-9,label);
            check(tag+"Radius",Math.abs(h.effectiveRadius-.1),1e-12,label);
            check(tag+"Unit",Math.abs(norm(h.normal)-1),1e-9,label);
            check(tag+"Witness",distance(h.b,plus(h.a,h.normal,h.depth)),cpp?1e-5:1e-9,label);
            // For separate cores, undo the sweep and rounding. Verify a
            // point on the finite triangle and on the physical cylinder.
            if(cpp) compareReference("normal",distance(h.normal,n),1e-3);
            if(bare>0) {
                if(!cpp) {
                    if(parallel) checked.parallelWitnesses++;
                    else checked.rimWitnesses++;
                    check("wasmNormal",distance(h.normal,n),1e-9,label);
                }
                const [u,v,z]=plus(h.a,h.normal,-sweep);
                const outside=Math.max(Math.abs(z),-u,-v,u-2,v-2,seam?0:u+v-2);
                check(tag+"Triangle",outside,cpp?1e-6:1e-9,label);
                const core=unrotate(q,plus(plus(h.b,h.normal,m),center,-1));
                const error=Math.max(Math.hypot(core[0],core[1])-radius+m,Math.abs(core[2])-half+m);
                if(cpp) compareReference("cylinder",Math.abs(error),1e-6);
                else check("wasmCylinder",Math.abs(error),1e-9,label);
                if(!cpp) check("wasmSupport",Math.abs(dot(h.b,n)-wasmTarget-sweep),1e-9,label);
            }
        }
        if(!hits.length) {
            check(tag+"Empty",Math.abs(impulse)+norm(spin),1e-9,label);
        } else if(hits.length===1) {
            // The cylinder has unit principal inertia and starts with zero spin.
            const {normal,b,depth}=hits[0];
            const lever=cross(plus(b,center,-1),normal);
            const expected=Math.max(0,2*dot(normal,n)-depth/dt)/(.5+dot(lever,lever));
            check(tag+"Impulse",Math.abs(impulse-expected*dot(normal,n)),cpp?1e-5:1e-8,label);
            check(tag+"Spin",distance(spin,lever.map(v=>v*expected)),cpp?1e-5:1e-8,label);
        }
    }
    if(cppTarget!==cutoff) compareReference("nominalPresence",Number(!!count!==(cppTarget<cutoff)),0);
    validate("cpp",ref,J,speed,omega);
    const key=[pose,sweep,em,ec,bare,margin].join("/");
    if(!reverse) previous.set(key,{count,J,omega});
    else {
        const other=previous.get(key);
        const s=order[margin]??={pairs:0,countMismatch:0,maxDeltaJ:0,maxDeltaSpin:0};
        s.pairs++;
        s.countMismatch+=Number(other.count!==count);
        s.maxDeltaJ=Math.max(s.maxDeltaJ,Math.abs(J-other.J));
        s.maxDeltaSpin=Math.max(s.maxDeltaSpin,distance(omega,other.omega));
    }
    if(!world) continue;
    world.reset([0,0,0]);
    world.setJointSolver("bb-contact");
    world.setNsc({friction:0,restitution:0,recovery:1,maxRecoverySpeed:8});
    const mesh={vertices:[[0,0,0],[2,0,0],[0,2,0],[2,2,0]],
        triangles:seam?[[0,1,2],[1,3,2]]:[[0,1,2]],sweepRadius:sweep};
    const floor=()=>world.addBody({fixed:true,mesh});
    const cylinder=()=>world.addBody({mass:2,cylinder:[radius,2*half],position:center});
    const [m,c]=reverse?[cylinder(),floor()].reverse():[floor(),cylinder()];
    world.setCollisionEnvelope(m,em);
    world.setCollisionEnvelope(c,ec);
    if(canRound) {
        world.setMeshCylinderMargin(c,margin);
        assert.equal(world.meshCylinderMargin(c),margin);
    }
    world.setOrientation(c,q);
    world.setInertia(c,[1,1,1]);
    world.setVelocity(c,n.map(v=>-2*v));
    const hits=world.contacts().map(h=>{
        const forward=h.b===c;
        const [a,b]=forward?[h.pointA,h.pointB]:[h.pointB,h.pointA];
        const normal=h.normal.map(v=>forward?v:-v);
        return {...h,normal,a,b};
    }).sort((a,b)=>a.depth-b.depth);
    world.step(dt);
    const state=world.state(c);
    const j=dt*dot(world.contactLoad(c).force,n), v=dot(state.velocity,n);
    const w=distance(omega,state.angularVelocity);
    // A rotated AABB may admit contacts just beyond the envelope sum
    // up to Bullet's relative contact breaking threshold. The only
    // cases here in that band are eight tilted rims whose bounds
    // reach the triangle. Keep exact cutoff ties as diagnostics.
    const extra=.3*Math.min(sweep+em,wasmMargin+ec);
    if(wasmTarget!==cutoff) {
        checked.offCutoff++;
        const inBand=wasmTarget>cutoff && wasmTarget<=cutoff+extra;
        if(inBand) checked.thresholdBand++;
        const active=wasmTarget<cutoff || inBand;
        check("wasmDetection",Number(!!hits.length!==active),0,label);
        if(active) check("wasmCount",Math.abs(hits.length-(1+seam)),0,label);
    }
    validate("wasm",hits,j,v,state.angularVelocity);
    const both=ref.length&&hits.length;
    const depth=both?Math.abs(ref[0].depth-hits[0].depth):"";
    for(const [table,name] of [[margins,margin],[poses,pose+" m="+margin]]) {
        const s=table[name]??={cases:0,cppHits:0,wasmHits:0,cppOnly:0,wasmOnly:0,atCutoff:0,
            both:0,countMismatch:0,maxGap:0,matchedJ:0,maxJ:0,maxSpin:0};
        s.cases++;
        s.cppHits+=count;
        s.wasmHits+=hits.length;
        if(!!count!==!!hits.length) {
            if(count) s.cppOnly++; else s.wasmOnly++;
            if(wasmTarget===cutoff) s.atCutoff++;
        } else if(both) {
            s.both++;
            if(count!==hits.length) s.countMismatch++;
            s.maxGap=Math.max(s.maxGap,depth);
            s.matchedJ=Math.max(s.matchedJ,Math.abs(j-J));
        }
        s.maxJ=Math.max(s.maxJ,Math.abs(j-J));
        s.maxSpin=Math.max(s.maxSpin,w);
    }
    const component=(list,k)=>list.map(h=>h[k].join(" ")).join(";");
    csv.push([pose,reverse,sweep,em,ec,bare,margin,wasmMargin,cppTarget,wasmTarget,count,hits.length,ref[0]?.depth,hits[0]?.depth,J,j,
        Math.abs(j-J),Math.abs(v-speed),w,both?distance(ref[0].normal,hits[0].normal):"",depth,
        component(ref,"a"),component(hits,"a"),component(ref,"b"),component(hits,"b"),
        component(ref,"normal"),component(hits,"normal"),omega.join(" "),state.angularVelocity.join(" ")].join(","));
}
console.log("C++ insertion order differences by cylinder safe margin");
console.table(order);
if(world) {
    // 9 poses x 32 combinations have bare - sweep == cutoff. When
    // the cylinder is rounded, 2 tilted poses x 16 of those move outside it.
    assert.equal(checked.offCutoff,2592+(canRound?32:0));
    assert.equal(checked.thresholdBand,canRound?8:0);
    assert.ok(checked.parallelWitnesses>0 && checked.rimWitnesses>0);
    await writeFile(out+"/mesh-cylinder-comparison.csv",csv.join("\n")+"\n");
    console.log(canRound?"Wasm uses the C++ cylinder safe margin":"Wasm uses sharp cylinders throughout");
    console.log("C++ and Wasm differences by pose and cylinder safe margin");
    console.table(poses);
    console.table(margins);
}
console.log("C++ deviations from ideal geometry");
console.table(bulletDeviations);
console.log({checked,max,failures});
JS
