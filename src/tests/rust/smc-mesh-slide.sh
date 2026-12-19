#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash smc-mesh-slide.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# Compare sliding and rolling spheres crossing the diagonal seam of a swept triangle mesh.
# CSVs contain contact depths at the start of the step, world-space contact loads
# on the sphere and its post-step state. Torque origins differ as explained below.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt" | head -1; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
mode=${3:?Provide the unpacked Wasm directory or --checkout}
if [[ "$mode" == --checkout ]]; then
    js=$root/rust/web/chrono.mjs
    wasm=$root/target/wasm32-unknown-unknown/release/chrono_rs.wasm
else
    js=$mode/chrono.mjs
    wasm=$mode/chrono_rs.wasm
fi
cat > "$out/smc-mesh-slide.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;
struct Report : ChContactContainer::ReportContactCallback {
    int count=0;
    double dmin=1e100,dmax=-1e100;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&,
                         double d, double r, const ChVector3d&, const ChVector3d&,
                         ChContactable*, ChContactable*, int) override {
        if (!(d<0 && r==.1)) throw std::runtime_error("Unexpected Hertz support");
        ++count;
        dmin=std::min(dmin,d);
        dmax=std::max(dmax,d);
        return true;
    }
};

void trial(bool rolling, bool reverse) {
    ChSystemSMC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetGravitationalAcceleration({0,0,-10});
    if (!system.UsingMaterialProperties() || system.GetContactForceModel()!=ChSystemSMC::Hertz)
        throw std::runtime_error("Unexpected SMC defaults");
    // Default material friction is 0.6 and restitution is 0.4.
    auto material=std::make_shared<ChContactMaterialSMC>();
    auto mesh=std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices()={{0,0,0},{2,0,0},{0,2,0},{2,2,0}};
    mesh->GetIndicesVertices()={{0,1,2},{1,3,2}};
    auto floor=std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,true,false,1./32));
    floor->EnableCollision(true);
    auto ball=std::make_shared<ChBody>();
    ball->SetMass(2);
    ball->SetInertiaXX({.05,.05,.05});
    ball->SetPos({.75,1,.25+1./32-1./512});
    ball->SetPosDt({1.25,0,0});
    ball->SetAngVelParent({0,rolling?5.:0.,0});
    ball->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material,.25));
    ball->EnableCollision(true);
    system.AddBody(reverse?ball:floor);
    system.AddBody(reverse?floor:ball);
    auto xyz=[](const ChVector3d& v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
    for (int i=1; i<=400; ++i) {
        if (!system.DoStepDynamics(.001)) throw std::runtime_error("Integration failed");
        auto report=std::make_shared<Report>();
        system.GetContactContainer()->ReportAllContacts(report);
        if (report->count<1 || report->count>2) throw std::runtime_error("Unexpected support count");
        std::cout<<rolling<<','<<reverse<<','<<i<<','<<report->count
                 <<','<<report->dmin<<','<<report->dmax;
        xyz(ball->GetContactForce());
        xyz(ball->GetContactTorque());
        xyz(ball->GetPos());
        xyz(ball->GetPosDt());
        xyz(ball->GetAngVelParent());
        std::cout<<'\n';
    }
}

int main() {
    std::cout<<std::setprecision(17)<<"rolling,reverse,step,count,dmin,dmax,fx,fy,fz,tx,ty,tz,x,y,z,vx,vy,vz,wx,wy,wz\n";
    for(bool rolling:{false,true}) for(bool reverse:{false,true}) trial(rolling,reverse);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/smc-mesh-slide.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/smc-mesh-slide"
"$out/smc-mesh-slide" > "$out/smc-mesh-slide-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" "$(setting CH_USE_BULLET_DOUBLE)" <<'JS' | tee "$out/smc-mesh-slide-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out,precision]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const world=await createSystem(await readFile(wasm));
const mesh={vertices:[[0,0,0],[2,0,0],[0,2,0],[2,2,0]],triangles:[[0,1,2],[1,3,2]],sweepRadius:1/32};
const initial=[0.75,1,0.25+mesh.sweepRadius-1/512], dt=0.001;
const header="rolling,reverse,step,count,dmin,dmax,fx,fy,fz,tx,ty,tz,x,y,z,vx,vy,vz,wx,wy,wz";
const rows=[];
for (const rolling of [0,1]) for (const reverse of [0,1]) {
    world.reset([0,0,-10]);
    world.setHertz(true);
    world.setMeshContactMode("per-triangle");
    const floor=()=>world.addBody({fixed:true,mesh});
    const ball=()=>world.addBody({radius:0.25,mass:2,position:initial});
    const [ground,id]=reverse?[ball(),floor()].reverse():[floor(),ball()];
    world.setInertia(id,[0.05,0.05,0.05]);
    world.setVelocity(id,[1.25,0,0]);
    world.setAngularVelocity(id,[0,rolling?5:0,0]);
    let seamSteps=0;
    for (let step=1;step<=400;++step) {
        const hits=world.contacts();
        assert.ok(hits.length===1 || hits.length===2);
        if (hits.length===2) ++seamSteps;
        for (const hit of hits) assert.ok(hit.depth<0 && hit.effectiveRadius===0.1);
        const depths=hits.map(hit=>hit.depth);
        const before=world.state(id);
        world.step(dt);
        const {position,velocity,angularVelocity}=world.state(id);
        const {force,torque}=world.contactLoad(id);
        const reaction=world.contactLoad(ground).force;
        for (let j=0;j<3;++j) {
            assert.ok(Math.abs(force[j]+reaction[j])<1e-12);
            assert.ok(Math.abs(velocity[j]-before.velocity[j]-dt*(force[j]/2-(j===2?10:0)))<1e-12);
            assert.ok(Math.abs(angularVelocity[j]-before.angularVelocity[j]-dt*torque[j]/0.05)<1e-12);
        }
        rows.push([rolling,reverse,step,hits.length,Math.min(...depths),Math.max(...depths),
            ...force,...torque,...position,...velocity,...angularVelocity]);
    }
    const {position:[x,y]}=world.state(id);
    assert.ok(x+y>2 && seamSteps>0 && seamSteps<400);
    console.log({rolling,reverse,seamSteps,x,y});
}
await writeFile(out+"/smc-mesh-slide-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
const [first,...lines]=(await readFile(out+"/smc-mesh-slide-cpp.csv","utf8")).trim().split(/\r?\n/);
assert.equal(first,header);
const keys=header.split(",");
const ref=lines.map(line=>line.split(",").map(Number));
assert.equal(ref.length,rows.length);
let rawTorqueError=0;
for (const [i,row] of ref.entries()) {
    assert.equal(row.length,keys.length);
    assert.ok(row.every(Number.isFinite));
    // ChContactContainer::SumAllContactForces reports moments about the
    // updated COM. Rust uses the COM when contact was evaluated. Translate
    // the C++ moments back for comparison while retaining both raw CSVs.
    const before=row[2]===1?initial:ref[i-1].slice(12,15);
    const d=before.map((x,j)=>row[12+j]-x);
    const spin=row[2]===1?[0,row[0]?5:0,0]:ref[i-1].slice(18,21);
    for (let j=0;j<3;++j) {
        rawTorqueError=Math.max(rawTorqueError,Math.abs(row[9+j]-rows[i][9+j]));
        const a=(j+1)%3,b=(j+2)%3;
        row[9+j]+=d[a]*row[6+b]-d[b]*row[6+a];
        assert.ok(Math.abs(row[18+j]-spin[j]-dt*row[9+j]/0.05)<1e-12);
    }
}
const differences=keys.map((key,j)=>{
    const errors=rows.map((r,i)=>Math.abs(r[j]-ref[i][j]));
    const max=Math.max(...errors), i=errors.indexOf(max);
    return {key,max,rolling:ref[i][0],reverse:ref[i][1],step:ref[i][2],cpp:ref[i][j],wasm:rows[i][j]};
});
console.table(differences);
console.log({steps:rows.length,precision,rawTorqueError});
// Single-precision Bullet rounds moving witnesses. A small normal error
// near a triangle edge also affects slip velocity and tangential force.
const single=precision==="OFF";
for (const {key,max} of differences) {
    const tolerance=["rolling","reverse","step","count"].includes(key)?0:
        ["dmin","dmax"].includes(key)?(single?2e-7:1e-10):
        key.startsWith("f")?(single?0.01:1e-7):
        key.startsWith("t")?(single?1e-4:1e-8):
        key.startsWith("v") || key.startsWith("w")?(single?1e-5:1e-9):
        (single?5e-7:1e-10);
    assert.ok(max<=tolerance,key+" error "+max+" exceeds "+tolerance);
}
JS
