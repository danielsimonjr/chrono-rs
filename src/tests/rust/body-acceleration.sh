#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash body-acceleration.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# ChFrameMoving queries after each integration step, with and without speed limits.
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
cat > "$out/body-acceleration.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;
void trial(bool limited) {
    ChSystemSMC system;
    system.SetGravitationalAcceleration({0,0,-2});
    auto body=std::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX({2,3,4});
    body->SetRot({.8,0,.6,0});
    body->SetPos({1,-2,.5});
    body->SetPosDt({.5,-.25,1});
    body->SetAngVelParent({1.4,-2.2,3.6});
    body->SetLimitSpeed(limited);
    body->SetMaxLinVel(1);
    body->SetMaxAngVel(3);
    system.AddBody(body);
    auto slot=body->AddAccumulator();
    body->AccumulateForce(slot,{8,-6,12},body->GetPos(),false);
    body->AccumulateTorque(slot,{3,-2,9},true);

    // The moving-point queries use independent local and world samples.
    const ChVector3d p(.25,-.5,1), v(-.5,.75,.25), a(1,2,-.5);
    const ChVector3d P(.5,-1,1), V(.25,.75,-1), A(-2,1,3);
    auto xyz=[](const ChVector3d& u){std::cout<<','<<u.x()<<','<<u.y()<<','<<u.z();};
    for (int step=1; step<=400; ++step) {
        if (!system.DoStepDynamics(.002)) throw std::runtime_error("Integration failed");
        std::cout<<limited<<','<<step;
        xyz(body->GetPosDt2());
        xyz(body->GetAngAccParent());
        xyz(body->PointSpeedLocalToParent(p));
        xyz(body->PointSpeedLocalToParent(p,v));
        xyz(body->PointSpeedParentToLocal(P,V));
        xyz(body->PointAccelerationLocalToParent(p));
        xyz(body->PointAccelerationLocalToParent(body->TransformPointParentToLocal(P)));
        xyz(body->PointAccelerationLocalToParent(p,v,a));
        xyz(body->PointAccelerationParentToLocal(P,V,A));
        std::cout<<'\n';
    }
}

int main() {
    std::cout<<std::setprecision(17)<<"limited,step,ax,ay,az,alphax,alphay,alphaz,pvx,pvy,pvz,vwx,vwy,vwz,vlx,vly,vlz,pax,pay,paz,aax,aay,aaz,awx,awy,awz,alx,aly,alz\n";
    trial(false);
    trial(true);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/body-acceleration.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/body-acceleration"
"$out/body-acceleration" > "$out/body-acceleration-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" <<'JS' | tee "$out/body-acceleration-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const world=await createSystem(await readFile(wasm));
const header="limited,step,ax,ay,az,alphax,alphay,alphaz,pvx,pvy,pvz,vwx,vwy,vwz,vlx,vly,vlz,pax,pay,paz,aax,aay,aaz,awx,awy,awz,alx,aly,alz";
const p=[0.25,-0.5,1], v=[-0.5,0.75,0.25], a=[1,2,-0.5];
const P=[0.5,-1,1], V=[0.25,0.75,-1], A=[-2,1,3];
const close=(x,y)=>assert.ok(Math.hypot(...x.map((u,j)=>u-y[j]))<1e-10);
const rows=[];
for (const limited of [0,1]) {
    world.reset([0,0,-2]);
    world.setHertz(true);
    const origin=[1,-2,0.5];
    const id=world.addBody({mass:2,position:origin});
    world.setInertia(id,[2,3,4]);
    world.setOrientation(id,[0.8,0,0.6,0]);
    world.setVelocity(id,[0.5,-0.25,1]);
    world.setAngularVelocity(id,[1.4,-2.2,3.6]);
    world.setSpeedLimits(id,{enabled:Boolean(limited),linear:1,angular:3});
    const slot=world.addAccumulator(id);
    world.accumulateForce(id,slot,[8,-6,12],origin);
    world.accumulateTorque(id,slot,[3,-2,9],true);
    for (let step=1;step<=400;++step) {
        world.step(0.002);
        const acceleration=world.acceleration(id);
        const alpha=world.angularAcceleration(id);
        if (step===200) {
            const point=world.accelerationToWorld(id,p,v,a);
            const saved=world.checkpoint();
            world.reset();
            world.restore(saved);
            assert.deepEqual(world.acceleration(id),acceleration);
            assert.deepEqual(world.angularAcceleration(id),alpha);
            assert.deepEqual(world.accelerationToWorld(id,p,v,a),point);
        }
        // ChSystemSMC computes acceleration from the uncapped solved rates.
        close(acceleration,[4,-3,4]);
        if (limited) {
            const {velocity,angularVelocity}=world.state(id);
            assert.ok(Math.hypot(...velocity)<=1+1e-12);
            assert.ok(Math.hypot(...angularVelocity)<=3+1e-12);
        }
        const fixedV=world.pointVelocity(id,p), fixedA=world.pointAcceleration(id,p);
        const pw=world.pointToWorld(id,p);
        const vw=world.velocityToWorld(id,p,v);
        const aw=world.accelerationToWorld(id,p,v,a);
        close(world.velocityAt(id,pw),fixedV);
        close(world.accelerationAt(id,pw),fixedA);
        close(world.velocityToLocal(id,pw,vw),v);
        close(world.accelerationToLocal(id,pw,vw,aw),a);
        // Compare inverse queries at an independent world-space sample too.
        rows.push([limited,step,...acceleration,...alpha,...fixedV,...vw,...world.velocityToLocal(id,P,V),
            ...fixedA,...world.accelerationAt(id,P),...aw,...world.accelerationToLocal(id,P,V,A)]);
    }
}
await writeFile(out+"/body-acceleration-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
const [first,...lines]=(await readFile(out+"/body-acceleration-cpp.csv","utf8")).trim().split(/\r?\n/);
assert.equal(first,header);
const keys=header.split(",");
const ref=lines.map(line=>line.split(",").map(Number));
assert.equal(ref.length,rows.length);
for (const row of ref) assert.ok(row.length===keys.length && row.every(Number.isFinite));
const differences=keys.map((key,j)=>{
    const errors=rows.map((r,i)=>Math.abs(r[j]-ref[i][j]));
    const max=Math.max(...errors), i=errors.indexOf(max);
    const [limited,step]=ref[i];
    return {key,max,limited,step,cpp:ref[i][j],wasm:rows[i][j]};
});
console.table(differences);
console.log({rows:rows.length,restarts:2});
for (const [j,{key,max}] of differences.entries()) {
    const tolerance=j<2?0:1e-8;
    assert.ok(max<=tolerance,key+" error "+max+" exceeds "+tolerance);
}
JS
