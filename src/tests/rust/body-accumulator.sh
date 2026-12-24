#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash body-accumulator.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# Compare persistent ChBodyFrame slots. Stored forces and angular velocities are
# in world coordinates. Stored torques are in the body frame.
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
cat > "$out/body-accumulator.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;
int main() {
    ChSystemSMC system;
    system.SetGravitationalAcceleration({0,0,-2});
    auto body=std::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX({2,3,4});
    body->SetRot({.8,0,.6,0});
    body->SetPos({1,-2,.5});
    body->SetPosDt({.5,-.25,1});
    body->SetAngVelParent({1.4,-2.2,3.6});
    system.AddBody(body);
    auto a=body->AddAccumulator();
    auto b=body->AddAccumulator();
    auto xyz=[](const ChVector3d& v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
    std::cout<<std::setprecision(17)<<"step,f0x,f0y,f0z,t0x,t0y,t0z,f1x,f1y,f1z,t1x,t1y,t1z,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz\n";
    for (int step=0; step<=400; ++step) {
        switch (step) {
            case 1:
                body->AccumulateForce(a,{3,-2,1},{.25,.5,-.75},true);
                body->AccumulateTorque(a,{.5,1,-.5},true);
                body->AccumulateForce(b,{-2,4,3},{.5,-1,1},false);
                body->AccumulateTorque(b,{-1,.25,.75},false);
                break;
            case 81:
            case 301:
                body->EmptyAccumulator(a);
                break;
            case 121:
                body->AccumulateForce(a,{1,2,-3},{1,-1,0},false);
                body->AccumulateTorque(a,{-1,2,.5},true);
                break;
            case 201:
            case 361:
                body->EmptyAccumulator(b);
                break;
            case 241:
                body->AccumulateForce(a,{-3,1,2},{.25,-.5,1},true);
                body->AccumulateTorque(a,{.25,1,-2},false);
                body->AccumulateForce(b,{2,-4,-1},{.5,1,0},true);
                body->AccumulateTorque(b,{1,-.5,.25},false);
                break;
        }
        if (step && !system.DoStepDynamics(.002)) throw std::runtime_error("Integration failed");
        std::cout<<step;
        for (auto slot:{a,b}) {
            xyz(body->GetAccumulatedForce(slot));
            xyz(body->GetAccumulatedTorque(slot));
        }
        xyz(body->GetPos());
        xyz(body->GetPosDt());
        auto q=body->GetRot();
        std::cout<<','<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3();
        xyz(body->GetAngVelParent());
        std::cout<<'\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/body-accumulator.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/body-accumulator"
"$out/body-accumulator" > "$out/body-accumulator-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" <<'JS' | tee "$out/body-accumulator-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const world=await createSystem(await readFile(wasm));
const header="step,f0x,f0y,f0z,t0x,t0y,t0z,f1x,f1y,f1z,t1x,t1y,t1z,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz";
world.reset([0,0,-2]);
world.setHertz(true);
const id=world.addBody({mass:2,position:[1,-2,0.5]});
world.setInertia(id,[2,3,4]);
world.setOrientation(id,[0.8,0,0.6,0]);
world.setVelocity(id,[0.5,-0.25,1]);
world.setAngularVelocity(id,[1.4,-2.2,3.6]);
assert.equal(world.accumulatorCount(id),0);
const a=world.addAccumulator(id), b=world.addAccumulator(id);
assert.deepEqual([a,b],[0,1]);
const slots=()=>[world.accumulator(id,a),world.accumulator(id,b)];
const rows=[];
for (let step=0;step<=400;++step) {
    switch (step) {
        case 1:
            world.accumulateForce(id,a,[3,-2,1],[0.25,0.5,-0.75],true);
            world.accumulateTorque(id,a,[0.5,1,-0.5],true);
            world.accumulateForce(id,b,[-2,4,3],[0.5,-1,1]);
            world.accumulateTorque(id,b,[-1,0.25,0.75]);
            break;
        case 81:
        case 301:
            world.emptyAccumulator(id,a);
            break;
        case 121:
            world.accumulateForce(id,a,[1,2,-3],[1,-1,0]);
            world.accumulateTorque(id,a,[-1,2,0.5],true);
            break;
        case 201:
        case 361:
            world.emptyAccumulator(id,b);
            break;
        case 241:
            world.accumulateForce(id,a,[-3,1,2],[0.25,-0.5,1],true);
            world.accumulateTorque(id,a,[0.25,1,-2]);
            world.accumulateForce(id,b,[2,-4,-1],[0.5,1,0],true);
            world.accumulateTorque(id,b,[1,-0.5,0.25]);
            break;
    }
    // Coordinate conversion happens when each load is added. The stored
    // components persist even as the body moves, rotates and restarts.
    const loads=slots();
    if (step) world.step(0.002);
    if (step===200 || step===220) {
        // Restart once with both slots full and once with the second empty.
        const saved=world.checkpoint();
        world.reset();
        world.restore(saved);
        assert.deepEqual(world.checkpoint(),saved);
    }
    assert.equal(world.accumulatorCount(id),2);
    assert.deepEqual(slots(),loads);
    const {position,velocity,orientation,angularVelocity}=world.state(id);
    rows.push([step,...loads.flatMap(slot=>[...slot.force,...slot.torque]),
        ...position,...velocity,...orientation,...angularVelocity]);
}
await writeFile(out+"/body-accumulator-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
const [first,...lines]=(await readFile(out+"/body-accumulator-cpp.csv","utf8")).trim().split(/\r?\n/);
assert.equal(first,header);
const keys=header.split(",");
const ref=lines.map(line=>line.split(",").map(Number));
assert.equal(ref.length,rows.length);
for (const row of ref) assert.ok(row.length===keys.length && row.every(Number.isFinite));
const differences=keys.map((key,j)=>{
    const errors=rows.map((r,i)=>Math.abs(r[j]-ref[i][j]));
    const max=Math.max(...errors), step=errors.indexOf(max);
    return {key,max,step,cpp:ref[step][j],wasm:rows[step][j]};
});
console.table(differences);
console.log({steps:rows.length-1,slots:world.accumulatorCount(id),restarts:2});
for (const {key,max} of differences) {
    const tolerance=key==="step"?0:1e-8;
    assert.ok(max<=tolerance,key+" error "+max+" exceeds "+tolerance);
}
JS
