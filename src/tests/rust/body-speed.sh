#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash body-speed.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# Compare ChBody speed clamping and gyroscopic torque in a contact-free SMC system.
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
cat > "$out/body-speed.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;
void trial(int scene, bool limited, bool gyro) {
    ChSystemSMC system;
    system.SetGravitationalAcceleration(VNULL);
    auto body=std::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX({1,1,1});
    body->SetPosDt({3,-4,0});
    body->SetAngVelParent({0,-6,8});
    if (scene==1) {
        body->SetPosDt({1.95,0,0});
        body->SetAngVelParent({0,0,2.95});
    } else if (scene==2) {
        body->SetInertiaXX({2,3,4});
        body->SetRot({.8,0,.6,0});
        body->SetAngVelParent({1.4,-2.2,3.6});
    }
    body->SetMaxLinVel(2);
    body->SetMaxAngVel(3);
    body->SetLimitSpeed(limited);
    body->SetUseGyroTorque(gyro);
    system.AddBody(body);
    if (scene==3) body->ClampSpeed();
    auto accumulator=body->AddAccumulator();
    auto xyz=[](const ChVector3d& v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
    for (int step=0; step<=(scene==2?400:20); ++step) {
        if (step>0) {
            if (scene==1) {
                body->EmptyAccumulator(accumulator);
                body->AccumulateForce(accumulator,{40,0,0},body->GetPos(),false);
                body->AccumulateTorque(accumulator,{0,0,20},false);
            }
            if (!system.DoStepDynamics(scene==2 ? .001 : .01)) throw std::runtime_error("Integration failed");
        }
        std::cout<<scene<<','<<limited<<','<<gyro<<','<<step;
        xyz(body->GetPos());
        xyz(body->GetPosDt());
        auto q=body->GetRot();
        std::cout<<','<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3();
        xyz(body->GetAngVelParent());
        std::cout<<'\n';
    }
}

int main() {
    std::cout<<std::setprecision(17)<<"scene,limited,gyro,step,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz\n";
    for(int scene:{0,1,2,3}) for(bool limited:{false,true})
        for(bool gyro:{false,true}) trial(scene,limited,gyro);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/body-speed.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/body-speed"
"$out/body-speed" > "$out/body-speed-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" <<'JS' | tee "$out/body-speed-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const world=await createSystem(await readFile(wasm));
const header="scene,limited,gyro,step,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz";
const rows=[];
const close=(a,b)=>assert.ok(Math.abs(a-b)<1e-10,a+" differs from "+b);
// 0 starts above both limits, 1 accelerates through them, 2 spins a
// rotated asymmetric body, 3 explicitly clamps before the first step.
for (const scene of [0,1,2,3]) for (const limited of [0,1]) for (const gyro of [0,1]) {
    world.reset([0,0,0]);
    world.setHertz(true);
    const id=world.addBody({mass:2});
    if (scene===2) {
        world.setInertia(id,[2,3,4]);
        world.setOrientation(id,[0.8,0,0.6,0]);
    }
    world.setVelocity(id,scene===1?[1.95,0,0]:[3,-4,0]);
    world.setAngularVelocity(id,scene===1?[0,0,2.95]:scene===2?[1.4,-2.2,3.6]:[0,-6,8]);
    const caps={enabled:Boolean(limited),linear:2,angular:3};
    world.setSpeedLimits(id,caps);
    world.setUseGyroTorque(id,Boolean(gyro));
    assert.deepEqual(world.speedLimits(id),caps);
    assert.equal(world.usesGyroTorque(id),Boolean(gyro));
    if (scene===3) world.clampSpeed(id);
    for (let step=0;step<=(scene===2?400:20);++step) {
        if (step>0) {
            if (scene===1) {
                world.applyForce(id,[40,0,0]);
                world.applyTorque(id,[0,0,20]);
            }
            world.step(scene===2?0.001:0.01);
        }
        const {position,velocity,orientation,angularVelocity}=world.state(id);
        rows.push([scene,limited,gyro,step,...position,...velocity,...orientation,...angularVelocity]);
        if (limited && (step>0 || scene===3)) {
            assert.ok(Math.hypot(...velocity)<=2+1e-12);
            assert.ok(Math.hypot(...angularVelocity)<=3+1e-12);
        }
        if (limited && step===1 && (scene===0 || scene===1)) {
            // Update clamps incoming motion. The pose then advances with
            // the full acceleration increment before output speed clamping.
            close(Math.hypot(...position),scene===0?0.02:0.0215);
            close(2*Math.acos(orientation[0]),scene===0?0.03:0.0315);
            close(Math.hypot(...velocity),2);
            close(Math.hypot(...angularVelocity),3);
        }
    }
}
await writeFile(out+"/body-speed-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
const [first,...lines]=(await readFile(out+"/body-speed-cpp.csv","utf8")).trim().split(/\r?\n/);
assert.equal(first,header);
const keys=header.split(",");
const ref=lines.map(line=>line.split(",").map(Number));
assert.equal(ref.length,rows.length);
for (const row of ref) assert.ok(row.length===keys.length && row.every(Number.isFinite));
const differences=keys.map((key,j)=>{
    const errors=rows.map((r,i)=>Math.abs(r[j]-ref[i][j]));
    const max=Math.max(...errors), i=errors.indexOf(max);
    const [scene,limited,gyro,step]=ref[i];
    return {key,max,scene,limited,gyro,step,cpp:ref[i][j],wasm:rows[i][j]};
});
console.table(differences);
console.log({trials:16,rows:rows.length});
// ChBody repeatedly converts angular speed through quaternion derivatives.
// The accumulated round-off is largest for the 400-step gyro trajectories.
for (const [j,{key,max}] of differences.entries()) {
    const tolerance=j<4?0:j<10?1e-12:1e-8;
    assert.ok(max<=tolerance,key+" error "+max+" exceeds "+tolerance);
}
JS
