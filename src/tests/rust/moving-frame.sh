#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash moving-frame.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# ChFrameMoving composition and inverse transforms. Velocities and accelerations
# use the parent axes of each output frame.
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
cat > "$out/moving-frame.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;
using Frame=ChFrameMoving<>;
void report(int step, int kind, const Frame& frame) {
    auto xyz=[](const ChVector3d& u){std::cout<<','<<u.x()<<','<<u.y()<<','<<u.z();};
    std::cout<<step<<','<<kind;
    xyz(frame.GetPos());
    auto q=frame.GetRot();
    std::cout<<','<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3();
    xyz(frame.GetPosDt());
    xyz(frame.GetAngVelParent());
    xyz(frame.GetPosDt2());
    xyz(frame.GetAngAccParent());
    std::cout<<'\n';
}

int main() {
    ChSystemSMC system;
    system.SetGravitationalAcceleration({0,0,-2});
    auto add=[&](double mass, const ChVector3d& inertia, const ChVector3d& p, const ChQuaternion<>& q,
                 const ChVector3d& v, const ChVector3d& w, const ChVector3d& force, const ChVector3d& torque) {
        auto body=std::make_shared<ChBody>();
        body->SetMass(mass);
        body->SetInertiaXX(inertia);
        body->SetPos(p);
        body->SetRot(q);
        body->SetPosDt(v);
        body->SetAngVelParent(w);
        system.AddBody(body);
        auto slot=body->AddAccumulator();
        body->AccumulateForce(slot,force,p,false);
        body->AccumulateTorque(slot,torque,true);
        return body;
    };
    auto a=add(2,{2,3,4},{1,-2,.5},{.8,0,.6,0},{.5,-.25,1},{1.4,-2.2,3.6},{8,-6,12},{3,-2,9});
    auto b=add(3,{3,4,5},{-.5,1,.75},{.6,.8,0,0},{-.5,.75,.25},{-1.25,2,1.5},{-3,6,9},{-2,3,1});

    // Reuse these instantaneous samples as inputs in either coordinate system.
    Frame fixed({.25,-.5,1},ChQuaternion<>(.5,-.5,.5,.5));
    Frame moving=fixed;
    moving.SetPosDt({-.5,.75,.25});
    moving.SetAngVelParent({.5,-1,2});
    moving.SetPosDt2({1,2,-.5});
    moving.SetAngAccParent({-2,1,3});
    std::cout<<std::setprecision(17)<<"step,kind,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz\n";
    for (int step=1;step<=400;++step) {
        if (!system.DoStepDynamics(.002)) throw std::runtime_error("Integration failed");
        report(step,0,*a);
        report(step,1,*b);
        report(step,2,a->TransformLocalToParent(fixed));
        report(step,3,a->TransformLocalToParent(moving));
        report(step,4,a->TransformParentToLocal(moving));
        report(step,5,a->TransformParentToLocal(*b));
        report(step,6,b->TransformParentToLocal(*a));
        report(step,7,a->TransformParentToLocal(fixed));
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/moving-frame.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/moving-frame"
"$out/moving-frame" > "$out/moving-frame-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" <<'JS' | tee "$out/moving-frame-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const world=await createSystem(await readFile(wasm));
const header="step,kind,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz";
world.reset([0,0,-2]);
world.setHertz(true);
function add(mass,inertia,position,rotation,v,w,force,torque) {
    const id=world.addBody({mass,position});
    world.setInertia(id,inertia);
    world.setOrientation(id,rotation);
    world.setVelocity(id,v);
    world.setAngularVelocity(id,w);
    const slot=world.addAccumulator(id);
    world.accumulateForce(id,slot,force,position);
    world.accumulateTorque(id,slot,torque,true);
    return id;
}
const a=add(2,[2,3,4],[1,-2,0.5],[0.8,0,0.6,0],[0.5,-0.25,1],[1.4,-2.2,3.6],[8,-6,12],[3,-2,9]);
const b=add(3,[3,4,5],[-0.5,1,0.75],[0.6,0.8,0,0],[-0.5,0.75,0.25],[-1.25,2,1.5],[-3,6,9],[-2,3,1]);
const fixed={position:[0.25,-0.5,1],orientation:[0.5,-0.5,0.5,0.5]};
const moving={...fixed,velocity:[-0.5,0.75,0.25],angularVelocity:[0.5,-1,2],
    acceleration:[1,2,-0.5],angularAcceleration:[-2,1,3]};
const values=f=>[...f.position,...f.orientation,...f.velocity,...f.angularVelocity,
    ...f.acceleration,...f.angularAcceleration];
let maxRoundTrip=0;
function compare(x,y) {
    const expected=values(y);
    const error=Math.max(...values(x).map((n,i)=>Math.abs(n-expected[i])));
    maxRoundTrip=Math.max(maxRoundTrip,error);
    assert.ok(error<1e-10);
}
function sample() {
    return [world.movingFrame(a),world.movingFrame(b),world.frameToWorld(a,fixed),
        world.frameToWorld(a,moving),world.frameToLocal(a,moving),
        world.relativeFrame(a,b),world.relativeFrame(b,a),world.frameToLocal(a,fixed)];
}
const rows=[];
for (let step=1;step<=400;++step) {
    world.step(0.002);
    const frames=sample();
    if (step===200) {
        const saved=world.checkpoint();
        world.reset();
        world.restore(saved);
        assert.deepEqual(sample(),frames);
    }
    compare(world.frameToLocal(a,frames[3]),moving);
    compare(world.frameToWorld(a,frames[4]),moving);
    compare(world.frameToWorld(a,frames[5]),frames[1]);
    compare(world.frameToWorld(b,frames[6]),frames[0]);
    for (const [kind,frame] of frames.entries()) rows.push([step,kind,...values(frame)]);
}
await writeFile(out+"/moving-frame-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
const [first,...lines]=(await readFile(out+"/moving-frame-cpp.csv","utf8")).trim().split(/\r?\n/);
assert.equal(first,header);
const keys=header.split(",");
const ref=lines.map(line=>line.split(",").map(Number));
assert.equal(ref.length,rows.length);
for (const row of ref) assert.ok(row.length===keys.length && row.every(Number.isFinite));
const differences=keys.map((key,j)=>{
    const errors=rows.map((r,i)=>Math.abs(r[j]-ref[i][j]));
    const max=Math.max(...errors), i=errors.indexOf(max);
    const [step,kind]=ref[i];
    return {key,max,step,kind,cpp:ref[i][j],wasm:rows[i][j]};
});
console.table(differences);
console.log({rows:rows.length,maxRoundTrip});
for (const [j,{key,max}] of differences.entries()) {
    const tolerance=j<2?0:1e-8;
    assert.ok(max<=tolerance,key+" error "+max+" exceeds "+tolerance);
}
JS
