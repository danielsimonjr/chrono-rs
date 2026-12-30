#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash auxref.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# ChBodyAuxRef setter sequences, independent COM and REF relocation, and restart.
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
cat > "$out/auxref.cpp" <<'CPP'
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;
using Frame=ChFrameMoving<>;
using V=ChVector3d;
using Q=ChQuaternion<>;
using Pose=ChFramed;
using Body=ChBodyAuxRef;

// Each sample records COM in world (0), REF in world (1), and REF in COM (2).
void sample(int scene, int step, const Body& b) {
    auto report=[&](int kind, const Frame& f) {
        auto xyz=[](V v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        std::cout<<scene<<','<<step<<','<<kind;
        xyz(f.GetPos());
        auto q=f.GetRot();
        std::cout<<','<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3();
        xyz(f.GetPosDt());
        xyz(f.GetAngVelParent());
        xyz(f.GetPosDt2());
        xyz(f.GetAngAccParent());
        std::cout<<'\n';
    };
    report(0,b);
    // Read the same cached absolute frame as ChSystem::WriteOutput.
    Frame ref(b.GetFrameRefToCOM());
    const auto& cached = b.GetFrameRefToAbs();
    auto composed = b.TransformLocalToParent(ref);
    if ((cached.GetPos() - composed.GetPos()).Length() > 1e-10 ||
        (cached.GetPosDt() - composed.GetPosDt()).Length() > 1e-10 ||
        (cached.GetPosDt2() - composed.GetPosDt2()).Length() > 1e-10 ||
        (cached.GetAngAccParent() - composed.GetAngAccParent()).Length() > 1e-10)
        throw std::runtime_error("Stale auxiliary frame");
    report(1,cached);
    report(2,ref);
}

// Both setter sequences from physics/utest_CH_body_auxref.cpp.
void setters() {
    ChSystemNSC system;
    auto b=std::make_shared<Body>();
    system.AddBody(b);
    b->SetFrameCOMToRef(Pose(V(27.3,0,0)));
    b->SetFrameRefToAbs(Pose());
    b->SetLinVel({0,28.665,0});
    b->SetAngVelParent({0,0,1.05});
    if (b->GetFrameRefToAbs().GetPosDt().Length()>1e-10) throw std::runtime_error("REF drift");
    system.Setup();
    system.Update(system.GetChTime());
    if (b->GetFrameRefToAbs().GetPosDt().Length()>1e-10) throw std::runtime_error("Updated REF drift");
    // Initialize quaternion second derivatives for zero angular acceleration.
    b->SetAngAccParent(VNULL);
    sample(0,0,*b);

    Body body;
    body.SetFrameCOMToRef(Pose(V(1,2,3),QuatFromAngleZ(.3)));
    body.SetLinVel({1,-2,.5});
    body.SetAngVelLocal({.2,-.4,1.1});
    body.SetAngAccParent(VNULL);
    sample(1,0,body);
    body.SetFrameRefToAbs(Pose(V(-1,0,4),QuatFromAngleX(.7)));
    sample(1,1,body);
    body.SetFrameCOMToAbs(Pose(V(2,1,0),QuatFromAngleY(-.2)));
    sample(1,2,body);
    body.SetPos({5,5,5});
    sample(1,3,body);
    body.SetRot(QuatFromAngleZ(1.2));
    sample(1,4,body);
}

void trajectory() {
    ChSystemSMC system;
    system.SetGravitationalAcceleration({0,0,-2});
    auto b=std::make_shared<Body>();
    b->SetMass(2);
    b->SetInertiaXX({2,3,4});
    b->SetFrameCOMToRef(Pose(V(.25,-.5,1),Q(.5,-.5,.5,.5)));
    b->SetFrameCOMToAbs(Pose(V(1,-2,.5),Q(.8,0,.6,0)));
    b->SetLinVel({.5,-.25,1});
    b->SetAngVelParent({1.4,-2.2,3.6});
    system.AddBody(b);
    auto slot=b->AddAccumulator();
    b->AccumulateForce(slot,{8,-6,12},b->GetPos(),false);
    b->AccumulateTorque(slot,{3,-2,9},true);
    for(int step=1;step<=400;++step) {
        if (!system.DoStepDynamics(.002)) throw std::runtime_error("Integration failed");
        sample(2,step,*b);
        if (step==100) {
            b->SetFrameCOMToRef(Pose(V(-.5,1,.75),Q(.6,.8,0,0)));
            // Recompute ChBody's cached gyroscopic torque in the new COM axes
            // before the next step consumes the force residual.
            system.Update(system.GetChTime());
            sample(3,step,*b);
        }
        if (step==200) {
            b->SetFrameRefToCOM(Pose(V(-.5,.25,.75),Q(.6,0,0,.8)));
            sample(3,step,*b);
        }
    }
}

int main() {
    std::cout<<std::setprecision(17)<<"scene,step,kind,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz\n";
    setters();
    trajectory();
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$out/auxref.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/auxref"
"$out/auxref" > "$out/auxref-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" <<'JS' | tee "$out/auxref-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const world=await createSystem(await readFile(wasm));
const header="scene,step,kind,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz";
const pose=(position,orientation=[1,0,0,0])=>({position,orientation});
function rotation(axis,angle) {
    const q=[Math.cos(angle/2),0,0,0];
    q[axis+1]=Math.sin(angle/2);
    return q;
}
const rows=[];
const zero=[0,0,0];
const motion=f=>[...f.velocity,...f.angularVelocity,...f.acceleration,...f.angularAcceleration];
const values=f=>[...f.position,...f.orientation,...motion(f)];
function frames(id) {
    return [world.movingFrame(id),world.referenceFrame(id),world.referenceToCom(id)];
}
function sample(id,scene,step) {
    const [com,ref,attachment]=frames(id);
    rows.push([scene,step,0,...values(com)],[scene,step,1,...values(ref)],
        [scene,step,2,...attachment.position,...attachment.orientation,...zero,...zero,...zero,...zero]);
}
// Temporarily align REF with COM to place the COM pose, then restore the attachment.
function placeCom(id,target) {
    const attachment=world.referenceToCom(id);
    world.setReferenceToCom(id,{});
    world.setReferenceToWorld(id,target);
    world.setReferenceToCom(id,attachment);
}
function setters() {
    world.reset();
    const a=world.addBody({});
    world.setComToReference(a,pose([27.3,0,0]));
    world.setReferenceToWorld(a,{});
    world.setVelocity(a,[0,28.665,0]);
    world.setAngularVelocity(a,[0,0,1.05]);
    assert.ok(Math.hypot(...world.referenceFrame(a).velocity)<1e-10);
    sample(a,0,0);

    const b=world.addBody({});
    world.setComToReference(b,pose([1,2,3],rotation(2,0.3)));
    world.setVelocity(b,[1,-2,0.5]);
    world.setAngularVelocity(b,world.directionToWorld(b,[0.2,-0.4,1.1]));
    sample(b,1,0);
    const rates=motion(world.movingFrame(b));
    const edits=[
        ()=>world.setReferenceToWorld(b,pose([-1,0,4],rotation(0,0.7))),
        ()=>placeCom(b,pose([2,1,0],rotation(1,-0.2))),
        ()=>placeCom(b,pose([5,5,5],rotation(1,-0.2))),
        ()=>world.setOrientation(b,rotation(2,1.2)),
    ];
    for (const [index,edit] of edits.entries()) {
        edit();
        // Rust stores physical world rates and preserves them across pose edits.
        assert.deepEqual(motion(world.movingFrame(b)),rates);
        sample(b,1,index+1);
    }
}

function trajectory() {
    world.reset([0,0,-2]);
    world.setHertz(true);
    const id=world.addBody({mass:2});
    world.setInertia(id,[2,3,4]);
    world.setComToReference(id,pose([0.25,-0.5,1],[0.5,-0.5,0.5,0.5]));
    const origin=[1,-2,0.5];
    placeCom(id,pose(origin,[0.8,0,0.6,0]));
    world.setVelocity(id,[0.5,-0.25,1]);
    world.setAngularVelocity(id,[1.4,-2.2,3.6]);
    const slot=world.addAccumulator(id);
    world.accumulateForce(id,slot,[8,-6,12],origin);
    world.accumulateTorque(id,slot,[3,-2,9],true);
    for (let step=1;step<=400;++step) {
        world.step(0.002);
        sample(id,2,step);
        if (step===100) {
            const before=values(world.referenceFrame(id));
            world.setComToReference(id,pose([-0.5,1,0.75],[0.6,0.8,0,0]));
            const after=values(world.referenceFrame(id));
            assert.ok(after.every((x,i)=>Math.abs(x-before[i])<1e-10));
            sample(id,3,step);
        }
        if (step===200) {
            const before=world.movingFrame(id);
            world.setReferenceToCom(id,pose([-0.5,0.25,0.75],[0.6,0,0,0.8]));
            assert.deepEqual(world.movingFrame(id),before);
            sample(id,3,step);
        }
        if (step===150 || step===300) {
            const before=frames(id);
            const saved=world.checkpoint();
            world.reset();
            world.restore(saved);
            assert.deepEqual(frames(id),before);
        }
    }
}
setters();
trajectory();
await writeFile(out+"/auxref-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
const [first,...lines]=(await readFile(out+"/auxref-cpp.csv","utf8")).trim().split(/\r?\n/);
assert.equal(first,header);
const keys=header.split(",");
const ref=lines.map(line=>line.split(",").map(Number));
assert.equal(ref.length,rows.length);
for (const row of [...ref,...rows]) assert.ok(row.length===keys.length && row.every(Number.isFinite));
// ChBodyAuxRef keeps raw quaternion derivatives across direct orientation changes.
// They can cease to be valid derivatives of the new rotation. Compare poses only
// on these COM and REF rows. Both CSVs retain the original rates for inspection.
const poseOnly=([scene,step,kind])=>scene===1 && step>0 && kind!==2;
const differences=keys.map((key,j)=>{
    const errors=rows.map((r,i)=>j>=10 && poseOnly(r)?-1:Math.abs(r[j]-ref[i][j]));
    const max=Math.max(...errors), i=errors.indexOf(max);
    const [scene,step,kind]=ref[i];
    return {key,max,scene,step,kind,cpp:ref[i][j],wasm:rows[i][j]};
});
console.table(differences);
console.log({rows:rows.length,poseOnly:rows.filter(poseOnly).length,restarts:2});
for (const [j,{key,max}] of differences.entries()) {
    const tolerance=j<3?0:1e-8;
    assert.ok(max<=tolerance,key+" error "+max+" exceeds "+tolerance);
}
JS
