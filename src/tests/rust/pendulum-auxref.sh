#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash pendulum-auxref.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# Core NSC counterpart to src/tests/unit_tests/multicore/utest_MCORE_bodyauxref.cpp.
# Compare the original ChLinkLockRevolute and the direct ChLinkRevolute variant
# in sequential PSOR and BB. Each CSV records the two COM frames and the pin.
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
cat > "$out/pendulum-auxref.cpp" <<'CPP'
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChSystemNSC.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

using namespace chrono;
using Frame=ChFrameMoving<>;

template<class Joint>
void trial(const std::string& name, ChSolver::Type type) {
    ChSystemNSC system;
    system.SetNumThreads(1);
    system.SetGravitationalAcceleration({0,0,-9.81});
    system.SetSolverType(type);
    auto solver=system.GetSolver()->AsIterative();
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);

    auto ground=std::make_shared<ChBody>();
    ground->SetFixed(true);
    system.AddBody(ground);
    auto attach=[&](std::shared_ptr<ChBody> body,double y) {
        body->SetMass(1);
        body->SetInertiaXX({.2,1,1});
        body->EnableCollision(false);
        system.AddBody(body);
        auto joint=std::make_shared<Joint>();
        // Marker order matters. ChLinkLock expresses errors in marker 2.
        joint->Initialize(ground,body,ChFramed({0,y,0},QuatFromAngleX(-CH_PI/2)));
        system.AddLink(joint);
    };
    auto plain=std::make_shared<ChBody>();
    plain->SetPos({1,1,0});
    attach(plain,1);
    auto aux=std::make_shared<ChBodyAuxRef>();
    aux->SetFrameCOMToRef(ChFramed(ChVector3d(1,0,0)));
    aux->SetFrameRefToAbs(ChFramed(ChVector3d(0,-1,0)));
    attach(aux,-1);

    std::ofstream csv("pend-aux-"+name+".csv");
    csv.exceptions(std::ios::badbit|std::ios::failbit);
    csv<<std::setprecision(17)<<"step,kind,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz\n";
    auto report=[&](int step,int kind,const Frame& f) {
        auto xyz=[&](const ChVector3d& v){csv<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        csv<<step<<','<<kind;
        xyz(f.GetPos());
        auto q=f.GetRot();
        csv<<','<<q.e0()<<','<<q.e1()<<','<<q.e2()<<','<<q.e3();
        xyz(f.GetPosDt());
        xyz(f.GetAngVelParent());
        xyz(f.GetPosDt2());
        xyz(f.GetAngAccParent());
        csv<<'\n';
    };
    for(int step=1;step<=5000;++step) {
        if (!system.DoStepDynamics(.001)) throw std::runtime_error("Integration failed");
        if (solver->GetIterations()>=300) throw std::runtime_error("C++ solver iteration limit");
        report(step,0,*plain);
        report(step,1,*aux);
        // Recompute REF with the latest acceleration after solver scatter.
        report(step,2,aux->TransformLocalToParent(Frame(aux->GetFrameRefToCOM())));
    }
    csv.close();
}

template<class Joint>
void both() {
    trial<Joint>("psor",ChSolver::Type::PSOR);
    trial<Joint>("bb",ChSolver::Type::BARZILAIBORWEIN);
}
int main(int argc,char** argv) {
    if (argc!=2) return 1;
    std::string type=argv[1];
    if (type=="direct") both<ChLinkRevolute>();
    else if (type=="lock") both<ChLinkLockRevolute>();
    else return 1;
}
CPP
"$compiler" -std=c++17 -O2 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/pendulum-auxref.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pendulum-auxref"
for joint in direct lock; do
    mkdir -p "$out/$joint"
    (cd "$out/$joint" && "$out/pendulum-auxref" "$joint")
done
node --input-type=module - "$js" "$wasm" "$out" <<'JS' | tee "$out/pendulum-auxref-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const module=await WebAssembly.compile(await readFile(wasm));
const header="step,kind,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz,ax,ay,az,alphax,alphay,alphaz";
const fields=header.split(",");
const dt=0.001, steps=5000;
const groups=["position","orientation","velocity","angularVelocity","acceleration","angularAcceleration"];
const indices=groups.flatMap((field,i)=>Array(field==="orientation"?4:3).fill(i));
const report=[];
for (const joint of ["direct","lock"]) for (const solver of ["psor","bb"]) {
    const dir=out+"/"+joint;
    const [first,...lines]=(await readFile(dir+"/pend-aux-"+solver+".csv","utf8")).trim().split(/\r?\n/);
    assert.equal(first,header);
    assert.equal(lines.length,steps*3);
    const world=await createSystem(module,[0,0,-9.81]);
    world.setNsc();
    world.setJointSolver(solver);
    const ground=world.addBody({fixed:true});
    function attach(body,y) {
        world.setInertia(body,[0.2,1,1]);
        if (joint==="lock") world.addLockRevolute(ground,body,[0,y,0],[Math.SQRT1_2,-Math.SQRT1_2,0,0]);
        else world.addRevolute(ground,body,[0,y,0],[0,1,0]);
    }
    const plain=world.addBody({mass:1,position:[1,1,0]});
    attach(plain,1);
    const aux=world.addBody({mass:1});
    world.setComToReference(aux,{position:[1,0,0]});
    world.setReferenceToWorld(aux,{position:[0,-1,0]});
    attach(aux,-1);

    const rows=[header], max=groups.map(()=>0);
    let replay, peakDrift=0;
    for(let step=1;step<=steps;++step) {
        world.step(dt);
        if (replay) {
            replay.step(dt);
            assert.deepEqual(replay.checkpoint(),world.checkpoint());
        }
        if (step===steps/2 || step===steps) {
            const bytes=world.checkpoint();
            await writeFile(dir+"/wasm-"+solver+"-"+step+".bin",bytes);
            if (step===steps/2) {
                replay=await createSystem(module);
                replay.restore(bytes);
                assert.deepEqual(replay.checkpoint(),bytes);
                assert.deepEqual(replay.referenceFrame(aux),world.referenceFrame(aux));
            }
        }
        const frames=[world.movingFrame(plain),world.movingFrame(aux),world.referenceFrame(aux)];
        const [x,y,z]=frames[2].position;
        peakDrift=Math.max(peakDrift,Math.hypot(x,y+1,z));
        const samples=frames.map((f,kind)=>[step,kind,...groups.flatMap(field=>f[field])]);
        const reference=lines.slice(3*step-3,3*step).map(line=>line.split(",").map(Number));
        for (const [kind,sample] of samples.entries()) {
            const expected=reference[kind];
            for (const row of [sample,expected]) {
                assert.equal(row.length,fields.length);
                assert.ok(row.every(Number.isFinite));
                assert.equal(row[0],step);
                assert.equal(row[1],kind);
            }
            rows.push(sample.join(","));
        }
        for (const [j,group] of indices.entries()) {
            const col=j+2;
            // The original test compares components. Also check the constant
            // separation along the pin axis and the full cross-runtime trace.
            const tolerance=group<4?1e-6:1e-5;
            for (const pair of [samples,reference]) {
                const delta=pair[0][col]-pair[1][col]-(j===1?2:0);
                assert.ok(Math.abs(delta)<=tolerance,joint+" "+solver+" twins "+fields[col]+" at step "+step);
            }
            for (let k=0;k<3;k++) {
                max[group]=Math.max(max[group],Math.abs(samples[k][col]-reference[k][col]));
            }
        }
    }
    await writeFile(dir+"/wasm-"+solver+".csv",rows.join("\n")+"\n");
    assert.ok(Math.abs(world.time-steps*dt)<1e-12);
    report.push({joint,solver,peakDrift,...Object.fromEntries(groups.map((key,i)=>[key,max[i]]))});
}
console.table(report);
console.log({steps,rows:report.length*steps*3,replayedSteps:report.length*steps/2});
for (const run of report) {
    for (const [i,key] of groups.entries()) {
        const error=run[key], tolerance=i<4?1e-6:1e-5;
        assert.ok(error<=tolerance,run.joint+" "+run.solver+" "+key+" error "+error+" exceeds "+tolerance);
    }
}
JS
