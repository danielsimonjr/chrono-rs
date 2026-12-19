#!/usr/bin/env bash
# Linux, shared Chrono_core, C++17, Node >=20.
#   bash smc-mesh-primitive.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Use --checkout in place of the runtime directory for rust/web and the release Wasm.
# Compare a sphere resting on a swept mesh face or exactly on its diagonal seam.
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
cat > "$out/smc-mesh-primitive.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;
struct Report : ChContactContainer::ReportContactCallback {
    int count=0;
    double depth=0, effective=0, normal=0;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&,
                         double d, double r, const ChVector3d& force, const ChVector3d&,
                         ChContactable*, ChContactable*, int) override {
        if (count && (r!=effective || std::abs(d-depth)>1e-6))
            throw std::runtime_error("Unequal seam supports");
        ++count;
        depth=d;
        effective=r;
        normal+=force.x();
        return true;
    }
};

void trial(bool seam, bool reverse, bool separated) {
    ChSystemSMC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetGravitationalAcceleration({0,0,-10});
    if (!system.UsingMaterialProperties() || system.GetContactForceModel()!=ChSystemSMC::Hertz)
        throw std::runtime_error("Unexpected SMC defaults");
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
    ball->SetInertiaXX({1,1,1});
    double xy=seam?1.:.5;
    ball->SetPos({xy,xy,.25+1./32+(separated?1.:-1.)/512});
    ball->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material,.25));
    ball->EnableCollision(true);
    system.AddBody(reverse?ball:floor);
    system.AddBody(reverse?floor:ball);
    for (int i=1; i<=(separated?1:400); ++i) {
        if (!system.DoStepDynamics(.001)) throw std::runtime_error("Integration failed");
        auto report=std::make_shared<Report>();
        system.GetContactContainer()->ReportAllContacts(report);
        std::cout<<seam<<','<<reverse<<','<<separated<<','<<i<<','<<report->count
                 <<','<<report->effective<<','<<report->depth<<','<<report->normal
                 <<','<<ball->GetContactForce().z()<<','<<floor->GetContactForce().z()
                 <<','<<ball->GetPos().z()<<','<<ball->GetPosDt().z()<<'\n';
    }
}

int main() {
    std::cout<<std::setprecision(17)<<"seam,reverse,separated,step,count,effective,depth,normal,ballFz,floorFz,z,vz\n";
    for(bool seam:{false,true}) for(bool reverse:{false,true})
        for(bool separated:{false,true}) trial(seam,reverse,separated);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/smc-mesh-primitive.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/smc-mesh-primitive"
"$out/smc-mesh-primitive" > "$out/smc-mesh-primitive-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" "$(setting CH_USE_BULLET_DOUBLE)" <<'JS' | tee "$out/smc-mesh-primitive-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js,wasm,out,precision]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(js));
const world=await createSystem(await readFile(wasm));
const mesh={vertices:[[0,0,0],[2,0,0],[0,2,0],[2,2,0]],triangles:[[0,1,2],[1,3,2]],sweepRadius:1/32};
const top=0.25+mesh.sweepRadius;
function initialize(seam,reverse,z,vz) {
    world.reset([0,0,-10]);
    world.setHertz(true);
    world.setMeshContactMode("per-triangle");
    const xy=seam?1:0.5;
    const floor=()=>world.addBody({fixed:true,mesh});
    const ball=()=>world.addBody({radius:0.25,mass:2,position:[xy,xy,z]});
    const ids=reverse?[ball(),floor()].reverse():[floor(),ball()];
    world.setVelocity(ids[1],[0,0,vz]);
    return ids;
}
const [header,...lines]=(await readFile(out+"/smc-mesh-primitive-cpp.csv","utf8")).trim().split(/\r?\n/);
const keys=header.split(",");
const ref=lines.map(line=>line.split(",").map(Number));
assert.equal(header,"seam,reverse,separated,step,count,effective,depth,normal,ballFz,floorFz,z,vz");
const rows=[];
for (const seam of [0,1]) for (const reverse of [0,1]) for (const separated of [0,1]) {
    const [floor,ball]=initialize(seam,reverse,top+(separated?1:-1)/512,0);
    for (let step=1;step<=(separated?1:400);++step) {
        // Chrono retains the start-of-step contact report after the update.
        const hits=world.contacts();
        const before=world.state(ball);
        assert.equal(hits.length,separated?0:seam+1);
        for (const hit of hits) {
            assert.equal(hit.effectiveRadius,0.1);
            assert.ok(Math.abs(hit.depth-(before.position[2]-top))<1e-14);
        }
        world.step(0.001);
        const {position,velocity}=world.state(ball);
        const fz=world.contactLoad(ball).force[2], ground=world.contactLoad(floor).force[2];
        assert.ok(Math.abs(fz+ground)<1e-12);
        assert.ok(Math.abs(velocity[2]-before.velocity[2]-0.001*(fz/2-10))<1e-12);
        // Every normal is vertical, so the ball load is also the sum of normal forces.
        rows.push([seam,reverse,separated,step,hits.length,hits[0]?.effectiveRadius??0,hits[0]?.depth??0,
            fz,fz,ground,position[2],velocity[2]]);
    }
}
await writeFile(out+"/smc-mesh-primitive-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
assert.equal(ref.length,rows.length);
let maxReplay=0;
for (const [i,row] of ref.entries()) {
    assert.equal(row.length,keys.length);
    assert.ok(row.every(Number.isFinite));
    const [seam,reverse,separated,step,,,depth,,force]=row;
    if (separated) {
        assert.equal(force,0);
        assert.equal(rows[i][8],0);
        continue;
    }
    // Replay the incoming C++ velocity and measured Bullet depth. This
    // separates the constitutive law from single-precision collision drift.
    const [,ball]=initialize(seam,reverse,top+depth,step===1?0:ref[i-1][11]);
    world.step(0.001);
    maxReplay=Math.max(maxReplay,Math.abs(world.contactLoad(ball).force[2]-force));
}
const differences=keys.map((key,j)=>{
    const errors=rows.map((row,i)=>Math.abs(row[j]-ref[i][j]));
    const max=Math.max(...errors), i=errors.indexOf(max);
    return {key,max,seam:ref[i][0],reverse:ref[i][1],step:ref[i][3],cpp:ref[i][j],wasm:rows[i][j]};
});
console.table(differences);
console.log({steps:rows.length,precision,maxReplay});
assert.ok(maxReplay<1e-9,"Hertz force at C++ depth and speed");
const single=precision==="OFF";
for (const {key,max} of differences) {
    const tolerance=["normal","ballFz","floorFz"].includes(key)?(single?5e-4:1e-8):
        key==="vz"?(single?2e-6:1e-10):
        ["depth","z"].includes(key)?(single?5e-8:1e-12):0;
    assert.ok(max<=tolerance,key+" error "+max+" exceeds "+tolerance);
}
JS
