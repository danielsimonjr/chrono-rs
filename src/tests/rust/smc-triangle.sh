#!/usr/bin/env bash
# Linux, CMake shared Chrono_core, C++17, Node >=20.
#   bash smc-triangle.sh /path/to/chrono-build /path/to/output /path/to/wasm-runtime
# Replace the runtime path by --checkout to use rust/web with target's release Wasm.
# Compare rust/web/mesh-pair.mjs geometry using default Hertz contact in both solvers.
# Each row has start-of-step geometry and load, and the resulting post-step state.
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
cat > "$out/triangle.cpp" <<'CPP'
// Independent counterpart to rust/web/mesh-pair.mjs using default SMC Hertz.
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"

#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;

struct Report : ChContactContainer::ReportContactCallback {
    int count = 0;
    double rmin = 1e100, rmax = -1e100, dmin = 1e100, dmax = -1e100, load = 0;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&, double distance,
                         double radius, const ChVector3d& force, const ChVector3d&,
                         ChContactable*, ChContactable*, int) override {
        ++count;
        rmin = std::min(rmin, radius);
        rmax = std::max(rmax, radius);
        dmin = std::min(dmin, distance);
        dmax = std::max(dmax, distance);
        load += force.x();
        return true;
    }
};

int main() {
    ChSystemSMC system;
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetGravitationalAcceleration({0,0,-10});
    if (!system.UsingMaterialProperties() || system.GetContactForceModel()!=ChSystemSMC::Hertz)
        throw std::runtime_error("Unexpected SMC defaults");
    auto material = std::make_shared<ChContactMaterialSMC>();
    auto add = [&](bool fixed, double mass, double z, double sweep,
                   const ChVector3d& a, const ChVector3d& b, const ChVector3d& c) {
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        mesh->AddTriangle(a,b,c);
        auto shape = std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,fixed,false,sweep);
        auto body = std::make_shared<ChBody>();
        body->SetFixed(fixed);
        body->SetMass(mass);
        body->SetInertiaXX({1,1,1});
        body->SetPos({0,0,z});
        body->AddCollisionShape(shape);
        body->EnableCollision(true);
        system.AddBody(body);
        return body;
    };
    auto floor = add(true,1,0,.015,{-2,-2,0},{2,-2,0},{0,2,0});
    auto plate = add(false,3,.03925,.025,{-.1,-.1,0},{0,.2,0},{.1,-.1,0});
    std::cout << std::setprecision(17)
              << "step,time,count,rmin,rmax,dmin,dmax,normal,fx,fy,fz,floor_z,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz\n";
    for (int i=1; i<=400; ++i) {
        if (!system.DoStepDynamics(.001)) throw std::runtime_error("Step failed");
        auto report=std::make_shared<Report>();
        system.GetContactContainer()->ReportAllContacts(report);
        auto r=plate->GetRot();
        std::cout << i << ',' << system.GetChTime() << ',' << report->count
                  << ',' << report->rmin << ',' << report->rmax
                  << ',' << report->dmin << ',' << report->dmax << ',' << report->load;
        auto xyz=[](ChVector3d v){ std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        xyz(plate->GetContactForce());
        std::cout << ',' << floor->GetContactForce().z();
        xyz(plate->GetPos());
        xyz(plate->GetPosDt());
        std::cout << ',' << r.e0() << ',' << r.e1() << ',' << r.e2() << ',' << r.e3();
        xyz(plate->GetAngVelLocal());
        std::cout << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/triangle.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/triangle"
"$out/triangle" > "$out/triangle-cpp.csv"
node --input-type=module - "$js" "$wasm" "$out" "$(setting CH_USE_BULLET_DOUBLE)" <<'JS' | tee "$out/triangle-comparison.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [js, wasm, out, precision] = process.argv.slice(2);
const { createSystem } = await import(pathToFileURL(js));
const world = await createSystem(await readFile(wasm));
const triangle = (vertices, sweepRadius) => ({ vertices, triangles: [[0,1,2]], sweepRadius });
function initialize(z, speed) {
    world.reset([0,0,-10]);
    world.setHertz(true);
    const floor = world.addBody({ fixed:true,
        mesh:triangle([[-2,-2,0],[2,-2,0],[0,2,0]], 0.015) });
    const plate = world.addBody({ mass:3, position:[0,0,z],
        mesh:triangle([[-0.1,-0.1,0],[0,0.2,0],[0.1,-0.1,0]], 0.025) });
    world.setVelocity(plate,[0,0,speed]);
    return {floor,plate};
}
const {floor,plate} = initialize(0.03925,0);
assert.ok(world.hertz());
for (const id of [floor,plate]) assert.deepEqual(world.hertzMaterial(id),{young:2e5,poisson:0.3});
const header = "step,time,count,rmin,rmax,dmin,dmax,normal,fx,fy,fz,floor_z,x,y,z,vx,vy,vz,qw,qx,qy,qz,wx,wy,wz";
const rows=[];
for(let i=1;i<=400;i++) {
    // ChSystem retains the start-of-step collision report after integrating.
    // Wasm recomputes contacts at the current pose, so query before stepping.
    const hits=world.contacts();
    assert.equal(hits.length,3);
    const bounds=key=>[Math.min(...hits.map(c=>c[key])),Math.max(...hits.map(c=>c[key]))];
    const before=world.state(plate);
    world.step(.001);
    const {position,velocity,orientation,angularVelocity}=world.state(plate);
    const f=world.contactLoad(plate).force;
    const ground=world.contactLoad(floor).force;
    assert.ok(Math.abs(f[2]+ground[2])<1e-12);
    assert.ok(Math.abs(velocity[2]-before.velocity[2]-.001*(f[2]/3-10))<1e-12);
    assert.ok(Math.abs(position[2]-before.position[2]-.001*velocity[2])<1e-12);
    rows.push([i,world.time,hits.length,...bounds("effectiveRadius"),...bounds("depth"),f[2],...f,ground[2],...position,...velocity,...orientation,...angularVelocity]);
}
await writeFile(out+"/triangle-wasm.csv",[header,...rows.map(r=>r.join(","))].join("\n")+"\n");
const [first,...values]=(await readFile(out+"/triangle-cpp.csv","utf8")).trim().split(/\r?\n/);
assert.equal(first,header);
assert.equal(values.length,rows.length);
const ref=values.map(line=>line.split(",").map(Number));
const keys=header.split(",");
const single=precision==="OFF";
let z=0.03925, speed=0, maxDepthError=0, maxReplay=0;
for (const row of ref) {
    assert.equal(row.length,keys.length);
    assert.ok(row.every(Number.isFinite));
    // Bullet receives the rounded transform, offsets the swept point on B,
    // derives A using the signed depth and refreshes both world witnesses.
    const f=single ? Math.fround : x=>x;
    const b=f(f(z)-f(0.025)), a=f(b-f(f(z)-0.04));
    maxDepthError=Math.max(maxDepthError,Math.abs(f(b-a)-row[5]),Math.abs(f(b-a)-row[6]));
    // Repeat the Wasm force evaluation at exactly the measured incoming
    // contact depth and velocity to isolate the Hertz constitutive law.
    const ids=initialize(0.04+row[5],speed);
    world.step(0.001);
    maxReplay=Math.max(maxReplay,Math.abs(world.contactLoad(ids.plate).force[2]-row[10]));
    z=row[14];
    speed=row[17];
}
const differences = keys.map((key,j)=>{
    const errors=rows.map((r,i)=>Math.abs(r[j]-ref[i][j]));
    const max=Math.max(...errors);
    const i=errors.indexOf(max);
    return {key,max,step:i+1,cpp:ref[i][j],wasm:rows[i][j]};
});
console.table(differences);
console.log({steps:rows.length,precision,maxDepthError,maxReplay});
assert.ok(maxReplay<1e-9,"Hertz force at C++ depth and velocity");
assert.ok(maxDepthError<1e-14,"Bullet depth reconstruction");
for (const {key,max} of differences) {
    // Free-running trajectories also include Bullet's scalar precision.
    const tolerance = ["step","count","rmin","rmax"].includes(key) ? 0 :
        ["normal","fx","fy","fz","floor_z"].includes(key) ? (single ? 1e-4:1e-8) :
        ["vx","vy","vz"].includes(key) ? (single ? 1e-7:1e-10) :
        (single ? 1e-8:1e-12);
    assert.ok(max<=tolerance,key+" max error "+max+" exceeds "+tolerance);
}
JS
