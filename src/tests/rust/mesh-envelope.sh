#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash mesh-envelope.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Two connected triangles with zero or split positive sweep radii. Test
# separate collision envelopes, contact reporting and speculative response.
# Binary fractions make the physical gaps exact in single-precision Bullet.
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
cat > "$out/mesh-envelope.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1./64, mass = 3, unit = 1./1024;

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* plate;
    int count = 0;
    double gap = 0, floor_z = 0, plate_z = 0, force = 0;
    explicit Report(ChBody* p) : plate(p) {}
    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane,
                         double distance, double radius, const V& local, const V&,
                         ChContactable* A, ChContactable* B, int) override {
        if (A != plate && B != plate) throw std::runtime_error("wrong body");
        double sign = B == plate ? 1. : -1.;
        if ((sign*plane.GetAxisX()-VECT_Z).Length()>1e-12 || radius != 0.1)
            throw std::runtime_error("unexpected normal or effective radius");
        const V& p = B == plate ? b : a;
        const V& q = B == plate ? a : b;
        if ((p-q-distance*VECT_Z).Length()>1e-12 ||
            (count && (distance!=gap || q.z()!=floor_z || p.z()!=plate_z)))
            throw std::runtime_error("inconsistent physical witnesses");
        ++count;
        gap = distance;
        floor_z = q.z();
        plate_z = p.z();
        force += sign*(plane*local).z();
        return true;
    }
};

void trial(double r0, double r1, double e0, double e1, double z, double speed, bool reverse) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(1.);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material=std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0);
    auto make_body=[&](bool fixed, double sweep, double envelope) {
        auto mesh=std::make_shared<ChTriangleMeshConnected>();
        if (fixed) mesh->AddTriangle({-2,-2,0},{2,-2,0},{0,2,0});
        else mesh->AddTriangle({-.125,-.125,0},{0,.25,0},{.125,-.125,0});
        auto body=std::make_shared<ChBody>();
        body->SetMass(fixed ? 1. : mass);
        body->SetInertiaXX({1,1,1});
        body->SetFixed(fixed);
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,fixed,false,sweep));
        body->GetCollisionModel()->SetEnvelope(static_cast<float>(envelope));
        body->EnableCollision(true);
        return body;
    };
    auto floor=make_body(true,r0,e0), plate=make_body(false,r1,e1);
    plate->SetPos(z*VECT_Z);
    plate->SetPosDt(speed*VECT_Z);
    sys.AddBody(reverse ? plate : floor);
    sys.AddBody(reverse ? floor : plate);
    if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
    auto report=std::make_shared<Report>(plate.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    if (std::abs(plate->GetContactForce().z()-report->force)>1e-10 ||
        std::abs(floor->GetContactForce().z()+report->force)>1e-10 ||
        plate->GetAngVelLocal().Length()>1e-9)
        throw std::runtime_error("inconsistent loads");
    std::cout<<r0<<','<<r1<<','<<e0<<','<<e1<<','<<z<<','<<speed<<','<<reverse<<','
             <<report->count<<','<<report->gap<<','<<report->floor_z<<','<<report->plate_z<<','
             <<dt*report->force<<','<<plate->GetPosDt().z()<<','<<plate->GetPos().z()<<'\n';
}

int main() {
    std::cout<<std::setprecision(17)<<"r0,r1,e0,e1,z,v,reverse,count,gap,floorZ,plateZ,J,vAfter,zAfter\n";
    for (int swept : {0,1})
        for (auto e : std::array<std::array<int,2>,4>{{{0,0},{4,0},{0,4},{1,3}}})
            for (int h=0; h<=13; ++h)
                for (double v : {-.5,-.0625,.5})
                    for (bool reverse : {false,true})
                        trial(3*swept*unit,5*swept*unit,e[0]*unit,e[1]*unit,h*unit,v,reverse);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/mesh-envelope.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-envelope"
"$out/mesh-envelope" > "$out/mesh-envelope.csv"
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
node --input-type=module - "$out" "$js" "$wasm" <<'JS' | tee "$out/mesh-envelope-comparison.txt"
import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [out, js, wasm] = process.argv.slice(2);
const world = js && await (await import(pathToFileURL(js))).createSystem(await readFile(wasm));
const rows = (await readFile(out+"/mesh-envelope.csv","utf8")).trim().split(/\r?\n/).slice(1);
const dt=1/64, mass=3;
const max = {cppImpulse:0, cppSpeed:0, cppPosition:0};
let contacts=0, positive=0, speculative=0;
for (const line of rows) {
    const values=line.split(",").map(Number);
    assert.equal(values.length,14);
    assert.ok(values.every(Number.isFinite));
    const [r0,r1,e0,e1,z,speed,reverse,count,gap,floorZ,plateZ,impulse,vAfter,zAfter]=values;
    function check(key,actual,expected,tolerance=1e-9) {
        const error=Math.abs(actual-expected);
        assert.ok(error<=tolerance, key+" got "+actual+", expected "+expected+" for "+line);
        max[key]=Math.max(max[key]??0,error);
    }
    // Connected triangles require a strictly positive bare separation.
    // Envelope contributes only to detection, never to the physical gap.
    const physical=z-r0-r1;
    const detected=z>0 && physical<e0+e1;
    assert.equal(count,detected?3:0,line);
    if (count) {
        contacts+=count;
        assert.equal(gap,physical,line);
        assert.equal(floorZ,r0,line);
        assert.equal(plateZ,z-r1,line);
        if (gap>0) {
            positive++;
            if (impulse>1e-9) speculative++;
        }
    }
    const expected=detected ? Math.max(-physical/dt,speed) : speed;
    check("cppImpulse",impulse,mass*(expected-speed));
    check("cppSpeed",vAfter,expected);
    check("cppPosition",zAfter,z+dt*expected);
    if (!world) continue;

    world.reset();
    world.setNsc({friction:0,restitution:0,recovery:1,maxRecoverySpeed:1});
    world.setJointSolver("bb-contact");
    const body = fixed => {
        const vertices=fixed ? [[-2,-2,0],[2,-2,0],[0,2,0]] :
            [[-.125,-.125,0],[0,.25,0],[.125,-.125,0]];
        const mesh={vertices,triangles:[[0,1,2]],sweepRadius:fixed?r0:r1};
        const id=world.addBody({fixed,mass:fixed?1:mass,position:[0,0,fixed?0:z],mesh});
        world.setCollisionEnvelope(id,fixed?e0:e1);
        return id;
    };
    const first=body(!reverse), second=body(!!reverse);
    const [floor,plate]=reverse?[second,first]:[first,second];
    world.setVelocity(plate,[0,0,speed]);
    const hits=world.contacts();
    assert.equal(hits.length,count,line);
    for (const hit of hits) {
        const sign=hit.b===plate?1:-1;
        const [base,top]=sign===1?[hit.pointA,hit.pointB]:[hit.pointB,hit.pointA];
        check("gap",hit.depth,gap,1e-12);
        check("floorZ",base[2],floorZ,1e-12);
        check("plateZ",top[2],plateZ,1e-12);
        check("witness",Math.hypot(top[0]-base[0],top[1]-base[1]),0,1e-12);
        check("normal",sign*hit.normal[2],1,1e-12);
        check("radius",hit.effectiveRadius,0.1,1e-12);
    }
    world.step(dt);
    const state=world.state(plate);
    check("plateImpulse",dt*world.contactLoad(plate).force[2],impulse);
    check("floorImpulse",dt*world.contactLoad(floor).force[2],-impulse);
    check("speed",state.velocity[2],vAfter);
    check("position",state.position[2],zAfter);
    check("rotation",Math.hypot(...state.angularVelocity),0);
}
assert.equal(rows.length,672);
assert.equal(contacts,882);
assert.equal(positive,108);
assert.equal(speculative,36);
console.log({cases:rows.length,contacts,positive,speculative,wasm:Boolean(world),max});
JS
