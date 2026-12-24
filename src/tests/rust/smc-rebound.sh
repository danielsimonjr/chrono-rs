#!/usr/bin/env bash
# Linux, Python 3, C++17, a shared Chrono_core build, optional Node >=20.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash smc-rebound.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Two runs of the sequential restitution tests with Bullet. The first keeps all
# defaults, the second supplies the exact sphere-pair effective radius, 0.25 m.
# Optional Wasm comparison tests both modes. Each trajectory row contains the
# post-step state and the contact geometry/forces used to advance that step.
# Output includes trajectories.csv, summary.csv, and with Wasm, comparison.csv.
# Summary records the upstream 1e-3 check against requested restitution. Our
# comparison uses measured C++ trajectories since clipping prevents tension.
# C++ MultiStep reduces to OneStep here, with no tangential motion.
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
fixture_path=$root/src/tests/unit_tests/smc_contact/sequential/utest_SMC_cor_normal.cpp

# Keep the constructor, destructor, simulation settings, and helper code of
# the actual test. Supply its parameter tuples without requiring gtest.
python3 - "$fixture_path" > "$out/rebound.cpp" <<'PY'
from pathlib import Path
import sys
src=Path(sys.argv[1]).read_text()
print(r'''
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <tuple>
#define SMC_SEQUENTIAL
#include "tests/unit_tests/smc_contact/utest_SMC.h"
#include "chrono/collision/ChCollisionInfo.h"
#include "chrono/physics/ChContactContainer.h"

using Model=ChSystemSMC::ContactForceModel;
struct CorNormalTest {
    Model model;
    float input;
    auto GetParam() const { return std::make_tuple(model,input); }
''')
fixture=src[src.index('    CorNormalTest() {'):src.index('TEST_P(')]
print(fixture.replace('CorNormalTest() {','CorNormalTest(Model law, float cor) : model(law), input(cor) {',1))
print(src[src.index('double t_end ='):src.index('while (sys->GetChTime()')])
PY
cat >> "$out/rebound.cpp" <<'CPP'
struct Contact : ChContactContainer::ReportContactCallback {
    int count = 0;
    double distance = 0, radius = 0, force = 0, pa = 0, pb = 0, ny = 0;
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& frame,
                         double gap, double effective, const ChVector3d& local, const ChVector3d&,
                         ChContactable*, ChContactable*, int) override {
        count++;
        distance=gap;
        radius=effective;
        force=local.x();
        pa=a.y();
        pb=b.y();
        ny=frame(1,0);
        return true;
    }
};

void simulate(const char* mode, Model model, float input, std::ostream& log) {
    CorNormalTest fixture(model,input);
    const auto name=ForceModel_name(model);
    auto sys=fixture.sys;
    auto a=fixture.body1, b=fixture.body2;
    auto hit=std::make_shared<Contact>();
    const double dt=fixture.time_step;
    int steps=0, active=0, clipped=0, first=0, last=0;
    double radius=0, peak=0, load=0, gapError=0, momentumError=0;
    while (sys->GetChTime() < t_end) {
        const double gap=a->GetPos().y()-b->GetPos().y()-1;
        const double previous=a->GetPosDt().y();
        if (!sys->DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        steps++;
        *hit=Contact{};
        sys->GetContactContainer()->ReportAllContacts(hit);
        if (hit->count>1) throw std::runtime_error("more than one contact for a sphere pair");
        if (hit->count) {
            if (!first) { first=steps; radius=hit->radius; }
            if (hit->radius!=radius || hit->distance>=0 || hit->force<0)
                throw std::runtime_error("inconsistent contact report");
            last=steps;
            active++;
            if (hit->force==0) clipped++;
            peak=std::max(peak,-hit->distance);
            load=std::max(load,hit->force);
            gapError=std::max(gapError,std::abs(gap-hit->distance));
        }
        const auto fa=a->GetContactForce().y(), fb=b->GetContactForce().y();
        momentumError=std::max({momentumError,std::abs(fa+fb),std::abs(fa-hit->force),
                                std::abs((a->GetPosDt().y()-previous)/dt-fa)});
        log << mode << ',' << name << ',' << input << ',' << steps << ',' << sys->GetChTime()
            << ',' << a->GetPos().y() << ',' << a->GetPosDt().y()
            << ',' << b->GetPos().y() << ',' << b->GetPosDt().y()
            << ',' << hit->count << ',' << hit->radius << ',' << hit->distance << ',' << gap
            << ',' << hit->pa << ',' << hit->pb << ',' << hit->ny
            << ',' << hit->force << ',' << fa << ',' << fb << '\n';
    }
    const auto cor=(b->GetPosDt()-a->GetPosDt()).Length()/fixture.rel_vm_in;
    if (!first || !std::isfinite(cor)) throw std::runtime_error("invalid rebound");
    std::cout << mode << ',' << name << ',' << input << ',' << cor << ',' << (std::abs(cor-input)<=.001)
              << ',' << sys->GetTimestepper()->GetTypeAsString() << ',' << sys->GetSolver()->GetTypeAsString()
              << ',' << dt << ',' << steps << ',' << radius << ',' << first << ',' << last
              << ',' << active << ',' << clipped << ',' << peak << ',' << load
              << ',' << gapError << ',' << momentumError << std::endl;
}

int main(int argc, char** argv) {
    if (argc!=2) return 1;
    std::ofstream log(argv[1]);
    log.exceptions(std::ios::badbit|std::ios::failbit);
    log << std::setprecision(17)
        << "mode,model,input,step,t,y1,v1,y2,v2,contacts,eff_radius,gap,exact_start_gap,pA_y,pB_y,normal_y,F_normal,F1_y,F2_y\n";
    std::cout << std::setprecision(17)
              << "mode,model,input,cor_out,within_1e-3,stepper,solver,dt,steps,eff_radius,first,last,contacts,zero_force,max_overlap,max_load,max_gap_error,max_force_error\n";
    auto run=[&](const char* mode) {
        for (auto model : {Model::Hooke,Model::Hertz,Model::PlainCoulomb})
            for (float input : {0.f,.25f,.5f,.75f,1.f})
                simulate(mode,model,input,log);
    };
    run("default");
    ChCollisionInfo::SetDefaultEffectiveCurvatureRadius(.25);
    run("matched");
    log.close();
}
CPP

"${CXX:-$compiler}" -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$build" -I"$root/src" -isystem "$root/src/chrono_thirdparty" -isystem "$eigen" \
    -c "$out/rebound.cpp" -o "$out/rebound.o"
"${CXX:-$compiler}" "$out/rebound.o" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -pthread -o "$out/rebound"
"$out/rebound" "$out/trajectories.csv" | tee "$out/summary.csv"

if [[ $# == 2 ]]; then exit 0; fi
node --input-type=module - "$out/trajectories.csv" "$3" <<'JS' | tee "$out/comparison.csv"
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
const [file,dir]=process.argv.slice(2);
const {createSystem}=await import(pathToFileURL(resolve(dir,'chrono.mjs')));
const module=await WebAssembly.compile(readFileSync(resolve(dir,'chrono_rs.wasm')));
const world=await createSystem(module);
const probe=await createSystem(module);
const dt=3e-5;
function configure(sim,mode,model,restitution,y,v) {
    sim.reset();
    // This override affects the force law only. The reported contact
    // always retains the geometric radius for two 0.5 m spheres.
    const effectiveRadius=mode==='default' ? .1 : null;
    sim.setSmc({model,effectiveRadius});
    assert.equal(sim.smc().model,model);
    assert.equal(sim.smc().effectiveRadius,effectiveRadius);
    for (const sign of [1,-1]) {
        const id=sim.addBody({mass:1,radius:.5,position:[0,sign*y,0]});
        sim.setHertzMaterial(id,{young:2e5,poisson:.3});
        sim.setMaterial(id,{friction:.3,restitution});
        sim.setVelocity(id,[0,sign*v,0]);
    }
}
// Bullet may use single-precision geometry. In addition to a free run,
// replay the observed start-of-step penetration and incoming velocities
// one contact at a time to isolate the force law from any geometric drift.
console.log('mode,model,input,steps,cor_cpp,cor_wasm,cor_error,contacts_cpp,contacts_wasm,max_y_error,max_v_error,max_F_error,max_gap_error,max_F_error_prescribed_gap');
let groups=0,rows=0,maxY,maxV,maxF,maxG,maxReplay,cppCount,wasmCount,previous;
for (const line of readFileSync(file,'utf8').trimEnd().split('\n')) {
    if (!line || line.startsWith('mode,')) continue;
    const [mode,name,...values]=line.split(',');
    const model=name[0].toLowerCase()+name.slice(1);
    assert(mode==='default'|| mode==='matched');
    const [input,step,time,y1,v1,y2,v2,count,radius,gap,exact,pa,pb,ny,fn,f1,f2]=values.map(Number);
    if (step===1) {
        configure(world,mode,model,input,.625,-1);
        groups++;
        rows=0;
        maxY=maxV=maxF=maxG=maxReplay=cppCount=wasmCount=0;
        previous=-1;
    }
    assert.equal(step,++rows);
    const hits=world.contacts();
    assert(hits.length<=1);
    wasmCount+=hits.length;
    cppCount+=count;
    if (count) {
        assert.equal(radius,mode==='default' ? .1 : .25);
        assert(gap<0);
        configure(probe,mode,model,input,(1+gap)*.5,previous);
        const [hit]=probe.contacts();
        assert.equal(hit.effectiveRadius,.25);
        probe.step(dt);
        maxReplay=Math.max(maxReplay,Math.abs(probe.contactLoad(0).force[1]-f1),Math.abs(probe.contactLoad(1).force[1]-f2));
    }
    previous=v1;
    maxG=Math.max(maxG,Math.abs((hits[0]?.depth??0)-gap));
    world.step(dt);
    const a=world.state(0),b=world.state(1);
    maxY=Math.max(maxY,Math.abs(a.position[1]-y1),Math.abs(b.position[1]-y2));
    maxV=Math.max(maxV,Math.abs(a.velocity[1]-v1),Math.abs(b.velocity[1]-v2));
    maxF=Math.max(maxF,Math.abs(world.contactLoad(0).force[1]-f1),Math.abs(world.contactLoad(1).force[1]-f2));
    if (time>=.5) {
        const cpp=Math.abs(v1-v2)*.5,wasm=Math.abs(a.velocity[1]-b.velocity[1])*.5;
        console.log([mode,name,input,step,cpp,wasm,Math.abs(cpp-wasm),cppCount,wasmCount,maxY,maxV,maxF,maxG,maxReplay].join(','));
        assert.equal(step,16667);
        assert(cppCount>0 && wasmCount>0);
        // Allow for Bullet's single-precision geometry in the free run.
        assert(maxY<1e-6 && maxV<1e-5 && maxG<1e-6 && maxF<.1);
        assert(Math.abs(cpp-wasm)<1e-6);
        assert(maxReplay<1e-8,'force mismatch at identical gap and incoming speed');
    }
}
assert.equal(groups,30);
assert.equal(rows,16667);
JS
