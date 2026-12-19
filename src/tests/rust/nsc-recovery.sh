#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash nsc-recovery.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Full ChSystemNSC, Bullet detection and unpreconditioned Barzilai-Borwein.
# One frictionless sphere against a fixed box or a second mobile sphere
# of double the mass. Test both body orders along each coordinate axis.
# Geometry uses binary fractions to make the Bullet witnesses exact even
# with single-precision coordinates. Inputs and results use SI units.
# contacts.csv records the reference. comparison.csv checks the closed
# form and, when a Wasm directory is supplied, Rust's bb-contact solver.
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
cat > "$out/recovery.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/utils/ChUtilsCreators.h"
using namespace chrono;
using V=ChVector3d;
constexpr double radius=.5, mass=2, step=1./128;

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* sphere;
    int count=0;
    double distance=0;
    V force=VNULL,normal=VNULL;
    explicit Report(ChBody* body):sphere(body){}
    bool OnReportContact(const V&, const V&, const ChMatrix33<>& frame,
                         double gap, double, const V& f, const V&,
                         ChContactable* a, ChContactable* b, int) override {
        ++count;
        if (a!=sphere && b!=sphere) throw std::runtime_error("unexpected body");
        const double sign=b==sphere?1.:-1.;
        force=sign*(frame*f);
        normal=sign*frame.GetAxisX();
        distance=gap;
        return true;
    }
};

struct Case {
    const char* name;
    double closing;
    float restitution;
    double threshold,depth,limit;
    double gravity=0,dt=step;
};

void simulate(Case c,int axis,bool pair,bool reverse){
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    sys.SetMinBounceSpeed(c.threshold);
    sys.SetMaxPenetrationRecoverySpeed(c.limit);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver=sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    V n(0),size(4,4,4);
    n[axis]=1;
    size[axis]=.25;
    sys.SetGravitationalAcceleration(c.gravity*n);
    auto body=[&](bool top){
        auto material=chrono_types::make_shared<ChContactMaterialNSC>();
        material->SetFriction(0);
        material->SetRestitution(top?c.restitution:1.f);
        auto b=chrono_types::make_shared<ChBody>();
        b->SetMass(top?mass:2*mass);
        b->SetInertiaXX(V(.2,.2,.2));
        b->EnableCollision(true);
        if(top||pair) {
            b->SetPos((top?radius-c.depth:-radius)*n);
            b->SetPosDt(c.closing*(top?(pair?-.75:-1):.25)*n);
            utils::AddSphereGeometry(b.get(),material,radius,VNULL,QUNIT,false);
        } else {
            b->SetPos(-.125*n);
            b->SetFixed(true);
            utils::AddBoxGeometry(b.get(),material,size,VNULL,QUNIT,false);
        }
        return b;
    };
    auto a=body(true),b=body(false);
    sys.AddBody(reverse?b:a);
    sys.AddBody(reverse?a:b);
    if(!sys.DoStepDynamics(c.dt)) throw std::runtime_error("integration failed");
    auto report=std::make_shared<Report>(a.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    if(report->count!=1) throw std::runtime_error(std::string("expected one contact for ")+c.name);
    if((report->normal-n).Length()>1e-12) throw std::runtime_error("unexpected contact normal");
    std::cout<<c.name<<','<<axis<<','<<pair<<','<<reverse<<','<<c.dt<<','<<c.closing<<','<<c.restitution
             <<','<<c.threshold<<','<<c.depth<<','<<c.limit<<','<<c.gravity<<','<<report->distance
             <<','<<c.dt*report->force.Dot(n)<<','<<a->GetPosDt().Dot(n)<<','<<b->GetPosDt().Dot(n)
             <<','<<a->GetPos().Dot(n)<<','<<b->GetPos().Dot(n)<<'\n';
}

int main() {
    std::cout<<std::setprecision(17)
        <<"case,axis,pair,reverse,dt,closing,restitution,threshold,depth,limit,gravity,gap,J,vA,vB,xA,xB\n";
    // Squaring 0.5 - 2^-12 also fits a float, avoiding a one-ulp
    // recovery-depth discrepancy on the reversed box-sphere path.
    constexpr double shallow=1./4096,deep=1./64;
    for(Case c:{
        Case{"below",.375,.25f,.125,shallow,1},
        Case{"equal",.5,.25f,.125,shallow,1},
        Case{"above",.5+0x1p-20,.25f,.125,shallow,1},
        Case{"priority",1,.25f,.125,deep,1},
        Case{"priority-unclamped",1,.25f,.125,deep,4},
        Case{"no-clamp-on-bounce",2,.75f,.125,shallow,.25},
        Case{"zero-limit-bounce",.5,1.f,0,shallow,0},
        Case{"zero-threshold",.03125,.125f,0,deep,1},
        Case{"no-bounce",.75,0,0,shallow,1},
        Case{"submicron",0,0,.125,0x1p-22,1},
        Case{"near-micron",.25,0,.125,0x1p-20,1},
        Case{"small",0,.5f,.125,0x1p-18,1},
        Case{"settle",0,.5f,.125,shallow,1},
        Case{"double-step",0,.5f,.125,shallow,1,0,2*step},
        Case{"clamp",0,.5f,.125,deep,.625},
        Case{"at-clamp",.5,.25f,.125,1./256,.5},
        Case{"no-recovery",.5,0,0,deep,0},
        Case{"depart-slow",-.125,.75f,0,deep,.5},
        Case{"depart-fast",-1,.75f,0,deep,.5},
        // Contact bias uses pre-step velocity, while the impulse also
        // compensates for the free velocity change due to gravity.
        Case{"gravity-threshold",.5,.25f,.125,shallow,1,-16},
        Case{"gravity-bounce",1,.5f,.125,deep,1,-16}
    }) for(int axis:{0,1,2}) for(bool pair:{false,true}) for(bool reverse:{false,true})
        simulate(c,axis,pair,reverse);
}
CPP
"${CXX:-$compiler}" -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$build" -I"$root/src" -isystem "$root/src/chrono_thirdparty" -isystem "$eigen" \
    "$out/recovery.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -pthread -o "$out/recovery"
"$out/recovery" > "$out/contacts.csv"

node --input-type=module - "$out/contacts.csv" "${3:-}" <<'JS' | tee "$out/comparison.csv"
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
const [file,dir]=process.argv.slice(2);
const api=dir?await import(pathToFileURL(resolve(dir,'chrono.mjs'))):null;
const world=api?await api.createSystem(readFileSync(resolve(dir,'chrono_rs.wasm'))):null;
const maxima={};
let context;
function check(key,a,b,tolerance=1e-9) {
    const error=Math.abs(a-b);
    maxima[key]=Math.max(maxima[key]??0,error);
    assert(error<=tolerance,context+' '+key+' error '+error+' actual '+a+' expected '+b);
}
function run(c) {
    const {axis,pair,reverse,dt,closing,restitution,threshold,depth,limit,gravity}=c;
    const along=value=>[0,1,2].map(i=>i===axis?value:0);
    world.reset(along(gravity));
    world.setJointSolver('bb-contact');
    world.setNsc({friction:0,restitution,bounceThreshold:threshold,recovery:1,maxRecoverySpeed:limit});
    const ids=[];
    for(const side of reverse?[1,0]:[0,1]){
        const fixed=side===1&&!pair;
        const shape=fixed?{box:[0,1,2].map(i=>i===axis ? .25 : 4)}:{radius:.5};
        const position=along(side===0 ? .5-depth : pair ? -.5 : -.125);
        const id=world.addBody({mass:side===0?2:4,fixed,position,...shape});
        ids[side]=id;
        if(side===1) world.setMaterial(id,{restitution:1});
        if(!fixed){
            world.setInertia(id,[.2,.2,.2]);
            world.setVelocity(id,along(closing*(side===0?(pair?-.75:-1):.25)));
        }
    }
    const hits=world.contacts();
    assert.equal(hits.length,1);
    check('wasmDepth',hits[0].depth,-depth,1e-14);
    check('wasmNormal',hits[0].normal[axis],hits[0].b===ids[0]?1:-1,1e-14);
    world.step(dt);
    const [a,b]=ids.map(id=>world.state(id));
    const [fa,fb]=ids.map(id=>world.contactLoad(id));
    for(const i of [0,1,2]){
        check('actionReaction',dt*(fa.force[i]+fb.force[i]),0);
        if(i!==axis) check('transverse',dt*fa.force[i],0);
        check('spinA',a.angularVelocity[i],0);
        check('spinB',b.angularVelocity[i],0);
    }
    return [dt*fa.force[axis],a.velocity[axis],b.velocity[axis],a.position[axis],b.position[axis]];
}
// Positive closing speed means approach. ChContactNSC compares the
// pre-step rebound e*v to the threshold, strictly. Only a failed bounce
// test uses the recovery speed limit. Unilateral impulses cannot pull.
function predicted({pair,dt,closing,restitution,threshold,depth,limit,gravity}){
    const bounce=closing*restitution;
    const active=bounce>threshold;
    const target=active?bounce:Math.min(depth/dt,limit);
    const freeA=closing*(pair?-.75:-1)+gravity*dt;
    const freeB=pair?closing*.25+gravity*dt:0;
    const J=Math.max(0,target-freeA+freeB)/(.5+pair*.25);
    const a=freeA+J/2,b=freeB-pair*J/4;
    const branch=active?'bounce':J===0?'depart':target<depth/dt?'clamp':'recover';
    return {branch,target,values:[J,a,b,.5-depth+dt*a,(pair?-.5:-.125)+dt*b]};
}
const rows=readFileSync(file,'utf8').trim().split('\n').slice(1);
assert.equal(rows.length,252);
const branches={bounce:0,recover:0,clamp:0,depart:0};
const keys=['J','vA','vB','xA','xB'];
console.log('case,axis,pair,reverse,branch,target,J_exact,J_cpp,J_wasm,speed_exact,speed_cpp,speed_wasm,delta_J,delta_vA,delta_vB,delta_xA,delta_xB');
for(const row of rows){
    const [name,...data]=row.split(',');
    const numbers=data.map(Number);
    assert(numbers.length===16 && numbers.every(Number.isFinite));
    const [axis,pair,reverse,dt,closing,restitution,threshold,depth,limit,gravity,gap,...cpp]=numbers;
    const config={axis,pair,reverse,dt,closing,restitution,threshold,depth,limit,gravity};
    context=[name,axis,pair,reverse].join('/');
    check('bulletDepth',gap,-depth,1e-14);
    const {branch,target,values}=predicted(config);
    branches[branch]++;
    const wasm=world?run(config):null;
    for(const [i,key] of keys.entries()){
        check('cpp_'+key,cpp[i],values[i]);
        if(wasm){
            check('wasm_'+key,wasm[i],values[i]);
            check('agreement_'+key,wasm[i],cpp[i]);
        }
    }
    const delta=wasm?wasm.map((value,i)=>Math.abs(value-cpp[i])):Array(5).fill('');
    const speed=values=>values[1]-values[2];
    console.log([name,axis,pair,reverse,branch,target,values[0],cpp[0],wasm?.[0],
                 speed(values),speed(cpp),wasm?speed(wasm):'',...delta].join(','));
}
assert(Object.values(branches).every(n=>n>0));
console.error({checked:rows.length,bbMatched:world?rows.length:0,branches,maxima});
JS
