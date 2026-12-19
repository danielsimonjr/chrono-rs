#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash nsc-envelope.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Full ChSystemNSC/Bullet, unpreconditioned BB, 2 kg sphere against a
# fixed box or a moving 4 kg sphere. Binary fractions limit Bullet
# rounding. The reversed sphere/box path can shift one witness by
# 2^-25 m on deeper overlaps whose recovery is clamped or replaced.
# contacts.csv contains the C++ results. comparison.csv labels cutoff
# differences and checks analytical and (optionally) Wasm results.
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
cat > "$out/envelope.cpp" <<'CPP'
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
constexpr double dt=1./128, unit=1./256, threshold=.125, limit=.625;

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* sphere;
    int count=0;
    double gap=0;
    V force=VNULL,normal=VNULL,upper=VNULL,lower=VNULL;
    explicit Report(ChBody* body):sphere(body){}
    bool OnReportContact(const V& pa, const V& pb, const ChMatrix33<>& frame,
                         double distance, double, const V& f, const V&,
                         ChContactable* a, ChContactable* b, int) override {
        if (++count>1 || (a!=sphere && b!=sphere)) throw std::runtime_error("unexpected contact");
        const double sign=b==sphere?1.:-1.;
        force=sign*(frame*f);
        normal=sign*frame.GetAxisX();
        gap=distance;
        upper=b==sphere?pb:pa;
        lower=b==sphere?pa:pb;
        return true;
    }
};

struct Case {
    const char* name;
    double gap,closing,restitution=0,cohesion=0;
    double upper=2*unit,lower=unit;
};

void simulate(Case c,int axis,bool pair,bool reverse) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    sys.SetMinBounceSpeed(threshold);
    sys.SetMaxPenetrationRecoverySpeed(limit);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver=sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    V n(0),size(4,4,4);
    n[axis]=1;
    size[axis]=.25;
    auto body=[&](bool top) {
        auto material=chrono_types::make_shared<ChContactMaterialNSC>();
        material->SetFriction(0);
        material->SetRestitution(c.restitution);
        material->SetCohesion(c.cohesion);
        auto b=chrono_types::make_shared<ChBody>();
        b->SetMass(top?2:4);
        b->SetInertiaXX(V(.2,.2,.2));
        b->EnableCollision(true);
        if(top||pair) {
            b->SetPos((top ? .5+c.gap : -.5)*n);
            b->SetPosDt(c.closing*(top?(pair?-.75:-1):.25)*n);
            utils::AddSphereGeometry(b.get(),material,.5,VNULL,QUNIT,false);
        } else {
            b->SetPos(-.125*n);
            b->SetFixed(true);
            utils::AddBoxGeometry(b.get(),material,size,VNULL,QUNIT,false);
        }
        b->GetCollisionModel()->SetEnvelope(top?c.upper:c.lower);
        return b;
    };
    auto a=body(true),b=body(false);
    sys.AddBody(reverse?b:a);
    sys.AddBody(reverse?a:b);
    if(!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
    auto report=std::make_shared<Report>(a.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    if(report->count) {
        if((report->normal-n).Length()>1e-12 || (report->upper-c.gap*n).Length()>4e-8 ||
           report->lower.Length()>4e-8 || std::abs(report->gap-c.gap)>4e-8)
            throw std::runtime_error(std::string("unexpected witnesses for ")+c.name);
    }
    const auto& rows=sys.GetSystemDescriptor()->GetConstraints();
    if(rows.size()!=unsigned(3*report->count)) throw std::runtime_error("unexpected row count");
    const double rhs=rows.empty()?0:rows.front()->GetRightHandSide();
    if((report->force-a->GetContactForce()).Length()>1e-9) throw std::runtime_error("inconsistent load");
    std::cout<<c.name<<','<<axis<<','<<pair<<','<<reverse<<','<<dt<<','<<threshold<<','<<limit
             <<','<<c.gap<<','<<c.upper<<','<<c.lower<<','<<c.closing<<','<<c.restitution<<','<<c.cohesion
             <<','<<report->count<<','<<report->gap<<','<<rhs<<','<<dt*report->force.Dot(n)
             <<','<<a->GetPosDt().Dot(n)<<','<<b->GetPosDt().Dot(n)
             <<','<<a->GetPos().Dot(n)<<','<<b->GetPos().Dot(n)<<'\n';
}

int main() {
    std::cout<<std::setprecision(17)
        <<"case,axis,pair,reverse,dt,threshold,limit,gap,upper,lower,closing,restitution,cohesion,contacts,reportedGap,rhs,J,vA,vB,xA,xB\n";
    for(Case c:{
        Case{"overlap",-unit,0},
        Case{"clamp",-2*unit,0},
        Case{"overlap-bounce",-2*unit,1,.25},
        Case{"touch",0,0},
        Case{"touch-bounce",0,1,.5},
        Case{"rest",unit,0},
        Case{"slow",unit,.25},
        Case{"reach",unit,.5},
        Case{"approach",unit,.75},
        Case{"depart",unit,-.0625},
        Case{"rebound-short",1.5*unit,1,.5},
        Case{"rebound-equal",unit,1,.5},
        Case{"rebound-cross",.5*unit,1,.5},
        Case{"rebound-threshold",.125*unit,.5,.25},
        Case{"bond-rest",unit,0,0,.25},
        Case{"bond-pull",unit,-.0625,0,.25},
        Case{"bond-push",unit,.25,0,.25},
        Case{"bond-bounce",.5*unit,1,.5,.25},
        Case{"upper-only",unit,-.0625,0,.25,2*unit,0},
        Case{"lower-only",unit,-.0625,0,.25,0,2*unit},
        Case{"sum-required",2.5*unit,-.0625,0,.25},
        Case{"inside",2.9375*unit,2},
        Case{"cutoff",3*unit,2},
        Case{"outside",3.0625*unit,2},
        Case{"beyond",8*unit,8},
        Case{"disabled-touch",0,1,0,0,0,0},
        Case{"disabled-gap",.0625*unit,1,0,0,0,0},
        Case{"disabled-overlap",-unit,0,0,0,0,0}
    }) for(int axis:{0,1,2}) for(bool pair:{false,true}) for(bool reverse:{false,true})
        simulate(c,axis,pair,reverse);
}
CPP
"${CXX:-$compiler}" -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$build" -I"$root/src" -isystem "$root/src/chrono_thirdparty" -isystem "$eigen" \
    "$out/envelope.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -pthread -o "$out/envelope"
"$out/envelope" > "$out/contacts.csv"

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
    assert(error<=tolerance,context+' '+key+' actual '+a+' expected '+b);
}

// Positive closing speed means approach. A bounce requires the projected
// rebound speed itself to cross the current gap in one step. With rigid
// cohesion the positive-gap contribution to the bias is clamped to zero.
// No tensile case here reaches the non-convex cutoff of the projector.
function predict({pair,dt,threshold,limit,gap,closing,restitution,cohesion},active) {
    const bounce=closing*restitution;
    const rebound=bounce>threshold && gap<bounce*dt;
    let rhs=rebound?-bounce:Math.max(gap/dt,-limit);
    if(cohesion) rhs=Math.min(0,rhs);
    if(!active) rhs=0;
    const trial=(closing-rhs)/(.5+pair*.25);
    if(cohesion) assert(trial>-cohesion);
    const J=active?(cohesion?trial:Math.max(0,trial)):0;
    const vA=(pair?-.75:-1)*closing+J/2;
    const vB=pair ? .25*closing-J/4 : 0;
    return {rhs,values:[J,vA,vB,.5+gap+dt*vA,(pair?-.5:-.125)+dt*vB]};
}

function run({axis,pair,reverse,dt,threshold,limit,gap,upper,lower,closing,restitution,cohesion},active) {
    const along=value=>[0,1,2].map(i=>i===axis?value:0);
    world.reset([0,0,0]);
    world.setJointSolver('bb-contact');
    world.setNsc({friction:0,restitution,bounceThreshold:threshold,recovery:1,maxRecoverySpeed:limit});
    const ids=[];
    for(const side of reverse?[1,0]:[0,1]) {
        const fixed=side===1 && !pair;
        const shape=fixed?{box:[0,1,2].map(i=>i===axis ? .25 : 4)}:{radius:.5};
        const position=along(side===0 ? .5+gap : pair ? -.5 : -.125);
        const id=world.addBody({mass:side===0?2:4,fixed,position,...shape});
        ids[side]=id;
        if(!fixed) {
            world.setInertia(id,[.2,.2,.2]);
            world.setVelocity(id,along(closing*(side===0?(pair?-.75:-1):.25)));
        }
        const envelope=side===0?upper:lower;
        assert.equal(world.collisionEnvelope(id),0);
        world.setCollisionEnvelope(id,envelope);
        assert.equal(world.collisionEnvelope(id),envelope);
        world.setCohesionImpulse(id,cohesion);
    }
    const hits=world.contacts();
    assert.equal(hits.length,Number(active),context+' contact count');
    if(active) {
        const hit=hits[0],topIsB=hit.b===ids[0];
        const high=topIsB?hit.pointB:hit.pointA,low=topIsB?hit.pointA:hit.pointB;
        check('gap',hit.depth,gap,1e-14);
        check('radius',hit.effectiveRadius,pair ? .25 : .5,1e-14);
        for(const i of [0,1,2]) {
            check('normal',hit.normal[i],along(topIsB?1:-1)[i],1e-14);
            check('upper',high[i],along(gap)[i],1e-14);
            check('lower',low[i],0,1e-14);
        }
    }
    world.step(dt);
    if(active) assert(world.contactSolveStats()?.converged,context+' convergence');
    const [a,b]=ids.map(id=>world.state(id));
    const [fa,fb]=ids.map(id=>world.contactLoad(id));
    for(const i of [0,1,2]) {
        check('actionReaction',dt*(fa.force[i]+fb.force[i]),0);
        if(i!==axis) check('transverse',dt*fa.force[i],0);
        check('spinA',a.angularVelocity[i],0);
        check('spinB',b.angularVelocity[i],0);
    }
    return [dt*fa.force[axis],a.velocity[axis],b.velocity[axis],a.position[axis],b.position[axis]];
}

const rows=readFileSync(file,'utf8').trim().split('\n').slice(1);
assert.equal(rows.length,336);
const counts={contact:0,separated:0,cutoff:0};
const keys=['J','vA','vB','xA','xB'];
console.log('case,axis,pair,reverse,group,gap,envelopeSum,cpp_contact,rust_contact,cpp_rhs,cpp_J,wasm_J,delta_J,delta_vA,delta_vB,delta_xA,delta_xB');
for(const row of rows) {
    const [name,...data]=row.split(',');
    const numbers=data.map(Number);
    assert(numbers.length===20 && numbers.every(Number.isFinite));
    const [axis,pair,reverse,dt,threshold,limit,gap,upper,lower,closing,restitution,cohesion,contacts,reportedGap,rhs,...cpp]=numbers;
    const config={axis,pair,reverse,dt,threshold,limit,gap,upper,lower,closing,restitution,cohesion};
    context=[name,axis,pair,reverse].join('/');
    // Chrono Bullet accepts exact tangency of the inflated shapes.
    // Rust includes equality for positive envelopes, but preserves strict
    // penetration when both settings are zero. Keep that case separate.
    const sum=upper+lower;
    const supported=gap<sum || (sum>0 && gap===sum);
    assert.equal(contacts,Number(gap<=sum),context+' Bullet contacts');
    check('bulletGap',reportedGap,contacts?gap:0,4e-8);
    const expected=predict(config,contacts);
    const group=contacts!==Number(supported)?'cutoff':contacts?'contact':'separated';
    counts[group]++;
    check('rhs',rhs,expected.rhs);
    const wasm=world?run(config,supported):null;
    const predicted=predict(config,supported).values;
    for(const [i,key] of keys.entries()) {
        check('cpp_'+key,cpp[i],expected.values[i]);
        if(wasm) {
            check('wasm_'+key,wasm[i],predicted[i]);
            if(group!=='cutoff') check('shared_'+key,wasm[i],cpp[i]);
        }
    }
    const errors=wasm?cpp.map((v,i)=>Math.abs(v-wasm[i])):Array(5).fill('');
    console.log([name,axis,pair,reverse,group,gap,sum,contacts,Number(supported),rhs,cpp[0],wasm?.[0],...errors].join(','));
}
assert.deepEqual(counts,{contact:288,separated:36,cutoff:12});
console.error({total:rows.length,wasm:Boolean(world),counts,maxima});
JS
