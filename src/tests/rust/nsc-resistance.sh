#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash nsc-resistance.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Full ChSystemNSC/Bullet and unpreconditioned Barzilai-Borwein.
# One frictionless-in-translation contact, no gravity, restitution, or recovery.
# One sphere against a fixed box or two equal spheres in symmetric impact.
# Contact couples reported via ReportAllContacts, since ChBody::GetContactTorque
# sums force moments only. Cases use all coordinate axes in both body orders.
# comparison.csv includes both the default Wasm projection and bb-contact.
# J and T are the magnitudes of the linear and angular impulses on the sphere.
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
cat > "$out/resistance.cpp" <<'CPP'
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
constexpr double dt=.01, mass=2, radius=.5, inertia=.2, gap=-1./512;

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* sphere;
    int count=0;
    V force,torque;
    explicit Report(ChBody* body):sphere(body){}
    bool OnReportContact(const V&, const V&, const ChMatrix33<>& frame,
                         double, double, const V& f, const V& t,
                         ChContactable* a, ChContactable* b, int) override {
        ++count;
        if (a!=sphere && b!=sphere) throw std::runtime_error("unexpected body");
        const double sign=b==sphere?1.:-1.;
        force=sign*(frame*f);
        torque=sign*(frame*t);
        return true;
    }
};

struct Case {
    const char* name;
    double u,v,s;    // initial spin components in a cyclic tangent/tangent/normal basis
    float roll,spin; // one surface per coefficient sets the smaller value
};

void triple(const V& value) {
    std::cout<<','<<value.x()<<','<<value.y()<<','<<value.z();
}

void simulate(Case c, int axis, bool pair, bool reverse) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(0);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->EnableDiagonalPreconditioner(false);
    sys.GetSolver()->AsIterative()->SetTolerance(1e-11);
    V n(0),w(0),size(4,4,4);
    n[axis]=1;
    size[axis]=.25;
    w[(axis+1)%3]=c.u;
    w[(axis+2)%3]=c.v;
    w[axis]=c.s;
    auto body=[&](bool top) {
        auto material=chrono_types::make_shared<ChContactMaterialNSC>();
        material->SetFriction(0);
        material->SetRestitution(0);
        material->SetRollingFriction(top?c.roll:.25f);
        material->SetSpinningFriction(top?.25f:c.spin);
        auto b=chrono_types::make_shared<ChBody>();
        b->SetMass(mass);
        b->SetInertiaXX(V(inertia,inertia,inertia));
        b->EnableCollision(true);
        if (top||pair) {
            b->SetPos((top?radius+gap:-radius)*n);
            b->SetPosDt(top?-n:n);
            b->SetAngVelParent(top?w:-w);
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
    if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
    auto report=std::make_shared<Report>(a.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    if (report->count!=1) throw std::runtime_error("expected one contact");
    const V j=dt*report->force,t=dt*report->torque;
    std::cout<<c.name<<','<<axis<<','<<pair<<','<<reverse<<','<<c.roll<<','<<c.spin;
    triple(w);triple(j);triple(t);
    triple(a->GetPosDt());triple(a->GetAngVelParent());
    triple(b->GetPosDt());triple(b->GetAngVelParent());
    triple(a->GetContactTorque());
    std::cout<<std::endl;
}

int main() {
    std::cout<<std::setprecision(17)
        <<"case,axis,pair,reverse,rolling,spinning,wx,wy,wz,Jx,Jy,Jz,Tx,Ty,Tz,"
          "ax,ay,az,awx,awy,awz,bx,by,bz,bwx,bwy,bwz,bodyTorqueX,bodyTorqueY,bodyTorqueZ\n";
    for (Case c : {
        Case{"disabled",.3,.4,.5,0,0},
        Case{"spin-stick",0,0,-.5,0,.125f},
        Case{"roll-stick",.3,-.4,0,.125f,.125f},
        Case{"both-stick",-.3,.4,.5,.125f,.125f},
        Case{"spin-limit",0,0,3,0,.125f},
        Case{"roll-limit",1.8,-2.4,0,.125f,.125f},
        Case{"zero-spin",0,0,.5,.125f,0}
    }) for (int axis:{0,1,2}) for (bool pair:{false,true}) for (bool reverse:{false,true})
        simulate(c,axis,pair,reverse);
}
CPP
"${CXX:-$compiler}" -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$build" -I"$root/src" -isystem "$root/src/chrono_thirdparty" -isystem "$eigen" \
    "$out/resistance.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -pthread -o "$out/resistance"
"$out/resistance" > "$out/contacts.csv"

node --input-type=module - "$out/contacts.csv" "${3:-}" <<'JS' | tee "$out/comparison.csv"
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
const [file,dir]=process.argv.slice(2);
const api=dir?await import(pathToFileURL(resolve(dir,'chrono.mjs'))):null;
const module=api?await WebAssembly.compile(readFileSync(resolve(dir,'chrono_rs.wasm'))):null;
const standard=api?await api.createSystem(module):null;
const bbContact=api?await api.createSystem(module):null;
const dt=.01,mass=2,inertia=.2,gap=-1/512;
const zero=[0,0,0],scale=(a,s)=>a.map(x=>x*s),norm=a=>Math.hypot(...a);
const add=(a,b)=>a.map((x,i)=>x+b[i]);
const error=(a,b)=>norm(a.map((x,i)=>x-b[i]));
const maxima={};
function check(group,a,b) {
    const difference=error(a,b);
    maxima[group]=Math.max(maxima[group]??0,difference);
    assert(difference<1e-8,group+' error: '+difference+' actual '+a+' expected '+b);
}
// In the unconstrained solution each sphere stops with normal impulse 2
// and angular impulse -I*w. A symmetric pair has twice both relative
// speeds and inverse masses, leaving the same solution as a static wall.
// For one saturated angular mode, C++ couples the normal and angular
// impulses in ChConstraintRollingNormal::Project. The BB solution minimizes
// J²/(2m) + T²/(2I) - J - |w|T along T = mu*J. The default Wasm solver keeps J fixed.
function predicted(name,normal,w,rolling,spinning,coupled) {
    const speed=norm(w);
    const limited=name.endsWith('-limit');
    const mu=name==='roll-limit'?rolling:spinning;
    const j=coupled&&limited?(1+mu*speed)/(1/mass+mu*mu/inertia):mass;
    // When rolling is enabled but spinning is zero the C++ projection
    // skips its spin branch, leaving that row unconstrained. bb-contact
    // preserves this behavior. The default solver disables spin resistance.
    const disabled=name==='disabled'||(!coupled&&name==='zero-spin');
    const factor=disabled?0:limited?mu*j/speed:inertia;
    const impulse=scale(normal,j),couple=scale(w,-factor);
    return {impulse,couple,v:scale(normal,j/mass-1),omega:add(w,scale(couple,1/inertia))};
}
function run(world,normal,pair,reverse,w,rolling,spinning) {
    world.reset();
    world.setNsc({friction:0,restitution:0,recovery:0,maxRecoverySpeed:0});
    const ids=[];
    for(const side of reverse?[1,0]:[0,1]) {
        const fixed=side===1&&!pair;
        const shape=fixed?{box:normal.map(n=>n ? .25 : 4)}:{radius:.5};
        const position=scale(normal,side===0 ? .5+gap : fixed ? -.125 : -.5);
        const id=world.addBody({mass,fixed,position,...shape});
        ids[side]=id;
        const coefficients=side===0?{rolling,spinning:.25}:{rolling:.25,spinning};
        world.setContactResistance(id,coefficients);
        assert.deepEqual(world.contactResistance(id),coefficients);
        if (!fixed) {
            world.setInertia(id,[inertia,inertia,inertia]);
            world.setVelocity(id,scale(normal,side===0?-1:1));
            world.setAngularVelocity(id,scale(w,side===0?1:-1));
        }
    }
    const hits=world.contacts();
    assert.equal(hits.length,1);
    assert(Math.abs(hits[0].depth-gap)<1e-12);
    if (world===bbContact) world.setJointSolver('bb-contact');
    world.step(dt);
    const [a,b]=ids.map(id=>world.state(id));
    const [fa,fb]=ids.map(id=>world.contactLoad(id));
    check('oppositeForce',fa.force,scale(fb.force,-1));
    check('oppositeTorque',fa.torque,scale(fb.torque,-1));
    return {impulse:scale(fa.force,dt),couple:scale(fa.torque,dt),v:a.velocity,omega:a.angularVelocity,
            otherV:b.velocity,otherOmega:b.angularVelocity};
}
const rows=readFileSync(file,'utf8').trim().split('\n').slice(1);
assert.equal(rows.length,84);
console.log('case,axis,pair,reverse,J_cpp,T_cpp,omega_cpp,J_wasm,T_wasm,omega_wasm,delta_J,delta_T,delta_omega,J_bb,T_bb,omega_bb,bb_delta_J,bb_delta_T,bb_delta_omega');
let matched=0,limited=0,zeroSpin=0,bbMatched=0;
for(const row of rows) {
    const [name,...rest]=row.split(',');
    const values=rest.map(Number);
    assert.equal(values.length,29);
    assert(values.every(Number.isFinite));
    const [axis,pair,reverse,rolling,spinning]=values;
    const vector=i=>values.slice(i,i+3);
    const normal=zero.map((_,i)=>Number(i===axis)),w=vector(5);
    const cpp={impulse:vector(8),couple:vector(11),v:vector(14),omega:vector(17),otherV:vector(20),otherOmega:vector(23)};
    check('cachedBodyTorque',vector(26),zero);
    const simulate=system=>system?run(system,normal,pair,reverse,w,rolling,spinning):null;
    const wasm=simulate(standard),bb=simulate(bbContact);
    for(const [group,data] of [['cpp',cpp],['wasm',wasm],['bb',bb]]) {
        if (!data) continue;
        const target=predicted(name,normal,w,rolling,spinning,group!=='wasm');
        for(const key of Object.keys(target)) check(group+'_'+key,data[key],target[key]);
        check(group+'_otherV',data.otherV,scale(target.v,-pair));
        check(group+'_otherOmega',data.otherOmega,scale(target.omega,-pair));
    }
    const record=[name,axis,pair,reverse,norm(cpp.impulse),norm(cpp.couple),norm(cpp.omega)];
    if (wasm) {
        for(const result of [wasm,bb]) {
            record.push(norm(result.impulse),norm(result.couple),norm(result.omega),
                        error(cpp.impulse,result.impulse),error(cpp.couple,result.couple),error(cpp.omega,result.omega));
        }
        for(const key of Object.keys(cpp)) check('bb_agreement_'+key,cpp[key],bb[key]);
        bbMatched++;
        if (name.endsWith('-limit')) {
            limited++;
            assert(norm(cpp.impulse)>norm(wasm.impulse));
            assert(norm(cpp.omega)<norm(wasm.omega));
        } else if(name==='zero-spin') {
            zeroSpin++;
            assert(norm(cpp.omega)<1e-8 && norm(wasm.omega)>.49);
        } else {
            matched++;
            for(const key of Object.keys(cpp)) check('agreement_'+key,cpp[key],wasm[key]);
        }
    } else record.push(...Array(12).fill(''));
    console.log(record.join(','));
}
if(api) assert.deepEqual([matched,limited,zeroSpin,bbMatched],[48,24,12,84]);
console.error({checked:rows.length,matched,limited,zeroSpin,bbMatched,maxima});
JS
