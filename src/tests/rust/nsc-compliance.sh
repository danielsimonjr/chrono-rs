#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash nsc-compliance.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime [--scalar]]
# Actual ChSystemNSC/Bullet constraints, compared to the unpreconditioned
# BB equations and optionally to packaged Wasm. The settling run includes
# both ordinary Bullet contacts and exact planar witnesses via a callback.
# --scalar uses Bullet witnesses for the ordinary cases and adds a sliding
# trial that reaches the BB iteration limit. The exact callback stays analytical.
set -euo pipefail
if (( $# > 4 )) || [[ ${3:-} == --scalar ]] || [[ $# == 4 && ( $4 != --scalar || -z $3 ) ]]; then
    echo "Usage: bash nsc-compliance.sh BUILD OUT [RUNTIME [--scalar]]" >&2
    exit 2
fi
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
cat > "$out/compliance.cpp" <<'CPP'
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
constexpr double dt=1./512, mass=2, radius=.5, inertia=.2;

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* sphere;
    int count=0;
    V force=VNULL,torque=VNULL,point=VNULL;
    double gap=0;
    explicit Report(ChBody* body):sphere(body){}
    bool OnReportContact(const V& pa, const V& pb, const ChMatrix33<>& frame,
                         double distance, double, const V& f, const V& t,
                         ChContactable* a, ChContactable* b, int) override {
        ++count;
        if (a!=sphere && b!=sphere) throw std::runtime_error("unexpected body");
        const double sign=b==sphere?1.:-1.;
        force=sign*(frame*f);
        torque=sign*(frame*t);
        gap=distance;
        point=b==sphere?pb:pa;
        return true;
    }
};

// Optional diagnostic. Keep Chrono's detector and force solve; replace
// only the contact geometry by the exact sphere and plane witnesses.
struct Exact : ChCollisionSystem::NarrowphaseCallback {
    ChBody* ball;
    explicit Exact(ChBody* b):ball(b){}
    bool OnNarrowphase(ChCollisionInfo& c) override {
        const auto center=ball->GetPos();
        c.distance=center.z()-radius;
        const bool onB=c.modelB->GetContactable()==ball;
        c.vpA=V(center.x(),center.y(),onB?0:c.distance);
        c.vpB=V(center.x(),center.y(),onB?c.distance:0);
        c.vN=V(0,0,onB?1:-1);
        return c.distance<0;
    }
};

void triple(const V& value) {
    std::cout<<','<<value.x()<<','<<value.y()<<','<<value.z();
}

struct Surface {
    double normal,tangential,rolling,spinning,damping;
};
struct Case {
    const char* name;
    int steps;
    bool exact;
    double depth;
    V v,w;
    double slide,resistance,restitution;
    Surface floor,ball;
};

void simulate(const Case& c) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    sys.SetGravitationalAcceleration(V(0,0,-10));
    sys.SetMaxPenetrationRecoverySpeed(.6);
    sys.SetMinBounceSpeed(.1);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver=sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material=[&](const Surface& s) {
        auto m=chrono_types::make_shared<ChContactMaterialNSC>();
        m->SetFriction(c.slide);
        m->SetRestitution(c.restitution);
        m->SetRollingFriction(c.resistance);
        m->SetSpinningFriction(c.resistance);
        m->SetCompliance(s.normal);
        m->SetComplianceT(s.tangential);
        m->SetComplianceRolling(s.rolling);
        m->SetComplianceSpinning(s.spinning);
        m->SetDampingF(s.damping);
        return m;
    };
    auto floor=chrono_types::make_shared<ChBody>();
    floor->SetPos(V(0,0,-.125));
    floor->SetFixed(true);
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(),material(c.floor),V(4,4,.25),VNULL,QUNIT,false);
    sys.AddBody(floor);
    auto ball=chrono_types::make_shared<ChBody>();
    ball->SetMass(mass);
    ball->SetInertiaXX(V(inertia,inertia,inertia));
    ball->SetPos(V(0,0,radius-c.depth));
    ball->SetPosDt(c.v);
    ball->SetAngVelParent(c.w);
    ball->EnableCollision(true);
    utils::AddSphereGeometry(ball.get(),material(c.ball),radius,VNULL,QUNIT,false);
    sys.AddBody(ball);
    if (c.exact) sys.GetCollisionSystem()->RegisterNarrowphaseCallback(std::make_shared<Exact>(ball.get()));
    for(int i=1;i<=c.steps;++i) {
        const auto start=ball->GetPos();
        const auto v=ball->GetPosDt()+sys.GetGravitationalAcceleration()*dt;
        const auto w=ball->GetAngVelParent();
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        auto report=std::make_shared<Report>(ball.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& rows=sys.GetSystemDescriptor()->GetConstraints();
        if (report->count!=1 || rows.size()!=(c.resistance?6:3)) throw std::runtime_error("unexpected rows");
        const V arm=report->point-start;
        const V torque=report->torque+Vcross(arm,report->force);
        const double rhs=rows[0]->GetRightHandSide();
        const double initial=std::hypot((v+Vcross(w,arm)+V(0,0,rhs)).Length(),c.resistance?w.Length():0.);
        const double relative=solver->GetError()/std::max(1e-10,initial);
        std::cout<<c.name<<','<<i<<','<<report->gap<<','<<solver->GetIterations()<<','<<relative<<','<<rhs;
        for (size_t j=0;j<6;++j) std::cout<<','<<(j<rows.size()?rows[j]->GetComplianceTerm():0);
        triple(ball->GetPos()); triple(ball->GetPosDt()); triple(ball->GetAngVelParent());
        triple(report->force); triple(torque); triple(report->torque);
        std::cout<<'\n';
    }
}

int main(int argc, char**) {
    std::cout<<std::setprecision(17)
        <<"case,step,gap,iterations,relativeResidual,rhs,N,U,V,spin,rollU,rollV,x,y,z,vx,vy,vz,wx,wy,wz,fx,fy,fz,tx,ty,tz,cx,cy,cz\n";
    // Total normal compliance = 1/16384 m/N, static compression = 20/16384 m.
    const Surface a{1./65536,.000022,.000040,.000036,.03125};
    const Surface b{3./65536,.000051,.0000215,.0000177,.015625};
    Surface p=a,q=b;
    p.normal=q.normal=0;
    const V u(.015625,-.0078125,0),w(.015625,-.0078125,.015625);
    const double d=20./16384;
    for (const Case& c : {
        Case{"settle",200,false,d/2,VNULL,VNULL,0,0,0,a,b},
        Case{"exact",200,true,d/2,VNULL,VNULL,0,0,0,a,b},
        Case{"equilibrium",1,false,d,VNULL,VNULL,0,0,0,b,a},
        Case{"single",1,false,d/4,VNULL,VNULL,0,0,0,a,{}},
        Case{"clamp",1,false,.015625,VNULL,VNULL,0,0,0,a,b},
        Case{"tangential",1,false,d,u,VNULL,.5,0,0,a,b},
        Case{"sliding",1,false,d,V(.5,-.25,0),VNULL,.5,0,0,b,a},
        Case{"angular",1,false,d,VNULL,w,0,.125,0,a,b},
        Case{"hard-normal",1,false,d,u,VNULL,.5,0,0,p,q},
        Case{"angular-only",1,false,d,VNULL,w,0,.125,0,p,q},
        Case{"low-speed",1,false,d,V(0,0,-.125),VNULL,0,0,.5,a,b},
        Case{"bounce",1,false,d,V(.01,0,-2),w,.5,.125,.5,a,b}
    }) simulate(c);
    if(argc>1) simulate(Case{"stress",1,false,d,V(.5,-.375,0),VNULL,.5,0,0,b,a});
}
CPP
"${CXX:-$compiler}" -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$build" -I"$root/src" -isystem "$root/src/chrono_thirdparty" -isystem "$eigen" \
    "$out/compliance.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -pthread -o "$out/compliance"
"$out/compliance" "${@:4}" > "$out/contacts.csv"

node --input-type=module - "$out/contacts.csv" "${3:-}" "${4:-}" <<'JS' | tee "$out/comparison.csv"
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
const [file,dir,option]=process.argv.slice(2);
const api=dir?await import(pathToFileURL(resolve(dir,'chrono.mjs'))):null;
const world=api?await api.createSystem(readFileSync(resolve(dir,'chrono_rs.wasm')),[0,0,-10]):null;
const h=1/512,m=2,R=.5,I=.2,d=20/16384,zero=[0,0,0];
const a={normal:1/65536,tangential:.000022,rolling:.00004,spinning:.000036,damping:.03125};
const b={normal:3/65536,tangential:.000051,rolling:.0000215,spinning:.0000177,damping:.015625};
const hard=[{...a,normal:0},{...b,normal:0}];
const u=[.015625,-.0078125,0],w=[.015625,-.0078125,.015625];
const scenes={
    settle:{steps:200,depth:d/2},exact:{steps:200,depth:d/2},
    equilibrium:{surfaces:[b,a]},single:{depth:d/4,surfaces:[a,{}]},clamp:{depth:.015625},
    tangential:{v:u,mu:.5},sliding:{v:[.5,-.25,0],mu:.5,surfaces:[b,a]},
    angular:{w,resistance:.125},'hard-normal':{v:u,mu:.5,surfaces:hard},
    'angular-only':{w,resistance:.125,surfaces:hard},
    'low-speed':{v:[0,0,-.125],e:.5},bounce:{v:[.01,0,-2],w,mu:.5,resistance:.125,e:.5}
};
if(option==='--scalar') scenes.stress={...scenes.sliding,v:[.5,-.375,0]};
const add=(a,b)=>a.map((x,i)=>x+b[i]),scale=(a,s)=>a.map(x=>x*s);
const error=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i]));
const limits={position:1e-9,v:1e-9,w:1e-9,force:1e-6,torque:1e-6,couple:1e-6};
const fields=Object.keys(limits);
function close(key,actual,expected,tol) {
    const diff=error(actual,expected);
    assert(diff<tol,key+' error '+diff+' actual '+actual+' expected '+expected);
    return diff;
}
// Check the actual Chrono descriptor terms. Material composition occurs
// in f32. Tangential compliance requires normal compliance on a settling
// contact. Rebound skips both, while active angular rows have their own terms.
function descriptor(c,gap,v) {
    const [a,b]=c.surfaces,f=Math.fround;
    const sum=key=>f(f(a[key]??0)+f(b[key]??0));
    const normal=sum('normal'),alpha=f(Math.min(a.damping??0,b.damping??0));
    const bounce=-v[2]*c.e>.1;
    const rhs=bounce?v[2]*c.e:Math.max(gap/(normal?h+alpha:h),-.6);
    const factor=1/(h*(h+alpha)),linear=normal&&!bounce?factor:0,angular=c.resistance?factor:0;
    const n=linear*normal,t=linear*sum('tangential'),s=angular*sum('spinning'),r=angular*sum('rolling');
    return [rhs,n,t,t,s,r,r];
}
// Independently solve one axis-aligned contact using the Schur complement.
// The two slip components couple to opposite rolling axes through the radius.
// Sliding reaches the coupled Coulomb cone generator.
// All angular cases remain strictly inside their rolling and spinning limits.
function analytic(c,prior,terms) {
    const [rhs,n,t,,spin,roll]=terms;
    const {position,v,w}=prior;
    const normalMass=1/m+n,normalSpeed=10*h-v[2]-rhs;
    const A=1/m+R*R/I+t,K=R/I,B=1/I+roll;
    const ux=v[0]-R*w[1],uy=v[1]+R*w[0];
    let jz=normalSpeed/normalMass;
    const arm=c.resistance?K/B:0;
    let jx=c.mu?(-ux-arm*w[1])/(A-K*arm):0;
    let jy=c.mu?(-uy+arm*w[0])/(A-K*arm):0;
    if(Math.hypot(jx,jy)>c.mu*jz) {
        assert(!c.resistance);
        const slip=Math.hypot(ux,uy);
        jz=(normalSpeed+c.mu*slip)/(normalMass+c.mu*c.mu*A);
        jx=-c.mu*jz*ux/slip;
        jy=-c.mu*jz*uy/slip;
    }
    const couple=c.resistance?scale([(-w[0]-K*jy)/B,(-w[1]+K*jx)/B,-w[2]/(1/I+spin)],1/h):zero;
    assert(Math.hypot(couple[0],couple[1])*h<=c.resistance*jz);
    assert(Math.abs(couple[2])*h<=c.resistance*jz);
    const force=scale([jx,jy,jz],1/h),torque=add(couple,[R*force[1],-R*force[0],0]);
    const next=add(add(v,[0,0,-10*h]),scale(force,h/m));
    return {position:add(position,scale(next,h)),v:next,w:add(w,scale(torque,h/I)),force,torque,couple};
}
function configure(c,state,scalar) {
    world.reset([0,0,-10]);
    if(scalar) world.setMeshContactMode('scalar');
    world.setJointSolver('bb-contact');
    world.setNsc({friction:c.mu,restitution:c.e,recovery:1,maxRecoverySpeed:.6,bounceThreshold:.1});
    const base=world.addBody({fixed:true,box:[4,4,.25],position:[0,0,-.125]});
    if(scalar) world.setMeshBoxMargin(base,.01);
    const ball=world.addBody({mass:m,position:state.position,radius:R});
    world.setInertia(ball,[I,I,I]);
    world.setVelocity(ball,c.v);
    world.setAngularVelocity(ball,c.w);
    for(const [side,id] of [base,ball].entries()) {
        world.setContactResistance(id,{rolling:c.resistance,spinning:c.resistance});
        const material=c.surfaces[side];
        if(material.normal!==undefined) world.setContactCompliance(id,material);
        for(const [key,value] of Object.entries(world.contactCompliance(id))) assert.equal(value,material[key]??0);
    }
    return ball;
}
function advance(ball) {
    const hits=world.contacts();
    assert.equal(hits.length,1);
    world.step(h);
    const {position,velocity:v,angularVelocity:w}=world.state(ball);
    const {force,torque}=world.contactLoad(ball);
    const couple=add(torque,[-R*force[1],R*force[0],0]);
    return {position,v,w,force,torque,couple,gap:hits[0].depth,...world.contactSolveStats()};
}
const rows=readFileSync(file,'utf8').trim().split('\n').slice(1);
let cursor=0;
console.log('case,step,cpp_iterations,cpp_residual,cpp_z,cpp_Fz,wasm_iterations,wasm_residual,wasm_z,wasm_Fz,delta_position,delta_v,delta_w,delta_force,delta_torque,delta_couple');
for(const [name,overrides] of Object.entries(scenes)) {
    const c={steps:1,depth:d,surfaces:[a,b],mu:0,e:0,resistance:0,v:zero,w:zero,...overrides};
    let previous={position:[0,0,R-c.depth],v:c.v,w:c.w},wasmPrevious=previous;
    const scalar=option==='--scalar' && name!=='exact';
    const ball=world?configure(c,previous,scalar):null;
    const summary={name,steps:c.steps,cppResidual:0,wasmResidual:0,maxErrors:{}};
    for(let step=1;step<=c.steps;step++) {
        const [key,...row]=rows[cursor++].split(',');
        assert.equal(key,name);
        const data=row.map(Number);
        assert(data.length===29 && data.every(Number.isFinite));
        const [i,gap,it,res]=data;
        assert.equal(i,step);
        const terms=descriptor(c,gap,previous.v);
        close(name+' descriptor',data.slice(4,11),terms,1e-11);
        const cpp={};
        fields.forEach((field,j)=>cpp[field]=data.slice(11+3*j,14+3*j));
        const expected=analytic(c,previous,terms);
        for(const field of fields) close(name+' C++ '+field,cpp[field],expected[field],limits[field]);
        previous=cpp;
        assert(name==='stress'?it===300&&res>1e-11:it>0&&it<=300&&res<=1e-11,name+' C++ convergence '+res);
        summary.cppResidual=Math.max(summary.cppResidual,res);
        const record=[name,step,it,res,cpp.position[2],cpp.force[2]];
        if(world) {
            const wasm=advance(ball);
            const reference=analytic(c,wasmPrevious,descriptor(c,wasm.gap,wasmPrevious.v));
            wasmPrevious=wasm;
            record.push(wasm.iterations,wasm.relativeResidual,wasm.position[2],wasm.force[2]);
            summary.wasmResidual=Math.max(summary.wasmResidual,wasm.relativeResidual);
            assert.equal(wasm.converged,res<=1e-11,name);
            if(scalar) {
                assert.equal(wasm.iterations,it,name);
                assert.equal(wasm.gap,gap,name);
                assert(Math.abs(wasm.relativeResidual-res)<1e-14,name);
            }
            // Only Bullet's evolving, single-precision gap in the settling
            // trajectory needs extra tolerance. Both laws are also verified
            // at every step using their respective measured penetrations.
            const rounded={position:1e-7,v:2e-6,force:.002};
            for(const field of fields) {
                close(name+' Wasm '+field,wasm[field],reference[field],limits[field]);
                const tolerance=scalar?1e-12:((name==='settle'?rounded[field]:undefined)??limits[field]);
                const delta=close(name+' '+field,wasm[field],cpp[field],tolerance);
                summary.maxErrors[field]=Math.max(summary.maxErrors[field]??0,delta);
                record.push(delta);
            }
        } else record.push(...Array(10).fill(''));
        console.log(record.join(','));
    }
    if(c.steps>1) for(const state of world?[previous,wasmPrevious]:[previous]) {
        assert(Math.abs(R-state.position[2]-d)<5e-8);
        assert(Math.abs(state.force[2]-m*10)<1e-6);
    }
    console.error(JSON.stringify(summary));
}
assert.equal(cursor,rows.length);
JS
