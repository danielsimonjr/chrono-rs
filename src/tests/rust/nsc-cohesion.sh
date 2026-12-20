#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Eigen 3 and Node >=20.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash nsc-cohesion.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime [--exact]]
# ChSystemNSC/Bullet with the unpreconditioned BB solver. A 2 kg sphere
# departs the box along +Z at a prescribed initial speed, with a 1 mm
# overlap unless the envelope diagnostic is selected. No gravity,
# restitution, compliance or penetration recovery. Cases with rotation
# resistance have no initial angular velocity. contacts.csv records the
# solver response, including best iterates at iteration exhaustion.
# projection.csv probes ChConstraintContactNormal::Project directly.
# comparison.csv compares only contacts where both solvers converged.
# Exhausted iterations and C++ positive-gap probes are marked separately.
# Omit the third argument to run C++ and its independent checks alone.
# --exact replaces only the overlapping sphere and plane witnesses to
# isolate the solver from Bullet rounding. Gap probes retain Bullet geometry.
set -euo pipefail
flags=()
if (( $# > 3 )); then
    [[ $# == 4 && $4 == --exact ]] || exit 2
    flags+=(-DEXACT_WITNESSES)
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
cat > "$out/cohesion.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/solver/ChConstraintContactNormal.h"
#include "chrono/utils/ChUtilsCreators.h"
using namespace chrono;
using V=ChVector3d;

#ifdef EXACT_WITNESSES
struct Exact : ChCollisionSystem::NarrowphaseCallback {
    ChBody* ball;
    explicit Exact(ChBody* b):ball(b){}
    bool OnNarrowphase(ChCollisionInfo& c) override {
        const bool onB=c.modelB->GetContactable()==ball;
        c.distance=ball->GetPos().z()-.5;
        c.vpA=V(0,0,onB?0:c.distance);
        c.vpB=V(0,0,onB?c.distance:0);
        c.vN=V(0,0,onB?1:-1);
        return c.distance<0;
    }
};
#endif

void simulate(const char* label, double dt, double mu, double c, double speed,
              double slip=0, double envelope=0, double depth=.001, bool skipFloor=false, double roll=0, double spin=0) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(envelope);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(0);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver=sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material=[&](float cohesion) {
        auto m=chrono_types::make_shared<ChContactMaterialNSC>();
        m->SetFriction(mu);
        m->SetRestitution(0);
        m->SetCohesion(cohesion);
        m->SetRollingFriction(roll);
        m->SetSpinningFriction(spin);
        return m;
    };
    auto floor=chrono_types::make_shared<ChBody>();
    floor->SetPos(V(0,0,-.125));
    floor->SetFixed(true);
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(),material(skipFloor?0:2*c),V(4,4,.25),VNULL,QUNIT,false);
    sys.AddBody(floor);
    auto ball=chrono_types::make_shared<ChBody>();
    ball->SetMass(2);
    ball->SetInertiaXX(V(.2,.2,.2));
    ball->SetPos(V(0,0,.5-depth));
    ball->SetPosDt(V(slip,0,speed));
    ball->EnableCollision(true);
    utils::AddSphereGeometry(ball.get(),material(c),.5,VNULL,QUNIT,false);
    sys.AddBody(ball);
#ifdef EXACT_WITNESSES
    if(depth>0) sys.GetCollisionSystem()->RegisterNarrowphaseCallback(std::make_shared<Exact>(ball.get()));
#endif
    if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
    const auto& rows=sys.GetSystemDescriptor()->GetConstraints();
    double actual=0,jn=0,rel=0,rhs=0;
    if(!rows.empty()) {
        auto n=dynamic_cast<ChConstraintContactNormal*>(rows.at(0));
        if(!n||rows.size()!=(roll||spin?6:3))throw std::runtime_error("unexpected constraints");
        actual=n->GetCohesion();
        if(actual!=(skipFloor?0:static_cast<float>(c)))throw std::runtime_error("composite cohesion mismatch");
        jn=n->GetLagrangeMultiplier();
        rhs=n->GetRightHandSide();
        rel=solver->GetError()/std::max(1e-10,std::hypot(speed+rhs,slip));
    }
    const V v=ball->GetPosDt(),f=ball->GetContactForce();
    if((v-V(slip,0,speed)-.5*dt*f).Length()>1e-9 || std::abs(f.z()*dt-jn)>1e-8)
        throw std::runtime_error("inconsistent body impulse");
    std::cout<<label<<','<<dt<<','<<mu<<','<<c<<','<<speed<<','<<slip<<','<<sys.GetNumContacts()
             <<','<<actual<<','<<rhs<<','<<jn<<','<<f.z()<<','<<dt*f.x()<<','<<v.z()<<','<<v.x()
             <<','<<ball->GetAngVelParent().y()<<','<<(rows.empty()?0:solver->GetIterations())
             <<','<<rel<<','<<(rel<=1e-11)<<','<<depth<<','<<envelope<<','<<roll<<','<<spin<<'\n';
}

// Independent checks of the original projector at the shifted cone tip.
void projection(std::ostream& log) {
    log<<std::setprecision(17)<<"mu,trialN,trialU,projectedN,projectedU\n";
    for (double mu : {0.,.5}) for (double j : {-.5,-.2500001,-.25,-.2499999,-.125,0.})
        for (double t : {0.,.01,.5}) {
            ChConstraintContactNormal n;
            ChConstraintContactTangential u,v;
            n.SetTangentialConstraintU(&u);
            n.SetTangentialConstraintV(&v);
            n.SetFrictionCoefficient(mu);
            n.SetCohesion(.25);
            n.SetLagrangeMultiplier(j);
            u.SetLagrangeMultiplier(t);
            v.SetLagrangeMultiplier(0);
            n.Project();
            log<<mu<<','<<j<<','<<t<<','<<n.GetLagrangeMultiplier()<<','<<u.GetLagrangeMultiplier()<<'\n';
        }
}

int main(int argc,char** argv) {
    if (argc!=2) return 1;
    std::ofstream log(argv[1]);
    if (!log) throw std::runtime_error("failed to open projection log");
    projection(log);
    std::cout<<std::setprecision(17)
          <<"case,dt,friction,input_cohesion,initial_vz,initial_vx,contacts,combined_cohesion,rhs,Jz,Fz,Jx,vz,vx,wy,iterations,relativeResidual,converged,depth,envelope,rolling,spinning\n";
    for(double mu:{0.,.5}) {
        for(double dt:{.001,.005,.01,.02}) {
            for(double vz:{-.0625,0.,.03125,.0625,.124999,.125,.125001,.25,1.})
                simulate("fixed",dt,mu,.25,vz);
            for(double vz:{.01,.05,.25})
                simulate("scaled",dt,mu,50*dt,vz);
            simulate("off",dt,mu,0,.0625);
            simulate("one-sided",dt,mu,.25,.0625,0,0,.001,true);
        }
        for(double vx:{.01,.1,.25,.5,1.})
            for(double vz:{0.,.0625,.125,.25}) simulate("slip",.01,mu,.25,vz,vx);
        for(double roll:{0.,.125}) for(double spin:{0.,.125})
            if(roll||spin) simulate("angular",.01,mu,.25,.0625,0,0,.001,false,roll,spin);
        for(double env:{0.,.03}) for(double depth:{-.01,-.001})
            simulate(env>0?"envelope":"separated",.01,mu,.25,.0625,0,env,depth);
    }
}
CPP
"${CXX:-$compiler}" "${flags[@]}" -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$build" -I"$root/src" -isystem "$root/src/chrono_thirdparty" -isystem "$eigen" \
    "$out/cohesion.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -pthread -o "$out/cohesion"
"$out/cohesion" "$out/projection.csv" > "$out/contacts.csv"

node --input-type=module - "$out" "${3:-}" "${4:-}" <<'JS' | tee "$out/comparison.csv"
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
const [out,dir,option]=process.argv.slice(2);
const api=dir?await import(pathToFileURL(resolve(dir,'chrono.mjs'))):null;
const world=api?await api.createSystem(readFileSync(resolve(dir,'chrono_rs.wasm'))):null;
const table=name=>readFileSync(resolve(out,name+'.csv'),'utf8').trim().split('\n').slice(1);
const near=(a,b,eps=1e-9)=>assert(Math.abs(a-b)<eps,a+' vs '+b);

// Check the shifted cone directly. At or below the tip, Chrono can
// return zero instead of the nearest allowed tensile impulse -c.
const projection=table('projection');
assert.equal(projection.length,36);
for(const row of projection) {
    const [mu,j,t,projectedN,projectedU]=row.split(',').map(Number);
    const n=j+.25;
    if(mu===0) {
        near(projectedN,n<0?0:j);
        near(projectedU,0);
    } else if(Math.abs(n)<1e-14 || (n<0 && Math.abs(t)<-n/mu)) {
        near(projectedN,0);
        near(projectedU,0);
    } else if(Math.abs(t)<mu*n) {
        near(projectedN,j);
        near(projectedU,t);
    } else {
        const shifted=(n+mu*Math.abs(t))/(1+mu*mu);
        near(projectedN,shifted-.25);
        near(projectedU,Math.sign(t)*mu*shifted);
    }
}

const rows=table('contacts');
assert.equal(rows.length,166);
const totals={cppOnly:0,compared:0,converged:0,bothExhausted:0,differentStatus:0};
const maximum={converged:{},diagnostic:{}};
const fields=['Jz','Fz','Jx','vz','vx','wy'];
console.log('case,dt,mu,cohesion_Ns,initial_vz,initial_vx,depth,rolling,spinning,group,cpp_iter,cpp_residual,cpp_Jz,cpp_Fz,cpp_Jx,cpp_vz,wasm_iter,wasm_residual,wasm_Jz,wasm_Fz,wasm_Jx,wasm_vz,delta_Jz,delta_Fz,delta_Jx,delta_vz,delta_vx,delta_wy');
for(const row of rows) {
    const [name,...rest]=row.split(',');
    const values=rest.map(Number);
    assert(values.length===21 && values.every(Number.isFinite));
    const [dt,mu,c,speed,slip,contacts,combined,rhs,Jz,Fz,Jx,vz,vx,wy,
           iterations,residual,converged,depth,envelope,rolling,spinning]=values;
    const cpp={Jz,Fz,Jx,vz,vx,wy};
    const label=[name,dt,mu,c,speed,slip,depth,rolling,spinning];
    const reference=[iterations,residual,Jz,Fz,Jx,vz];
    near(rhs,0);
    near(Fz*dt,Jz);
    near(vz,speed+.5*Jz);
    near(vx,slip+.5*Jx);
    assert.equal(Boolean(converged),residual<=1e-11);
    if(!converged) assert.equal(iterations,300);
    // The default Bullet envelope can connect separated surfaces.
    // nsc-envelope.sh checks explicit Rust envelopes separately.
    if(depth<0) {
        assert.equal(contacts,Number(envelope>0));
        near(Jz,envelope>0?-.125:0);
        totals.cppOnly++;
        console.log([...label,'cpp-gap-only',...reference,...Array(12).fill('')].join(','));
        continue;
    }
    assert.equal(contacts,1);
    assert.equal(combined,name==='one-sided'?0:Math.fround(c));
    if(name==='angular'||combined===0) near(Jz,0);
    if(name==='fixed'&&speed<.125) {
        near(Jz,-2*speed);
        near(Fz,-2*speed/dt);
    }
    if(converged) {
        assert(Jz>=-combined-1e-8);
        assert(Math.abs(Jx)<=mu*(Jz+combined)+1e-8);
    }
    if(!world) {
        console.log([...label,'host-only',...reference,...Array(12).fill('')].join(','));
        continue;
    }
    world.reset();
    world.setJointSolver('bb-contact');
    world.setNsc({friction:mu,restitution:0,recovery:0,maxRecoverySpeed:0});
    const floor=world.addBody({fixed:true,box:[4,4,.25],position:[0,0,-.125]});
    const ball=world.addBody({mass:2,position:[0,0,.5-depth],radius:.5});
    world.setInertia(ball,[.2,.2,.2]);
    world.setVelocity(ball,[slip,0,speed]);
    if(name!=='one-sided') world.setCohesionImpulse(floor,2*c);
    world.setCohesionImpulse(ball,c);
    assert.equal(world.cohesionImpulse(ball),c);
    assert.equal(world.cohesionImpulse(floor),name==='one-sided'?0:2*c);
    for(const body of [floor,ball]) world.setContactResistance(body,{rolling,spinning});
    assert.equal(world.contacts().length,1);
    world.step(dt);
    const load=world.contactLoad(ball),base=world.contactLoad(floor),state=world.state(ball);
    const stats=world.contactSolveStats();
    assert(stats && Number.isFinite(stats.relativeResidual));
    assert.equal(stats.converged,stats.relativeResidual<=1e-11);
    if(!stats.converged) assert.equal(stats.iterations,300);
    const wasm={Jz:dt*load.force[2],Fz:load.force[2],Jx:dt*load.force[0],
                vz:state.velocity[2],vx:state.velocity[0],wy:state.angularVelocity[1]};
    near(wasm.vz,speed+.5*wasm.Jz);
    near(wasm.vx,slip+.5*wasm.Jx);
    near(base.force[2],-wasm.Fz);
    assert(wasm.Jz>=-combined-1e-8);
    assert(Math.abs(wasm.Jx)<=mu*(wasm.Jz+combined)+1e-8);
    if(name==='fixed'&&speed<.125) {
        assert(stats.converged);
        near(wasm.Jz,-2*speed);
    }
    if(name==='angular'||combined===0) near(wasm.Jz,0);
    const group=converged&&stats.converged?'converged':!converged&&!stats.converged?'bothExhausted':'differentStatus';
    if(option==='--exact') {
        assert.equal(stats.iterations,iterations,row);
        assert.equal(stats.converged,Boolean(converged),row);
        near(wasm.Jz,cpp.Jz,1e-14);
        for(const key of fields.slice(1)) assert(wasm[key]===cpp[key],row);
    }
    totals.compared++;
    totals[group]++;
    // Only compare converged results quantitatively. Keep the diagnostics
    // for interrupted iterations visible, including convergence mismatches.
    const errors=maximum[group==='converged'?'converged':'diagnostic'];
    const deltas=fields.map(key=>{
        const difference=Math.abs(cpp[key]-wasm[key]);
        errors[key]=Math.max(errors[key]??0,difference);
        if(group==='converged') near(cpp[key],wasm[key],key==='Fz'?2e-5:2e-7);
        return difference;
    });
    console.log([...label,group,...reference,stats.iterations,stats.relativeResidual,
                 wasm.Jz,wasm.Fz,wasm.Jx,wasm.vz,...deltas].join(','));
}
assert.equal(totals.cppOnly,8);
if(world) assert(totals.compared===158 && totals.converged>100);
console.error({rows:rows.length,projected:projection.length,...totals,maximum});
JS
