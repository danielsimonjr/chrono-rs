#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash nsc-mixed.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime [--scalar]]
# Rolling and spinning sphere under gravity, with simultaneous sliding resistance.
# The primary reference keeps Bullet witnesses. A separate callback supplies
# exact sphere/plane witnesses to measure the effect of Bullet rounding.
# With --scalar, comparison.csv also includes a scalar Wasm replay of
# the unmodified Bullet rows. The original Wasm comparisons use the
# analytical sphere-box detector. The reference file stays unchanged.
# The sticking case must converge. The high-speed stress case diagnoses BB
# iteration exhaustion and the best available iterates, without assuming
# that trajectories from unconverged steps are physically accurate.
set -euo pipefail
if (( $# > 4 )) || [[ ${3:-} == --scalar ]] || [[ $# == 4 && ( $4 != --scalar || -z $3 ) ]]; then
    echo "Usage: bash nsc-mixed.sh BUILD OUT [RUNTIME [--scalar]]" >&2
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
cat > "$out/mixed.cpp" <<'CPP'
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
constexpr double dt=.001, mass=2, radius=.5, inertia=.2;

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

void simulate(bool stick,bool exact) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    sys.SetGravitationalAcceleration(stick?V(.05,-.025,-10):V(0,0,-10));
    sys.SetMaxPenetrationRecoverySpeed(0);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver=sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material=chrono_types::make_shared<ChContactMaterialNSC>();
    material->SetFriction(.5f);
    material->SetRestitution(0);
    material->SetRollingFriction(.015625f);
    material->SetSpinningFriction(.0078125f);
    auto floor=chrono_types::make_shared<ChBody>();
    floor->SetPos(V(0,0,-.125));
    floor->SetFixed(true);
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(),material,V(4,4,.25),VNULL,QUNIT,false);
    sys.AddBody(floor);
    auto ball=chrono_types::make_shared<ChBody>();
    ball->SetMass(mass);
    ball->SetInertiaXX(V(inertia,inertia,inertia));
    ball->SetPos(V(0,0,.499));
    ball->SetPosDt(stick?V(-.002,.001,0):V(1,0,0));
    ball->SetAngVelParent(stick?V(.005,.01,.00001):V(0,2,.5));
    const auto accumulator=ball->AddAccumulator();
    ball->EnableCollision(true);
    utils::AddSphereGeometry(ball.get(),material,radius,VNULL,QUNIT,false);
    sys.AddBody(ball);
    if (exact) sys.GetCollisionSystem()->RegisterNarrowphaseCallback(std::make_shared<Exact>(ball.get()));
    for(int i=1;i<=100;++i) {
        const auto start=ball->GetPos();
        const auto v=ball->GetPosDt()+sys.GetGravitationalAcceleration()*dt;
        const auto w=ball->GetAngVelParent()+(stick?V(0,0,.05*dt/inertia):VNULL);
        ball->EmptyAccumulator(accumulator);
        if (stick) ball->AccumulateTorque(accumulator,V(0,0,.05),false);
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        // Bullet sets the sphere safe margin to its radius during setup.
        // The box keeps Chrono's single-precision NSC default.
        if (i==1 && (floor->GetCollisionModel()->GetSafeMargin()!=.01f ||
                     ball->GetCollisionModel()->GetSafeMargin()!=radius ||
                     floor->GetCollisionModel()->GetEnvelope()!=0 ||
                     ball->GetCollisionModel()->GetEnvelope()!=0))
            throw std::runtime_error("Unexpected sphere-box margins or envelopes");
        auto report=std::make_shared<Report>(ball.get());
        sys.GetContactContainer()->ReportAllContacts(report);
        if (report->count>1) throw std::runtime_error("unexpected extra contact");
        const V arm=report->point-start;
        const V torque=report->torque+Vcross(arm,report->force);
        // ChSolverBB::GetError returns an absolute residual. For this
        // one-contact sphere the initial six-row gradient is free point
        // velocity and free angular velocity in the contact frame.
        const double initial=std::hypot((v+Vcross(w,arm)).Length(),w.Length());
        const double relative=solver->GetError()/std::max(1e-10,initial);
        std::cout<<(stick?"stick":"stress")<<','<<(exact?"exact":"bullet")<<','<<i<<','<<report->count<<','<<report->gap
                 <<','<<solver->GetIterations()<<','<<relative;
        triple(ball->GetPos()); triple(ball->GetPosDt()); triple(ball->GetAngVelParent());
        triple(report->force); triple(torque); triple(report->torque);
        std::cout<<'\n';
    }
}

int main() {
    std::cout<<std::setprecision(17)
        <<"case,mode,step,contacts,gap,iterations,relativeResidual,x,y,z,vx,vy,vz,wx,wy,wz,fx,fy,fz,tx,ty,tz,cx,cy,cz\n";
    for(bool stick:{true,false}) for(bool exact:{false,true}) simulate(stick,exact);
}
CPP
"${CXX:-$compiler}" -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$build" -I"$root/src" -isystem "$root/src/chrono_thirdparty" -isystem "$eigen" \
    "$out/mixed.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -pthread -o "$out/mixed"
"$out/mixed" > "$out/contacts.csv"

node --input-type=module - "$out/contacts.csv" "${3:-}" "${4:-}" <<'JS' | tee "$out/comparison.csv"
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {resolve} from 'node:path';
import {pathToFileURL} from 'node:url';
const [file,dir,option]=process.argv.slice(2);
const api=dir?await import(pathToFileURL(resolve(dir,'chrono.mjs'))):null;
const module=api?await WebAssembly.compile(readFileSync(resolve(dir,'chrono_rs.wasm'))):null;
const norm=a=>Math.hypot(...a),sub=(a,b)=>a.map((x,i)=>x-b[i]);
const cross=([x,y,z],[u,v,w])=>[y*w-z*v,z*u-x*w,x*v-y*u];
const error=(a,b)=>norm(sub(a,b));
const fields=['position','velocity','omega','force','torque','couple'];
const scalarLimits={gap:0,residual:1e-14,position:0,velocity:0,omega:0,
                    force:0,torque:0,couple:1e-12};
// First impulse stops the low-speed sphere. Thereafter contact balances
// both the diagonal gravity vector and the constant applied spin torque.
// The total torque here includes the moment of tangential contact force.
function checkStick(step,state) {
    assert(state.converged);
    assert(error(state.position,[0,0,.499])<1e-9);
    assert(norm(state.velocity)<1e-9 && norm(state.omega)<1e-9);
    assert(error(state.force,step===1?[3.9,-1.95,20]:[-.1,.05,20])<1e-7);
    assert(error(state.torque,step===1?[-1,-2,-.052]:[0,0,-.05])<1e-7);
    assert(error(state.couple,step===1?[-.025,-.05,-.052]:[-.025,-.05,-.05])<1e-6);
}
function checkStats(state) {
    assert(fields.every(key=>state[key].every(Number.isFinite)));
    assert(Number.isInteger(state.iterations) && state.iterations<=300);
    assert(Number.isFinite(state.relativeResidual) && state.relativeResidual>=0);
    assert.equal(state.converged,state.relativeResidual<=1e-11);
    if(!state.converged) assert.equal(state.iterations,300);
}
async function simulate(stick,scalar=false) {
    const world=await api.createSystem(module,stick?[.05,-.025,-10]:[0,0,-10]);
    world.setNsc({friction:.5,restitution:0,recovery:0,maxRecoverySpeed:0});
    world.setJointSolver('bb-contact');
    const floor=world.addBody({fixed:true,box:[4,4,.25],position:[0,0,-.125]});
    const ball=world.addBody({mass:2,position:[0,0,.499],radius:.5});
    if(scalar) {
        world.setMeshContactMode('scalar');
        world.setMeshBoxMargin(floor,Math.fround(.01));
    }
    world.setInertia(ball,[.2,.2,.2]);
    world.setVelocity(ball,stick?[-.002,.001,0]:[1,0,0]);
    world.setAngularVelocity(ball,stick?[.005,.01,.00001]:[0,2,.5]);
    for(const id of [ball,floor]) world.setContactResistance(id,{rolling:1/64,spinning:1/128});
    const result=[];
    for(let step=1;step<=100;++step) {
        const hits=world.contacts();
        assert.equal(hits.length,1);
        // Scalar contacts retain Bullet's rounded witness on the sphere.
        // Compute the moment using its offset before integration.
        const arm=scalar?sub(hits[0].a===ball?hits[0].pointA:hits[0].pointB,world.state(ball).position):[0,0,-.5];
        if(stick) world.applyTorque(ball,[0,0,.05]);
        world.step(.001);
        const {position,velocity,angularVelocity:omega}=world.state(ball);
        const {force,torque}=world.contactLoad(ball);
        const couple=sub(torque,cross(arm,force));
        const stats=world.contactSolveStats();
        assert(stats);
        const state={position,velocity,omega,force,torque,couple,gap:hits[0].depth,...stats};
        checkStats(state);
        if(stick) checkStick(step,state);
        result.push(state);
    }
    return result;
}
const rows=readFileSync(file,'utf8').trim().split('\n').slice(1);
assert.equal(rows.length,400);
console.log('case,mode,step,cpp_iterations,cpp_relative_residual,cpp_converged,cpp_z,cpp_Fz,wasm_iterations,wasm_relative_residual,wasm_converged,wasm_z,wasm_Fz,delta_gap,delta_residual,delta_position,delta_velocity,delta_omega,delta_force,delta_torque,delta_couple');
for(const name of ['stick','stress']) {
    const stick=name==='stick';
    const analytical=api?await simulate(stick):null;
    const modes=['bullet','exact'];
    if(option==='--scalar') modes.push('scalar');
    for(const mode of modes) {
        const scalar=mode==='scalar';
        const run=scalar?await simulate(stick,true):analytical;
        const stats={name,mode,cppExhausted:0,maxCppResidual:0};
        if(run) Object.assign(stats,{wasmExhausted:0,maxWasmResidual:0,iterationDifferences:0,convergenceDifferences:0,maxErrors:{}});
        let i=0;
        for(const row of rows) {
            const [scenario,witness,...rest]=row.split(',');
            if(scenario!==name||witness!==(scalar?'bullet':mode)) continue;
            const values=rest.map(Number);
            assert(values.length===23 && values.every(Number.isFinite));
            const [step,count,gap,iterations,relativeResidual]=values;
            assert.equal(step,++i);
            assert.equal(count,1);
            const cpp={gap,iterations,relativeResidual,converged:relativeResidual<=1e-11};
            fields.forEach((key,index)=>cpp[key]=values.slice(5+3*index,8+3*index));
            checkStats(cpp);
            if(stick) checkStick(step,cpp);
            if(!cpp.converged) stats.cppExhausted++;
            stats.maxCppResidual=Math.max(stats.maxCppResidual,relativeResidual);
            const record=[name,mode,step,iterations,relativeResidual,cpp.converged,cpp.position[2],cpp.force[2]];
            if(run) {
                const wasm=run[step-1];
                if(scalar) {
                    assert.equal(wasm.iterations,cpp.iterations,name+' step '+step+' iterations');
                    assert.equal(wasm.converged,cpp.converged,name+' step '+step+' convergence');
                }
                if(!wasm.converged) stats.wasmExhausted++;
                if(cpp.iterations!==wasm.iterations) stats.iterationDifferences++;
                if(cpp.converged!==wasm.converged) stats.convergenceDifferences++;
                stats.maxWasmResidual=Math.max(stats.maxWasmResidual,wasm.relativeResidual);
                const deltas={gap:Math.abs(gap-wasm.gap),residual:Math.abs(relativeResidual-wasm.relativeResidual)};
                for(const key of fields) deltas[key]=error(cpp[key],wasm[key]);
                for(const [key,diff] of Object.entries(deltas)) {
                    stats.maxErrors[key]=Math.max(stats.maxErrors[key]??0,diff);
                    if(scalar) assert(diff<=scalarLimits[key],name+' step '+step+' '+key+' error '+diff);
                    if(stick) assert(diff<(key==='gap'||key==='couple'?1e-6:1e-8),key+' error '+diff);
                }
                record.push(wasm.iterations,wasm.relativeResidual,wasm.converged,wasm.position[2],wasm.force[2],...Object.values(deltas));
            } else record.push(...Array(13).fill(''));
            console.log(record.join(','));
        }
        assert.equal(i,100);
        console.error(JSON.stringify(stats));
    }
}
JS
