#!/usr/bin/env bash
# Linux, C++17, a shared Chrono_core build, Node.js >=20 and optional Wasm.
# Example setup from the Chrono source root (set EIGEN3_INCLUDE_DIR if needed):
#   cmake -S . -B build -DBUILD_SHARED_LIBS=ON -DBUILD_DEMOS=OFF \
#       -DCH_USE_SIMD=OFF -DCH_ENABLE_OPENMP=OFF -DCH_ENABLE_MODULE_FEA=OFF
#   cmake --build build --target Chrono_core
#   bash mesh-sphere.sh /path/to/chrono-build /path/to/output [/path/to/wasm-runtime]
# Add --measure after the runtime path to report older builds without enforcing parity.
# Compare Chrono connected triangles to both analytic and scalar Rust mesh-sphere kernels.
# Collect both witness and load errors, keeping seam multiplicity and
# strict admission thresholds separate from swept geometry errors.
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
cat > "$out/mesh-sphere.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1./64, mass = 2, radius = .25;
struct Report : ChContactContainer::ReportContactCallback {
    ChBody* sphere;
    int count = 0;
    double depth = 0, effective = 0;
    V meshPoint=VNULL, spherePoint=VNULL, normal=VNULL;
    explicit Report(ChBody* p) : sphere(p) {}
    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane,
                         double distance, double curvature, const V&, const V&,
                         ChContactable* A, ChContactable* B, int) override {
        if (A != sphere && B != sphere) throw std::runtime_error("wrong body");
        const V n=(B==sphere?1.:-1.)*plane.GetAxisX();
        const V m=B==sphere?a:b;
        const V s=B==sphere?b:a;
        // Both triangles of the diagonal fixture should report the same
        // witness to Bullet precision. Check both before retaining one.
        if (++count > 1 && (std::abs(distance-depth)>1e-6 || curvature!=effective ||
            (n-normal).Length()>1e-6 || (m-meshPoint).Length()>1e-6 ||
            (s-spherePoint).Length()>1e-6)) throw std::runtime_error("seam witness mismatch");
        normal=n;
        depth=distance;
        effective=curvature;
        meshPoint=m;
        spherePoint=s;
        return true;
    }
};

struct Feature { const char* name; V point,normal; bool seam=false; };
void trial(const Feature& f, bool reverse, double sweep, double em, double es, double gap) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(8.);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver=sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material=std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0);
    auto mesh=std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices()={{0,0,0},{2,0,0},{0,2,0},{2,2,0}};
    mesh->GetIndicesVertices()={{0,1,2}};
    if (f.seam) mesh->GetIndicesVertices().push_back({1,3,2});
    auto floor=std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,true,false,sweep));
    floor->GetCollisionModel()->SetEnvelope(em);
    floor->EnableCollision(true);
    auto sphere=std::make_shared<ChBody>();
    sphere->SetMass(mass);
    sphere->SetInertiaXX({1,1,1});
    sphere->SetPos(f.point+(radius+gap)*f.normal);
    sphere->SetPosDt(-2*f.normal);
    sphere->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material,radius));
    sphere->GetCollisionModel()->SetEnvelope(es);
    sphere->EnableCollision(true);
    sys.AddBody(reverse?sphere:floor);
    sys.AddBody(reverse?floor:sphere);
    if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
    auto report=std::make_shared<Report>(sphere.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    auto xyz=[](V v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
    std::cout<<f.name<<','<<reverse<<','<<sweep<<','<<em<<','<<es<<','<<gap;
    xyz(f.point); xyz(f.normal);
    std::cout<<','<<report->count<<','<<report->depth<<','<<report->effective;
    xyz(report->meshPoint); xyz(report->spherePoint); xyz(report->normal);
    std::cout<<','<<dt*sphere->GetContactForce().Dot(f.normal)<<','<<sphere->GetPosDt().Dot(f.normal)<<'\n';
}
int main(){
    std::cout<<std::setprecision(17)<<"feature,reverse,sweep,em,es,bare,px,py,pz,nx,ny,nz,count,depth,effective,ax,ay,az,bx,by,bz,dx,dy,dz,J,v\n";
    for (const auto& f : {
        Feature{"face",{.5,.5,0},VECT_Z},
        Feature{"back",{.5,.5,0},-VECT_Z},
        Feature{"edge",{1,0,0},-VECT_Y},
        Feature{"vertex",{0,0,0},-VECT_X},
        Feature{"oblique-edge",{1,0,0},{0,-.6,.8}},
        Feature{"oblique-vertex",{0,0,0},{-.6,-.8,0}},
        Feature{"seam",{1,1,0},VECT_Z,true}
    }) for (bool reverse : {false,true})
        for (double sweep : {0.,1./32})
            for (int mode=0; mode<4; ++mode)
                for (int k : {-5,-2,0,1,2,3,4,5,6,8})
                    trial(f,reverse,sweep,mode==1?1./64:mode==3?1./256:0.,
                          mode==2?1./64:mode==3?3./256:0.,k/128.);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/mesh-sphere.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-sphere"
"$out/mesh-sphere" > "$out/mesh-sphere.csv"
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
node --input-type=module - "$out" "$js" "$wasm" "${4:-}" <<'JS' | tee "$out/mesh-sphere-summary.txt"
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";

const [out,js,wasm,mode] = process.argv.slice(2);
assert.ok(!mode || mode==="--measure");
const world=js && await (await import(pathToFileURL(js))).createSystem(await readFile(wasm));
const dt=1/64, radius=0.25, mass=2;
const rows=(await readFile(out+"/mesh-sphere.csv","utf8")).trim().split(/\r?\n/).slice(1);
const result=["case,feature,reverse,sweep,meshEnvelope,sphereEnvelope,bare,cppCount,wasmCount,cppDepth,wasmDepth,cppJ,wasmJ,exception,scalarCount,scalarDepth,scalarJ"];
const shift=(p,n,t)=>p.map((x,i)=>x+n[i]*t);
const dot=(p,n)=>p.reduce((s,x,i)=>s+x*n[i],0);
const error=(a,b)=>Math.hypot(...a.map((x,i)=>x-b[i]));
const max={}, failure={};
let contacts=0, shared=0, sharedContacts=0, wasmContacts=0, countDifferences=0;
const scalar={cases:0,contacts:0,countDifferences:0};
const exceptions={zeroThreshold:0,obliqueLimit:0,breakingBand:0};
function check(key,delta,limit,id) {
    max[key]=Math.max(max[key]??0,delta);
    if (!(delta<=limit)) {
        failure[key]=(failure[key]??0)+1;
        if (!mode) assert.fail(key+" error "+delta+" at case "+id);
    }
}
for (const [id,line] of rows.entries()) {
    const [feature,...fields]=line.split(",");
    const values=fields.map(Number);
    assert.ok(values.every(Number.isFinite));
    const [reverse,sweep,em,es,bare]=values;
    const p=values.slice(5,8), n=values.slice(8,11);
    const [count,depth,effective]=values.slice(11,14);
    const a=values.slice(14,17), b=values.slice(17,20), normal=values.slice(20,23);
    const [impulse,after]=values.slice(23);
    const gap=bare-sweep, excess=gap-em-es, oblique=feature.startsWith("oblique-");
    const expected=excess<=0 ? (feature==="seam" ? 2 : 1) : 0;
    contacts+=count;
    let exception="";
    if (count!==expected) {
        // Bullet uses generic GJK for connected triangle vs sphere. Oblique
        // AABBs may overlap even beyond the requested detection distance.
        // cbtCollisionShape.cpp sets the breaking threshold to 0.3*margin.
        // cbtPersistentManifold.cpp:291 can discard contacts at threshold
        // zero from even a tiny tangential witness reconstruction error.
        const threshold=0.3*Math.min(sweep+em,radius+es);
        assert.ok(oblique,"unexpected axial count at "+id);
        if (excess===0) exception="obliqueLimit";
        else if (!count && !threshold) exception="zeroThreshold";
        else if (count && excess>0 && excess<=threshold) exception="breakingBand";
        else assert.fail("unexpected Bullet count at "+id);
        exceptions[exception]++;
    }
    if (count) {
        check("cppGap",Math.abs(depth-gap),1e-6,id);
        check("cppMeshPoint",error(a,shift(p,n,sweep)),1e-6,id);
        check("cppSpherePoint",error(b,shift(p,n,bare)),1e-6,id);
        check("cppNormal",error(n,normal),1e-6,id);
        assert.equal(effective,0.1);
    }
    const finalSpeed=count ? Math.max(-2,-gap/dt) : -2;
    check("cppImpulse",Math.abs(impulse-mass*(finalSpeed+2)),2e-4,id);
    check("cppSpeed",Math.abs(after-finalSpeed),1e-4,id);
    if (!world) continue;
    function run(useScalar) {
        world.reset();
        if (useScalar) world.setMeshContactMode("scalar");
        world.setNsc({friction:0,restitution:0,recovery:1,maxRecoverySpeed:8});
        world.setJointSolver("bb-contact");
        const mesh={vertices:[[0,0,0],[2,0,0],[0,2,0],[2,2,0]],
            triangles:feature==="seam"?[[0,1,2],[1,3,2]]:[[0,1,2]],sweepRadius:sweep};
        const floor=()=>world.addBody({fixed:true,mesh});
        const ball=()=>world.addBody({mass,radius,position:shift(p,n,radius+bare)});
        const [m,s]=reverse?[ball(),floor()].reverse():[floor(),ball()];
        world.setCollisionEnvelope(m,em);
        world.setCollisionEnvelope(s,es);
        world.setVelocity(s,n.map(x=>-2*x));
        const hits=world.contacts().map(hit=>{
            const top=hit.b===s;
            return {depth:hit.depth,effectiveRadius:hit.effectiveRadius,
                pa:top?hit.pointA:hit.pointB,pb:top?hit.pointB:hit.pointA,
                direction:hit.normal.map(x=>top?x:-x)};
        });
        world.step(dt);
        return {hits,J:dt*dot(world.contactLoad(s).force,n),velocity:dot(world.state(s).velocity,n),
            floorImpulse:dt*dot(world.contactLoad(m).force,n)};
    }
    const {hits,J,velocity,floorImpulse}=run(false);
    wasmContacts+=hits.length;
    if (hits.length!==count) countDifferences++;
    // All oblique fixtures have overlapping child bounds. The Bullet
    // breaking threshold can admit additional points inside those bounds.
    const threshold=0.3*Math.min(sweep+em,radius+es);
    const analytic=oblique && excess<=threshold ? 1 : expected;
    check("count",Math.abs(analytic-hits.length),0,id);
    for (const hit of hits) {
        const {pa,pb,direction}=hit;
        check("analyticGap",Math.abs(hit.depth-gap),1e-12,id);
        check("analyticMeshPoint",error(pa,shift(p,n,sweep)),1e-12,id);
        check("analyticSpherePoint",error(pb,shift(p,n,bare)),1e-12,id);
        check("analyticNormal",error(direction,n),1e-12,id);
        if (count) {
            check("depth",Math.abs(depth-hit.depth),1e-6,id);
            check("witnessA",error(a,pa),1e-6,id);
            check("witnessB",error(b,pb),1e-6,id);
            check("normal",error(normal,direction),1e-6,id);
            check("effectiveRadius",Math.abs(hit.effectiveRadius-effective),1e-12,id);
        }
    }
    const expectedV=hits.length?Math.max(-2,-gap/dt):-2;
    check("analyticImpulse",Math.abs(J-mass*(expectedV+2)),1e-8,id);
    check("analyticSpeed",Math.abs(velocity-expectedV),1e-8,id);
    check("balance",Math.abs(J+floorImpulse),1e-12,id);
    if (count===hits.length) {
        if (count) shared++;
        sharedContacts+=count;
        check("impulse",Math.abs(impulse-J),2e-4,id);
        check("speed",Math.abs(after-velocity),1e-4,id);
    }
    const row=[id,feature,reverse,sweep,em,es,bare,count,hits.length,depth,hits[0]?.depth??0,impulse,J,exception];
    if (mode && !world.setMeshContactMode) {
        result.push(row.join(",")+",,,");
        continue;
    }
    // Require Bullet's exact admission decisions, including zero
    // thresholds, oblique edges and both witnesses on a diagonal seam.
    const ref=run(true);
    scalar.cases++;
    scalar.contacts+=ref.hits.length;
    if (ref.hits.length!==count) scalar.countDifferences++;
    check("scalarCount",Math.abs(ref.hits.length-count),0,id);
    // A C++ miss has placeholder zero witnesses in the CSV. Do not
    // include those in the geometry statistics for older builds.
    if (count) for (const hit of ref.hits) {
        check("scalarDepth",Math.abs(hit.depth-depth),1e-12,id);
        check("scalarMeshPoint",error(hit.pa,a),1e-12,id);
        check("scalarSpherePoint",error(hit.pb,b),1e-12,id);
        check("scalarNormal",error(hit.direction,normal),1e-12,id);
        check("scalarRadius",Math.abs(hit.effectiveRadius-effective),1e-12,id);
    }
    check("scalarImpulse",Math.abs(ref.J-impulse),1e-8,id);
    check("scalarSpeed",Math.abs(ref.velocity-after),1e-8,id);
    check("scalarBalance",Math.abs(ref.J+ref.floorImpulse),1e-12,id);
    result.push([...row,ref.hits.length,ref.hits[0]?.depth??0,ref.J].join(","));
}
if (world) await writeFile(out+"/mesh-sphere-comparison.csv",result.join("\n")+"\n");
assert.equal(rows.length,1120);
console.log({cases:rows.length,contacts,wasm:Boolean(world),wasmContacts,shared,sharedContacts,countDifferences,exceptions,scalar,max,failure});
JS
