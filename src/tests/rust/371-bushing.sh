#!/usr/bin/env bash
# Usage from the repository root:
# bash src/tests/rust/371-bushing.sh SHARED_CHRONO_BUILD OUT
# Compare the same 50 ms of motion in C++ and Rust. CSV columns are dt (s),
# mode (0 plain, 1 stiff, 2 consistent), step, speed (m/s), force on B (N).
# RLIB may point to the matching native chrono_rs build.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build}")
mkdir -p "${2:?Provide an output directory}"
p=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
arch=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a flags <<< "${GEN_ARCH_FLAGS-$arch}"
if [ -z "${RLIB:-}" ]; then
    cargo build -j1 --locked -p chrono_rs --lib
    RLIB="${CARGO_TARGET_DIR:-target}/debug/libchrono_rs.rlib"
fi
cat > "$p/bushing.cpp" <<'CPP'
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <iomanip>
using namespace chrono;
struct Plain:ChLoadBodyBodyBushingSpherical {
    using ChLoadBodyBodyBushingSpherical::ChLoadBodyBodyBushingSpherical;
    bool IsStiff() override {return false;}
};
int main() {
    std::cout << std::setprecision(17);
    for(double dt:{1e-3,1e-4}) for(int stiff:{0,1}) {
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto fixed = chrono_types::make_shared<ChBody>();
        fixed->SetFixed(true);
        auto m = chrono_types::make_shared<ChBody>();
        m->SetMass(2.);m->SetPos(VECT_X);m->SetPosDt(0.5*VECT_X);
        sys.AddBody(fixed);sys.AddBody(m);
        auto loads = chrono_types::make_shared<ChLoadContainer>();sys.Add(loads);
        std::shared_ptr<ChLoadBodyBodyBushingSpherical> mount;
        if(stiff) mount=chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(m,fixed,ChFrame<>(VECT_X),50000.*VECT_X,300.*VECT_X);
        else mount=chrono_types::make_shared<Plain>(m,fixed,ChFrame<>(VECT_X),50000.*VECT_X,300.*VECT_X);
        loads->Add(mount);
        for(int i=1;i<=std::lround(0.05/dt);++i) {
            sys.DoStepDynamics(dt);
            std::cout<<dt<<","<<stiff<<","<<i<<","<<m->GetPosDt().x()<<","<<mount->GetForce().x()<<"\n";
        }
    }
}
CPP
cat > "$p/bushing.rs" <<'RS'
use chrono_rs::{physics::{Body,System},math::{Vec3,Frame,Quat},loads::Bushing};
fn main(){
for dt in [1.0e-3_f64,1.0e-4] { for stiff in [0,1,2] {
    let mut sys=System::new(Vec3::ZERO);
    let mut b=Body::new(1.,Vec3::ZERO).unwrap();b.fixed=true;sys.add_body(b);
    let mut a=Body::new(2.,Vec3::X).unwrap();a.velocity=0.5*Vec3::X;sys.add_body(a);
    let(mut k,mut c)=([[0.;6];6],[[0.;6];6]);
    k[0][0]=50000.;c[0][0]=300.;
    let mut mount=Bushing::new(1,0,Frame::new(Vec3::X,Quat::IDENTITY),k,c,sys.bodies()).unwrap();
    mount.consistent_damping=stiff==2;
    if stiff>0 {sys.add_bushing(mount.clone()).unwrap();}
    for i in 1..=(0.05/dt).round() as usize {
        if stiff==0 {let f=mount.response(sys.bodies()).unwrap().wrench[0];sys.body_mut(1).unwrap().apply_force(-f*Vec3::X);}
        sys.step(dt).unwrap();
        println!("{dt},{stiff},{i},{},{}",sys.body(1).unwrap().velocity.x,mount.response(sys.bodies()).unwrap().wrench[0]);
    }
}}
}
RS
"${CXX:-$(setting CMAKE_CXX_COMPILER)}" -std=c++17 -O0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${flags[@]}" \
    -Isrc -Isrc/chrono_thirdparty/yaml-cpp/include -I"$build" -Isrc/chrono/collision/bullet -Isrc/chrono_thirdparty -isystem "$eigen" \
    "$p/bushing.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$p/bushing-cpp"
rustc --edition=2021 --extern chrono_rs="$RLIB" "$p/bushing.rs" -o "$p/bushing-rs"
OMP_NUM_THREADS=1 "$p/bushing-cpp" > "$p/cpp.csv"
"$p/bushing-rs" > "$p/rs.csv"
cd "$p"
python3 - <<'PY'
import csv


def rows(name):
    with open(name, newline="") as f:
        return {(dt, kind, int(n)): (v, force) for dt, kind, n, v, force in (map(float, r) for r in csv.reader(f))}


c, r = rows("cpp.csv"), rows("rs.csv")
assert len(c) == 1100 and len(r) == 1650
for dt in (1e-3, 1e-4):
    steps = range(1, round(.05 / dt) + 1)
    for mode in (0, 1):
        keys = [(dt, mode, n) for n in steps]
        errors = [max(abs(c[k][i] - r[k][i]) for k in keys) for i in (0, 1)]
        print(dt, mode, "first (speed, force)", c[keys[0]], "max errors", *errors)
        # The stiff case uses a force difference over 1e-8. Allow finite-difference roundoff.
        assert errors[0] <= 1e-7 and errors[1] <= 1e-4
    for mode in (1, 2):
        delta = [max(abs(r[dt, mode, n][i] - r[dt, 0, n][i]) for n in steps) for i in (0, 1)]
        print(dt, mode, "max differences from plain", *delta)
        if mode == 1:
            assert delta[0] > .10
        else:
            assert delta[0] < 25 * dt
PY
