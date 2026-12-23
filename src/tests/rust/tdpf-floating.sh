#!/usr/bin/env bash
# Usage: bash src/tests/rust/tdpf-floating.sh BUILD OUT
# BUILD as for tdpf-hydro.sh (Chrono_fsitdpf). Writes OUT/tdpf-floating.csv.
#
# Free bodies in the real ChFsiSystemTDPF: ChSystemNSC with the Barzilai-Borwein solver
# (which takes the inverse of the mass matrix with the added mass of ChLoadHydrodynamics)
# and the Euler implicit linearized integrator, sequential coupling with
# ChFsiInterfaceTDPF, as in demo_FSI-TDPF_sphere_decay and _reg_waves. Rows:
#   scene,step,time,body,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz (angular velocity in body axes)
#   followed by fx,fy,fz,tx,ty,tz, the hydrodynamic load applied over the step (zero at step 0).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tdpf-floating.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_fsi/tdpf/ChFsiSystemTDPF.h"
#include "chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h"
using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::tdpf;

struct Body {
    double mass;
    ChVector3d inertia_xx, inertia_xy, pos, angles, vel, w_local;
};

void run(const std::string& data, int scene, std::ostream& csv) {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->EnableDiagonalPreconditioner(true);
    ChFsiFluidSystemTDPF fluid;
    std::vector<Body> spec;
    ChTdpfSeaState sea;
    std::vector<ChVector3d> refs;
    double dt = 0.015;
    int steps = 1200, every = 20;
    if (scene == 0) {  // Free decay of the 5 m sphere, tilted and spinning.
        fluid.SetHydroFilename(data + "fsi-tdpf/sphere_5.0/sphere.h5");
        spec.push_back({261.8e3, {2.6e6, 2.8e6, 3.0e6}, {1e4, -2e4, 5e3}, {0.3, -0.2, -1}, {0.05, -0.03, 0.1}, {0.02, 0, -0.05}, {0.02, -0.01, 0.03}});
    } else if (scene == 1) {  // Regular waves, hydrodynamic reference point off the center of mass.
        fluid.SetHydroFilename(data + "fsi-tdpf/sphere_5.0/sphere.h5");
        spec.push_back({261.8e3, {2.7e6, 2.7e6, 2.9e6}, {0, 0, 0}, {0, 0, -2}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}});
        sea.type = "regular";
        sea.amplitude = 1.5;
        sea.omega = CH_2PI / 5;
        sea.direction_deg = 25;
        fluid.SetRampDuration(5);
        refs.push_back({0.4, -0.3, 0.5});
        dt = 0.02;
        steps = 800;
    } else {  // OSWEC flap and base, free, coupled added mass and radiation.
        fluid.SetHydroFilename(data + "fsi-tdpf/oswec/oswec.h5");
        spec.push_back({127e3, {1.85e6, 1.9e6, 1.7e5}, {0, 0, 0}, {0, 0, -3.9}, {0, 0.02, 0}, {0, 0, 0}, {0, 0.01, 0}});
        spec.push_back({999e3, {1e7, 1e7, 1e7}, {0, 0, 0}, {0, 0, -10.9}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}});
        sea.type = "regular";
        sea.amplitude = 0.5;
        sea.omega = CH_2PI / 8;
        dt = 0.02;
        steps = 300;
        every = 10;
    }
    fluid.SetSeaState(sea);
    ChFsiSystemTDPF fsi(&sys, &fluid);
    fsi.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    fsi.SetStepSizeCFD(dt);
    fsi.SetStepsizeMBD(dt);
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (const auto& b : spec) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(b.mass);
        body->SetInertiaXX(b.inertia_xx);
        body->SetInertiaXY(b.inertia_xy);
        body->SetPos(b.pos);
        ChQuaterniond q;
        q.SetFromCardanAnglesXYZ(b.angles);
        body->SetRot(q);
        body->SetPosDt(b.vel);
        body->SetAngVelLocal(b.w_local);
        sys.AddBody(body);
        fsi.AddRigidBody(body, nullptr, false);
        bodies.push_back(body);
    }
    if (!refs.empty()) fsi.SetHydroReferencePoints(refs);
    fsi.Initialize();
    auto print = [&](int step) {
        for (size_t i = 0; i < bodies.size(); ++i) {
            const auto& b = *bodies[i];
            auto p = b.GetPos();
            auto q = b.GetRot();
            auto v = b.GetPosDt();
            auto w = b.GetAngVelLocal();
            auto f = fsi.GetFsiBodyForce(i);
            auto t = fsi.GetFsiBodyTorque(i);
            csv << scene << ',' << step << ',' << sys.GetChTime() << ',' << i << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ','
                << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << v.x() << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ','
                << w.z() << ',' << f.x() << ',' << f.y() << ',' << f.z() << ',' << t.x() << ',' << t.y() << ',' << t.z() << '\n';
        }
    };
    print(0);
    for (int step = 1; step <= steps; ++step) {
        fsi.DoStepDynamics(dt);
        if (step <= 5 || step % every == 0) print(step);
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    for (int scene = 0; scene < 3; ++scene) run(argv[1], scene, csv);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsitdpf -lChrono_fsi -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root/data/" "$out/tdpf-floating.csv"
