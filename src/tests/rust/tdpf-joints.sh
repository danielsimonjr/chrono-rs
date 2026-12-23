#!/usr/bin/env bash
# Usage: bash src/tests/rust/tdpf-joints.sh BUILD OUT
# BUILD as for tdpf-hydro.sh (Chrono_fsitdpf). Writes OUT/tdpf-joints.csv.
#
# Bodies with joints in the real ChFsiSystemTDPF: ChSystemNSC with the SparseLU direct
# solver (the KKT system with the added-mass block of ChLoadHydrodynamics) and the Euler
# implicit linearized integrator, sequential coupling with ChFsiInterfaceTDPF, 200 steps.
# SparseLU, not the SparseQR of the TDPF demos: with SparseQR the constraints next to the 1e6 kg
# masses are not enforced (scene 0: the base welded to ground moves 4 m in 200 steps).
# Scenes:
#   scene 0: OSWEC flap on a ChLinkLockRevolute to its base, base on a ChLinkLockLock to
#            ground with an initial offset (C / h above the 0.6 m/s clamp), regular waves;
#   scene 1: RM3 float and plate on a ChLinkLockPrismatic with a ChLinkTSDA power take-off,
#            both free, rolling start, regular waves;
#   scene 2: 5 m sphere on a ChLinkLockRevolute with ground as first body (axis X, 4 m off)
#            and a ChLinkTSDA mooring to ground at an off-center point, released above equilibrium, still water;
#   scene 3: the 5 m sphere free, tilted and spinning, with two ChLinkTSDA moorings (one from ground, one to
#            ground) at off-center points, still water: the spring torques about every body axis.
# Rows: scene,step,time,body,x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz (angular velocity in body
#   axes), then fx,fy,fz,tx,ty,tz, the hydrodynamic load applied over the step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tdpf-joints.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono_fsi/tdpf/ChFsiSystemTDPF.h"
#include "chrono_fsi/tdpf/ChFsiFluidSystemTDPF.h"
using namespace chrono;
using namespace chrono::fsi;
using namespace chrono::fsi::tdpf;

struct Body {
    double mass;
    ChVector3d inertia_xx, pos, angles, vel, w_local;
};

std::shared_ptr<ChBody> make(ChSystem& sys, const Body& b) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(b.mass);
    body->SetInertiaXX(b.inertia_xx);
    body->SetPos(b.pos);
    ChQuaterniond q;
    q.SetFromCardanAnglesXYZ(b.angles);
    body->SetRot(q);
    body->SetPosDt(b.vel);
    body->SetAngVelLocal(b.w_local);
    sys.AddBody(body);
    return body;
}

void run(const std::string& data, int scene, std::ostream& csv) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetSolverType(ChSolver::Type::SPARSE_LU);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    ChFsiFluidSystemTDPF fluid;
    ChTdpfSeaState sea;
    std::vector<std::shared_ptr<ChBody>> bodies;
    double dt = 0.02;
    if (scene == 0) {
        fluid.SetHydroFilename(data + "fsi-tdpf/oswec/oswec.h5");
        sea.type = "regular";
        sea.amplitude = 0.5;
        sea.omega = CH_2PI / 8;
        auto flap = make(sys, {1.27e5, {0.65e6, 1.85e6, 0.31e6}, {0, 0, -3.9}, {0, 0.1, 0}, {0, 0, 0}, {0, 0.05, 0}});
        auto base = make(sys, {1e6, {1e6, 1e6, 1e6}, {0, 0, -10.15}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}});
        auto weld = chrono_types::make_shared<ChLinkLockLock>();
        ChQuaterniond off;
        off.SetFromCardanAnglesXYZ(ChVector3d(0.01, 0, 0.02));
        weld->Initialize(base, ground, false, ChFramed(), ChFramed(ChVector3d(0.02, -0.01, 0.015), off));
        sys.Add(weld);
        auto hinge = chrono_types::make_shared<ChLinkLockRevolute>();
        hinge->Initialize(base, flap, ChFramed(ChVector3d(0, 0, -8.9), Q_ROTATE_Y_TO_Z));
        sys.AddLink(hinge);
        bodies = {flap, base};
    } else if (scene == 1) {
        fluid.SetHydroFilename(data + "fsi-tdpf/rm3/rm3.h5");
        sea.type = "regular";
        sea.amplitude = 0.8;
        sea.omega = CH_2PI / 6;
        sea.direction_deg = 20;
        auto fl = make(sys, {725834, {20907301.0, 21306090.66, 37085481.11}, {0, 0, -0.72}, {0, 0, 0}, {0.05, 0, 0.1}, {0.01, 0.02, 0}});
        auto plate = make(sys, {886691, {94419614.57, 94407091.24, 28542224.82}, {0, 0, -21.29}, {0, 0, 0}, {0, 0, -0.05}, {0, 0, 0}});
        auto slider = chrono_types::make_shared<ChLinkLockPrismatic>();
        slider->Initialize(fl, plate, false, ChFramed(ChVector3d(0, 0, -0.72)), ChFramed(ChVector3d(0, 0, -21.29)));
        sys.AddLink(slider);
        auto pto = chrono_types::make_shared<ChLinkTSDA>();
        pto->Initialize(fl, plate, false, ChVector3d(0, 0, -0.72), ChVector3d(0, 0, -21.29));
        pto->SetSpringCoefficient(5e5);
        pto->SetDampingCoefficient(1.2e6);
        sys.AddLink(pto);
        bodies = {fl, plate};
    } else if (scene == 3) {
        fluid.SetHydroFilename(data + "fsi-tdpf/sphere_5.0/sphere.h5");
        auto ball = make(sys, {261.8e3, {2.6e6, 2.8e6, 3.0e6}, {0.2, -0.1, -0.4}, {0.15, -0.1, 0.3}, {0.05, 0, 0.1}, {0.02, -0.03, 0.05}});
        auto mooring = chrono_types::make_shared<ChLinkTSDA>();
        mooring->Initialize(ground, ball, false, ChVector3d(0, 0, -30), ChVector3d(1.0, 0.5, -2.0));
        mooring->SetSpringCoefficient(2e4);
        mooring->SetDampingCoefficient(5e3);
        sys.AddLink(mooring);
        auto tether = chrono_types::make_shared<ChLinkTSDA>();
        tether->Initialize(ball, ground, false, ChVector3d(-1.5, 0.8, -1.0), ChVector3d(10, -5, -30));
        tether->SetSpringCoefficient(3e4);
        tether->SetDampingCoefficient(2e3);
        sys.AddLink(tether);
        bodies = {ball};
    } else {
        fluid.SetHydroFilename(data + "fsi-tdpf/sphere_5.0/sphere.h5");
        auto ball = make(sys, {261.8e3, {2.6e6, 2.8e6, 3.0e6}, {0, 0, -0.5}, {0, 0, 0}, {0, 0.1, 0}, {0, 0, 0}});
        auto hinge = chrono_types::make_shared<ChLinkLockRevolute>();
        hinge->Initialize(ground, ball, ChFramed(ChVector3d(0, 4, -0.5), Q_ROTATE_Z_TO_X));
        sys.AddLink(hinge);
        auto mooring = chrono_types::make_shared<ChLinkTSDA>();
        mooring->Initialize(ground, ball, false, ChVector3d(0, 0, -30), ChVector3d(1.0, 0.5, -2.0));
        mooring->SetSpringCoefficient(2e4);
        mooring->SetDampingCoefficient(5e3);
        sys.AddLink(mooring);
        bodies = {ball};
    }
    fluid.SetSeaState(sea);
    ChFsiSystemTDPF fsi(&sys, &fluid);
    fsi.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    fsi.SetStepSizeCFD(dt);
    fsi.SetStepsizeMBD(dt);
    for (auto& b : bodies)
        fsi.AddRigidBody(b, nullptr, false);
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
    for (int step = 1; step <= 200; ++step) {
        fsi.DoStepDynamics(dt);
        if (step <= 5 || step % 5 == 0) print(step);
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    for (int scene = 0; scene < 4; ++scene) run(argv[1], scene, csv);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsitdpf -lChrono_fsi -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root/data/" "$out/tdpf-joints.csv"
