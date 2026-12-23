#!/usr/bin/env bash
# Usage: bash src/tests/rust/tdpf-added-mass.sh BUILD OUT
# BUILD as for tdpf-hydro.sh (Chrono_fsitdpf). Writes OUT/tdpf-added-mass.csv.
#
# ChFsiSystemTDPF::SetBodyAddedMassBlocks after initialization: the blocks replace the added
# mass of ChLoadHydrodynamics unshifted, from the next step on. Euler implicit linearized,
# sequential coupling with ChFsiInterfaceTDPF:
#   scene 0: free 5 m sphere with an offset hydrodynamic reference point (Barzilai-Borwein,
#            which recomputes the mass inverse), decay; new blocks after step 60 of 120;
#   scene 1: OSWEC flap on a ChLinkLockRevolute to its base welded to ground (SparseLU),
#            regular waves; new blocks with cross-body terms after step 100 of 200.
# Block of body i (6 x 6N): d_i (1 + 0.15 r) on its diagonal, s_i at (0,4), (1,3), (2,5) and
# their transposes in its own block, x on the diagonals of the cross-body blocks.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tdpf-added-mass.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkLock.h"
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

std::vector<ChMatrixDynamic<>> blocks(const std::vector<double>& d, const std::vector<double>& s, double x) {
    int n = (int)d.size();
    std::vector<ChMatrixDynamic<>> out;
    for (int i = 0; i < n; ++i) {
        ChMatrixDynamic<> b(6, 6 * n);
        b.setZero();
        for (int r = 0; r < 6; ++r) {
            b(r, 6 * i + r) = d[i] * (1 + 0.15 * r);
            const int pair[6] = {4, 3, 5, 1, 0, 2};
            b(r, 6 * i + pair[r]) = s[i];
            for (int j = 0; j < n; ++j)
                if (j != i) b(r, 6 * j + r) = x;
        }
        out.push_back(b);
    }
    return out;
}

void run(const std::string& data, int scene, std::ostream& csv) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    ChFsiFluidSystemTDPF fluid;
    ChTdpfSeaState sea;
    std::vector<std::shared_ptr<ChBody>> bodies;
    double dt = 0.02;
    int steps = 200, change = 100;
    std::vector<ChMatrixDynamic<>> next;
    std::vector<ChVector3d> refs;
    if (scene == 0) {
        sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
        sys.GetSolver()->AsIterative()->SetMaxIterations(300);
        sys.GetSolver()->AsIterative()->EnableDiagonalPreconditioner(true);
        fluid.SetHydroFilename(data + "fsi-tdpf/sphere_5.0/sphere.h5");
        bodies.push_back(make(sys, {261.8e3, {2.6e6, 2.8e6, 3.0e6}, {0.3, -0.2, -1}, {0.05, -0.03, 0.1}, {0.02, 0, -0.05}, {0.02, -0.01, 0.03}}));
        refs.push_back({0.4, -0.3, 0.5});
        dt = 0.015;
        steps = 120;
        change = 60;
        next = blocks({1.5e5}, {1e4}, 0);
    } else {
        sys.SetSolverType(ChSolver::Type::SPARSE_LU);
        fluid.SetHydroFilename(data + "fsi-tdpf/oswec/oswec.h5");
        sea.type = "regular";
        sea.amplitude = 0.5;
        sea.omega = CH_2PI / 8;
        auto flap = make(sys, {1.27e5, {0.65e6, 1.85e6, 0.31e6}, {0, 0, -3.9}, {0, 0.1, 0}, {0, 0, 0}, {0, 0.05, 0}});
        auto base = make(sys, {1e6, {1e6, 1e6, 1e6}, {0, 0, -10.15}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}});
        auto weld = chrono_types::make_shared<ChLinkLockLock>();
        weld->Initialize(base, ground, ChFramed());
        sys.Add(weld);
        auto hinge = chrono_types::make_shared<ChLinkLockRevolute>();
        hinge->Initialize(base, flap, ChFramed(ChVector3d(0, 0, -8.9), Q_ROTATE_Y_TO_Z));
        sys.AddLink(hinge);
        bodies = {flap, base};
        next = blocks({6e4, 2e5}, {5e3, 1e4}, -8e3);
    }
    fluid.SetSeaState(sea);
    ChFsiSystemTDPF fsi(&sys, &fluid);
    fsi.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    fsi.SetStepSizeCFD(dt);
    fsi.SetStepsizeMBD(dt);
    for (auto& b : bodies)
        fsi.AddRigidBody(b, nullptr, false);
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
        if (step == change) fsi.SetBodyAddedMassBlocks(next);
        if (step <= 3 || step % 5 == 0 || (step > change && step <= change + 3)) print(step);
    }
}

int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    for (int scene = 0; scene < 2; ++scene) run(argv[1], scene, csv);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsitdpf -lChrono_fsi -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root/data/" "$out/tdpf-added-mass.csv"
