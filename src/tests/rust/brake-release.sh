#!/usr/bin/env bash
# Usage: bash brake-release.sh BUILD OUT (shared Chrono_core, no Vehicle module).
# Four independent ChLinkLockRevolute hubs with ChLinkLockBrake, 2 kg m^2 each.
# Rows: BB sweep limit, case, step, hub, locked, relative spin at UpdateForces
# (rad/s), applied sliding torque (N m), spin after 1 ms (rad/s).
# Step 0 locks the hubs. Step 1 imposes a known spin before the force update
# to isolate release direction from the unknown sign of a lock residual.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
build=$(realpath "${1:?Provide the Chrono build directory}")
out=${2:?Provide the output directory}
mkdir -p "$out"
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/brake-release.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include "chrono/physics/ChLinkLockBrake.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolverVI.h"

using namespace chrono;

struct Wheel {
    std::shared_ptr<ChBody> rotor = chrono_types::make_shared<ChBody>();
    std::shared_ptr<ChLinkLockRevolute> hub = chrono_types::make_shared<ChLinkLockRevolute>();
    std::shared_ptr<ChLinkLockBrake> brake = chrono_types::make_shared<ChLinkLockBrake>();
};

void run(int sweeps, int scenario, const std::array<double, 4>& spin) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = std::static_pointer_cast<ChIterativeSolverVI>(sys.GetSolver());
    solver->SetMaxIterations(sweeps);
    solver->SetTolerance(0);

    auto base = chrono_types::make_shared<ChBody>();
    base->SetFixed(true);
    sys.AddBody(base);
    std::array<Wheel, 4> wheels;
    for (auto& w : wheels) {
        w.rotor->SetMass(3);
        w.rotor->SetInertiaXX({3, 3, 2});
        sys.AddBody(w.rotor);
        w.hub->Initialize(w.rotor, base, ChFrame<>());
        sys.AddLink(w.hub);
        w.brake->Initialize(w.rotor, base, true, *w.hub->GetMarker1(), *w.hub->GetMarker2());
        sys.AddLink(w.brake);
        w.hub->Lock(true);
        w.brake->SetBrakeTorque(16);
    }
    // The exact-zero case ends as the rotor returns to rest. Another
    // torque would take the sign of that step's roundoff again.
    const int steps = scenario == 0 ? 5 : 3;
    for (int step = 0; step < steps; ++step) {
        if (step == 1) {
            for (int i = 0; i < 4; ++i) {
                auto& w = wheels[i];
                w.hub->Lock(false);
                w.rotor->SetAngVelParent({0, 0, spin[i]});
                w.brake->SetBrakeTorque(8);
            }
        }
        // Set the markers' relative velocity and compute the brake load
        // before the integrator reads the residual for this step.
        sys.Update();
        std::array<double, 4> before, torque;
        for (int i = 0; i < 4; ++i) {
            auto& w = wheels[i];
            if (w.hub->GetNumConstraintsBilateral() != (step == 0 ? 6 : 5))
                throw std::runtime_error("unexpected hub lock transition");
            before[i] = w.brake->GetRelativeAngVel().z();
            torque[i] = w.brake->GetAccumulatedTorque().z();
            if (step == 1 && before[i] != spin[i])
                throw std::runtime_error("release input was not applied");
        }
        sys.DoStepDynamics(0.001);
        for (int i = 0; i < 4; ++i) {
            const double after = wheels[i].rotor->GetAngVelParent().z();
            if (!std::isfinite(after) || (step == 0 && std::abs(after) > 1e-12))
                throw std::runtime_error("invalid rotor speed");
            std::printf("%d,%d,%d,%d,%d,%.17g,%.17g,%.17g\n", sweeps, scenario, step, i, step == 0, before[i],
                        torque[i], after);
        }
    }
}

int main() {
    for (int sweeps : {3000, 4096}) {
        run(sweeps, 0, {2, -3, 6, -5});
        run(sweeps, 1, {0, 0, 1e-9, -1e-9});
    }
}
CPP
"${CXX:-$(setting CMAKE_CXX_COMPILER)}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/run"
"$tmp/run" > "$out/brake-release.csv"
awk -F, 'NF != 8 {bad=1} END {exit bad || NR != 64}' "$out/brake-release.csv"
