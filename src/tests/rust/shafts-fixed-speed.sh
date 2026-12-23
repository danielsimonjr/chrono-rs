#!/usr/bin/env bash
# Usage: bash shafts-fixed-speed.sh BUILD OUT (shared Chrono_core)
# The stored speed of a fixed ChShaft: SetPosDt after SetFixed keeps a speed that the step does not change, and the
# shaft elements read it through ChShaft::GetPosDt. Shaft 0 is free (inertia 0.5 kg m^2, speed 3 rad/s); shaft 1 is
# fixed with the stored speed given below. A ChSystemNSC with the linearized implicit Euler stepper takes 5 steps of
# 1 ms.
#   scene 0: ChShaftsTorsionSpring 0-1, stiffness 50 N m/rad, damping 2 N m s/rad; stored speed 2.
#   scene 1: ChShaftsThermalEngine, crank 0 and block 1, torque curve (-1, 50) (0, 100) (2, 200) (5, 300) N m,
#            throttle 0.5; stored speed 2.
#   scene 2: ChShaftsTorqueConverter, pump 0, turbine 2 (free, inertia 0.3, speed 1) and stator 1, capacity factor
#            (0, 10) (1, 20), torque ratio (0, 2) (1, 1); stored speed 0.5.
#   scene 3: ChShaftsClutch 0-1 with limits -5 and 5 N m and the ChSolverSparseQR (the clutch law of the linear
#            solvers); stored speed 3, so the clutch sees no slip and sticks.
#   scene 4: scene 3 with a stored speed of 0: the clutch slips.
# Headerless cpp.csv, one row per step: scene, step, time after the step, angle and speed of shaft 0, angle and speed
# of shaft 1, angle and speed of shaft 2 (zeros without it), then the element values: GetReaction1 of the spring
# for scene 0 and of the engine for scene 1; the torques on input, output and stator and
# GetSpeedRatio for scene 2; GetReaction1 for scenes 3 and 4. 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/shafts-fixed-speed.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsThermalEngine.h"
#include "chrono/physics/ChShaftsTorqueConverter.h"
#include "chrono/physics/ChShaftsTorsionSpring.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

static std::shared_ptr<ChFunctionInterp> curve(std::initializer_list<std::pair<double, double>> points) {
    auto f = chrono_types::make_shared<ChFunctionInterp>();
    for (auto& p : points)
        f->AddPoint(p.first, p.second);
    return f;
}

static void run(int scene) {
    ChSystemNSC sys;
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    if (scene >= 3)
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    auto a = chrono_types::make_shared<ChShaft>();
    a->SetInertia(0.5);
    a->SetPosDt(3);
    sys.AddShaft(a);
    auto b = chrono_types::make_shared<ChShaft>();
    b->SetInertia(0.2);
    sys.AddShaft(b);
    b->SetFixed(true);
    b->SetPosDt(scene == 2 ? 0.5 : (scene == 3 ? 3 : (scene == 4 ? 0 : 2)));
    std::shared_ptr<ChShaft> c;
    std::shared_ptr<ChShaftsTorsionSpring> spring;
    std::shared_ptr<ChShaftsThermalEngine> engine;
    std::shared_ptr<ChShaftsTorqueConverter> converter;
    std::shared_ptr<ChShaftsClutch> clutch;
    if (scene == 0) {
        spring = chrono_types::make_shared<ChShaftsTorsionSpring>();
        spring->Initialize(a, b);
        spring->SetTorsionalStiffness(50);
        spring->SetTorsionalDamping(2);
        sys.Add(spring);
    } else if (scene == 1) {
        engine = chrono_types::make_shared<ChShaftsThermalEngine>();
        engine->Initialize(a, b);
        engine->SetTorqueCurve(curve({{-1, 50}, {0, 100}, {2, 200}, {5, 300}}));
        engine->SetThrottle(0.5);
        sys.Add(engine);
    } else if (scene == 2) {
        c = chrono_types::make_shared<ChShaft>();
        c->SetInertia(0.3);
        c->SetPosDt(1);
        sys.AddShaft(c);
        converter = chrono_types::make_shared<ChShaftsTorqueConverter>();
        converter->Initialize(a, c, b);
        converter->SetCurveCapacityFactor(curve({{0, 10}, {1, 20}}));
        converter->SetCurveTorqueRatio(curve({{0, 2}, {1, 1}}));
        sys.Add(converter);
    } else {
        clutch = chrono_types::make_shared<ChShaftsClutch>();
        clutch->Initialize(a, b);
        clutch->SetTorqueLimit(-5, 5);
        clutch->SetModulation(1);
        sys.Add(clutch);
    }
    for (int step = 0; step < 5; step++) {
        sys.DoStepDynamics(1e-3);
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ',' << a->GetPos() << ',' << a->GetPosDt() << ','
                  << b->GetPos() << ',' << b->GetPosDt() << ',' << (c ? c->GetPos() : 0.) << ','
                  << (c ? c->GetPosDt() : 0.);
        if (spring)
            std::cout << ',' << spring->GetReaction1();
        if (engine)
            std::cout << ',' << engine->GetReaction1();
        if (converter)
            std::cout << ',' << converter->GetTorqueReactionOnInput() << ',' << converter->GetTorqueReactionOnOutput()
                      << ',' << converter->GetTorqueReactionOnStator() << ',' << converter->GetSpeedRatio();
        if (clutch)
            std::cout << ',' << clutch->GetReaction1();
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 5; scene++)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
