#!/usr/bin/env bash
# Usage: bash system-output-distance.sh BUILD OUT
# Frame, moving X position and velocity, both local forces, both local torques and signed violation.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-distance.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace chrono;

int main() {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(2, 0, 0));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(30);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetFixed(true);
    b->SetPos(ChVector3d(1, 0, 0));
    b->SetMass(1);
    sys.AddBody(a);
    sys.AddBody(b);
    using Mode = ChLinkDistance::Mode;
    auto link = chrono_types::make_shared<ChLinkDistance>();
    link->Initialize(a, b, true, VNULL, VNULL, false, 1, Mode::BILATERAL);
    sys.AddLink(link);
    std::cout << std::setprecision(17);
    for (int i = 0; i <= 12; ++i) {
        if (i == 2)
            link->SetImposedDistance(1.25);
        if (i == 3)
            link->SetEndPoint2Rel(ChVector3d(0.125, 0, 0));
        if (i == 4)
            link->SetMode(Mode::UNILATERAL_MAXDISTANCE);
        if (i == 5)
            link->SetImposedDistance(1.125);
        if (i == 7)
            link->SetMode(Mode::UNILATERAL_MINDISTANCE);
        if (i == 9) {
            link->SetEndPoint1Abs(ChVector3d(0.25, 0, 0));
            link->SetMode(Mode::BILATERAL);
        }
        if (i == 10)
            link->SetImposedDistance(b->GetPos().x() - 0.125);
        if (i == 1 || i == 6 || i == 8 || i == 11 || i == 12) {
            // Regenerate the same control on builds predating the fix for #917.
            sys.ForceUpdate();
            sys.DoStepDynamics(0.125);
        }
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(i, db);
        std::cout << i << ',' << b->GetPos().x() << ',' << b->GetPosDt().x();
        std::string word;
        while (text >> word && word != "Joint") {}
        for (auto kind : {"FORCE", "TORQUE"}) {
            while (text >> word && word != "REACTION") {}
            if (!(text >> word) || word != kind || !(text >> word) || word != "1/2:")
                return 1;
            double component;
            for (int j = 0; j < 6; ++j) {
                if (j == 3 && (!(text >> word) || word != "|"))
                    return 1;
                if (!(text >> component))
                    return 1;
                std::cout << ',' << component;
            }
        }
        double gap;
        if (!(text >> word >> gap) || word != "VIOLATIONS:")
            return 1;
        std::cout << ',' << gap << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
