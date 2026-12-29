#!/usr/bin/env bash
# Usage: bash system-output-mate.sh BUILD OUT
# Step, joint ID matches hierarchy, reaction forces 1/2 and torques 1/2
# in a cyclically rotated mate frame, six constraint violations.
# First three rows: fixed mate. Next six: moving offset frame on a free body.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-mate.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
#include "chrono/physics/ChLinkMotionImposed.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iomanip>
#include <sstream>
#include <iostream>

using namespace chrono;

int run(bool moving) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(30);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto part = chrono_types::make_shared<ChBody>();
    auto base = chrono_types::make_shared<ChBody>();
    base->SetFixed(!moving);
    base->SetMass(1);
    base->SetInertiaXX({1, 1, 1});
    part->SetMass(1);
    part->SetInertiaXX({1, 1, 1});
    part->SetPosDt({1, 2, 3});
    part->SetAngVelParent({4, 5, 6});
    sys.AddBody(part);
    sys.AddBody(base);
    std::shared_ptr<ChLinkMateGeneric> mate;
    if (moving) {
        auto ramp = [](double a, double b) { return chrono_types::make_shared<ChFunctionRamp>(a, b); };
        auto pos = chrono_types::make_shared<ChFunctionPositionXYZFunctions>();
        pos->SetFunctionX(ramp(0.02, 0.5));
        pos->SetFunctionY(ramp(0, -0.2));
        auto rot = chrono_types::make_shared<ChFunctionRotationABCFunctions>();
        rot->SetRotationRepresentation(RotRepresentation::CARDAN_ANGLES_XYZ);
        rot->SetFunctionAngleA(ramp(-0.05, 0.4));
        rot->SetFunctionAngleB(ramp(0, 0.3));
        auto imposed = chrono_types::make_shared<ChLinkMotionImposed>();
        imposed->SetPositionFunction(pos);
        imposed->SetRotationFunction(rot);
        mate = imposed;
    } else {
        mate = chrono_types::make_shared<ChLinkMateGeneric>();
    }
    mate->SetName("coupler");
    ChVector3d origin = moving ? ChVector3d(0.1, -0.2, 0.3) : VNULL;
    mate->Initialize(part, base, ChFramed(origin, ChQuaternion<>(0.5, 0.5, 0.5, 0.5)));
    sys.AddLink(mate);
    sys.SetGravitationalAcceleration({-1,-3,-5});
    std::stringstream hierarchy;
    sys.ShowHierarchy(hierarchy);
    std::string key;
    int id;
    while (hierarchy >> key && key != "LINK:") {}
    if (!(hierarchy >> id >> key) || key != "coupler" || id != mate->GetIdentifier())
        return 1;
    std::cout << std::setprecision(17);
    for (int i = 1; i <= (moving ? 6 : 3); ++i) {
        if (!sys.DoStepDynamics(0.125))
            return 1;
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(i, db);
        while (text >> key && key != "Joint") {}
        int output_id;
        if (!(text >> output_id >> key) || key != "'coupler'" || output_id != id)
            return 1;
        std::cout << i << ',' << (id == output_id);
        for (int group = 0; group < 3; ++group) {
            if (group < 2) {
                if (!(text >> key >> key >> key) || key != "1/2:")
                    return 1;
            } else if (!(text >> key) || key != "VIOLATIONS:") {
                return 1;
            }
            for (int k = 0; k < 6; ++k) {
                double value;
                if (group < 2 && k == 3 && (!(text >> key) || key != "|"))
                    return 1;
                if (!(text >> value))
                    return 1;
                std::cout << ',' << value;
            }
        }
        std::cout << '\n';
    }
    return 0;
}

int main() {
    return run(false) || run(true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
