#!/usr/bin/env bash
# Usage: bash system-output-connectors.sh BUILD OUT [--trajectory]
# cpp.csv: sample, six multipliers, then the revolute-translational and revolute-spherical
# reactions (force 1, force 2, torque 1, torque 2, each xyz) and violations (4 then 2).
# Sample 0 combines all rows. Samples 1-6 isolate each row after a 1/8 m slide.
# Sample 7 unloads both connectors.
# --trajectory: sample, three multipliers, then trajectory reactions and three violations.
# The line parameter wraps after the second sample. The bodies turn after the fourth.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-connectors.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
case ${3:-} in
    "") mode=() ;;
    --trajectory) mode=(trajectory) ;;
    *) echo "Expected --trajectory or no option" >&2; exit 1 ;;
esac
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLinkLockTrajectory.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkRevoluteTranslational.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

int main(int argc, char**) {
    const bool trajectory = argc == 2;
    ChSystemNSC sys;
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetPos({-0.5, 0.25, 0});
    b->SetPos({1, -0.25, 0.5});
    a->SetRot({0.5, 0.5, 0.5, 0.5});
    b->SetRot({0.5, -0.5, -0.5, -0.5});
    sys.AddBody(a);
    sys.AddBody(b);
    if (trajectory) {
        auto link = chrono_types::make_shared<ChLinkLockTrajectory>();
        auto line = chrono_types::make_shared<ChLineSegment>(ChVector3d(-0.25, 0.5, 0), ChVector3d(0.75, 0, 0.5));
        link->Initialize(a, b, ChVector3d(0.25, -0.5, 0.125), line);
        link->SetTimeLaw(chrono_types::make_shared<ChFunctionRamp>(0.8125, 1));
        link->WrapTimeLaw(true);
        link->SetName("path");
        sys.AddLink(link);
    } else {
        const ChVector3d pivot(0.25, -0.5, 0.125);
        auto slide = chrono_types::make_shared<ChLinkRevoluteTranslational>();
        slide->Initialize(a, b, false, pivot, VECT_X, pivot + VECT_Y + 0.5 * VECT_Z, VECT_Y, VECT_Z);
        slide->SetName("slide");
        sys.AddLink(slide);
        auto ball = chrono_types::make_shared<ChLinkRevoluteSpherical>();
        ball->Initialize(a, b, false, pivot, VECT_X, pivot + VECT_Y);
        ball->SetName("ball");
        sys.AddLink(ball);
    }
    sys.Setup();
    std::cout << std::setprecision(17);
    const int rows = trajectory ? 3 : 6;
    for (int sample = 0; sample < rows + (trajectory ? 3 : 2); ++sample) {
        if (trajectory) {
            sys.SetChTime(sample * 0.125);
            if (sample == 4) {
                a->SetRot({0.5, -0.5, -0.5, -0.5});
                b->SetRot({0.5, 0.5, 0.5, 0.5});
            }
        }
        if (sample == 1)
            b->SetPos({1, -0.125, 0.5});
        sys.Update(UpdateFlags::UPDATE_ALL);
        ChVectorDynamic<> L(rows);
        L.setZero();
        if (!sample || (trajectory && sample == 4)) {
            L.head(3) << 2, -3, 5;
            if (!trajectory)
                L.tail(3) << -7, -4, 3;
        } else if (sample <= rows) {
            L(sample - 1) = 1;
        }
        sys.StateScatterReactions(L);
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(sample, db);
        std::cout << sample;
        for (int i = 0; i < rows; ++i)
            std::cout << ',' << L(i);
        for (int j = 0; j < (trajectory ? 1 : 2); ++j) {
            const int count = trajectory ? 3 : (j == 0 ? 4 : 2);
            const char* name = trajectory ? "'path'" : (j == 0 ? "'slide'" : "'ball'");
            std::string key;
            while (text >> key && key != "Joint") {}
            if (!(text >> key >> key) || key != name)
                return 1;
            for (int group = 0; group < 3; ++group) {
                if (group < 2) {
                    if (!(text >> key >> key >> key) || key != "1/2:")
                        return 1;
                } else if (!(text >> key) || key != "VIOLATIONS:") {
                    return 1;
                }
                for (int i = 0; i < (group < 2 ? 6 : count); ++i) {
                    if (group < 2 && i == 3 && (!(text >> key) || key != "|"))
                        return 1;
                    double value;
                    if (!(text >> value))
                        return 1;
                    std::cout << ',' << value;
                }
            }
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "${mode[@]}" > "$out/cpp.csv"
