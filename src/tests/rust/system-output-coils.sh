#!/usr/bin/env bash
# Usage: bash system-output-coils.sh BUILD OUT
# Frame, time, moving body X and X speed, angular speed around Z, both TSDA endpoints, length, speed and force, then RSDA angle, speed and torque.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-coils.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

using namespace chrono;

int main() {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetFixed(true);
    b->SetMass(1);
    b->SetInertiaXX(ChVector3d(1, 1, 1));
    b->SetPos(ChVector3d(2, 0, 0));
    b->SetPosDt(ChVector3d(1, 0, 0));
    b->SetAngVelParent(ChVector3d(0, 0, 1));
    sys.AddBody(a);
    sys.AddBody(b);
    auto linear = chrono_types::make_shared<ChLinkTSDA>();
    linear->Initialize(a, b, true, VNULL, VNULL);
    linear->SetRestLength(1.5);
    linear->SetSpringCoefficient(8);
    linear->SetDampingCoefficient(2);
    sys.AddLink(linear);
    auto rotary = chrono_types::make_shared<ChLinkRSDA>();
    rotary->Initialize(a, b, ChFrame<>());
    rotary->SetSpringCoefficient(3);
    rotary->SetDampingCoefficient(0.25);
    rotary->SetActuatorTorque(0.5);
    sys.AddLink(rotary);

    std::cout << std::setprecision(17);
    for (int frame = 0; frame < 10; ++frame) {
        if (frame == 2) {
            b->ForceToRest();
        } else if (frame == 5) {
            b->SetPos(ChVector3d(1.25, 0, 0));
            b->SetPosDt(ChVector3d(-0.5, 0, 0));
            b->SetAngVelParent(ChVector3d(0, 0, -0.25));
        } else if (frame != 3 && frame != 6) {
            sys.DoStepDynamics(0.0625);
        }
        std::stringstream text;
        text << std::setprecision(17);
        ChOutputASCII db(text, ChOutput::Mode::FRAMES);
        sys.WriteOutput(frame, db);
        auto skip_to = [&text](const std::string& field) {
            std::string token;
            while (text >> token)
                if (token == field)
                    return;
            throw std::runtime_error("Missing output field " + field);
        };
        std::cout << frame << ',' << sys.GetChTime() << ',' << b->GetPos().x() << ',' << b->GetPosDt().x()
                  << ',' << b->GetAngVelParent().z();
        auto read = [&text](double expected) {
            double value;
            if (!(text >> value) || value != expected)
                throw std::runtime_error("Spring output differs from its getter");
            std::cout << ',' << value;
        };
        skip_to("TSDA");
        skip_to("1/2:");
        for (int k = 0; k < 3; ++k)
            read(linear->GetPoint1Abs()[k]);
        skip_to("|");
        for (int k = 0; k < 3; ++k)
            read(linear->GetPoint2Abs()[k]);
        skip_to("LEN/VEL:");
        read(linear->GetLength());
        read(linear->GetVelocity());
        skip_to("FORCE:");
        read(linear->GetForce());
        skip_to("RSDA");
        skip_to("ANG/VEL:");
        read(rotary->GetAngle());
        read(rotary->GetVelocity());
        skip_to("TORQUE:");
        read(rotary->GetTorque());
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
