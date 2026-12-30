#!/usr/bin/env bash
# Usage: bash system-output-bushing.sh BUILD OUT
# Frame, simulation time, local bushing force and torque, including output between a setter and the next step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-output-bushing.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace chrono;

int main() {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetGravitationalAcceleration(VNULL);
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    a->SetFixed(true);
    sys.AddBody(a);
    sys.AddBody(b);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    ChMatrix66d zero;
    zero.setZero();
    auto mount = chrono_types::make_shared<ChLoadBodyBodyBushingGeneric>(a, b, ChFramed(), zero, zero);
    loads->Add(mount);
    auto set = [&](double scale) {
        mount->SetNeutralForce(scale * ChVector3d(1, -2, 3));
        mount->SetNeutralTorque(scale * ChVector3d(-4, 5, -6));
    };
    auto output = [&](int frame) {
        std::stringstream stream;
        ChOutputASCII db(stream, ChOutput::Mode::FRAMES);
        sys.WriteOutput(frame, db);
        std::string key;
        while (stream >> key && key != "FORCE:") {}
        ChVector3d f, t;
        if (!(stream >> f.x() >> f.y() >> f.z() >> key >> t.x() >> t.y() >> t.z()) || key != "TORQUE:")
            throw std::runtime_error("missing body-body load in " + stream.str());
        if (f != mount->GetForce() || t != mount->GetTorque())
            throw std::runtime_error("output differs from the stored wrench");
        std::cout << frame << ',' << sys.GetChTime() << ',' << f.x() << ',' << f.y() << ',' << f.z()
                  << ',' << t.x() << ',' << t.y() << ',' << t.z() << '\n';
    };
    set(1);
    sys.DoStepDynamics(0.01);
    output(0);
    set(-2);
    output(1);
    output(2);
    sys.DoStepDynamics(0.01);
    output(3);
    set(0);
    output(4);
    sys.DoStepDynamics(0.01);
    output(5);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
