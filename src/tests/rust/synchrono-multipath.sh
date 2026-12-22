#!/usr/bin/env bash
# Usage: bash synchrono-multipath.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# The real ChMultiplePathSteeringController of SynMultiPathDriver.cpp with the
# real ChSteeringController, ChWorldFrame and ChBezierCurveTracker, compiled from
# source; build requirements as in synchrono-zombies.sh. Three lanes (one added
# with addPath), lane changes and a reset along a weaving synthetic motion.
# The compiled Reset dereferences the null path of the base tracker (the class is
# built with ChSteeringController(nullptr)), so the reset here does what the
# inherited Reset documents without that tracker: sentinel, zero errors, OnReset.
# synchrono-multipath.csv, headerless, 21 columns:
#   step, lane, reset, dt, position xyz, rotation wxyz, sentinel xyz, target xyz,
#   Advance output, error, error integral, error derivative
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory configured with the vehicle module}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${3:-${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}}
lib=$(dirname "$(find "$build" -name 'libChrono_core.so' -print -quit)")
cat > "$out/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/core/ChBezierCurve.h"
#include "chrono/core/ChFrameMoving.h"
#include "chrono/core/ChRotation.h"
#define protected public
#include "chrono_vehicle/utils/ChSteeringController.h"
#undef protected
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/utils/ChSteeringController.cpp"
#include "chrono_synchrono/controller/driver/SynMultiPathDriver.cpp"
using namespace chrono;
using namespace chrono::synchrono;

static std::shared_ptr<ChBezierCurve> Lane(double offset) {
    std::vector<ChVector3d> points;
    for (int k = 0; k <= 12; k++)
        points.push_back(ChVector3d(-10 + 10 * k, offset + 0.8 * std::sin(0.35 * k), 0.02 * k));
    return std::make_shared<ChBezierCurve>(points, false);
}

int main() {
    std::ofstream csv("synchrono-multipath.csv");
    csv << std::setprecision(17);
    ChMultiplePathSteeringController c({Lane(0), Lane(3.5)}, 0);
    c.SetLookAheadDistance(5);
    c.SetGains(0.5, 0.05, 0.1);
    for (int i = 0; i < 64; i++) {
        const double dt = 0.05 + 0.01 * (i % 3);
        const double yaw = 0.1 * std::cos(0.3 * i);
        ChFrameMoving<> pose(ChVector3d(-5 + 1.5 * i, 0.6 * std::sin(0.2 * i) + (i >= 20 && i < 40 ? 1.2 : 0), 0.1),
                             QuatFromAngleZ(yaw) * QuatFromAngleY(0.03 * std::sin(0.5 * i)));
        if (i == 20) c.changePath(1);
        if (i == 35) c.addPath(Lane(-3.5));
        if (i == 40) c.changePath(2);
        if (i == 55) c.changePath(0);
        const bool reset = i == 0 || i == 50;
        if (reset) {
            c.m_sentinel = pose.TransformPointLocalToParent(c.m_dist * vehicle::ChWorldFrame::Forward());
            c.m_err = c.m_erri = c.m_errd = 0;
            c.OnReset(pose);
        }
        const double s = c.Advance(pose, 0.1 * i, dt);
        const auto& p = pose.GetPos();
        const auto& q = pose.GetRot();
        csv << i << ',' << (i < 20 || i >= 55 ? 0 : i < 40 ? 1 : 2) << ',' << reset << ',' << dt << ',' << p.x() << ','
            << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
            << c.m_sentinel.x() << ',' << c.m_sentinel.y() << ',' << c.m_sentinel.z() << ',' << c.m_target.x() << ','
            << c.m_target.y() << ',' << c.m_target.z() << ',' << s << ',' << c.m_err << ',' << c.m_erri << ','
            << c.m_errd << '\n';
    }
    return 0;
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE -DCH_API_COMPILE_VEHICLE -DCHRONO_DATA="\"$root/data\"" \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" reference.cpp \
        -L"$lib" -Wl,-rpath,"$lib" -lChrono_core -Wl,--unresolved-symbols=ignore-all -o reference
./reference
