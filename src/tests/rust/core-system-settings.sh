#!/usr/bin/env bash
# bash core-system-settings.sh BUILD OUT. Settings of ChSystem that hold a value, on a ChSystemNSC. Each row: case, three
# values. Case 0 the default GetGravitationalAcceleration; case 1 the default GetNumThreadsChrono,
# GetNumThreadsCollision and GetNumThreadsEigen; cases 2 to 6 the same counts after SetNumThreads(4, 0, 0), (0, 0, 0),
# (-2, 3, 0), (3, 2, 5) and (2, -1, 7); cases 7 to 9 the gravity after SetGravityX, SetGravityY and SetGravityZ; case
# 10 GetChTime after SetChTime(2.5); cases 11 and 12 the time, the height and the vertical speed of a free 1 kg ChBody
# after one step of 0.01 s under SetGravityY from SetChTime(2.5) and SetChTime(-1.25); case 13 the length of GetName
# by default and after SetName("rig"), then 0; case 14 GetNumShafts, GetNumShaftsSleeping and GetNumShaftsFixed, case
# 15 GetNumShaftsTotal, GetNumBodiesSleeping and GetNumBodiesFixed of a system with sleeping allowed, a fixed body, a
# body put to sleep with SetSleeping(true) and a free body, and no shaft.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-system-settings.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

static void row(int id, double a, double b, double c) {
    std::cout << id << ',' << a << ',' << b << ',' << c << '\n';
}

static void vec(int id, const ChVector3d& v) {
    row(id, v.x(), v.y(), v.z());
}

static void threads(int id, ChSystem& sys) {
    row(id, sys.GetNumThreadsChrono(), sys.GetNumThreadsCollision(), sys.GetNumThreadsEigen());
}

int main() {
    std::cout << std::setprecision(17);
    {
        ChSystemNSC sys;
        vec(0, sys.GetGravitationalAcceleration());
        threads(1, sys);
        const int counts[5][3] = {{4, 0, 0}, {0, 0, 0}, {-2, 3, 0}, {3, 2, 5}, {2, -1, 7}};
        for (int k = 0; k < 5; ++k) {
            sys.SetNumThreads(counts[k][0], counts[k][1], counts[k][2]);
            threads(2 + k, sys);
        }
        sys.SetGravityX();
        vec(7, sys.GetGravitationalAcceleration());
        sys.SetGravityY();
        vec(8, sys.GetGravitationalAcceleration());
        sys.SetGravityZ();
        vec(9, sys.GetGravitationalAcceleration());
        sys.SetChTime(2.5);
        row(10, sys.GetChTime(), 0, 0);
    }
    int id = 11;
    for (double start : {2.5, -1.25}) {
        ChSystemNSC sys;
        sys.SetGravityY();
        auto body = chrono_types::make_shared<ChBody>();
        sys.AddBody(body);
        sys.SetChTime(start);
        sys.DoStepDynamics(0.01);
        row(id++, sys.GetChTime(), body->GetPos().y(), body->GetPosDt().y());
    }
    ChSystemNSC sys;
    const double before = static_cast<double>(sys.GetName().size());
    sys.SetName("rig");
    row(13, before, static_cast<double>(sys.GetName().size()), 0);
    sys.SetSleepingAllowed(true);
    auto fixed = chrono_types::make_shared<ChBody>();
    fixed->SetFixed(true);
    sys.AddBody(fixed);
    auto asleep = chrono_types::make_shared<ChBody>();
    sys.AddBody(asleep);
    sys.AddBody(chrono_types::make_shared<ChBody>());
    asleep->SetSleeping(true);
    sys.Setup();
    row(14, sys.GetNumShafts(), sys.GetNumShaftsSleeping(), sys.GetNumShaftsFixed());
    row(15, sys.GetNumShaftsTotal(), sys.GetNumBodiesSleeping(), sys.GetNumBodiesFixed());
    return 0;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-system-settings.csv"
