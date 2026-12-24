#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-export.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# The text that ChMulticoreDataManager writes after three steps of 0.002 s of
# a ChSystemMulticoreNSC (SLIDING, APGD, 20 iterations) with two spheres on a
# fixed box, and the report of a ChTimerMulticore. ExportCurrentSystem is
# not called: it throws std::bad_alloc, since VectorType fric(n, -2)
# (ChDataManager.cpp:85) is a size of n by -2 to Eigen.
# Rows (no header): kind, then the bytes of one line of text, for kind
#   0 OutputEigenVector of R, 1 of b, 2 OutputEigenMatrix of D_T, 3 of
#   M_inv, 4 PrintMatrix of M_inv, 5 PrintReport of three timers that have
#   not run
set -euo pipefail
build=$(realpath "${1:?Chrono build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
thrust=${THRUST_INCLUDE_DIR:-$(setting THRUST_INCLUDE_DIR)}
module=${CHRONO_MULTICORE_BUILD:-$build/lib}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono/utils/ChUtilsCreators.h"
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
using namespace chrono;
static_assert(sizeof(real) == 8);

static void lines(std::ofstream& out, int kind, std::istream&& in) {
    std::string line;
    while (std::getline(in, line)) {
        out << kind;
        for (unsigned char c : line)
            out << ',' << int(c);
        out << '\n';
    }
}

template <class F>
static std::istringstream printed(F f) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    f();
    std::cout.rdbuf(old);
    return std::istringstream(text.str());
}

int main(int argc, char** argv) {
    const std::string dir = argv[2];
    std::ofstream out(argv[1]);
    ChSystemMulticoreNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::MULTICORE);
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    sys.GetSettings()->collision.collision_envelope = 0.005;
    sys.GetSettings()->solver.max_iteration_sliding = 20;
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.4f);
    for (int k = 0; k < 3; ++k) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(0.4);
        b->SetInertiaXX({0.004, 0.005, 0.006});
        b->SetFixed(k == 0);
        b->EnableCollision(true);
        if (k == 0) {
            utils::AddBoxGeometry(b.get(), mat, ChVector3d(4, 4, 0.2), ChVector3d(0, 0, -0.1));
        } else {
            b->SetPos({0.5 * k, 0.25, 0.1496});
            b->SetPosDt({0.5, -0.25 * k, 0});
            utils::AddSphereGeometry(b.get(), mat, 0.15);
        }
        sys.AddBody(b);
    }
    for (int k = 0; k < 3; ++k)
        sys.DoStepDynamics(0.002);
    auto& dm = *sys.data_manager;
    const std::string file = dir + "/text";
    dm.OutputEigenVector(dm.host_data.R, file);
    lines(out, 0, std::ifstream(file));
    dm.OutputEigenVector(dm.host_data.b, file);
    lines(out, 1, std::ifstream(file));
    dm.OutputEigenMatrix(dm.host_data.D_T, file);
    lines(out, 2, std::ifstream(file));
    dm.OutputEigenMatrix(dm.host_data.M_inv, file);
    lines(out, 3, std::ifstream(file));
    lines(out, 4, printed([&] { dm.PrintMatrix(dm.host_data.M_inv); }));
    ChTimerMulticore timers;
    for (const char* name : {"step", "advance", "collision"})
        timers.AddTimer(name);
    lines(out, 5, printed([&] { timers.PrintReport(); }));
    out.close();
    return out ? 0 : 1;
}
CPP
# A system directory such as /usr/include (distribution Thrust) must not be
# passed with -isystem: it breaks the #include_next of the C++ headers.
system=()
for dir in "$eigen" "$thrust"; do
    case "$dir" in "" | /usr/include | /usr/include/) ;; *) system+=(-isystem "$dir") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fopenmp -DEIGEN_DONT_PARALLELIZE \
    -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP \
    -I"$module/include" -I"$root/src" -I"$build" "${system[@]}" \
    "$tmp/reference.cpp" -L"$module" -L"$build/lib" -Wl,-rpath,"$module:$build/lib" \
    -lChrono_multicore -lChrono_core -o "$tmp/reference"
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-export.csv" "$tmp"
