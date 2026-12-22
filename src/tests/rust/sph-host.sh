# Shared by the SPH reference generators sph-kernels.sh, sph-crm.sh and sph-boundary.sh (source it).
# The generators compile the REAL upstream code of src/chrono_fsi/sph/physics on the host with the 64-bit Real:
# SphGeneral.cuh and SphMarkerType.cuh are included unchanged, and kernels of the .cu files (which include thrust)
# are cut out with sed and compiled unchanged. The only addition is the stub ChFsiConfigSPH.h, which selects the
# 64-bit Real. Each __global__ kernel runs once per marker with blockIdx set by a loop.
#   sph_host_init "$@"    sets build, out, root, compiler, tmp, sph and writes the stub header
#   sph_host_prologue     prints the C++ includes that every generator needs
#   sph_host_epilogue     prints the C++ helpers: Real check, csv output, row(), Lcg
#   sph_host_run NAME.csv compiles "$tmp/host.cpp" and writes the CSV into the output folder
sph_host_init() {
    build=$(realpath "${1:?Chrono_core build directory}")
    mkdir -p "${2:?output directory}"
    out=$(realpath "$2")
    setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
    root=$(setting CMAKE_HOME_DIRECTORY)
    compiler=$(setting CMAKE_CXX_COMPILER)
    tmp=$(mktemp -d)
    trap 'rm -rf "$tmp"' EXIT
    mkdir -p "$tmp/shim/chrono_fsi/sph"
    cat > "$tmp/shim/chrono_fsi/sph/ChFsiConfigSPH.h" <<'H'
#pragma once
#include "chrono/ChConfig.h"
#define CHRONO_SPH_USE_DOUBLE
H
    sph="$root/src/chrono_fsi/sph/physics"
}

sph_host_prologue() {
    cat <<'CPP'
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <vector>
#include "chrono/utils/ChConstants.h"
// The device code calls abs() and isfinite() on a Real. CUDA provides the floating overloads. On the host the global
// abs() would bind to int abs(int) and cut the whole q < 1 gradient of the quadratic and cubic kernels to zero.
using std::abs;
using std::isfinite;
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/physics/SphMarkerType.cuh"
struct Dim3 { unsigned x = 0, y = 0, z = 0; };
static Dim3 blockIdx, blockDim, threadIdx;
CPP
}

sph_host_epilogue() {
    cat <<'CPP'
using namespace chrono::fsi::sph;
static_assert(sizeof(Real) == 8, "the reference needs the 64-bit Real");
static std::ofstream csv;
static void row(int tag, std::initializer_list<double> v) {
    csv << tag;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
struct Lcg {
    unsigned long long s;
    explicit Lcg(unsigned long long seed) : s(seed) {}
    double next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return double(s >> 11) / 9007199254740992.0; }
    double in(double a, double b) { return a + (b - a) * next(); }
};
CPP
}

sph_host_run() {
    "${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$tmp/shim" -I"$root/src" -I"$build" "$tmp/host.cpp" -o "$tmp/host"
    "$tmp/host" "$out/$1" > /dev/null
}
