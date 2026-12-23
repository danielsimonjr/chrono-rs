#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-fluid-kernels.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# Every function of ChFluidKernels.h at three smoothing lengths, three
# directions and nine distances from 0.03 h to 2.5 h, the boundaries
# h and 2 h included.
# Rows (no header): h,d,xij(3), then N(d, h), cubic_spline,
# grad_cubic_spline(3), poly6, grad_poly6(3), spiky, grad_spiky(3),
# unormalized_spiky, unormalized_grad_spiky(3), viscosity(3),
# grad2_viscosity(3), kernel, grad2_poly6.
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
#include "chrono_multicore/physics/ChFluidKernels.h"
#include <fstream>
#include <iomanip>
using namespace chrono;
static_assert(sizeof(real) == 8);

static void put(std::ofstream& out, const real3& v) {
    out << ',' << v.x << ',' << v.y << ',' << v.z;
}

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    const real hs[3] = {0.05, 0.4, 1.7};
    const real3 dirs[3] = {real3(1, 0, 0), real3(0.6, -0.8, 0), real3(2.0 / 7, 3.0 / 7, 6.0 / 7)};
    const real qs[9] = {0.03, 0.25, 0.5, 0.999, 1.0, 1.4, 1.999, 2.0, 2.5};
    for (real h : hs)
        for (const real3& u : dirs)
            for (real q : qs) {
                const real d = q * h;
                const real3 x = u * d;
                out << h << ',' << d;
                put(out, x);
                out << ',' << N(d, h) << ',' << cubic_spline(d, h);
                put(out, grad_cubic_spline(x, d, h));
                out << ',' << poly6(d, h);
                put(out, grad_poly6(x, d, h));
                out << ',' << spiky(d, h);
                put(out, grad_spiky(x, d, h));
                out << ',' << unormalized_spiky(d, h);
                put(out, unormalized_grad_spiky(x, d, h));
                put(out, viscosity(x, d, h));
                put(out, grad2_viscosity(x, d, h));
                out << ',' << kernel(d, h) << ',' << grad2_poly6(d, h) << '\n';
            }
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-fluid-kernels.csv" >/dev/null
