#!/usr/bin/env bash
# Usage: bash mumps-engine.sh BUILD OUT [MUMPS_INCLUDE MUMPS_LIB [MUMPS_NAME]]
# Optional only. Requires the sequential MUMPS C API and a shared Chrono_core build.
# CasADi wheels: MUMPS_INCLUDE=$casadi/include/coin-or/mumps
# MUMPS_LIB=$casadi MUMPS_NAME=coinmumps
# cpp.csv: diagonal 0..2, INFOG(1), INFOG(28), first null pivot (zero-based,
# -1 if none), solution 0..2, residual infinity norm, normwise backward error.
# The demo's second RHS is inconsistent. Compare null diagnostics, not a solve.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
inc=${3:-${MUMPS_INCLUDE:?path to directory containing dmumps_c.h}}
lib=$(realpath "${4:-${MUMPS_LIB:?path to directory containing MUMPS shared library}}")
name=${5:-${MUMPS_NAME:-coinmumps}}
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/demo.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <algorithm>
#include "chrono_mumps/ChMumpsEngine.h"
static std::ofstream output;
void record(chrono::ChMumpsEngine& m, const chrono::ChSparseMatrix& A, const chrono::ChVectorDynamic<>& x) {
    chrono::ChVectorDynamic<> b(3);
    b << 2,1,3;
    const double residual = (b-A*x).lpNorm<Eigen::Infinity>();
    const double norm = std::max({A.coeff(0,0),A.coeff(1,1),A.coeff(2,2)});
    const double error = residual / (norm*x.lpNorm<Eigen::Infinity>() + b.lpNorm<Eigen::Infinity>());
    const auto& data = m.GetMumpsStruc();
    const int count = m.GetINFOG(28);
    std::cerr << "MUMPS " << data.version_number << " null pivots " << count << '\n';
    for (int i=0; i<3; ++i) output << A.coeff(i,i) << ',';
    output << m.GetINFOG(1) << ',' << count << ',' << (count ? data.pivnul_list[0]-1 : -1);
    for (int i=0; i<3; ++i) output << ',' << x(i);
    output << ',' << residual << ',' << error << '\n';
}
CPP
# Leave all matrix setup and solver calls in the demo unchanged.
sed -e 's/^int main() {/int main(int argc, char** argv) { output.exceptions(std::ios::failbit | std::ios::badbit); output.open(argv[1]); output << std::setprecision(17);/' \
    -e '/mumps_engine.PrintINFOG();/a\    record(mumps_engine,mat,rhs_sol);' \
    "$root/src/demos/mumps/demo_MUMPS_MumpsEngine.cpp" >> "$tmp/demo.cpp"
"${CXX:-$compiler}" -std=c++17 -DNDEBUG -O0 -g0 -DCH_API_COMPILE_MUMPS \
    -I"$root/src" -I"$build" -isystem "$eigen" -I"$inc" \
    "$tmp/demo.cpp" "$root/src/chrono_mumps/ChMumpsEngine.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -L"$lib" -Wl,-rpath,"$lib" -l"$name" -o "$tmp/demo"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "$tmp/demo" "$tmp/data.csv"
awk -F, 'NF!=11 || $4!=0 || $5!=NR-1 || $6!=(NR==1 ? -1 : 2) {exit 1} END {if(NR!=2)exit 1}' "$tmp/data.csv"
cp "$tmp/data.csv" "$out/cpp.csv"
