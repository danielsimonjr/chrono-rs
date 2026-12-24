#!/usr/bin/env bash
# Usage: bash src/tests/rust/multicore-constraint-utils.sh BUILD OUT
# C++ only. Requires a double precision Chrono::Multicore build with Thrust.
# An additional local build of the module may be specified with
# CHRONO_MULTICORE_BUILD (containing include/ and libChrono_multicore.so).
#
# The templates of ChConstraintUtils.h on a 12 x 18 row-major sparse matrix
# and Compute_Jacobian_Rolling.
# Rows (no header):
#   0,op,row,col,a(3),b(3), then every stored entry (row, column, value)
#     after the call, for op 0 AppendRow6 (init a.x), 1 AppendRow3 (init
#     a.x), 2 SetRow6, 3 SetRow3, 4 AppendRow6Weak (init a.x), 5
#     AppendRow3Weak (init a.x), 6 SetRow3Weak, 7 SetCol3, 8 SetCol6
#   1,quaternion wxyz, U(3), V(3), W(3), T1(3), T2(3), T3(3)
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
#include "chrono_multicore/constraints/ChConstraintUtils.h"
#include <fstream>
#include <iomanip>
using namespace chrono;
static_assert(sizeof(real) == 8);

int main(int argc, char** argv) {
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    SparseMatrixType D(12, 18);
    auto call = [&](int op, int row, int col, real3 a, real3 b = real3(0)) {
        switch (op) {
            case 0: AppendRow6(D, row, col, a.x); break;
            case 1: AppendRow3(D, row, col, a.x); break;
            case 2: SetRow6(D, row, col, a, b); break;
            case 3: SetRow3(D, row, col, a); break;
            case 4: AppendRow6Weak(D, row, col, a.x); break;
            case 5: AppendRow3Weak(D, row, col, a.x); break;
            case 6: SetRow3Weak(D, row, col, a); break;
            case 7: SetCol3(D, row, col, a); break;
            case 8: SetCol6(D, row, col, a, b); break;
        }
        out << "0," << op << ',' << row << ',' << col << ',' << a.x << ',' << a.y << ',' << a.z << ',' << b.x << ',' << b.y << ',' << b.z;
        for (int r = 0; r < D.outerSize(); ++r)
            for (SparseMatrixType::InnerIterator it(D, r); it; ++it)
                out << ',' << it.row() << ',' << it.col() << ',' << it.value();
        out << '\n';
    };
    call(0, 0, 6, real3(0));
    call(1, 0, 0, real3(0.5, 0, 0));
    call(2, 0, 6, real3(1, -2, 3), real3(-4, 5, -6));
    call(3, 1, 3, real3(0.1, 0.2, 0.3));
    call(4, 1, 1, real3(7, 0, 0));
    call(5, 1, 2, real3(-8, 0, 0));
    call(6, 0, 7, real3(0, 9, 0));
    call(6, 2, 15, real3(1.5, 0, 2.5));
    call(7, 2, 0, real3(11, 0, 13));
    call(8, 6, 17, real3(1, 2, 3), real3(4, 0, 6));
    const real4 q[3] = {real4(1, 0, 0, 0), real4(0.5, -0.5, 0.5, 0.5), real4(0.2, 0.4, -0.4, 0.8)};
    for (int k = 0; k < 3; ++k) {
        const quaternion rot = Normalize(quaternion(q[k].x, q[k].y, q[k].z, q[k].w));
        const real3 U = Normalize(real3(1 + k, -2, 0.5 * k));
        real3 V, W, T1, T2, T3;
        Orthogonalize(U, V, W);
        Compute_Jacobian_Rolling(rot, U, V, W, T1, T2, T3);
        out << "1," << rot.w << ',' << rot.x << ',' << rot.y << ',' << rot.z;
        for (const real3& v : {U, V, W, T1, T2, T3})
            out << ',' << v.x << ',' << v.y << ',' << v.z;
        out << '\n';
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
OMP_DYNAMIC=FALSE OMP_NUM_THREADS=1 "$tmp/reference" "$out/multicore-constraint-utils.csv" >/dev/null
