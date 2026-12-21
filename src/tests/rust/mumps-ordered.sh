#!/usr/bin/env bash
# Usage: bash mumps-ordered.sh BUILD OUT MUMPS_INCLUDE MUMPS_LIB [MUMPS_NAME]
# Optional C++ comparison with sequential MUMPS. For CasADi wheels, use
# "$casadi/include/coin-or/mumps" "$casadi" coinmumps as the final arguments.
# One row per SOLVE job: symmetry (0 general, 2 symmetric indefinite),
# factor index, transpose, n, nnz, nrhs, INFOG(7), negative count (-1 general),
# determinant, requested and actual symbolic positions by original variable
# (n each, zero-based), nnz (row,col,value) entries, then nrhs blocks
# (rhs[n], x[n], residual infinity norm, normwise backward error).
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
cat > "$tmp/ordered.cpp" <<'CPP'
#include "chrono_mumps/ChMumpsEngine.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace chrono;

void require(bool ok) {
    if (!ok) throw std::runtime_error("Unexpected MUMPS analysis or solve");
}

void run(std::ofstream& out, ChMumpsEngine::mumps_SYM mode) {
    constexpr int n = 6;
    MUMPS_INT order[n] = {4, 2, 6, 1, 3, 5};
    ChSparseMatrix a(n,n);
    double dense[n][n]{};
    std::array<double,3*n> values{};
    ChMumpsEngine m;
    auto& data = m.GetMumpsStruc();
    const bool symmetric = mode == m.SYMMETRIC_GENERAL;
    if (symmetric) {
        // ChMumpsEngine constructs with INIT in general mode. MUMPS reads
        // SYM at initialization, so reinitialize for lower triangular input.
        require(m.MumpsCall(m.END) == 0);
        m.SetMatrixSymmetry(mode);
        require(m.MumpsCall(m.INIT) == 0);
    }
    std::cerr << "MUMPS " << data.version_number << " symmetry " << mode << '\n';
    m.SetNumThreads(1);
    m.SetICNTL(2,0); m.SetICNTL(3,0); m.SetICNTL(4,1);
    m.SetICNTL(6,0); m.SetICNTL(8,0); m.SetICNTL(10,0);
    m.SetICNTL(7,1); m.SetICNTL(28,1);
    m.SetICNTL(33,1); // determinant
    data.perm_in = order;
    for (int revision=0; revision<2; ++revision) {
        a.setZero();
        auto add = [&](int i, int j, double v) {
            v *= 1. + revision * ((i+3*j)%5-2) / 16.;
            a.coeffRef(i,j) = dense[i][j] = v;
            if (symmetric) dense[j][i] = v;
        };
        add(1,0,2); add(1,1,-1); add(2,2,3); add(3,1,1); add(3,3,-2);
        add(4,3,1); add(4,4,2); add(5,2,2); add(5,0,1); add(5,3,-1);
        if (!symmetric) {
            add(0,1,1); add(0,2,-1); add(1,2,1); add(1,5,-1);
            add(2,5,2); add(3,5,1); add(5,5,4);
        }
        a.makeCompressed();
        m.SetMatrix(a);
        if (!revision) require(m.MumpsCall(m.ANALYZE) == 0);
        require(m.GetINFOG(7)==1 && data.sym_perm);
        require(m.MumpsCall(m.FACTORIZE) == 0);
        const double det = std::ldexp(m.GetRINFOG(12),m.GetINFOG(34));
        const int negative = symmetric ? m.GetINFOG(12) : -1;
        require(std::isfinite(det) && det!=0 && (!symmetric || negative==3));
        for (int transpose=0; transpose<2; ++transpose) {
            const int count = transpose ? 2 : 3;
            const std::array<double,3*n> rhs = transpose
                ? std::array<double,3*n>{3,1,0,-4,0,2, -1,2,1,0,0,3}
                : std::array<double,3*n>{1,2,3,4,5,6, 1,0,-1,2,3,1, 1.5,-2,0,1.25,3.5,0};
            values = rhs;
            data.nrhs = count;
            data.lrhs = n;
            m.SetRhsVector(values.data());
            m.SetICNTL(9,1-transpose);
            require(m.MumpsCall(m.SOLVE) == 0);
            out << mode << ',' << revision << ',' << transpose << ',' << n
                << ',' << data.nz << ',' << count << ',' << m.GetINFOG(7)
                << ',' << negative << ',' << det;
            for (int i : order) out << ',' << i-1;
            for (int i=0; i<n; ++i) out << ',' << data.sym_perm[i]-1;
            for (int k=0; k<data.nz; ++k)
                out << ',' << data.irn[k]-1 << ',' << data.jcn[k]-1 << ',' << data.a[k];
            for (int h=0; h<count; ++h) {
                auto b = rhs.data()+h*n;
                auto x = values.data()+h*n;
                double residual=0, bn=0, xn=0, norm=0;
                for (int i=0; i<n; ++i) {
                    double product=0, sum=0;
                    for (int j=0; j<n; ++j) {
                        double v = transpose ? dense[j][i] : dense[i][j];
                        product += v*x[j];
                        sum += std::abs(v);
                    }
                    require(std::isfinite(product));
                    norm = std::max(norm,sum);
                    bn = std::max(bn,std::abs(b[i]));
                    xn = std::max(xn,std::abs(x[i]));
                    residual = std::max(residual,std::abs(b[i]-product));
                }
                require(residual < 1e-11);
                for (int i=0; i<n; ++i) out << ',' << b[i];
                for (int i=0; i<n; ++i) out << ',' << x[i];
                out << ',' << residual << ',' << residual/(norm*xn+bn);
            }
            out << '\n';
        }
    }
}

int main(int, char** argv) {
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(argv[1]);
    out << std::setprecision(17);
    run(out, ChMumpsEngine::UNSYMMETRIC);
    run(out, ChMumpsEngine::SYMMETRIC_GENERAL);
}
CPP
export LD_LIBRARY_PATH="$lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
"${CXX:-$compiler}" -std=c++17 -DNDEBUG -O0 -g0 -DCH_API_COMPILE_MUMPS \
    -I"$root/src" -I"$build" -isystem "$eigen" -I"$inc" \
    "$tmp/ordered.cpp" "$root/src/chrono_mumps/ChMumpsEngine.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -L"$lib" -Wl,-rpath,"$lib" -l"$name" -o "$tmp/ordered"
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "$tmp/ordered" "$tmp/data.csv"
cp "$tmp/data.csv" "$out/cpp.csv"
