#!/usr/bin/env bash
# Usage: bash src/tests/rust/solver-insertion.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/solver-insertion.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChVariablesGenericDiagonalMass.h"
#include "chrono/solver/ChConstraintTwoGeneric.h"
#include "chrono/solver/ChSystemDescriptor.h"
using namespace chrono;

void emit(ChVectorConstRef v) {
    for (int i=0; i<v.size(); ++i) std::cout << ',' << v(i);
}

int main() {
    std::cout << std::setprecision(17);
    ChVariablesGenericDiagonalMass a(2), b(1);
    a.GetMassDiagonal() << 2, 3;
    b.GetMassDiagonal() << 4;
    ChKRMBlock block(&a, &b);
    block.GetMatrix().setIdentity();
    ChSystemDescriptor d;
    d.SetMassFactor(1.25);
    for (int i = 0; i < 6; ++i) {
        // Reinsert in alternating order, including fixed variables and an inactive tail.
        b.SetDisabled(i == 2 || i == 3);
        d.BeginInsertion();
        d.InsertVariables(i % 2 ? &b : &a);
        d.InsertVariables(i % 2 ? &a : &b);
        if (i == 0) d.InsertKRMBlock(&block);
        ChConstraintTwoGeneric rows[9];
        for (int j = 0; j < 9; ++j) {
            auto& r = rows[j];
            r.SetVariables(&a, &b);
            r.Get_Cq_a() << 1 + .25 * j, 1 - .5 * j;
            r.Get_Cq_b() << -.5 - j;
            r.SetComplianceTerm(j * .03125);
            if ((j >= 1 && j <= 3) || (j >= 5 && j <= 7))
                r.SetMode(ChConstraint::Mode::FRICTION);
            if (j == 4) r.SetMode(ChConstraint::Mode::UNILATERAL);
            r.SetDisabled(j == 8 && i % 2);
            d.InsertConstraint(&r);
        }
        d.EndInsertion();
        int n = d.CountActiveVariables(), k = d.CountActiveConstraints();
        std::cout << i << ',' << n << ',' << k << ',' << a.GetOffset() << ',' << b.GetOffset()
                  << ',' << d.GetMassFactor() << ',' << d.SupportsSchurComplement();
        ChVectorDynamic<> diagonal;
        d.BuildDiagonalVector(diagonal);
        emit(diagonal);
        if (d.SupportsSchurComplement()) {
            ChVectorDynamic<> x(k), product(k), inverse(k);
            for (int j = 0; j < k; ++j) x(j) = .5 * j - 2;
            for (bool average : {false, true, false}) {
                d.SchurComplementUpdateConstraints(average);
                d.SchurComplementProduct(product, x, &inverse);
                emit(product);
                emit(inverse);
            }
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
