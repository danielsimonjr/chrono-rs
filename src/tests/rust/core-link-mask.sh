#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-link-mask.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv, one row per step of a fixed ChLinkMask sequence:
# step, value returned by the step (count or IsEqual, else -1), number of
# rows, active, unilateral active and bilateral active rows, then per row
# valid, disabled, redundant, broken, active, mode (0 FREE, 1 LOCK,
# 2 UNILATERAL, 3 FRICTION) and cfm_i, then the row index of each
# GetActiveConstraint(k) for k = 0 .. rows, -1 for none.
# Steps (m is a ChLinkMaskLF, c a ChLinkMask):
#  0 new LF mask              1 SetLockMask(1,1,1,0,1,1,0)
#  2 SetValid(true) on all    3 Z UNILATERAL, E0 FRICTION, E2 cfm 1e-6
#  4 SetAllDisabled(true)     5 SetAllDisabled(true) again
#  6 SetAllDisabled(false), SetAllBroken(true)
#  7 SetAllBroken(false), Y SetRedundant(true), X SetActive(false)
#  8 c = m, then each row of c takes the active flag of m (the ChConstraint
#    copy constructor leaves it indeterminate); IsEqual(c, m)
#  9 c row 1 SetBroken(true); IsEqual(c, m)
# 10 c row 1 SetBroken(false), row 2 cfm 2e-6; IsEqual(c, m)
# 11 m.SetNumConstraints(7)  12 m.SetNumConstraints(3)
# 13 m.AddConstraint(new row with SetValid(true), UNILATERAL)
# 14 c = ChLinkMask(2), then SetValid(true) on row 0
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-link-mask.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>

#include "chrono/physics/ChLinkMask.h"

using namespace chrono;
using Mode = ChConstraint::Mode;

void emit(int step, double value, ChLinkMask& m) {
    unsigned int n = m.GetNumConstraints();
    std::cout << step << ',' << value << ',' << n << ',' << m.GetNumConstraintsActive() << ','
              << m.GetNumConstraintsUnilateralActive() << ',' << m.GetNumConstraintsBilateralActive();
    for (unsigned int i = 0; i < n; ++i) {
        auto& c = m.GetConstraint(i);
        std::cout << ',' << c.IsValid() << ',' << c.IsDisabled() << ',' << c.IsRedundant() << ',' << c.IsBroken()
                  << ',' << c.IsActive() << ',' << static_cast<int>(c.GetMode()) << ',' << c.GetComplianceTerm();
    }
    for (unsigned int k = 0; k <= n; ++k) {
        auto* a = m.GetActiveConstraint(k);
        int index = -1;
        for (unsigned int i = 0; i < n; ++i)
            if (a == &m.GetConstraint(i))
                index = i;
        std::cout << ',' << index;
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    ChLinkMaskLF m;
    emit(0, -1, m);
    m.SetLockMask(true, true, true, false, true, true, false);
    emit(1, -1, m);
    for (unsigned int i = 0; i < 7; ++i)
        m.GetConstraint(i).SetValid(true);
    emit(2, -1, m);
    m.Constr_Z().SetMode(Mode::UNILATERAL);
    m.Constr_E0().SetMode(Mode::FRICTION);
    m.Constr_E2().SetComplianceTerm(1e-6);
    emit(3, -1, m);
    emit(4, m.SetAllDisabled(true), m);
    emit(5, m.SetAllDisabled(true), m);
    m.SetAllDisabled(false);
    emit(6, m.SetAllBroken(true), m);
    m.SetAllBroken(false);
    m.Constr_Y().SetRedundant(true);
    m.Constr_X().SetActive(false);
    emit(7, -1, m);
    ChLinkMask c;
    c = m;
    for (unsigned int i = 0; i < c.GetNumConstraints(); ++i)
        c.GetConstraint(i).SetActive(m.GetConstraint(i).IsActive());
    emit(8, c.IsEqual(m), c);
    c.GetConstraint(1).SetBroken(true);
    emit(9, c.IsEqual(m), c);
    c.GetConstraint(1).SetBroken(false);
    c.GetConstraint(2).SetComplianceTerm(2e-6);
    emit(10, c.IsEqual(m), c);
    m.SetNumConstraints(7);
    emit(11, -1, m);
    m.SetNumConstraints(3);
    emit(12, -1, m);
    auto* extra = new ChConstraintTwoBodies;
    extra->SetValid(true);
    extra->SetMode(Mode::UNILATERAL);
    m.AddConstraint(extra);
    emit(13, -1, m);
    ChLinkMask d(2);
    d.GetConstraint(0).SetValid(true);
    emit(14, -1, d);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
