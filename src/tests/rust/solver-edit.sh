#!/usr/bin/env bash
# Usage: bash src/tests/rust/solver-edit.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/solver-edit.XXXXXXXX")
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

void header(int i, ChSystemDescriptor& d) {
    std::cout << i << ',' << d.GetVariables().size() << ',' << d.GetConstraints().size()
              << ',' << d.CountActiveVariables() << ',' << d.CountActiveConstraints()
              << ',' << d.GetMassFactor() << ',' << d.SupportsSchurComplement();
}
int main() {
    ChSystemDescriptor d;
    std::cout << std::setprecision(17);
    header(0,d);
    std::cout << '\n';
    ChVariablesGenericDiagonalMass a(2), b(1);
    a.GetMassDiagonal() << 2., 3.;
    b.GetMassDiagonal() << 4.;
    a.State()<<1.,2.;
    b.State()<<3.;
    a.Force()<<4.,5.;
    b.Force()<<6.;
    ChConstraintTwoGeneric eq, unilateral;
    eq.SetVariables(&a,&b);
    unilateral.SetVariables(&b,&a);
    eq.Get_Cq_a() << 1.,-1.;
    eq.Get_Cq_b() << 0.5;
    unilateral.Get_Cq_a() << -1.;
    unilateral.Get_Cq_b() << -2.,1.;
    unilateral.SetMode(ChConstraint::Mode::UNILATERAL);
    d.SetMassFactor(1.25);
    d.BeginInsertion();
    d.InsertVariables(&a);
    d.InsertVariables(&b);
    d.InsertConstraint(&eq);
    d.InsertConstraint(&unilateral);
    d.EndInsertion();
    for (int i=1;i<=8;++i) {
        d.GetVariables()[1]->SetDisabled(i==2 || i==3);
        d.GetVariables()[0]->State()(1)=-i*.25;
        d.GetVariables()[1]->Force()(0)=i*.625;
        for (int j=0;j<2;j++) {
            auto r=d.GetConstraints()[j];
            r->SetDisabled((i+j)%4==0);
            r->SetRightHandSide(-2.*i+j);
            r->SetComplianceTerm((2*i+j)/32.);
            r->SetLagrangeMultiplier(i*.125+j);
        }
        auto& active=static_cast<ChConstraintTwoGeneric&>(*d.GetConstraints()[0]);
        active.Get_Cq_a()(0)=.25*i;
        d.UpdateCountsAndOffsets();
        header(i,d);
        for (auto var:d.GetVariables()) {
            auto m=static_cast<ChVariablesGenericDiagonalMass*>(var);
            std::cout << ',' << m->GetOffset() << ',' << m->IsDisabled();
            for (int j=0;j<m->State().size();++j)
                std::cout << ',' << m->State()(j) << ',' << m->Force()(j) << ',' << m->GetMassDiagonal()(j);
        }
        for (auto c:d.GetConstraints()) {
            auto r=static_cast<ChConstraintTwoGeneric*>(c);
            std::cout << ',' << r->IsDisabled() << ',' << (r->GetMode()==ChConstraint::Mode::UNILATERAL)
                      << ',' << r->GetRightHandSide() << ',' << r->GetComplianceTerm()
                      << ',' << r->GetLagrangeMultiplier();
            for (auto v : {r->Get_Cq_a(), r->Get_Cq_b()})
                for (int j=0;j<v.size();++j) std::cout << ',' << v(j);
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
