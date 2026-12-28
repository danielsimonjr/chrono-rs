#!/usr/bin/env bash
# Usage: bash src/tests/rust/solver-schur.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/solver-descriptor.XXXXXXXX")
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

void run(int id, double factor) {
    ChVariablesGeneric a(2);
    ChVariablesGenericDiagonalMass b(1);
    a.GetMass() << 2,-.5,-.5,3;
    a.GetInvMass() << 12./23,2./23,2./23,8./23;
    b.GetMassDiagonal() << 4;
    a.State() << .25,.5; b.State() << -.5;
    a.Force() << 3,2; b.Force() << 1;
    b.SetDisabled(id==1 || id==4);
    ChConstraintTwoGeneric p(&a,&b), q(&a,&b), r(&b,&a);
    p.Get_Cq_a() << 1,-2; p.Get_Cq_b() << .75;
    q.Get_Cq_a() << .5,1; q.Get_Cq_b() << -1;
    r.Get_Cq_a() << .75; r.Get_Cq_b() << -1,0;
    p.SetRightHandSide(.25); q.SetRightHandSide(-.5); r.SetRightHandSide(1.);
    p.SetLagrangeMultiplier(.5); q.SetLagrangeMultiplier(-.25); r.SetLagrangeMultiplier(.125);
    p.SetComplianceTerm(.125); q.SetComplianceTerm(.0625);
    q.SetMode(ChConstraint::Mode::UNILATERAL);
    r.SetDisabled(id==1 || id==4);
    ChKRMBlock extra(&a,&b);
    extra.SetNoKRComponents();
    extra.GetMatrix().setIdentity();
    ChSystemDescriptor d;
    d.BeginInsertion();
    d.InsertVariables(&a);
    d.InsertVariables(&b);
    if (id==3 || id==4) d.InsertKRMBlock(&extra);
    if (id!=2 && id!=5) {
        // Move disabled rows ahead of the active rows to distinguish packed and insertion offsets.
        if (!r.IsActive()) d.InsertConstraint(&r);
        d.InsertConstraint(&p);
        d.InsertConstraint(&q);
        if (r.IsActive()) d.InsertConstraint(&r);
    }
    d.EndInsertion();
    d.SetMassFactor(factor);
    int n = d.CountActiveVariables(), k = d.CountActiveConstraints();
    std::cout << id << ',' << n << ',' << k << ',' << d.SupportsSchurComplement();
    if (id>=3) {
        // The caller supplies the full inverse for active DOFs only.
        ChMatrixDynamic<> inverse(n,n);
        for (int i=0;i<n;++i)
            for (int j=0;j<n;++j)
                inverse(i,j)=i==j ? .5/(1+i) : .0625;
        d.SetMassInverse(inverse);
    }
    std::cout << ',' << d.HasMassInverse() << ',' << d.SupportsSchurComplement();
    d.SchurComplementUpdateConstraints(false);
    auto diagnostics = [&] {
        double v,f;
        d.ComputeFeasibilityViolation(v,f);
        std::cout << ',' << v << ',' << f;
    };
    diagnostics();
    ChVectorDynamic<> rhs(k), mif(n), state(n), x(k), result(k), idiag(k);
    for (int i=0;i<k;++i) x(i)=.75*i-1;
    d.SchurComplementRHS(rhs,&mif);
    emit(rhs); emit(mif);
    d.SchurComplementProduct(result,x,&idiag);
    emit(result); emit(idiag);
    auto snapshot = [&] { d.FromVariablesToVector(state); emit(state); };
    snapshot();
    d.SchurComplementIncrementVariables(&mif); snapshot();
    d.SchurComplementIncrementVariables(x); snapshot();
    d.SchurComplementIncrementVariables(); snapshot();
    diagnostics();
    std::cout << '\n';
}

int main(int argc, char**) {
    std::cout << std::setprecision(17);
    if (argc == 1) {
        for (int id = 0; id < 6; ++id) run(id, 1.);
    } else {
        for (double factor : {1.25, 0.5}) {
            for (int id = 0; id < 6; ++id) {
                std::cout << factor << ',';
                run(id, factor);
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
"$tmp/check" scaled > "$out/solver-schur-mass.csv"
