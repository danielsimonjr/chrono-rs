#!/usr/bin/env bash
# Usage: bash src/tests/rust/solver-descriptor.sh BUILD OUT [WASM]
# Also create dump.csv with byte-for-byte text output for each system.
# Row prefix: id, active dofs, active constraints, mass factor, assembly
# scale, KRM present, supports Schur, and 3 block offsets. Then vectors
# and sparse entries (nnz, row, col, value, ...) in the order below.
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
#include <fstream>
#include "chrono/serialization/ChArchiveJSON.h"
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

void emit(ChSparseMatrix& m) {
    m.makeCompressed();
    std::cout << ',' << m.nonZeros();
    for (int i=0; i<m.outerSize(); ++i)
        for (ChSparseMatrix::InnerIterator it(m,i);it;++it)
            std::cout << ',' << it.row() << ',' << it.col() << ',' << it.value();
}

void block(ChKRMBlock& k, int seed) {
    auto& m=k.GetMatrix();
    for (int r=0; r<m.rows(); ++r)
        for (int c=0; c<m.cols(); ++c)
            m(r,c) = ((7*r + 3*c + seed)%9 - 4)/16. + (r==c ? 1.25 : 0.);
}

void write_files(ChSystemDescriptor& d,int id) {
    auto path=std::string(std::getenv("DUMP_DIR"));
    for (int base : {0,1}) {
        auto prefix=std::to_string(id)+"_"+std::to_string(base);
        d.WriteMatrixBlocks(path,prefix,base!=0);
        d.WriteMatrix(path,prefix,base!=0);
        d.WriteMatrixSpmv(path,prefix+"_spmv",base!=0);
    }
    const auto file=path+"/descriptor.json";
    {
        std::ofstream output(file);
        ChArchiveOutJSON writer(output);
        writer << CHNVP(d,"descriptor");
    }
    std::ifstream input(file);
    ChArchiveInJSON reader(input);
    reader >> CHNVP(d,"descriptor");
}

void run(int id, double factor, double scale) {
    ChVariablesGeneric a(2);
    ChVariablesGenericDiagonalMass b(1), c(2);
    a.GetMass() << 2,-.5,-.5,3;
    b.GetMassDiagonal() << 4;
    c.GetMassDiagonal() << 5,7;
    a.State() << .25,.5; b.State() << .75; c.State() << 1.,1.25;
    a.Force() << 3,2; b.Force() << 1; c.Force() << 0,-1;
    b.SetOffset(77); c.SetOffset(99);
    b.SetDisabled(id==2 || id==4);
    c.SetDisabled(id==3);
    ChKRMBlock first(&c,&a), second;
    second.SetVariables({&b,&a,&c});
    block(first,1); block(second,5);
    if (id==4) {
        first.SetNoKRComponents();
        second.SetNoKRComponents();
    }
    ChKRMBlock copy;
    copy=second;
    second.GetMatrix().setZero();
    if (copy.GetNumVariables()!=3 || copy.GetVariable(1)!=&a)
        throw std::runtime_error("bad block assignment");
    ChConstraintTwoGeneric p(&a,&c), q(&c,&b), r(&b,&a);
    p.Get_Cq_a() << 1,-2; p.Get_Cq_b() << 0,.75;
    q.Get_Cq_a() << .5,1; q.Get_Cq_b() << -1;
    r.Get_Cq_a() << .75; r.Get_Cq_b() << -1,0;
    p.SetRightHandSide(.25); q.SetRightHandSide(-.5); r.SetRightHandSide(1.);
    p.SetLagrangeMultiplier(.5); q.SetLagrangeMultiplier(-.25); r.SetLagrangeMultiplier(.125);
    p.SetComplianceTerm(.125); q.SetComplianceTerm(.0625);
    q.SetMode(ChConstraint::Mode::UNILATERAL);
    r.SetDisabled(id==3 || id==4);
    ChSystemDescriptor d;
    d.BeginInsertion();
    d.InsertVariables(&a); d.InsertVariables(&b); d.InsertVariables(&c);
    if (id) {
        d.InsertKRMBlock(&first);
        d.InsertKRMBlock(&copy);
    }
    if (id!=5) {
        d.InsertConstraint(&p); d.InsertConstraint(&q); d.InsertConstraint(&r);
    }
    d.EndInsertion();
    d.SetMassFactor(factor);
    int n=d.CountActiveVariables(), k=d.CountActiveConstraints();
    write_files(d,id);
    std::cout << id << ',' << n << ',' << k << ',' << d.GetMassFactor() << ',' << scale
              << ',' << d.HasKRMBlocks() << ',' << d.SupportsSchurComplement()
              << ',' << a.GetOffset() << ',' << b.GetOffset() << ',' << c.GetOffset();
    ChVectorDynamic<> y, x(n+k);
    for (int i=0; i<n+k; ++i) x(i) = .5*i-1.;
    d.FromVariablesToVector(y); emit(y);
    d.BuildFbVector(y); emit(y);
    d.BuildBiVector(y); emit(y);
    d.FromConstraintsToVector(y); emit(y);
    d.FromUnknownsToVector(y); emit(y);
    d.BuildDiagonalVector(y); emit(y);
    d.BuildDiagonalVectorUpper(y); emit(y);
    d.BuildDiagonalVectorLower(y); emit(y);
    d.SystemProduct(y,x); emit(y);
    d.SystemProductUpper(y,x.head(n),x.tail(k),true); emit(y);
    d.SystemProductLower(y,x.head(n),x.tail(k),true); emit(y);
    ChSparseMatrix z;
    d.BuildSystemMatrix(&z,&y,scale);
    emit(y); emit(z);
    ChSparseMatrix sub(n+k+2,n+k+3);
    sub.SetElement(1,2,9);
    d.PasteMassKRMMatrixInto(sub,1,2,scale);
    d.PasteConstraintsJacobianMatrixInto(sub,n+1,2,true);
    d.PasteConstraintsJacobianMatrixTransposedInto(sub,1,n+2,true);
    d.PasteComplianceMatrixInto(sub,n+1,n+2,scale,true);
    emit(sub);
    if (id) {
        std::cout << ',' << copy.HasKRComponents();
        y=ChVectorDynamic<>::Constant(n,1.);
        copy.AddMatrixTimesVectorInto(y,x.head(n)); emit(y);
        copy.DiagonalAdd(y); emit(y);
        ChSparseMatrix target(n+2,n+3);
        target.SetElement(0,0,10.);
        target.SetElement(1,2,-5.);
        copy.PasteMatrixInto(target,1,2,scale,id%2!=0);
        emit(target);
    }
    d.FromConstraintsToVector(y);
    d.ConstraintsProject(y); emit(y);
    y=x; d.UnknownsProject(y); emit(y);
    d.FromVectorToUnknowns(x,scale);
    d.FromVariablesToVector(y); emit(y);
    d.FromConstraintsToVector(y); emit(y);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    run(0,1.,1.); run(1,2.,.5); run(2,1.25,-2.);
    run(3,-1.,4.); run(4,0.,1.); run(5,1.,1.);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
DUMP_DIR="$tmp" "$tmp/check" > "$out/cpp.csv"
python3 - "$tmp" > "$out/dump.csv" <<'PYDUMP'
from pathlib import Path
import sys
directory=Path(sys.argv[1])
for system in range(6):
    for base in [0,1]:
        for i,name in enumerate(["H","Cq","E","f","b","Z","rhs","spmv_Z","spmv_rhs"]):
            data=(directory/f"{system}_{base}_{name}.dat").read_bytes().replace(b"\r\n",b"\n")
            print(system,base,i,*data,sep=",")
print(0,0,9,*(directory/"descriptor.json").read_bytes().replace(b"\r\n",b"\n"),sep=",")
PYDUMP
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/solver_descriptor.mjs" "$3" "$out/cpp.csv" "$out/dump.csv"
fi
