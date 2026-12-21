#!/usr/bin/env bash
# Usage: bash src/tests/rust/solver-variables.sh BUILD OUT [WASM | JSON_DIRECTORY]
# Each row: case, diagonal, dof, disabled, active, offset, scale, state, force,
# inverse*force, force+mass*state, two system vectors, nnz, [row,col,value]...
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
if [[ -n ${3:-} && "$3" -ef "$out" ]]; then
    echo "Use a separate JSON directory" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/solver-variables.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include "chrono/solver/ChVariablesGeneric.h"
#include "chrono/solver/ChVariablesGenericDiagonalMass.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;

void require(bool ok) {
    if (!ok) throw std::runtime_error("variables mismatch");
}

void emit(ChVectorConstRef v) {
    for (int i=0; i<v.size(); ++i) std::cout << ',' << v(i);
}

template<class T>
void run(int id, T source, int offset, bool disabled, double scale, const std::string& input) {
    const int n = source.GetDOF(), size = n + offset + 2;
    require(source.IsActive() && !source.IsDisabled() && source.GetOffset() == 0);
    require(source.State().isZero() && source.Force().isZero());
    source.SetOffset(offset);
    source.SetDisabled(disabled);
    for (int i=0; i<n; ++i) {
        source.State()(i) = 0.25 * (1+i);
        source.Force()(i) = 1.5 - i;
    }
    T variables;
    variables = source;
    source.State().setZero();
    source.Force().setZero();
    source.SetOffset(10);
    source.SetDisabled(!disabled);
    require(variables.GetOffset() == offset && variables.IsDisabled() == disabled);
    const std::string file = "solver-variables-" + std::to_string(id) + ".json";
    if (input.empty()) {
        std::ofstream stream(file);
        require(stream.good());
        ChArchiveOutJSON archive(stream);
        archive << CHNVP(variables);
    }
    // Base ChVariables archives contain the metadata only. Keep the actual
    // mass, state and force on a block initialized with the matching size.
    variables.SetOffset(10);
    variables.SetDisabled(!disabled);
    std::ifstream stream(input.empty() ? file : input + "/" + file);
    require(stream.good());
    ChArchiveInJSON archive(stream);
    archive >> CHNVP(variables);
    require(variables.GetOffset() == offset && variables.IsDisabled() == disabled && variables.GetDOF() == n);
    std::cout << id << ',' << (id % 2) << ',' << variables.GetDOF() << ',' << variables.IsDisabled()
              << ',' << variables.IsActive() << ',' << variables.GetOffset() << ',' << scale;
    emit(variables.State());
    emit(variables.Force());
    ChVectorDynamic<> result(n);
    variables.ComputeMassInverseTimesVector(result, variables.Force());
    emit(result);
    result = variables.Force();
    variables.AddMassTimesVector(result, variables.State());
    emit(result);
    ChVectorDynamic<> x(size), y(size);
    for (int i=0; i<size; ++i) {
        x(i) = i-1.25;
        y(i) = 2.5-2*i;
    }
    result = y;
    variables.AddMassTimesVectorInto(result, x, scale);
    emit(result);
    variables.AddMassDiagonalInto(y, scale);
    emit(y);
    ChSparseMatrix mat(size+1,size+3);
    mat.SetElement(0,1,8.);
    mat.SetElement(offset+1,offset+3,99.);
    mat.SetElement(offset+1,offset+4,-8.);
    variables.PasteMassInto(mat,1,3,scale);
    mat.makeCompressed();
    std::cout << ',' << mat.nonZeros();
    for (int i=0; i<mat.outerSize(); ++i)
        for (ChSparseMatrix::InnerIterator it(mat,i);it;++it)
            std::cout << ',' << it.row() << ',' << it.col() << ',' << it.value();
    std::cout << '\n';
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const std::string input = argc == 2 ? argv[1] : "";
    run(0,ChVariablesGeneric(),0,false,1,input);
    run(1,ChVariablesGenericDiagonalMass(),0,false,1,input);
    ChVariablesGeneric a(3);
    a.GetMass() << 4,1,0, 1,3,-1, 0,-1,2;
    a.GetInvMass() = a.GetMass().inverse();
    run(2,a,2,true,-1.25,input);
    ChVariablesGenericDiagonalMass b(4);
    b.GetMassDiagonal() << 0.5,2,4,7;
    run(3,b,3,false,2.25,input);
    // The dense inverse is independent storage, even for a nonsymmetric block.
    ChVariablesGeneric c(2);
    c.GetMass() << 2,3,4,-1;
    c.GetInvMass() << -2,5,0.5,1;
    run(4,c,1,false,0,input);
    ChVariablesGenericDiagonalMass d(3);
    d.GetMassDiagonal() << 2,5,6;
    run(5,d,2,true,0,input);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
(cd "$out" && "$tmp/check" > cpp.csv)
sed -i 's/[[:space:]]*$//' "$out"/solver-variables-?.json
if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        source=$(realpath "$3")
    else
        source="$out/wasm"
        mkdir -p "$source"
        node "$(dirname "$0")/../../../rust/tests/solver_variables.mjs" "$3" "$source" "$out"
    fi
    "$tmp/check" "$source" > "$out/roundtrip.csv"
    cmp "$out/cpp.csv" "$out/roundtrip.csv"
fi
