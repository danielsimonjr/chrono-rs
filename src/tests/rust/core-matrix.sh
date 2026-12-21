#!/usr/bin/env bash
# Usage: bash core-matrix.sh BUILD OUT [REWRITTEN_DIR].
# Optional third argument makes ChArchiveInJSON read the Rust or Wasm
# rewrites and compare every coefficient of both matrix storage orders.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if [[ -n ${3:-} && $3 -ef $out ]]; then
    echo "Use separate reference and rewritten directories" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-matrix.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include "chrono/core/ChMatrix.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

using namespace chrono;
void require(bool ok) {
    if (!ok) throw std::runtime_error("matrix comparison failed");
}

template<class M>
void archive(const std::string& target, const std::string& source, const std::string& order, M matrix) {
    auto file = "/core-matrix-" + order + ".json";
    {
        std::ofstream output(target + file);
        require(output.good());
        ChArchiveOutJSON writer(output);
        writer << CHNVP(matrix);
    }
    M expected = matrix;
    matrix.resize(0, 0);
    std::ifstream input(source + file);
    require(input.good());
    ChArchiveInJSON reader(input);
    reader >> CHNVP(matrix);
    require(expected.rows()==matrix.rows() && expected.cols()==matrix.cols() && expected==matrix);
}

template<class M>
void emit(const M& m) {
    for (int i=0; i<m.size(); ++i) {
        if (i) std::cout << ',';
        require(std::isfinite(m(i)));
        std::cout << m(i);
    }
    std::cout << '\n';
}

int main(int argc, char** argv) {
    require(argc==2 || argc==3);
    std::string out = argv[1];
    std::string source = argc==3 ? argv[2] : out;
    std::cout << std::setprecision(17);
    ChMatrixDynamic<> a(3,4);
    a << 1.,-2.,0.,.25, 4.,1.5,-3.,8., -.5,.75,2.,-1.;
    ChMatrixDynamic_col<> b=a;
    archive(out,source,"row",a);
    archive(out,source,"column",b);
    emit(a); emit(b);
    auto diagonal = a;
    diagonal.fillDiagonal(-.5);
    emit(diagonal);
    emit((a+2.25).eval());
    emit((2.25+a).eval());

    ChVectorDynamic<> v(5), weights(5), empty;
    v << 3.,-.5,1.,4.,-2.;
    weights << -1.,1.25,.5,0.,2.;
    ChRowVectorDynamic<> row=v.transpose(), w=weights.transpose();
    emit(v); emit(weights);
    std::cout << a.rmsNorm() << ',' << v.rmsNorm() << ',' << v.wrmsNorm(weights)
              << ',' << row.wrmsNorm(w) << ',' << empty.rmsNorm()
              << ',' << empty.wrmsNorm(empty) << '\n';
    ChArray<int> indices(6);
    indices << 3,0,4,3,2,0;
    emit(indices); emit(SliceVector(v,indices));
    ChMatrix66d six;
    six.setZero(); six.fillDiagonal(.75);
    emit((six+.125).eval());

    // Capture the actual draws as inputs. Rust need not emulate libc rand.
    ChMatrixDynamic<> draws(3,4), mapped(3,4);
    std::srand(123);
    draws.fillRandom(0.,1.);
    std::srand(123);
    mapped.fillRandom(-2.,3.);
    emit(draws); emit(mapped);

    ChSparseMatrix matrix(6,7);
    PasteMatrix(matrix,a,1,2);
    PasteMatrix(matrix,diagonal,2,1,false);
    PasteMatrix(matrix,a.block(0,1,2,2),1,2,true);
    require(matrix.nonZeros()==18);
    std::ofstream text(out+"/core-matrix-stream.txt");
    text << std::setprecision(17);
    StreamOut(a,text);
    StreamOut(matrix,text);
    StreamOut(matrix,text,true);
    // A structural zero in the last row and column suppresses the extent.
    matrix.SetElement(5,6,0.);
    StreamOut(matrix,text);
    ChMatrixDynamic<> varied(1,6);
    varied << 999999.5, 0.00009999999998, -0., 1.25e-12, -8.372913e25, 12.345678901234567;
    ChSparseMatrix triplets(1,6);
    PasteMatrix(triplets,varied,0,0);
    for (int digits : {6, 1, 8, 17}) {
        text << std::setprecision(digits);
        StreamOut(varied,text);
        StreamOut(triplets,text,true);
    }
    require(text.good());
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out" "${@:3}" > "$out/cpp.csv"
# Strip the archive writer's trailing spaces for source control.
for order in row column; do
    sed 's/[[:space:]]*$//' "$out/core-matrix-$order.json" > "$tmp/clean"
    mv "$tmp/clean" "$out/core-matrix-$order.json"
done
