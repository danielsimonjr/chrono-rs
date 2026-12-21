#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-sparse-archive.sh BUILD OUT [WASM | JSON_DIRECTORY]
# cpp.csv: case, complex, rows, columns, nnz, compressed offsets, inner
# indices, interleaved real/imag values. Re-open Rust or Wasm output in C++.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sparse-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <complex>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <list>
#include <stdexcept>
#include <string>
#include "chrono/core/ChSparsityPatternLearner.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;

void require(bool ok) {
    if (!ok) throw std::runtime_error("sparse archive mismatch");
}

template<class M>
void run(int id, M myMat, const std::string& input) {
    const std::string file = "core-sparse-" + std::to_string(id) + ".json";
    myMat.makeCompressed();
    if (input.empty()) {
        std::ofstream output(file);
        require(output.good());
        ChArchiveOutJSON archive(output);
        archive << CHNVP(myMat);
    }
    M expected = myMat;
    myMat = M();
    std::ifstream stream(input.empty() ? file : input + "/" + file);
    require(stream.good());
    ChArchiveInJSON archive(stream);
    archive >> CHNVP(myMat);
    require(myMat.rows() == expected.rows() && myMat.cols() == expected.cols());
    require(myMat.isCompressed() && myMat.nonZeros() == expected.nonZeros());
    std::cout << id << ',' << !M::IsRowMajor << ',' << myMat.rows() << ',' << myMat.cols()
              << ',' << myMat.nonZeros();
    for (int i = 0; i <= myMat.outerSize(); ++i) {
        require(myMat.outerIndexPtr()[i] == expected.outerIndexPtr()[i]);
        std::cout << ',' << myMat.outerIndexPtr()[i];
    }
    for (int i = 0; i < myMat.nonZeros(); ++i) {
        require(myMat.innerIndexPtr()[i] == expected.innerIndexPtr()[i]);
        std::cout << ',' << myMat.innerIndexPtr()[i];
    }
    for (int i = 0; i < myMat.nonZeros(); ++i) {
        auto value = myMat.valuePtr()[i];
        require(value == expected.valuePtr()[i]);
        std::cout << ',' << std::real(value) << ',' << std::imag(value);
    }
    std::cout << '\n';
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const std::string input = argc == 2 ? argv[1] : "";
    // utest_CH_archive.cpp, ChArchiveJSON real and complex cases.
    ChSparseMatrix a(3,3);
    a.SetElement(0,0,1.1); a.SetElement(0,1,1.2); a.SetElement(2,2,3.3);
    run(0,a,input);
    ChComplexSparseMatrix b(3,3);
    b.coeffRef(0,0) = {1.1,3.3}; b.coeffRef(1,0) = {2.1,1.2}; b.coeffRef(2,2) = {3.3,1.1};
    run(1,b,input);

    // Repeated learner Apply and explicit zero slots on an empty-row matrix.
    ChSparsityPatternLearner learner(4,5);
    auto assemble = [](auto& m) {
        m.SetElement(3,1,-2.);
        m.SetElement(3,1,2.,false);
        m.SetElement(0,4,-12.);
        m.SetElement(3,4,0.);
        m.SetElement(2,0,7.);
        m.SetElement(2,0,-3.);
        m.SetElement(2,0,0.25,false);
    };
    assemble(learner);
    ChSparseMatrix c, blank;
    learner.Apply(c); learner.Apply(blank);
    for (int i = 0; i <= 4; ++i) require(c.outerIndexPtr()[i] == blank.outerIndexPtr()[i]);
    for (int i = 0; i < 4; ++i) require(c.innerIndexPtr()[i] == blank.innerIndexPtr()[i]);
    assemble(c); assemble(blank);
    blank.setZeroValues();
    run(2,c,input);
    ChComplexSparseMatrix d(5,4);
    d.coeffRef(0,3) = {-4.,3.};
    d.coeffRef(4,1) = {1.,2.};
    d.coeffRef(4,1) += std::complex<double>(-1.,-2.);
    d.coeffRef(2,1) = {0.,-0.125};
    d.coeffRef(3,0) = {1.25,0.};
    run(3,d,input);
    run(4,blank,input);
    d.setZeroValues();
    run(5,d,input);
    run(6,ChSparseMatrix(3,3),input);
    run(7,ChComplexSparseMatrix(3,3),input);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
(cd "$out" && "$tmp/check" > cpp.csv)
sed -i 's/[[:space:]]*$//' "$out"/core-sparse-?.json
if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        source=$(realpath "$3")
    else
        source="$out/wasm"
        mkdir -p "$source"
        node "$(dirname "$0")/../../../rust/tests/core_sparse_archive.mjs" "$3" "$source" "$out"
    fi
    "$tmp/check" "$source" > "$out/roundtrip.csv"
    cmp "$out/cpp.csv" "$out/roundtrip.csv"
fi
