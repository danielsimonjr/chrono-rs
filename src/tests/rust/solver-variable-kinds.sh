#!/usr/bin/env bash
set -euo pipefail
# Usage: bash solver-variable-kinds.sh BUILD OUT
# ChVariablesBodyOwnMass, ChVariablesBodySharedMass with ChSharedMassBody,
# ChVariablesNode and ChVariablesShaft: getters, mass products and archives.
# Output, one line per case: case, kind (0 own body, 1 shared body, 2 node,
# 3 shaft), dof, offset, then the getters (body: mass, inertia 9, inverse
# inertia 9; node: mass; shaft: inertia, inverse inertia), then
# ComputeMassInverseTimesVector(x), AddMassTimesVector into r0,
# AddMassTimesVectorInto(g, X, ca), AddMassDiagonalInto(g, ca) and the
# PasteMassInto(M, 1, 2, ca) entries of a 12 x 12 matrix (count, then row,
# column, value). x_i = 0.3 i - 0.7, r0_i = 0.1 i, X_k = 0.05 k^2 - 0.4 k + 1,
# g_k = 0.2 - 0.03 k for the 10 global entries, ca = -1.75.
# The JSON archives of the cases go to OUT/solver-variable-kinds-<case>.json;
# each is read back into a new object and written again unchanged.
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include "chrono/solver/ChVariablesBodyOwnMass.h"
#include "chrono/solver/ChVariablesBodySharedMass.h"
#include "chrono/solver/ChVariablesNode.h"
#include "chrono/solver/ChVariablesShaft.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;

std::string dir;

template <class T>
std::string save(T& v) {
    std::ostringstream out;
    {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(v, "variables");
    }
    return out.str();
}

template <class T>
void archive(int id, T& v) {
    auto json = save(v);
    std::ofstream(dir + "/solver-variable-kinds-" + std::to_string(id) + ".json") << json;
    std::istringstream in(json);
    T copy;
    ChArchiveInJSON reader(in);
    reader >> CHNVP(copy, "variables");
    if (save(copy) != json)
        throw std::runtime_error("archive round trip " + std::to_string(id));
}

void products(ChVariables& v) {
    int n = v.GetDOF();
    ChVectorDynamic<> x(n), r(n), X(10), g(10);
    for (int i = 0; i < n; ++i) {
        x(i) = 0.3 * i - 0.7;
        r(i) = 0.1 * i;
    }
    for (int k = 0; k < 10; ++k) {
        X(k) = 0.05 * k * k - 0.4 * k + 1;
        g(k) = 0.2 - 0.03 * k;
    }
    double ca = -1.75;
    ChVectorDynamic<> y(n);
    v.ComputeMassInverseTimesVector(y, x);
    for (int i = 0; i < n; ++i) std::cout << "," << y(i);
    v.AddMassTimesVector(r, x);
    for (int i = 0; i < n; ++i) std::cout << "," << r(i);
    ChVectorDynamic<> h = g;
    v.AddMassTimesVectorInto(h, X, ca);
    for (int k = 0; k < 10; ++k) std::cout << "," << h(k);
    h = g;
    v.AddMassDiagonalInto(h, ca);
    for (int k = 0; k < 10; ++k) std::cout << "," << h(k);
    ChSparseMatrix M(12, 12);
    v.PasteMassInto(M, 1, 2, ca);
    M.makeCompressed();
    std::cout << "," << M.nonZeros();
    for (int k = 0; k < M.outerSize(); ++k)
        for (ChSparseMatrix::InnerIterator it(M, k); it; ++it)
            std::cout << "," << it.row() << "," << it.col() << "," << it.value();
    std::cout << "\n";
}

void body(int id, int kind, ChVariablesBody& v) {
    std::cout << id << "," << kind << "," << v.GetDOF() << "," << v.GetOffset() << "," << v.GetBodyMass();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) std::cout << "," << v.GetBodyInertia()(i, j);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) std::cout << "," << v.GetBodyInvInertia()(i, j);
    products(v);
}

ChMatrix33<> inertia(double s) {
    ChMatrix33<> J;
    J << 2 * s, 0.3, -0.1, 0.3, 3 * s, 0.2, -0.1, 0.2, 4 * s;
    return J;
}

int main(int argc, char** argv) {
    dir = argv[1];
    std::cout << std::setprecision(17);
    // 0: defaults; 1: mass and full inertia at offset 2; 2: zero mass (inverse 1e32); 3: assignment from 1.
    {
        ChVariablesBodyOwnMass v;
        body(0, 0, v);
        archive(0, v);
        ChVariablesBodyOwnMass w;
        w.SetBodyMass(2.5);
        w.SetBodyInertia(inertia(1));
        w.SetOffset(2);
        w.SetDisabled(true);
        body(1, 0, w);
        archive(1, w);
        ChVariablesBodyOwnMass z;
        z.SetBodyMass(0);
        z.SetOffset(1);
        body(2, 0, z);
        ChVariablesBodyOwnMass a;
        a = w;
        body(3, 0, a);
    }
    // 4, 5: two blocks share one ChSharedMassBody; 6: the first after the shared mass and inertia change.
    {
        ChSharedMassBody shared;
        shared.SetBodyMass(3);
        shared.SetBodyInertia(inertia(2));
        ChVariablesBodySharedMass a, b;
        a.SetSharedMass(&shared);
        b.SetSharedMass(&shared);
        b.SetOffset(4);
        body(4, 1, a);
        body(5, 1, b);
        shared.SetBodyMass(5);
        shared.SetBodyInertia(inertia(0.5));
        body(6, 1, a);
        std::ostringstream out;
        {
            ChArchiveOutJSON archive(out);
            archive << CHNVP(shared, "shared");
        }
        std::ofstream(dir + "/solver-variable-kinds-6.json") << out.str();
        std::ofstream(dir + "/solver-variable-kinds-5.json") << save(b);
    }
    // 7: default node; 8: mass 1.5 at offset 3; 9: assignment from 8.
    {
        ChVariablesNode v;
        std::cout << 7 << "," << 2 << "," << v.GetDOF() << "," << v.GetOffset() << "," << v.GetNodeMass();
        products(v);
        ChVariablesNode w;
        w.SetNodeMass(1.5);
        w.SetOffset(3);
        std::cout << 8 << "," << 2 << "," << w.GetDOF() << "," << w.GetOffset() << "," << w.GetNodeMass();
        products(w);
        archive(8, w);
        ChVariablesNode a;
        a = w;
        std::cout << 9 << "," << 2 << "," << a.GetDOF() << "," << a.GetOffset() << "," << a.GetNodeMass();
        products(a);
    }
    // 10: default shaft; 11: inertia 0.4 at offset 5; 12: assignment from 11, which keeps the old inverse inertia.
    {
        ChVariablesShaft v;
        std::cout << 10 << "," << 3 << "," << v.GetDOF() << "," << v.GetOffset() << "," << v.GetInertia() << "," << v.GetInvInertia();
        products(v);
        ChVariablesShaft w;
        w.SetInertia(0.4);
        w.SetOffset(5);
        std::cout << 11 << "," << 3 << "," << w.GetDOF() << "," << w.GetOffset() << "," << w.GetInertia() << "," << w.GetInvInertia();
        products(w);
        archive(11, w);
        ChVariablesShaft a;
        a = w;
        std::cout << 12 << "," << 3 << "," << a.GetDOF() << "," << a.GetOffset() << "," << a.GetInertia() << "," << a.GetInvInertia();
        products(a);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" "$out" > "$out/solver-variable-kinds.csv"
sed -i 's/[[:blank:]]*$//' "$out"/solver-variable-kinds-*.json
