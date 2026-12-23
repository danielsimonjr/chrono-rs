#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-object.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv, one row per step of a fixed sequence on ChObj
# records: step, record (0 a, 1 b, 2 c), identifier minus the identifier
# of a, name code (1 when "_obj_" followed by the identifier, 2 for "arm",
# 3 for the empty name, 0 otherwise), tag, ChTime.
# Steps: 0 a = ChObj(); 1 b = ChObj(); 2 a.SetTag(7), a.SetName("arm"),
# a.Update(2.5, DYNAMICS); 3 c = copy of a; 4 a.Update(3, NONE);
# 5 b.SetName(""), b.SetTag(-5), b.SetChTime(-1.25), b.Update(0.5, UPDATE_ALL).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-object.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <string>

#include "chrono/physics/ChObject.h"

using namespace chrono;

struct Obj : public ChObj {
    Obj() = default;
    Obj(const Obj& other) = default;
    Obj* Clone() const override { return new Obj(*this); }
};

int base = 0;
void emit(int step, int record, const ChObj& o) {
    const std::string& n = o.GetName();
    int code = n == "_obj_" + std::to_string(o.GetIdentifier()) ? 1 : n == "arm" ? 2 : n.empty() ? 3 : 0;
    std::cout << step << ',' << record << ',' << o.GetIdentifier() - base << ',' << code << ',' << o.GetTag() << ','
              << o.GetChTime() << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    Obj a;
    base = a.GetIdentifier();
    emit(0, 0, a);
    Obj b;
    emit(1, 1, b);
    a.SetTag(7);
    a.SetName("arm");
    a.Update(2.5, UpdateFlags::DYNAMICS);
    emit(2, 0, a);
    Obj c(a);
    emit(3, 2, c);
    emit(3, 0, a);
    a.Update(3, UpdateFlags::NONE);
    emit(4, 0, a);
    b.SetName("");
    b.SetTag(-5);
    b.SetChTime(-1.25);
    emit(5, 1, b);
    b.Update(0.5, UpdateFlags::UPDATE_ALL);
    emit(5, 1, b);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
