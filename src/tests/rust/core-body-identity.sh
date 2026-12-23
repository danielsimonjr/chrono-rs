#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-body-identity.sh BUILD OUT (shared Chrono_core)
# The ChObj identity of bodies in a ChSystemNSC: identifiers, names and tags, the ChBody copy constructor, and
# ChAssembly::SearchBody and SearchBodyID. Headerless OUT/cpp.csv, one row per record and step: step, kind
# (0 body record, 1 search result), then for kind 0 the body index, its identifier minus that of body 0, the name
# code (1 when "_obj_" followed by the identifier, 2 for "arm", 3 for the empty name, 4 for "wheel", 0 otherwise)
# and the tag; for kind 1 the query (0 SearchBody("arm"), 1 SearchBody("wheel"), 2 SearchBody("none"),
# 3 SearchBodyID of body 1, 4 SearchBodyID of an identifier that no body has) and the index of the body found,
# -1 for none.
# Steps: 0 two bodies added; 1 body 0 SetTag(7), SetName("arm"); 2 body 2 = ChBody(body 0) added;
# 3 one DoStepDynamics(0.01); 4 body 1 SetName(""), SetTag(-5), body 2 SetName("wheel"), SetTag(3).
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/identity.cpp" <<'CPP'
#include <iostream>
#include <string>
#include "chrono/physics/ChSystemNSC.h"
using namespace chrono;

int code(const ChBody& b) {
    const auto& n = b.GetName();
    if (n == "_obj_" + std::to_string(b.GetIdentifier()))
        return 1;
    if (n == "arm")
        return 2;
    if (n.empty())
        return 3;
    if (n == "wheel")
        return 4;
    return 0;
}

int main() {
    ChSystemNSC sys;
    auto rows = [&](int step) {
        const auto& bodies = sys.GetBodies();
        const int base = bodies[0]->GetIdentifier();
        for (size_t i = 0; i < bodies.size(); ++i)
            std::cout << step << ",0," << i << ',' << bodies[i]->GetIdentifier() - base << ',' << code(*bodies[i])
                      << ',' << bodies[i]->GetTag() << '\n';
        auto index = [&](std::shared_ptr<ChBody> found) {
            for (size_t i = 0; i < bodies.size(); ++i)
                if (bodies[i] == found)
                    return int(i);
            return -1;
        };
        int max_id = base;
        for (auto& b : bodies)
            max_id = std::max(max_id, b->GetIdentifier());
        const int found[5] = {index(sys.SearchBody("arm")), index(sys.SearchBody("wheel")),
                              index(sys.SearchBody("none")), index(sys.SearchBodyID(bodies[1]->GetIdentifier())),
                              index(sys.SearchBodyID(max_id + 1000))};
        for (int q = 0; q < 5; ++q)
            std::cout << step << ",1," << q << ',' << found[q] << ",0,0\n";
    };
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    sys.AddBody(a);
    sys.AddBody(b);
    rows(0);
    a->SetTag(7);
    a->SetName("arm");
    rows(1);
    auto c = chrono_types::make_shared<ChBody>(*a);
    sys.AddBody(c);
    rows(2);
    sys.DoStepDynamics(0.01);
    rows(3);
    b->SetName("");
    b->SetTag(-5);
    c->SetName("wheel");
    c->SetTag(3);
    rows(4);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/identity.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/identity"
"$tmp/identity" > "$out/cpp.csv"
