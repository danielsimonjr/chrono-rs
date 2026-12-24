#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-casting.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-casting.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChClassFactory.h"
#include <algorithm>
#include <memory>
#include <sstream>
#include <vector>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChMarker.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
using namespace chrono;

template<class To, class From>
void check(std::shared_ptr<From> object) {
    std::string from = ChCastingMap::GetClassnameFromPtrTypeindex(typeid(From*));
    std::string to = ChCastingMap::GetClassnameFromPtrTypeindex(typeid(To*));
    if (from.empty() || to.empty()) throw std::logic_error("Missing type");
    auto expected = static_cast<To*>(object.get());
    std::shared_ptr<void> shared = object;
    auto result = ChCastingMap::Convert(from,to,shared);
    if (result.get() != expected || result.owner_before(shared) || shared.owner_before(result)
        || ChCastingMap::Convert(from,to,object.get()) != expected
        || ChCastingMap::Convert(typeid(From*),typeid(To*),shared).get() != expected)
        throw std::logic_error("Wrong conversion");
    std::cout << from << ',' << to << ",1\n";
}

int main() {
    std::ostringstream buffer;
    auto saved = std::cout.rdbuf(buffer.rdbuf());
    ChCastingMap::PrintCastingFunctions();
    std::cout.rdbuf(saved);
    std::vector<std::string> edges;
    std::istringstream input(buffer.str());
    for(std::string line;std::getline(input,line);) {
        line.replace(line.find(" -> "),4,",");
        edges.push_back(line);
    }
    std::sort(edges.begin(),edges.end());
    for(const auto& edge:edges) std::cout << edge << ",0\n";
    auto body = std::make_shared<ChBodyEasySphere>(.4,1500,false,false);
    check<ChBody>(body);
    check<ChBodyFrame>(body);
    check<ChPhysicsItem>(body);
    check<ChContactable>(body);
    check<ChLoadableUVW>(body);
    auto shaft = std::make_shared<ChShaft>();
    check<ChLoadable>(shaft);
    check<ChPhysicsItem>(shaft);
    auto marker = std::make_shared<ChMarker>();
    check<ChFrameMoving<double>>(marker);
    check<ChObj>(marker);
    auto solver = std::make_shared<ChSolverPSOR>();
    check<ChSolver>(solver);
    check<ChSolverVI>(solver);
    check<ChIterativeSolver>(solver);
    auto hht = std::make_shared<ChTimestepperHHT>(nullptr);
    check<ChTimestepper>(hht);
    check<ChTimestepperImplicit>(hht);
    check<ChTimestepperIIorder>(hht);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -ffp-contract=off -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
"$tmp/check" > "$out/cpp.csv"
