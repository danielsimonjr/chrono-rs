#!/usr/bin/env bash
# Usage: bash src/tests/rust/archive-frames.sh BUILD OUT [REWRITTEN_JSON]
# Two named vectors of shared moving frames. Replay both before and
# after changing a frame held by each vector.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-frames.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <algorithm>
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/core/ChFrameMoving.h"
#include <memory>
#include <vector>
using namespace chrono;

void emit(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
void emit(ChQuaterniond q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

using FramePtr = std::shared_ptr<ChFrameMoving<>>;
using Batch = std::vector<FramePtr>;
int main(int argc, char** argv) {
    const std::string path = argv[1];
    if (argc == 3) {
        auto a = std::make_shared<ChFrameMoving<>>();
        auto b = std::make_shared<ChFrameMoving<>>();
        a->SetPos({1, 2, 3});
        b->SetPos({-4, 2, 3});
        a->SetRot({-.5, .5, .5, .5});
        a->SetPosDt({-1, .5, .25});
        a->SetPosDt2({4, 5, -2});
        a->SetAngVelParent({1, -2, 3});
        a->SetAngAccParent({-1, 2, .5});
        auto c = std::make_shared<ChFrameMoving<>>(*a);
        Batch links = {nullptr, a, b, a, nullptr, c};
        Batch anchors = {c, b, b, nullptr, a};
        std::ofstream out(path);
        ChArchiveOutJSON archive(out);
        archive << CHNVP(links) << CHNVP(anchors);
    }
    std::ifstream in(path);
    ChArchiveInJSON archive(in);
    Batch links, anchors;
    archive >> CHNVP(links) >> CHNVP(anchors);
    std::cout << std::setprecision(17);
    Batch seen;
    for (int step = 0; step < 2; ++step) {
        if (step == 1) {
            anchors.at(4)->SetPos({8, 9, 10});
            links.at(2)->SetPosDt({.25, -.25, .75});
        }
        for (auto group : {&links, &anchors}) {
            int slot = 0;
            for (auto& item : *group) {
                std::cout << step << ',' << (group == &anchors) << ',' << slot++;
                if (!item) {
                    std::cout << ",0";
                    for (int i = 0; i < 21; ++i) std::cout << ",0";
                } else {
                    auto it = std::find(seen.begin(), seen.end(), item);
                    std::cout << ',' << (it - seen.begin() + 1);
                    if (it == seen.end()) seen.push_back(item);
                    emit(item->GetPos());
                    emit(item->GetRot());
                    emit(item->GetPosDt());
                    emit(item->GetRotDt());
                    emit(item->GetPosDt2());
                    emit(item->GetRotDt2());
                }
                std::cout << '\n';
            }
        }
    }
}

CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/check"
if [[ -n ${3:-} ]]; then
    "$tmp/check" "$3" > "$out/reloaded.csv"
else
    "$tmp/check" "$tmp/frames.json" generate > "$out/cpp.csv"
    sed 's/[[:blank:]]*$//' "$tmp/frames.json" > "$out/archive-frames.json"
fi
