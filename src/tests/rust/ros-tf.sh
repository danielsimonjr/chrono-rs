#!/usr/bin/env bash
# Usage: bash src/tests/rust/ros-tf.sh BUILD OUT
# The transform of ChROSTFHandler::Tick for two bodies: the reference frame of the child in
# the frame of the parent, parent->GetFrameRefToAbs().GetInverse() * child->GetFrameRefToAbs(),
# with the real ChBody of Chrono_core (the handler itself needs the ROS bridge).
#
# ros-tf.csv, no header, 17 significant digits, first column the kind:
#   0 (body): index, index again, position x y z, rotation e0 e1 e2 e3 (as GetFrameRefToAbs gives them)
#   1 (tf): parent index, child index, translation x y z, rotation e0 e1 e2 e3
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
lib=$(dirname "$(find "$build" -name 'libChrono_core.so' -print -quit)")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ros-tf.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat > "$tmp/probe.cpp" <<'CPP'
#include <cstdio>
#include <memory>
#include <vector>
#include "chrono/physics/ChBody.h"
using namespace chrono;

int main() {
    std::vector<std::shared_ptr<ChBody>> bodies;
    auto add = [&](ChVector3d pos, ChQuaternion<> rot) {
        auto b = std::make_shared<ChBody>();
        b->SetPos(pos);
        b->SetRot(rot);
        bodies.push_back(b);
    };
    add({1, 2, 3}, QuatFromAngleAxis(0.3, ChVector3d(1, 1, 0).GetNormalized()));
    add({-0.5, 4, 0.25}, QuatFromAngleZ(1.2) * QuatFromAngleX(-0.7));
    add({0, 0, 0}, QUNIT);
    add({10, -3, 7}, ChQuaternion<>(0.5, 0.5, 0.5, 0.5));
    add({1e-3, -2e3, 0.125}, QuatFromAngleY(-2.9) * QuatFromAngleZ(3.1));
    for (size_t i = 0; i < bodies.size(); i++) {
        const auto& f = bodies[i]->GetFrameRefToAbs();
        const auto& p = f.GetPos();
        const auto& q = f.GetRot();
        std::printf("0,%zu,%zu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", i, i, p.x(), p.y(), p.z(), q.e0(),
                    q.e1(), q.e2(), q.e3());
    }
    const int pairs[][2] = {{0, 1}, {1, 0}, {2, 3}, {3, 3}, {0, 2}, {3, 1}, {4, 0}, {1, 4}};
    for (const auto& pc : pairs) {
        chrono::ChFrame<> child_to_parent =
            bodies[pc[0]]->GetFrameRefToAbs().GetInverse() * bodies[pc[1]]->GetFrameRefToAbs();
        const auto& p = child_to_parent.GetPos();
        const auto& q = child_to_parent.GetRot();
        std::printf("1,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", pc[0], pc[1], p.x(), p.y(), p.z(), q.e0(),
                    q.e1(), q.e2(), q.e3());
    }
    return 0;
}
CPP

"$compiler" -std=c++17 -O2 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$inc" "$tmp/probe.cpp" \
    -L"$lib" -Wl,-rpath,"$lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/ros-tf.csv"
