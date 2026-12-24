#!/usr/bin/env bash
# Usage: bash src/tests/rust/rev-sph-jacobian.sh BUILD OUT (shared Chrono_core)
# The constraint rows of the compiled ChLinkRevoluteSpherical (ChLinkRevoluteSpherical::Update) for five poses: two
# ChBody, the joint initialized with Initialize(body1, body2, csys, distance), then both bodies moved and turned.
# OUT/rows.csv, headerless, 17 significant digits, one row per case:
#   case, initial body 1 position xyz and rotation e0..e3, initial body 2 position and rotation, joint frame position
#   and rotation, distance, moved body 1 position and rotation, moved body 2 position and rotation, then for the
#   distance row and the plane row: GetConstraintViolation and the Jacobian Cq_a (translation, rotation in body 1
#   axes) and Cq_b (translation, rotation in body 2 axes).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/rev-sph-jacobian.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/solver/ChConstraintTwoBodies.h"
#include "chrono/solver/ChSystemDescriptor.h"

using namespace chrono;

static void put(const ChVector3d& v) { std::printf(",%.17g,%.17g,%.17g", v.x(), v.y(), v.z()); }
static void put(const ChQuaterniond& q) { std::printf(",%.17g,%.17g,%.17g,%.17g", q.e0(), q.e1(), q.e2(), q.e3()); }

int main() {
    struct Case {
        ChVector3d p1, p2, pj;
        ChQuaterniond q1, q2, qj;
        double distance;
        ChVector3d m1, m2;
        ChQuaterniond n1, n2;
    };
    auto rot = [](double angle, ChVector3d axis) { return QuatFromAngleAxis(angle, axis.GetNormalized()); };
    const Case cases[] = {
        // Aligned bodies, a small turn of body 1 about its own axis.
        {{0, 0, 0}, {1, 0, 0}, {0, 0, 0}, QUNIT, QUNIT, QUNIT, 1, {0, 0, 0}, {1, 0, 0}, rot(0.01, {0, 0, 1}), QUNIT},
        // Pivot away from the centre of body 1, a turned joint frame and turned bodies.
        {{0.2, -0.1, 0.3}, {1.1, 0.4, 0.2}, {0.5, 0.1, 0.25}, rot(0.3, {1, 2, 3}), rot(-0.4, {0, 1, 1}),
         rot(0.7, {1, -1, 2}), 0.6, {0.25, -0.08, 0.31}, {1.05, 0.45, 0.18}, rot(0.36, {1, 2.2, 3}),
         rot(-0.5, {0.1, 1, 1})},
        // The Pitman idler of the HMMWV: chassis at the origin, a link tilted about Y.
        {{0, 0, 0}, {1.367, 0, 0.56}, {1.24, -0.4, 0.62}, QUNIT, rot(0.3229, {0, 1, 0}), rot(0.3229, {0, 1, 0}),
         0.15, {0.001, 0.0003, 0.0021}, {1.3672, 0.0004, 0.5602}, rot(0.004, {0.2, 1, 0.1}), rot(0.33, {0, 1, 0.05})},
        // A violated length and plane after a large motion.
        {{0, 0, 0}, {0, 2, 0}, {0, 1, 0}, QUNIT, QUNIT, rot(1.1, {0, 0, 1}), 0.8, {0.1, 0.2, -0.1}, {0.3, 1.9, 0.4},
         rot(0.8, {1, 0, 1}), rot(-0.6, {0, 1, 0})},
        // Body 2 far from the ball point, both bodies turned by more than a radian.
        {{-1, 0.5, 2}, {2, -1, 0}, {0.4, 0.2, 1.1}, rot(1.3, {0, 1, 0}), rot(2.2, {1, 1, 0}), rot(-0.9, {1, 0, 0}), 1.3,
         {-0.9, 0.6, 2.1}, {2.1, -0.8, -0.2}, rot(1.5, {0.1, 1, 0}), rot(2.0, {1, 1.3, 0})},
    };
    int index = 0;
    for (const auto& c : cases) {
        ChSystemNSC sys;
        auto b1 = chrono_types::make_shared<ChBody>();
        auto b2 = chrono_types::make_shared<ChBody>();
        b1->SetPos(c.p1);
        b1->SetRot(c.q1);
        b2->SetPos(c.p2);
        b2->SetRot(c.q2);
        sys.AddBody(b1);
        sys.AddBody(b2);
        auto link = chrono_types::make_shared<ChLinkRevoluteSpherical>();
        link->Initialize(b1, b2, ChCoordsysd(c.pj, c.qj), c.distance);
        sys.AddLink(link);
        b1->SetPos(c.m1);
        b1->SetRot(c.n1);
        b2->SetPos(c.m2);
        b2->SetRot(c.n2);
        link->Update(0, UpdateFlags::UPDATE_ALL);
        ChSystemDescriptor descriptor;
        // Private in ChLinkRevoluteSpherical, public in ChPhysicsItem.
        static_cast<ChPhysicsItem*>(link.get())->InjectConstraints(descriptor);
        std::printf("%d", index++);
        put(c.p1);
        put(c.q1);
        put(c.p2);
        put(c.q2);
        put(c.pj);
        put(c.qj);
        std::printf(",%.17g", c.distance);
        put(c.m1);
        put(c.n1);
        put(c.m2);
        put(c.n2);
        auto violation = link->GetConstraintViolation();
        int row = 0;
        for (auto constraint : descriptor.GetConstraints()) {
            auto two = dynamic_cast<ChConstraintTwoBodies*>(constraint);
            std::printf(",%.17g", violation(row++));
            for (int k = 0; k < 6; k++)
                std::printf(",%.17g", two->Get_Cq_a()(k));
            for (int k = 0; k < 6; k++)
                std::printf(",%.17g", two->Get_Cq_b()(k));
        }
        std::printf("\n");
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/rows"
"$tmp/rows" > "$out/rows.csv"
