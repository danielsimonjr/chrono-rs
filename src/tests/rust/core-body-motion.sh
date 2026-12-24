#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-body-motion.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/core-body-motion.csv from the compiled frame setters of ChBodyAuxRef and the ChFrameMoving
# assignments of ChBodyFrame on a ChBody. One row per case and operation:
#   case, operation, then the state after it: COM position xyz (m), COM quaternion e0..e3, velocity xyz (m/s),
#   GetAngVelParent xyz (rad/s), acceleration xyz (m/s^2), GetAngAccParent xyz (rad/s^2), then GetFrameRefToAbs:
#   position xyz, quaternion e0..e3, velocity xyz, GetAngVelParent xyz; then GetRotDt e0..e3 of the COM.
# A new rotation keeps GetRotDt, which then has a part along the quaternion: PointSpeedLocalToParent
# (ChFrameMoving.h:330) adds 2 dot(q, q_dt) R p to the speed of the reference point, which GetAngVelParent does not
# show. The replay accounts for that term from the last four columns.
# Each operation starts from the same body: SetFrameCOMToRef(offset of the case), then SetPos, SetRot, SetPosDt,
# SetAngVelParent, SetPosDt2 and SetAngAccParent, in this order (the angular rates after the rotation).
# Operations: 0 SetRot(ChMatrix33), 1 SetRot(quaternion), 2 SetCoordsys(ChCoordsysd), 3 SetCoordsys(v, q),
# 4 SetRotDt(q_dt), 5 SetAngVelLocal, 6 SetCoordsysDt, 7 SetPos, 8 SetFrameCOMToAbs, 9 the initial state,
# 10 ChBody = ChFrameMoving, 11 ChBody = ChFrame (operations 10 and 11 on a ChBody: its reference is its COM).
# The quaternion derivative of operations 4 and 6 is tangent: 0.5 q (0, w) for the current rotation.
# Cases cover a body at rest, a spinning and accelerating body, a quarter turn, a half turn and a far body.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-body-motion.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>

#include "chrono/physics/ChBodyAuxRef.h"

using namespace chrono;

static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

struct Case {
    ChFramed offset;
    ChVector3d p0;
    ChQuaterniond q0;
    ChVector3d v0, w0, a0, al0;
    ChVector3d p1;
    ChQuaterniond q1;
    ChVector3d v1, w1, a1, al1;
};

template <class B>
static void prepare(B& body, const Case& c, bool aux) {
    if (aux)
        static_cast<ChBodyAuxRef&>(body).SetFrameCOMToRef(c.offset);
    body.SetPos(c.p0);
    body.SetRot(c.q0);
    body.SetPosDt(c.v0);
    body.SetAngVelParent(c.w0);
    body.SetPosDt2(c.a0);
    body.SetAngAccParent(c.al0);
}

template <class B>
static void row(int k, int op, B& body, const ChFrameMoving<>& ref) {
    std::cout << k << ',' << op;
    put(body.GetPos());
    put(body.GetRot());
    put(body.GetPosDt());
    put(body.GetAngVelParent());
    put(body.GetPosDt2());
    put(body.GetAngAccParent());
    put(ref.GetPos());
    put(ref.GetRot());
    put(ref.GetPosDt());
    put(ref.GetAngVelParent());
    put(body.GetRotDt());
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d z(0, 0, 0);
    const Case cases[] = {
        {ChFramed(ChVector3d(0.1, -0.2, 0.3), QuatFromAngleZ(0.4)), z, QUNIT, z, z, z, z, ChVector3d(1, 2, 3),
         QuatFromAngleX(0.3), ChVector3d(0.5, 0, -1), ChVector3d(0.2, -0.1, 0.3), ChVector3d(1, 1, 0),
         ChVector3d(0, 0.5, 0)},
        {ChFramed(ChVector3d(-0.5, 0.25, 1), QuatFromAngleAxis(0.7, ChVector3d(1, 2, -2).GetNormalized())),
         ChVector3d(1, -2, 0.5), QuatFromAngleAxis(0.9, ChVector3d(0, 1, 1).GetNormalized()), ChVector3d(0.3, 0.1, -2),
         ChVector3d(1.5, -0.5, 2), ChVector3d(0, -9.81, 0), ChVector3d(0.4, 0.3, -0.2), ChVector3d(-3, 0.25, 7),
         QuatFromAngleAxis(-2.3, ChVector3d(-3, 1, 4).GetNormalized()), ChVector3d(-1, 2, 0.5), ChVector3d(-2, 1, 0.75),
         ChVector3d(0.1, 0.2, 0.3), ChVector3d(-1, 0, 2)},
        {ChFramed(ChVector3d(0, 0, 0.5), QUNIT), ChVector3d(2, 2, 2), QuatFromAngleY(CH_PI_2), ChVector3d(0, 1, 0),
         ChVector3d(0, 0, 3), z, ChVector3d(0, 0, -1), ChVector3d(2, 2, 2), QuatFromAngleZ(CH_PI_2), z,
         ChVector3d(3, 0, 0), z, z},
        {ChFramed(ChVector3d(1, 1, 1), QuatFromAngleX(CH_PI)), ChVector3d(-1, 0, 4), QuatFromAngleX(CH_PI),
         ChVector3d(1, 1, 1), ChVector3d(-0.5, 0.25, 0.125), ChVector3d(2, 0, 0), ChVector3d(0, 0, 0.5),
         ChVector3d(0, 0, 0), QuatFromAngleAxis(1.1, ChVector3d(0, 1, 1).GetNormalized()), ChVector3d(0, 0, 0),
         ChVector3d(0, 0, -4), ChVector3d(1, 2, 3), ChVector3d(0.5, 0.5, 0.5)},
        {ChFramed(ChVector3d(3, -2, 1), QuatFromAngleAxis(0.3, ChVector3d(1, 0, 1).GetNormalized())),
         ChVector3d(1e3, -2e3, 5e2), QuatFromAngleAxis(0.3, ChVector3d(1, 0, 1).GetNormalized()), ChVector3d(7, 8, 9),
         ChVector3d(-1, 2, -3), ChVector3d(0.1, 0, 0), ChVector3d(0, 0.1, 0), ChVector3d(1e3 + 1, -2e3, 5e2 - 2),
         QuatFromAngleAxis(-0.2, ChVector3d(2, -1, 1).GetNormalized()), ChVector3d(-7, 0, 1), ChVector3d(0.5, -1, 0),
         ChVector3d(0, 0, 0.2), ChVector3d(0.3, 0, 0)},
    };
    int k = 0;
    for (const auto& c : cases) {
        const ChMatrix33<> m1(c.q1);
        for (int op = 0; op <= 9; op++) {
            ChBodyAuxRef body;
            prepare(body, c, true);
            const ChQuaterniond qdt = body.GetRot() * ChQuaterniond(0, c.w1) * 0.5;
            switch (op) {
                case 0: body.SetRot(m1); break;
                case 1: body.SetRot(c.q1); break;
                case 2: body.SetCoordsys(ChCoordsysd(c.p1, c.q1)); break;
                case 3: body.SetCoordsys(c.p1, c.q1); break;
                case 4: body.SetRotDt(qdt); break;
                case 5: body.SetAngVelLocal(c.w1); break;
                case 6: body.SetCoordsysDt(ChCoordsysd(c.v1, qdt)); break;
                case 7: body.SetPos(c.p1); break;
                case 8: body.SetFrameCOMToAbs(ChFramed(c.p1, c.q1)); break;
                default: break;
            }
            row(k, op, body, body.GetFrameRefToAbs());
        }
        {
            ChBody body;
            prepare(body, c, false);
            ChFrameMoving<> f(c.p1, c.q1);
            f.SetPosDt(c.v1);
            f.SetAngVelParent(c.w1);
            f.SetPosDt2(c.a1);
            f.SetAngAccParent(c.al1);
            static_cast<ChBodyFrame&>(body) = f;
            row(k, 10, body, body.GetFrameRefToAbs());
        }
        {
            ChBody body;
            prepare(body, c, false);
            static_cast<ChBodyFrame&>(body) = ChFramed(c.p1, c.q1);
            row(k, 11, body, body.GetFrameRefToAbs());
        }
        k++;
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/out.csv"
mv "$tmp/out.csv" "$out/core-body-motion.csv"
