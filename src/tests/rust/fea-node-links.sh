#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-node-links.sh BUILD OUT (shared Chrono_core with FEA multiphysics)
# Headerless cpp.csv from the link classes of ChLinkNodeFrame.h, ChLinkNodeSlopeFrame.h,
# ChLinkNodeNode.h and ChLinkNodeFace.h, without a solver: the reactions are the
# multipliers given to IntStateScatterReactions. Rows, in script order:
#  0, node, x, y, z, slope x, y, z (0 for a node without slope): the state of a node
#  9, body, x, y, z, qw, qx, qy, qz: the state of a body
#  1, step, constraints, affected coords, toggles (3), attach csys (7), violation (3),
#     GetFrameNodeAbs (7), reaction on node (3), on body (3), GetReaction1 (6),
#     GetReaction2 (6), gathered reactions: ChLinkNodeFrame and ChLinkNodeFrameGeneric
#  2, step, constraints, affected coords, direction (3), attach csys (7), violation (2),
#     GetFrameNodeAbs (7), reaction on node (3), on body (3), GetReaction1 (6),
#     GetReaction2 (6), gathered reactions (2): ChLinkNodeSlopeFrame
#  3, step, constraints, affected coords, violation (3), frame of node 1 (7), of node 2 (7),
#     reaction on node 1 (3), on node 2 (3), GetReaction1 (6), GetReaction2 (6),
#     gathered reactions (3): ChLinkNodeNode
#  4, step, constraints, affected coords, s2, s3, offset, GetFrameNodeAbs (7), reaction on
#     node (3), on triangle (3, as compiled), GetReaction1 (6), GetReaction2 (6), gathered
#     reactions (3): ChLinkNodeFace
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/links.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChLinkNodeFace.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChLinkNodeNode.h"
#include "chrono/fea/ChLinkNodeSlopeFrame.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/physics/ChBody.h"

using namespace chrono;
using namespace chrono::fea;

static bool first = true;
void N(double x) {
    std::cout << (first ? "" : ",") << x;
    first = false;
}
void End() {
    std::cout << '\n';
    first = true;
}
void V(const ChVector3d& v) {
    N(v.x());
    N(v.y());
    N(v.z());
}
void Q(const ChQuaternion<>& q) {
    N(q.e0());
    N(q.e1());
    N(q.e2());
    N(q.e3());
}
void C(const ChCoordsys<>& c) {
    V(c.pos);
    Q(c.rot);
}
void F(const ChFrame<>& f) {
    V(f.GetPos());
    Q(f.GetRot());
}
void W(const ChWrenchd& w) {
    V(w.force);
    V(w.torque);
}
void Vec(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        N(v(i));
}
void Gathered(ChLinkBase& link) {
    ChVectorDynamic<> l(link.GetNumConstraintsBilateral());
    link.IntStateGatherReactions(0, l);
    Vec(l);
}
void Scatter(ChLinkBase& link, std::vector<double> values) {
    ChVectorDynamic<> l(values.size());
    for (size_t i = 0; i < values.size(); ++i)
        l((int)i) = values[i];
    link.IntStateScatterReactions(0, l);
}

std::vector<std::shared_ptr<ChNodeFEAxyz>> xyz;
std::shared_ptr<ChNodeFEAxyzD> slope;
std::vector<std::shared_ptr<ChNodeFEAxyzrot>> rot;
std::vector<std::shared_ptr<ChBody>> bodies;

void NodeRow(int i) {
    N(0);
    N(i);
    if (i < 4) {
        V(xyz[i]->GetPos());
        V(VNULL);
    } else if (i == 4) {
        V(slope->GetPos());
        V(slope->GetSlope1());
    } else {
        V(rot[i - 5]->GetPos());
        V(VNULL);
    }
    End();
}

int step = 0;
template <class L>
void Frame(L& link) {
    ChLinkBase& base = link;
    N(1);
    N(step++);
    N(link.GetNumConstraintsBilateral());
    N(link.GetNumAffectedCoords());
    if constexpr (std::is_same_v<L, ChLinkNodeFrameGeneric>) {
        N(link.IsConstrainedX());
        N(link.IsConstrainedY());
        N(link.IsConstrainedZ());
    } else {
        V(ChVector3d(1, 1, 1));
    }
    C(link.GetAttachReference());
    Vec(link.GetConstraintViolation());
    F(link.GetFrameNodeAbs());
    V(link.GetReactionOnNode());
    V(link.GetReactionOnBody());
    W(base.GetReaction1());
    W(base.GetReaction2());
    Gathered(link);
    End();
}
void Slope(ChLinkNodeSlopeFrame& link) {
    ChLinkBase& base = link;
    N(2);
    N(step++);
    N(link.GetNumConstraintsBilateral());
    N(link.GetNumAffectedCoords());
    V(link.GetDirection());
    // The attachment csys has no getter: rebuild it from the frame and the body.
    ChQuaternion<> local = link.GetConstrainedBodyFrame()->GetRot().GetConjugate() * link.GetFrameNodeAbs().GetRot();
    C(ChCoordsys<>(VNULL, local));
    Vec(link.GetConstraintViolation());
    F(link.GetFrameNodeAbs());
    V(link.GetReactionOnNode());
    V(link.GetReactionOnBody());
    W(base.GetReaction1());
    W(base.GetReaction2());
    Gathered(link);
    End();
}
void Pair(ChLinkNodeNode& link) {
    ChLinkBase& base = link;
    N(3);
    N(step++);
    N(link.GetNumConstraintsBilateral());
    N(link.GetNumAffectedCoords());
    Vec(link.GetConstraintViolation());
    F(link.GetFrameNode1Abs());
    F(link.GetFrameNode2Abs());
    V(link.GetReactionOnNode1());
    V(link.GetReactionOnNode2());
    W(base.GetReaction1());
    W(base.GetReaction2());
    Gathered(link);
    End();
}
void Face(ChLinkNodeFace& link) {
    ChLinkBase& base = link;
    N(4);
    N(step++);
    N(link.GetNumConstraintsBilateral());
    N(link.GetNumAffectedCoords());
    double s2, s3;
    link.GetAreaCoords(s2, s3);
    N(s2);
    N(s3);
    N(link.GetOffset());
    F(link.GetFrameNodeAbs());
    V(link.GetReactionOnNode());
    V(link.GetReactionOnTriangle());
    W(base.GetReaction1());
    W(base.GetReaction2());
    Gathered(link);
    End();
}

int main() {
    std::cout << std::setprecision(17);
    for (auto p : {ChVector3d(0.1, 0.2, 0.3), ChVector3d(1.2, -0.4, 0.5), ChVector3d(0.3, 1.1, -0.2),
                   ChVector3d(0.45, 0.35, 0.6)})
        xyz.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
    slope = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(0.7, 0.1, -0.3), ChVector3d(0.6, 0.64, 0.48));
    for (auto p : {ChVector3d(0, 0, 0.1), ChVector3d(1, 0.1, 0), ChVector3d(0.2, 0.9, 0.05), ChVector3d(0.3, 0.3, 0.4)})
        rot.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p)));
    for (int i = 0; i < 2; ++i)
        bodies.push_back(chrono_types::make_shared<ChBody>());
    bodies[0]->SetPos(ChVector3d(0.5, -0.2, 0.1));
    bodies[0]->SetRot(QuatFromAngleAxis(0.8, ChVector3d(0.48, 0.6, 0.64)));
    bodies[1]->SetPos(ChVector3d(-0.3, 0.4, 0.9));
    bodies[1]->SetRot(QuatFromAngleAxis(-1.3, ChVector3d(0, 0.28, 0.96)));
    for (int i = 0; i < 9; ++i)
        NodeRow(i);
    for (int i = 0; i < 2; ++i) {
        N(9);
        N(i);
        V(bodies[i]->GetPos());
        Q(bodies[i]->GetRot());
        End();
    }

    // ChLinkNodeFrame
    ChLinkNodeFrame frame;
    frame.Initialize(xyz[0], bodies[0]);
    Frame(frame);
    xyz[0]->SetPos(xyz[0]->GetPos() + ChVector3d(0.01, -0.02, 0.03));
    NodeRow(0);
    Frame(frame);
    frame.SetAttachPositionInBodyCoords(ChVector3d(0.1, 0.2, -0.3));
    Frame(frame);
    frame.SetAttachPositionInAbsoluteCoords(ChVector3d(0.4, -0.1, 0.2));
    Frame(frame);
    frame.SetAttachReferenceInBodyCoords(ChCoordsys<>(ChVector3d(0.05, 0.1, 0.15), QuatFromAngleAxis(0.4, ChVector3d(0, 0.6, 0.8))));
    Frame(frame);
    frame.SetAttachReferenceInAbsoluteCoords(ChCoordsys<>(ChVector3d(0.2, 0.3, 0.4), QuatFromAngleAxis(-0.6, ChVector3d(0.8, 0, 0.6))));
    Frame(frame);
    Scatter(frame, {1.5, -2, 0.25});
    Frame(frame);
    ChLinkNodeFrame frame2;
    ChVector3d at(0.9, -0.1, 0.4);
    frame2.Initialize(xyz[1], bodies[1], &at);
    Frame(frame2);

    // ChLinkNodeFrameGeneric
    ChLinkNodeFrameGeneric generic(true, false, true);
    ChVector3d at2(0.3, 1.0, -0.1);
    generic.Initialize(xyz[2], bodies[0], &at2);
    Frame(generic);
    generic.Initialize(xyz[2], bodies[1], ChCoordsys<>(ChVector3d(0.25, 1.05, -0.15), QuatFromAngleAxis(0.9, ChVector3d(0.6, 0, 0.8))));
    Frame(generic);
    Scatter(generic, {3.0, -1.0});
    Frame(generic);
    generic.SetConstrainedCoords(false, true, true);
    Frame(generic);
    Scatter(generic, {0.5, 0.75});
    Frame(generic);
    ChLinkNodeFrameGeneric generic2;
    generic2.Initialize(xyz[3], bodies[0]);
    Frame(generic2);

    // ChLinkNodeSlopeFrame
    ChLinkNodeSlopeFrame slopelink;
    slopelink.Initialize(slope, bodies[0]);
    Slope(slopelink);
    ChVector3d dir(0.2, -0.5, 0.9);
    slopelink.Initialize(slope, bodies[1], &dir);
    Slope(slopelink);
    slopelink.SetDirectionInBodyCoords(ChVector3d(1, 1, 0));
    Slope(slopelink);
    slopelink.SetDirectionInAbsoluteCoords(ChVector3d(0.3, 0.2, -0.7));
    Slope(slopelink);
    slope->SetSlope1(ChVector3d(0.5, 0.6, 0.62));
    NodeRow(4);
    Slope(slopelink);
    Scatter(slopelink, {2.5, -1.5});
    Slope(slopelink);

    // ChLinkNodeNode
    ChLinkNodeNode pair;
    pair.Initialize(xyz[0], xyz[3]);
    Pair(pair);
    Scatter(pair, {0.1, 0.2, -0.3});
    Pair(pair);

    // ChLinkNodeFace, the four Initialize overloads
    ChLinkNodeFace a;
    a.Initialize(xyz[3], xyz[0], xyz[1], xyz[2]);
    Face(a);
    a.SetAreaCoords(0.2, 0.3);
    a.SetOffset(-0.05);
    Face(a);
    Scatter(a, {1, -2, 3});
    Face(a);
    ChLinkNodeFace b;
    b.Initialize(xyz[3], rot[0], rot[1], rot[2]);
    Face(b);
    ChLinkNodeFace c;
    c.Initialize(rot[3], xyz[0], xyz[1], xyz[2]);
    Face(c);
    ChLinkNodeFace d;
    d.Initialize(rot[3], rot[0], rot[1], rot[2]);
    Scatter(d, {-0.5, 0.25, 1});
    Face(d);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/links.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/links"
"$out/links" > "$out/cpp.csv"
