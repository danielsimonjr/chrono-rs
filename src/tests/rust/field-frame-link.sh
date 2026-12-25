#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-frame-link.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: ChLinkFieldFrame of
# chrono/fea/multiphysics joining node 0 of a ChFieldDisplacement3D to a
# ChBody. Case 1 initializes at the node position, case 2 at (0.5, −1, 2);
# then the node moves to (1.3, 2.1, 2.7) and the body to (0.2, 0.4, −0.3)
# rotated 0.4 rad about (1, 2, 2)/3 (it starts at (0.1, 0.2, 0.3), rotated
# 0.3 rad about z). Node variables at offset 0, body variables at 3.
#  0, case, GetNumAffectedCoords, GetNumConstraintsBilateral, GetAttachPosition
#     (3), GetAttachReference rotation (4) after Initialize; then after the
#     move GetConstraintViolation (3), GetFrameNodeAbs position (3) and
#     rotation (4), GetFrame2Abs position and rotation
#  1, case, after LoadConstraintJacobians: IntLoadResidual_CqL with
#     L = (0.7, −1.1, 2.3) at offset 1 and c = 0.5 into R = (0.1 i, i < 9);
#     IntLoadConstraint_C with c = 0.5 into Qc = (1, 2, 3, 4) at offset 1,
#     without clamping, then with clamping at 0.01
#  2, case, IntStateScatterReactions of L = (0.7, −1.1, 2.3), GetReactionOnNode,
#     GetReactionOnBody, GetReaction1 force, GetReaction2 force,
#     IntStateGatherReactions at offset 2 into 5 zeros; IntToDescriptor with
#     L and Qc = (0.25, 0.5, 0.75) at offset 0, the right-hand sides, then
#     IntFromDescriptor into 3 zeros; ConstraintsBiReset, right-hand sides;
#     ConstraintsBiLoad_C(2), right-hand sides; ConstraintsBiLoad_Ct(2),
#     right-hand sides; ConstraintsFetch_react(0.5), GetReactionOnNode
#  3, case, SetAttachPositionInBodyCoords(0.1, 0.2, 0.3), GetAttachPosition;
#     SetAttachPositionInAbsoluteCoords(1, 1, 1), GetAttachPosition;
#     SetAttachReferenceInBodyCoords((0, 0.5, 0), 0.2 rad about x),
#     GetAttachReference (7); SetAttachReferenceInAbsoluteCoords((1, 0, 0),
#     0.6 rad about y), GetAttachReference (7); Clone and the copy
#     constructor: their GetAttachReference (7) and GetReactionOnNode (3)
#  4, case, 1 when GetConstrainedBodyFrame is the body of Initialize,
#     GetChTime after Update(0.25), the characters that ArchiveOut writes
#     into a ChArchiveOutJSON, GetReactionOnNode (3) after ArchiveIn
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/link.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include "chrono/physics/ChBody.h"
#include "chrono/fea/multiphysics/ChField.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/serialization/ChArchiveJSON.h"
// The right-hand sides of the three constraints are private members.
#define private public
#include "chrono/fea/multiphysics/ChLinkFieldNode.h"
#undef private

using namespace chrono;
using namespace chrono::fea;

void P(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void P(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
void P(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        std::cout << ',' << v(i);
}
void Rhs(ChLinkFieldFrame& l) {
    std::cout << ',' << l.m_constraint1.GetRightHandSide() << ',' << l.m_constraint2.GetRightHandSide() << ','
              << l.m_constraint3.GetRightHandSide();
}

int main() {
    std::cout << std::setprecision(17);
    for (int c : {1, 2}) {
        auto node = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1, 2, 3));
        auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
        field->AddNode(node);
        auto data = (ChFieldDataPos3D*)field->GetNodeDataPointer(node);
        data->SetPos(ChVector3d(1.1, 2.2, 2.9));
        auto body = chrono_types::make_shared<ChBody>();
        body->SetPos(ChVector3d(0.1, 0.2, 0.3));
        body->SetRot(QuatFromAngleAxis(0.3, VECT_Z));
        ChLinkFieldFrame l;
        ChVector3d at(0.5, -1, 2);
        l.Initialize(node, field, body, c == 2 ? &at : nullptr);
        std::cout << 0 << ',' << c << ',' << l.GetNumAffectedCoords() << ',' << l.GetNumConstraintsBilateral();
        P(l.GetAttachPosition());
        P(l.GetAttachReference().rot);
        data->SetPos(ChVector3d(1.3, 2.1, 2.7));
        body->SetPos(ChVector3d(0.2, 0.4, -0.3));
        body->SetRot(QuatFromAngleAxis(0.4, ChVector3d(1, 2, 2) / 3));
        P(l.GetConstraintViolation());
        P(l.GetFrameNodeAbs().GetPos());
        P(l.GetFrameNodeAbs().GetRot());
        P(l.GetFrame2Abs().GetPos());
        P(l.GetFrame2Abs().GetRot());
        std::cout << '\n';

        data->GetVariable().SetOffset(0);
        body->Variables().SetOffset(3);
        l.LoadConstraintJacobians();
        ChVectorDynamic<> L(4), R(9), Qc(4);
        L << 0, 0.7, -1.1, 2.3;
        for (int i = 0; i < 9; ++i)
            R(i) = 0.1 * i;
        l.IntLoadResidual_CqL(1, R, L, 0.5);
        Qc << 1, 2, 3, 4;
        std::cout << 1 << ',' << c;
        P(R);
        l.IntLoadConstraint_C(1, Qc, 0.5, 0, false, 0.1);
        P(Qc);
        Qc << 1, 2, 3, 4;
        l.IntLoadConstraint_C(1, Qc, 0.5, 0, true, 0.01);
        P(Qc);
        std::cout << '\n';

        ChVectorDynamic<> L3(3), Q3(3), G(5), F(3);
        L3 << 0.7, -1.1, 2.3;
        Q3 << 0.25, 0.5, 0.75;
        G.setZero();
        F.setZero();
        ChStateDelta v(9, nullptr);
        l.IntStateScatterReactions(0, L3);
        std::cout << 2 << ',' << c;
        P(l.GetReactionOnNode());
        P(l.GetReactionOnBody());
        P(l.GetReaction1().force);
        P(l.GetReaction2().force);
        l.IntStateGatherReactions(2, G);
        P(G);
        l.IntToDescriptor(0, v, R, 0, L3, Q3);
        Rhs(l);
        l.IntFromDescriptor(0, v, 0, F);
        P(F);
        l.ConstraintsBiReset();
        Rhs(l);
        l.ConstraintsBiLoad_C(2);
        Rhs(l);
        l.ConstraintsBiLoad_Ct(2);
        Rhs(l);
        l.ConstraintsFetch_react(0.5);
        P(l.GetReactionOnNode());
        std::cout << '\n';

        std::cout << 3 << ',' << c;
        l.SetAttachPositionInBodyCoords(ChVector3d(0.1, 0.2, 0.3));
        P(l.GetAttachPosition());
        l.SetAttachPositionInAbsoluteCoords(ChVector3d(1, 1, 1));
        P(l.GetAttachPosition());
        l.SetAttachReferenceInBodyCoords(ChCoordsys<>(ChVector3d(0, 0.5, 0), QuatFromAngleAxis(0.2, VECT_X)));
        P(l.GetAttachReference().pos);
        P(l.GetAttachReference().rot);
        l.SetAttachReferenceInAbsoluteCoords(ChCoordsys<>(ChVector3d(1, 0, 0), QuatFromAngleAxis(0.6, VECT_Y)));
        P(l.GetAttachReference().pos);
        P(l.GetAttachReference().rot);
        std::unique_ptr<ChLinkFieldFrame> clone(l.Clone());
        ChLinkFieldFrame copy(l);
        P(clone->GetAttachReference().pos);
        P(clone->GetAttachReference().rot);
        P(clone->GetReactionOnNode());
        P(copy.GetAttachReference().pos);
        P(copy.GetAttachReference().rot);
        P(copy.GetReactionOnNode());
        std::cout << '\n';

        l.Update(0.25, UpdateFlags::UPDATE_ALL);
        std::ostringstream text;
        ChArchiveOutJSON json(text);
        size_t before = text.str().size();
        l.ArchiveOut(json);
        std::cout << 4 << ',' << c << ',' << (l.GetConstrainedBodyFrame() == body) << ',' << l.GetChTime() << ','
                  << text.str().size() - before;
        std::istringstream source("{}");
        ChArchiveInJSON in(source);
        l.ArchiveIn(in);
        P(l.GetReactionOnNode());
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/link.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/link"
"$out/link" > "$out/cpp.csv"
