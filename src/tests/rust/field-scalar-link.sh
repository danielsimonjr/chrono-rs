#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-scalar-link.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: the constraint terms of
# ChLinkField and ChLinkFieldField of chrono/fea/multiphysics outside of a
# system. Node 0 and node 1 have State = 1.5, -0.75 and StateDt = 2.25, 0.5
# in a ChFieldTemperature (first order, constrained at the StateDt level)
# and in a ChFieldScalar (constrained at the State level). The offset is
# ChFunctionRamp(0.375, -1.25), the time 0.7 set with Update.
# One row per link and field choice:
#   link (1 ChLinkField on node 0, 2 ChLinkFieldField on nodes 0 and 1),
#   field of the first node, field of the second node (1 temperature,
#   2 scalar; equal for link 1), GetChTime, GetConstraintViolation, then
#   IntLoadConstraint_C into Qc = (1, 2, 3) at offset 1 with c 3, c_vel 5:
#   Qc unclamped [3] and with do_clamp and recovery_clamp 0.125 [3],
#   IntLoadConstraint_Ct into the same Qc [3], the right-hand side
#   after SetRightHandSide(9) and ConstraintsBiReset, after
#   ConstraintsBiLoad_C(2, 0.1, true), after ConstraintsBiLoad_Ct(3),
#   GetFrame1Abs (3 + 4) and GetFrame2Abs (3 + 4), then with the reaction
#   0.625 of IntStateScatterReactions: the characters that ArchiveOut
#   writes into a ChArchiveOutJSON and GetReaction1 x after ArchiveIn into
#   a link with reaction -8, then with the reaction 0.625
#   GetReactionOnNode of link 1 and GetReactionOnNode1 of link 2.
# After each of them the exchange with the solver of the same link:
#   10 + link, the two fields, GetNumAffectedCoords,
#   GetNumConstraintsBilateral, then with ChFunctionSine(0.5, 1.5, 0.25,
#   0.125) as offset GetConstraintViolation, IntLoadConstraint_C and
#   IntLoadConstraint_Ct into zero with c 3 and c_vel 5;
#   IntLoadResidual_CqL into R = (1, 2, 3, 4) with node 0 at offset 2 and
#   node 1 at offset 1, multiplier 0.75 and c 2 [4], before and after
#   LoadConstraintJacobians and with node 0 fixed; IntStateScatterReactions
#   of -1.5 and IntStateGatherReactions into (7, 7) at offset 1 [2]; the
#   multiplier and the right-hand side after IntToDescriptor of 0.5 and
#   0.25, IntFromDescriptor into (7, 7) at offset 1 [2]; after
#   ConstraintsFetch_react(3) GetReaction1 x, GetReaction2 x,
#   GetReactionOnNode (GetReactionOnNode1) and GetReactionOnNode2 (0 for
#   link 1); 1 when the link holds a node, 1 when its Clone holds one, the
#   offset of the clone at 0.7 and its reaction.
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
#include "chrono/fea/multiphysics/ChField.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChBody.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/serialization/ChArchiveJSON.h"
// The constraint of each link is a private member.
#define private public
#include "chrono/fea/multiphysics/ChLinkFieldNode.h"
#undef private

using namespace chrono;
using namespace chrono::fea;

void P(const ChFrame<>& f) {
    std::cout << ',' << f.GetPos().x() << ',' << f.GetPos().y() << ',' << f.GetPos().z() << ',' << f.GetRot().e0()
              << ',' << f.GetRot().e1() << ',' << f.GetRot().e2() << ',' << f.GetRot().e3();
}
void P(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        std::cout << ',' << v(i);
}
double OnNode(const ChLinkField& l) {
    return l.GetReactionOnNode();
}
double OnNode(const ChLinkFieldField& l) {
    return l.GetReactionOnNode1();
}
template <class L>
void Row(int kind, int f1, int f2, L& l, L& other) {
    l.SetOffset(chrono_types::make_shared<ChFunctionRamp>(0.375, -1.25));
    l.Update(0.7, UpdateFlags::UPDATE_ALL);
    std::cout << kind << ',' << f1 << ',' << f2 << ',' << l.GetChTime();
    P(l.GetConstraintViolation());
    ChVectorDynamic<> Qc(3);
    Qc << 1, 2, 3;
    l.IntLoadConstraint_C(1, Qc, 3, 5, false, 0.125);
    P(Qc);
    Qc << 1, 2, 3;
    l.IntLoadConstraint_C(1, Qc, 3, 5, true, 0.125);
    P(Qc);
    Qc << 1, 2, 3;
    l.IntLoadConstraint_Ct(1, Qc, 3, 5);
    P(Qc);
    l.m_constraint1.SetRightHandSide(9);
    l.ConstraintsBiReset();
    std::cout << ',' << l.m_constraint1.GetRightHandSide();
    l.ConstraintsBiLoad_C(2, 0.1, true);
    std::cout << ',' << l.m_constraint1.GetRightHandSide();
    l.ConstraintsBiLoad_Ct(3);
    std::cout << ',' << l.m_constraint1.GetRightHandSide();
    P(l.GetFrame1Abs());
    P(l.GetFrame2Abs());
    ChVectorDynamic<> R(1);
    R << 0.625;
    l.IntStateScatterReactions(0, R);
    R << -8;
    other.IntStateScatterReactions(0, R);
    std::ostringstream text;
    ChArchiveOutJSON json(text);
    size_t before = text.str().size();
    l.ArchiveOut(json);
    std::cout << ',' << text.str().size() - before;
    std::istringstream source("{}");
    ChArchiveInJSON in(source);
    other.ArchiveIn(in);
    std::cout << ',' << other.GetReaction1().force.x() << ',' << OnNode(l) << '\n';
}

const ChNodeFEAbase* First(const ChLinkField& l) {
    return l.m_node.get();
}
const ChNodeFEAbase* First(const ChLinkFieldField& l) {
    return l.m_node1.get();
}
double Second(const ChLinkField&) {
    return 0;
}
double Second(const ChLinkFieldField& l) {
    return l.GetReactionOnNode2();
}
// The solver exchange of the same link, on fields with offsets.
template <class L>
void Solver(int kind, int f1, int f2, L& l, ChFieldDataState* first, ChFieldDataState* second) {
    std::cout << 10 + kind << ',' << f1 << ',' << f2 << ',' << l.GetNumAffectedCoords() << ',' << l.GetNumConstraintsBilateral();
    l.SetOffset(chrono_types::make_shared<ChFunctionSine>(0.5, 1.5, 0.25, 0.125));
    l.Update(0.7, UpdateFlags::UPDATE_ALL);
    P(l.GetConstraintViolation());
    ChVectorDynamic<> Q(1);
    Q << 0;
    l.IntLoadConstraint_C(0, Q, 3, 5, false, 0);
    P(Q);
    Q << 0;
    l.IntLoadConstraint_Ct(0, Q, 3, 5);
    P(Q);
    first->GetVariable().SetOffset(2);
    second->GetVariable().SetOffset(1);
    ChVectorDynamic<> lam(2), R(4);
    lam << 9, 0.75;
    for (int step = 0; step < 3; ++step) {
        // Before the Jacobians are loaded, after it, and with node 0 fixed.
        if (step == 1)
            l.LoadConstraintJacobians();
        if (step == 2)
            first->SetFixed(true);
        R << 1, 2, 3, 4;
        l.IntLoadResidual_CqL(1, R, lam, 2);
        P(R);
    }
    first->SetFixed(false);
    ChVectorDynamic<> G(2), Qc(2);
    lam << 9, -1.5;
    G << 7, 7;
    Qc << 8, 0.25;
    l.IntStateScatterReactions(1, lam);
    l.IntStateGatherReactions(1, G);
    P(G);
    lam << 9, 0.5;
    ChStateDelta v(4, nullptr);
    l.IntToDescriptor(0, v, R, 1, lam, Qc);
    std::cout << ',' << l.m_constraint1.GetLagrangeMultiplier() << ',' << l.m_constraint1.GetRightHandSide();
    G << 7, 7;
    l.IntFromDescriptor(0, v, 1, G);
    P(G);
    l.ConstraintsFetch_react(3);
    std::cout << ',' << l.GetReaction1().force.x() << ',' << l.GetReaction2().force.x() << ',' << OnNode(l) << ',' << Second(l);
    // The copy keeps the offset and the reaction, not the node.
    std::unique_ptr<L> copy(l.Clone());
    std::cout << ',' << (First(l) != nullptr) << ',' << (First(*copy) != nullptr) << ',' << copy->offset_function->GetVal(0.7)
              << ',' << copy->GetReaction1().force.x() << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    std::shared_ptr<ChNodeFEAbase> nodes[2] = {chrono_types::make_shared<ChNodeFEAfieldXYZ>(),
                                               chrono_types::make_shared<ChNodeFEAfieldXYZ>()};
    std::shared_ptr<ChFieldBase> fields[2] = {chrono_types::make_shared<ChFieldTemperature>(),
                                              chrono_types::make_shared<ChFieldScalar>()};
    for (auto& f : fields)
        for (int n = 0; n < 2; ++n) {
            f->AddNode(nodes[n]);
            f->GetNodeDataPointer(nodes[n])->State()(0) = n ? -0.75 : 1.5;
            f->GetNodeDataPointer(nodes[n])->StateDt()(0) = n ? 0.5 : 2.25;
        }
    for (int f = 0; f < 2; ++f) {
        ChLinkField l, other;
        l.Initialize(nodes[0], fields[f]);
        Row(1, f + 1, f + 1, l, other);
        Solver(1, f + 1, f + 1, l, fields[f]->GetNodeDataPointer(nodes[0]), fields[f]->GetNodeDataPointer(nodes[1]));
    }
    for (int f = 0; f < 2; ++f)
        for (int g = 0; g < 2; ++g) {
            ChLinkFieldField l, other;
            l.Initialize(nodes[0], fields[f], nodes[1], fields[g]);
            Row(2, f + 1, g + 1, l, other);
            Solver(2, f + 1, g + 1, l, fields[f]->GetNodeDataPointer(nodes[0]), fields[g]->GetNodeDataPointer(nodes[1]));
        }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/link.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/link"
"$out/link" > "$out/cpp.csv"
