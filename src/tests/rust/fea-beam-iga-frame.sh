#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-beam-iga-frame.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from ChLinkBeamIGAFrame on a chain of three cubic ChElementBeamIGA (six control nodes,
# open uniform knots) and a ChBody, read through the constraints that InjectConstraints puts in a
# ChSystemDescriptor. Rows:
#  0, node, position (3)
#  1, element, local knots (8)
#  2, case, body position (3) and rotation (4), outlet (absolute, 7), then after the case set-up:
#     active element, NumAffectedCoords, attach reference (7), FrameBodyAbs (7), the two right-hand sides of
#     ConstraintsBiLoad_C(1), the Jacobian rows (4 nodes x 3, then the body 6, per constraint),
#     Qc of IntLoadConstraint_C(c = 1, no clamp), reactions on spline (3) and body (3) after
#     ConstraintsFetch_react(2) of multipliers 0.7 and -1.3, and IntStateGatherReactions (2)
# Case 0 initializes at the body origin, case 1 at an absolute position, case 2 sets the outlet reference in
# absolute coordinates, case 3 moves the body of case 2 and calls Update, cases 4 and 5 move the outlet in
# absolute and body coordinates and call Update.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/iga.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>
#include "chrono/fea/ChElementBeamIGA.h"
#include "chrono/fea/ChLinkBeamIGAFrame.h"
#include "chrono/physics/ChBody.h"
#include "chrono/solver/ChConstraintNgeneric.h"
#include "chrono/solver/ChSystemDescriptor.h"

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

int main() {
    std::cout << std::setprecision(17);
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    for (int i = 0; i < 6; ++i) {
        ChVector3d p(i, 0.3 * std::sin(1.0 * i), 0.1 * i * i);
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p)));
        N(0); N(i); V(p); End();
    }
    const std::vector<double> knots = {0, 0, 0, 0, 1.0 / 3, 2.0 / 3, 1, 1, 1, 1};
    std::vector<std::shared_ptr<ChElementBeamIGA>> elements;
    for (int e = 0; e < 3; ++e) {
        auto el = chrono_types::make_shared<ChElementBeamIGA>();
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> en(nodes.begin() + e, nodes.begin() + e + 4);
        std::vector<double> ek(knots.begin() + e, knots.begin() + e + 8);
        el->SetNodesGenericOrder(en, ek, 3);
        elements.push_back(el);
        N(1); N(e);
        for (double k : ek) N(k);
        End();
    }
    auto body = chrono_types::make_shared<ChBody>();
    ChLinkBeamIGAFrame link;
    auto run = [&](int c, const ChCoordsys<>& outlet) {
        ChSystemDescriptor desc;
        link.InjectConstraints(desc);
        auto& cons = desc.GetConstraints();
        auto* c2 = static_cast<ChConstraintNgeneric*>(cons[0]);
        auto* c3 = static_cast<ChConstraintNgeneric*>(cons[1]);
        N(2); N(c); V(body->GetPos()); Q(body->GetRot()); V(outlet.pos); Q(outlet.rot);
        int active = -1;
        for (int e = 0; e < 3; ++e)
            if (c2->GetVariables_N(0) == &elements[e]->GetNodes()[0]->Variables())
                active = e;
        N(active);
        N(link.GetNumAffectedCoords());
        V(link.GetAttachReference().pos); Q(link.GetAttachReference().rot);
        ChFrame<> f = link.GetFrameBodyAbs();
        V(f.GetPos()); Q(f.GetRot());
        link.ConstraintsBiReset();
        link.ConstraintsBiLoad_C(1.0, 0.0, false);
        N(c2->GetRightHandSide()); N(c3->GetRightHandSide());
        link.LoadConstraintJacobians();
        for (auto* k : {c2, c3}) {
            for (int i = 0; i < 4; ++i)
                for (int j = 0; j < 3; ++j) N(k->Get_Cq_N(i)(j));
            for (int j = 0; j < 6; ++j) N(k->Get_Cq_N(4)(j));
        }
        ChVectorDynamic<> Qc(2);
        Qc.setZero();
        link.IntLoadConstraint_C(0, Qc, 1.0, 1.0, false, 0.0);
        N(Qc(0)); N(Qc(1));
        c2->SetLagrangeMultiplier(0.7);
        c3->SetLagrangeMultiplier(-1.3);
        link.ConstraintsFetch_react(2.0);
        V(link.GetReactionOnSpline()); V(link.GetReactionOnBody());
        ChVectorDynamic<> L(2);
        link.IntStateGatherReactions(0, L);
        N(L(0)); N(L(1));
        End();
    };
    body->SetPos(ChVector3d(1.2, 0.5, 0.3));
    body->SetRot(QuatFromAngleAxis(0.4, ChVector3d(0.3, 0.5, 0.8).GetNormalized()));
    link.Initialize(elements, body);
    run(0, ChCoordsys<>(body->GetPos(), QUNIT));
    ChVector3d p1(3.7, 0.2, 1.0);
    link.Initialize(elements, body, &p1);
    run(1, ChCoordsys<>(p1, QUNIT));
    ChCoordsys<> o2(ChVector3d(2.4, 0.1, 0.9), QuatFromAngleAxis(-0.7, ChVector3d(0.2, -0.9, 0.4).GetNormalized()));
    link.SetAttachReferenceInAbsoluteCoords(o2);
    run(2, o2);
    body->SetPos(ChVector3d(0.1, -0.3, -0.2));
    link.Update(0.0, UpdateFlags::UPDATE_ALL);
    run(3, ChCoordsys<>(link.GetFrameBodyAbs().GetPos(), link.GetFrameBodyAbs().GetRot()));
    link.SetAttachPositionInAbsoluteCoords(ChVector3d(4.5, -0.2, 2.0));
    link.Update(0.0, UpdateFlags::UPDATE_ALL);
    run(4, ChCoordsys<>(link.GetFrameBodyAbs().GetPos(), link.GetFrameBodyAbs().GetRot()));
    link.SetAttachPositionInBodyCoords(ChVector3d(2.0, 0.3, 0.6));
    link.Update(0.0, UpdateFlags::UPDATE_ALL);
    run(5, ChCoordsys<>(link.GetFrameBodyAbs().GetPos(), link.GetFrameBodyAbs().GetRot()));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/iga.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/iga"
"$out/iga" > "$out/cpp.csv"
