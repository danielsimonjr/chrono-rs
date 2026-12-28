#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-contactables.sh BUILD OUT (shared Chrono_core with FEA multiphysics)
# Headerless cpp.csv from the contactable proxies of ChContactSurfaceNodeCloud.h,
# ChContactSurfaceSegmentSet.h and ChContactSurfaceMesh.h. Each row starts with
# proxy, kind and index; proxy 0..8 is node xyz, node xyzrot, node field,
# segment xyz, segment xyzrot, triangle xyz, triangle xyzrot, triangle field and
# a degenerate triangle xyz. Kinds:
#  0: type, pos coords, vel coords, mass, active, tuple sizes (3), frame (7), pos block, vel block
#  1: incremented pos state (from the pos block and a fixed dw)
#  2 (index = point): u, v (triangles) or u (segments), contact point, point speed
#     from the state, absolute point speed, residual R (80), Q (offset 2, 22 wide),
#     Jacobian N U V rows (18 wide each) with second = index odd
#  3 (triangles): loadable pos and vel coords, field coords, sub blocks with offset,
#     size and active for three blocks, variables, pos block at offset 1 (22),
#     vel block at offset 1 (19), state increment at offsets 1 and 2 (22)
#  4 (triangles, index = U V pair): Qi (18), det J, normal, triangle integration
#  5 (proxy 9): the contact plane of the Jacobians, row by row
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/contactables.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChContactSurfaceSegmentSet.h"
#include "chrono/fea/multiphysics/ChField.h"
#include "chrono/solver/ChConstraintTuple.h"

using namespace chrono;
using namespace chrono::fea;

const int NSYS = 80;

void Row(int proxy, int kind, int index) { std::cout << proxy << ',' << kind << ',' << index; }
void V(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void N(double x) { std::cout << ',' << x; }
void Vec(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        N(v(i));
}

ChRowVectorDynamic<> Cq(ChConstraintTuple* t, int nvars, int i) {
    if (nvars == 1) {
        if (auto p = dynamic_cast<ChConstraintTuple_1vars<3>*>(t)) return p->Cq1();
        return static_cast<ChConstraintTuple_1vars<6>*>(t)->Cq1();
    }
    if (nvars == 2) {
        if (auto p = dynamic_cast<ChConstraintTuple_2vars<3, 3>*>(t)) return i == 0 ? ChRowVectorDynamic<>(p->Cq1()) : ChRowVectorDynamic<>(p->Cq2());
        auto p = static_cast<ChConstraintTuple_2vars<6, 6>*>(t);
        return i == 0 ? ChRowVectorDynamic<>(p->Cq1()) : ChRowVectorDynamic<>(p->Cq2());
    }
    if (auto p = dynamic_cast<ChConstraintTuple_3vars<3, 3, 3>*>(t))
        return i == 0 ? ChRowVectorDynamic<>(p->Cq1()) : i == 1 ? ChRowVectorDynamic<>(p->Cq2()) : ChRowVectorDynamic<>(p->Cq3());
    auto p = static_cast<ChConstraintTuple_3vars<6, 6, 6>*>(t);
    return i == 0 ? ChRowVectorDynamic<>(p->Cq1()) : i == 1 ? ChRowVectorDynamic<>(p->Cq2()) : ChRowVectorDynamic<>(p->Cq3());
}

int Vars(ChContactable::Type t) {
    switch (t) {
        case ChContactable::Type::TWO_33:
        case ChContactable::Type::TWO_66:
            return 2;
        case ChContactable::Type::THREE_333:
        case ChContactable::Type::THREE_666:
            return 3;
        default:
            return 1;
    }
}

const std::vector<ChVector3d> points{{0.31, 0.27, 0.42}, {-0.45, 0.6, -0.2}, {1.3, -0.4, 0.05}, {0.1, 1.2, 0.9}};

void Contactable(int proxy, ChContactable& c, int nvars) {
    int npos = c.GetContactableNumCoordsPosLevel(), nvel = c.GetContactableNumCoordsVelLevel();
    ChState x(npos, nullptr);
    x.setZero(x.size(), nullptr);
    ChStateDelta w(nvel, nullptr);
    w.setZero(w.size(), nullptr);
    c.ContactableGetStateBlockPosLevel(x);
    c.ContactableGetStateBlockVelLevel(w);
    auto tuple = std::unique_ptr<ChConstraintTuple>(c.CreateConstraintTuple());
    Row(proxy, 0, 0);
    N((int)c.GetContactableType());
    N(npos);
    N(nvel);
    N(c.GetContactableMass());
    N(c.IsContactActive());
    for (int i = 0; i < 3; ++i)
        N(i < nvars ? Cq(tuple.get(), nvars, i).size() : 0);
    auto frame = c.GetCollisionModelFrame();
    V(frame.GetPos());
    auto q = frame.GetRot();
    N(q.e0()); N(q.e1()); N(q.e2()); N(q.e3());
    Vec(x);
    Vec(w);
    std::cout << '\n';
    ChStateDelta dw(nvel, nullptr);
    for (int i = 0; i < nvel; ++i)
        dw(i) = 0.01 * (i + 1) * (i % 2 ? -1 : 1);
    ChState xn(npos, nullptr);
    xn.setZero(xn.size(), nullptr);
    c.ContactableIncrementState(x, dw, xn);
    Row(proxy, 1, 0);
    Vec(xn);
    std::cout << '\n';
    ChStateDelta wn(nvel, nullptr);
    for (int i = 0; i < nvel; ++i)
        wn(i) = w(i) + 0.05 * (i + 2) * (i % 3 ? 1 : -1);
    ChMatrix33<> plane(QuatFromAngleAxis(0.7, ChVector3d(0.3, -0.5, 0.8).GetNormalized()));
    for (int ip = 0; ip < (int)points.size(); ++ip) {
        const auto& p = points[ip];
        Row(proxy, 2, ip);
        if (auto t = dynamic_cast<ChContactTriangleXYZ*>(&c)) {
            double u, v;
            t->ComputeUVfromP(p, u, v);
            N(u); N(v);
        } else if (auto t = dynamic_cast<ChContactTriangleXYZRot*>(&c)) {
            double u, v;
            t->ComputeUVfromP(p, u, v);
            N(u); N(v);
        } else if (auto t = dynamic_cast<ChContactTriangleFieldXYZ*>(&c)) {
            double u, v;
            t->ComputeUVfromP(p, u, v);
            N(u); N(v);
        } else if (auto s = dynamic_cast<ChContactSegmentXYZ*>(&c)) {
            N(s->ComputeUfromP(p)); N(0);
        } else if (auto s = dynamic_cast<ChContactSegmentXYZRot*>(&c)) {
            N(s->ComputeUfromP(p)); N(0);
        } else {
            N(0); N(0);
        }
        V(c.GetContactPoint(p, xn));
        V(c.GetContactPointSpeed(p, xn, wn));
        V(c.GetContactPointSpeed(p));
        ChVector3d F(1.5 - ip, -2 + 0.5 * ip, 0.7);
        ChVector3d T = ip == 0 ? VNULL : ChVector3d(0.3, 0.2 * ip, -0.4);
        ChVectorDynamic<> R(NSYS);
        R.setZero();
        c.ContactForceLoadResidual_F(F, T, p, R);
        Vec(R);
        ChVectorDynamic<> Q(22);
        Q.setZero();
        c.ContactComputeQ(F, T, p, xn, Q, 2);
        Vec(Q);
        auto tn = std::unique_ptr<ChConstraintTuple>(c.CreateConstraintTuple());
        auto tu = std::unique_ptr<ChConstraintTuple>(c.CreateConstraintTuple());
        auto tv = std::unique_ptr<ChConstraintTuple>(c.CreateConstraintTuple());
        c.ComputeJacobianForContactPart(p, plane, tn.get(), tu.get(), tv.get(), ip % 2 == 1);
        for (auto* t : {tn.get(), tu.get(), tv.get()}) {
            int written = 0;
            for (int i = 0; i < nvars; ++i) {
                auto r = Cq(t, nvars, i);
                for (int j = 0; j < r.size(); ++j, ++written)
                    N(r(j));
            }
            for (; written < 18; ++written)
                N(0);
        }
        std::cout << '\n';
    }
}

void Loadable(int proxy, ChLoadableUV& l) {
    Row(proxy, 3, 0);
    int npos = l.GetLoadableNumCoordsPosLevel(), nvel = l.GetLoadableNumCoordsVelLevel();
    N(npos); N(nvel);
    N(l.GetNumFieldCoords());
    N(l.GetNumSubBlocks());
    for (unsigned int b = 0; b < 3; ++b) {
        N(l.GetSubBlockOffset(b)); N(l.GetSubBlockSize(b)); N(l.IsSubBlockActive(b));
    }
    std::vector<ChVariables*> vars;
    l.LoadableGetVariables(vars);
    N(vars.size());
    ChState x(22, nullptr);
    x.setZero(x.size(), nullptr);
    l.LoadableGetStateBlockPosLevel(1, x);
    Vec(x);
    ChStateDelta w(19, nullptr);
    w.setZero(w.size(), nullptr);
    l.LoadableGetStateBlockVelLevel(1, w);
    Vec(w);
    ChStateDelta dv(20, nullptr);
    for (int i = 0; i < 20; ++i)
        dv(i) = 0.02 * (i + 1) * (i % 2 ? 1 : -1);
    ChState xn(22, nullptr);
    xn.setZero(xn.size(), nullptr);
    l.LoadableStateIncrement(1, xn, x, 2, dv);
    Vec(xn);
    std::cout << '\n';
    const double uv[3][2] = {{0.2, 0.3}, {0.6, 0.1}, {-0.1, 0.5}};
    for (int k = 0; k < 3; ++k) {
        ChVectorDynamic<> F(l.GetNumFieldCoords());
        for (int i = 0; i < F.size(); ++i)
            F(i) = 1.25 * (i + 1) - 3.5 + k;
        ChVectorDynamic<> Qi(18);
        Qi.setZero();
        double detJ = 0;
        l.ComputeNF(uv[k][0], uv[k][1], Qi, detJ, F, nullptr, nullptr);
        Row(proxy, 4, k);
        Vec(Qi);
        N(detJ);
        V(l.ComputeNormal(uv[k][0], uv[k][1]));
        N(l.IsTriangleIntegrationNeeded());
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d pos[3] = {{0.1, -0.2, 0.3}, {1.2, 0.1, 0.4}, {0.3, 1.1, 0.8}};
    const ChVector3d vel[3] = {{0.5, -0.25, 1.0}, {-0.75, 0.4, 0.2}, {0.3, 0.9, -0.6}};
    std::vector<std::shared_ptr<ChNodeFEAxyz>> xyz;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> rot;
    auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
    std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> fnodes;
    const unsigned int ox[3] = {2, 9, 20}, ow[3] = {1, 7, 15};
    for (int i = 0; i < 3; ++i) {
        auto n = chrono_types::make_shared<ChNodeFEAxyz>(pos[i]);
        n->SetPosDt(vel[i]);
        n->NodeSetOffsetPosLevel(ox[i]);
        n->NodeSetOffsetVelLevel(ow[i]);
        n->SetFixed(i == 2);
        xyz.push_back(n);
        auto r = chrono_types::make_shared<ChNodeFEAxyzrot>(
            ChFrame<>(pos[i] + ChVector3d(0.05 * i, -0.1, 0.2), QuatFromAngleAxis(0.4 + 0.3 * i, ChVector3d(1, 2 - i, 0.5 * i).GetNormalized())));
        r->SetPosDt(vel[i] * 0.5);
        r->SetAngVelLocal(ChVector3d(0.2 * i - 0.3, 0.7, -0.4 + 0.1 * i));
        r->NodeSetOffsetPosLevel(30 + 10 * i);
        r->NodeSetOffsetVelLevel(25 + 9 * i);
        r->SetFixed(i == 1);
        rot.push_back(r);
        auto f = chrono_types::make_shared<ChNodeFEAfieldXYZ>();
        field->AddNode(f);
        auto& d = field->NodeData(f);
        d.SetPos(pos[i] * 1.5 + ChVector3d(0, 0.2 * i, -0.1));
        d.SetPosDt(vel[i] * -0.8);
        d.DataSetOffsetPosLevel(60 + 4 * i);
        d.DataSetOffsetVelLevel(52 + 4 * i);
        d.SetFixed(i == 0);
        fnodes.push_back(f);
    }
    auto line = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(2.5, 0.0, 0.0));
    line->NodeSetOffsetPosLevel(74);
    line->NodeSetOffsetVelLevel(66);
    ChContactNodeXYZ n0(xyz[0].get());
    ChContactNodeXYZRot n1(rot[0].get());
    ChContactNodeFieldXYZ n2(&field->NodeData(fnodes[1]));
    ChContactSegmentXYZ s3(xyz[0], xyz[1]);
    ChContactSegmentXYZRot s4(rot[0], rot[1]);
    ChContactTriangleXYZ t5(xyz[0], xyz[1], xyz[2]);
    ChContactTriangleXYZRot t6(rot[0], rot[1], rot[2]);
    ChContactTriangleFieldXYZ t7(fnodes[0], fnodes[1], fnodes[2], field);
    // Collinear vertices: PointTrianglePlaneDistance leaves u = v = -1.
    auto mid = chrono_types::make_shared<ChNodeFEAxyz>((xyz[0]->GetPos() + line->GetPos()) * 0.5);
    mid->NodeSetOffsetPosLevel(77);
    mid->NodeSetOffsetVelLevel(69);
    ChContactTriangleXYZ t8(xyz[0], mid, line);
    ChMatrix33<> plane(QuatFromAngleAxis(0.7, ChVector3d(0.3, -0.5, 0.8).GetNormalized()));
    Row(9, 5, 0);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            N(plane(i, j));
    std::cout << '\n';
    Contactable(0, n0, 1);
    Contactable(1, n1, 1);
    Contactable(2, n2, 1);
    Contactable(3, s3, 2);
    Contactable(4, s4, 2);
    Contactable(5, t5, 3);
    Contactable(6, t6, 3);
    Contactable(7, t7, 3);
    Contactable(8, t8, 3);
    Loadable(5, t5);
    Loadable(6, t6);
    Loadable(7, t7);
    Loadable(8, t8);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$out/contactables.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/contactables"
"$out/contactables" > "$out/cpp.csv"
