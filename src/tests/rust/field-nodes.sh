#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-nodes.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: ChField and its ChFieldData on
# three ChNodeFEAfieldXYZ nodes at (1,2,3), (4,5,6), (7,8,9), the second one
# fixed, for the fields 1 ChFieldScalar, 2 ChFieldVector, 3
# ChFieldTemperature, 4 ChFieldElectricPotential, 5 ChFieldDisplacement3D
# and 6 ChField<ChFieldDataGeneric<2>>. Node k (0, 1, 2) starts with State
# = 10 k + j + 0.5, StateDt = −(10 k + j)/4 and Load = k + j/10 for its
# coordinates j; a displacement node also has acceleration 3 k − j, mass
# 1.5 + k, and starts at its reference position (printed before the
# states are set). The field has SetOffset_x(2) and SetOffset_w(1), then
# Setup. The class keeps its nodes in an unordered map, so each vector is
# printed node by node at the offsets of that node (DataGetOffset*), and
# each input vector is built over the free nodes in the same way (a fixed
# node shares its offset with a free node).
#  0, field, GetNumNodes, GetNumFieldCoordsPosLevel, GetNumFieldCoordsVelLevel,
#     IsFirstOrderField, GetNumCoordsPosLevel, GetNumCoordsVelLevel
#  1, field, node, IsFixed, DataGetOffsetPosLevel − 2, DataGetOffsetVelLevel − 1
#  2, field, op, node, values of the node (n coordinates)
#     op 0 reference start position (displacement), 1 IntStateGather x,
#     2 IntStateGather v, 3 State after IntStateScatter (x = 100 + 10 k + j),
#     4 StateDt after it (v = 200 + 10 k + j), 5 IntStateGatherAcceleration,
#     6 acceleration after IntStateScatterAcceleration (a = 300 + 10 k + j,
#     read back by a second gather), 7 IntStateIncrement x_new (x = 10 k + j,
#     Dv = 0.5 − j), 8 IntStateGetIncrement Dv (x_new = 3 k j, x = k − j),
#     9 IntLoadResidual_F (c = 2.5) at offset 1, 10 IntLoadResidual_Mv
#     (w = 1 + k + j, c = −1.5), 11 IntLoadLumpedMass_Md (c = 3),
#     12 variables state and 13 force after IntToDescriptor (v = 7 k + j,
#     R = −k − j), 14 IntFromDescriptor, 15 Vpos (displacement),
#     16 _dummy_ and T or V (first order), all after the scatter
#     Ops 1, 2, 5, 7 to 14 list the free nodes only.
#  3, field, op, value: 0 the time that IntStateGather returns before the
#     scatter, 1 the time after IntStateScatter(T = 1.25), 2 the entries of
#     the gathered x and v left at −1, 3 the lumping error, 4 GetNumNodes
#     after RemoveNode of node 1, 5 IsNodeAdded(node 1) after it, 6 the
#     iterator count and 7 the sum of all states over the iterator, both
#     after the removal
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/nodes.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/multiphysics/ChField.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"

using namespace chrono;
using namespace chrono::fea;

using Nodes = std::array<std::shared_ptr<ChNodeFEAfieldXYZ>, 3>;

void Values(int field, int op, int k, const ChVectorDynamic<>& vec, unsigned int off, unsigned int n) {
    std::cout << 2 << ',' << field << ',' << op << ',' << k;
    for (unsigned int j = 0; j < n; ++j)
        std::cout << ',' << vec(off + j);
    std::cout << '\n';
}

void Values(int field, int op, int k, ChVectorRef vec) {
    std::cout << 2 << ',' << field << ',' << op << ',' << k;
    for (int j = 0; j < vec.size(); ++j)
        std::cout << ',' << vec(j);
    std::cout << '\n';
}

template <class F>
void Run(int field, Nodes& nodes) {
    F f;
    for (auto& n : nodes)
        f.AddNode(n);
    const unsigned int n = f.GetNumFieldCoordsPosLevel();
    auto data = [&](int k) { return f.GetNodeDataPointer(nodes[k]); };
    auto pos3d = [&](int k) { return dynamic_cast<ChFieldDataPos3D*>(data(k)); };
    for (int k = 0; k < 3; ++k) {
        if (pos3d(k))
            Values(field, 0, k, data(k)->State());
        for (unsigned int j = 0; j < n; ++j) {
            data(k)->State()(j) = 10 * k + j + 0.5;
            data(k)->StateDt()(j) = -(10.0 * k + j) / 4;
            data(k)->Load()(j) = k + j / 10.0;
        }
        if (auto p = pos3d(k)) {
            p->SetPosDt2(ChVector3d(3 * k, 3 * k - 1, 3 * k - 2));
            static_cast<ChVariablesNode&>(p->GetVariable()).SetNodeMass(1.5 + k);
        }
    }
    data(1)->SetFixed(true);
    f.SetOffset_x(2);
    f.SetOffset_w(1);
    f.Setup();
    std::cout << 0 << ',' << field << ',' << f.GetNumNodes() << ',' << f.GetNumFieldCoordsPosLevel() << ','
              << f.GetNumFieldCoordsVelLevel() << ',' << f.IsFirstOrderField() << ',' << f.GetNumCoordsPosLevel() << ','
              << f.GetNumCoordsVelLevel() << '\n';
    for (int k = 0; k < 3; ++k)
        std::cout << 1 << ',' << field << ',' << k << ',' << data(k)->IsFixed() << ','
                  << data(k)->DataGetOffsetPosLevel() - 2 << ',' << data(k)->DataGetOffsetVelLevel() - 1 << '\n';
    const unsigned int nx = 2 + f.GetNumCoordsPosLevel() + 2, nv = 1 + f.GetNumCoordsVelLevel() + 2;
    auto ox = [&](int k) { return data(k)->DataGetOffsetPosLevel(); };
    auto ov = [&](int k) { return data(k)->DataGetOffsetVelLevel(); };
    auto free = [&](int k) { return !data(k)->IsFixed(); };
    // Gather.
    ChState x(nx, nullptr);
    ChStateDelta v(nv, nullptr);
    x.setConstant(-1);
    v.setConstant(-1);
    double T = 99;
    f.IntStateGather(2, x, 1, v, T);
    std::cout << 3 << ',' << field << ',' << 0 << ',' << T << '\n';
    int untouched = 0;
    for (unsigned int i = 0; i < nx; ++i)
        untouched += x(i) == -1;
    for (unsigned int i = 0; i < nv; ++i)
        untouched += v(i) == -1;
    std::cout << 3 << ',' << field << ',' << 2 << ',' << untouched << '\n';
    for (int k = 0; k < 3; ++k)
        if (free(k)) {
            Values(field, 1, k, x, ox(k), n);
            Values(field, 2, k, v, ov(k), n);
        }
    // Scatter.
    for (int k = 0; k < 3; ++k)
        if (free(k))
            for (unsigned int j = 0; j < n; ++j) {
            x(ox(k) + j) = 100 + 10 * k + j;
            v(ov(k) + j) = 200 + 10 * k + j;
        }
    f.IntStateScatter(2, x, 1, v, 1.25, UpdateFlags::UPDATE_ALL);
    std::cout << 3 << ',' << field << ',' << 1 << ',' << f.GetChTime() << '\n';
    for (int k = 0; k < 3; ++k) {
        Values(field, 3, k, data(k)->State());
        Values(field, 4, k, data(k)->StateDt());
    }
    // Accelerations.
    ChStateDelta a(nv, nullptr);
    a.setConstant(-1);
    f.IntStateGatherAcceleration(1, a);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 5, k, a, ov(k), n);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            for (unsigned int j = 0; j < n; ++j)
            a(ov(k) + j) = 300 + 10 * k + j;
    f.IntStateScatterAcceleration(1, a);
    a.setConstant(-1);
    f.IntStateGatherAcceleration(1, a);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 6, k, a, ov(k), n);
    // Increments.
    ChState xa(nx, nullptr), xn(nx, nullptr);
    ChStateDelta dv(nv, nullptr);
    xa.setConstant(0);
    xn.setConstant(0);
    dv.setConstant(0);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            for (unsigned int j = 0; j < n; ++j) {
            xa(ox(k) + j) = 10 * k + j;
            dv(ov(k) + j) = 0.5 - j;
        }
    f.IntStateIncrement(2, xn, xa, 1, dv);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 7, k, xn, ox(k), n);
    dv.setConstant(0);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            for (unsigned int j = 0; j < n; ++j) {
            xn(ox(k) + j) = 3.0 * k * j;
            xa(ox(k) + j) = k - (double)j;
        }
    f.IntStateGetIncrement(2, xn, xa, 1, dv);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 8, k, dv, ov(k), n);
    // Residuals and masses.
    ChVectorDynamic<> R(nv), w(nv), Md(nv);
    R.setZero();
    f.IntLoadResidual_F(1, R, 2.5);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 9, k, R, ov(k), n);
    R.setZero();
    w.setZero();
    for (int k = 0; k < 3; ++k)
        if (free(k))
            for (unsigned int j = 0; j < n; ++j)
            w(ov(k) + j) = 1 + k + j;
    f.IntLoadResidual_Mv(1, R, w, -1.5);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 10, k, R, ov(k), n);
    Md.setZero();
    double err = 0;
    f.IntLoadLumpedMass_Md(1, Md, err, 3);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 11, k, Md, ov(k), n);
    std::cout << 3 << ',' << field << ',' << 3 << ',' << err << '\n';
    // Descriptor.
    ChStateDelta vd(nv, nullptr);
    ChVectorDynamic<> Rd(nv), L, Qc;
    vd.setConstant(0);
    Rd.setZero();
    for (int k = 0; k < 3; ++k)
        if (free(k))
            for (unsigned int j = 0; j < n; ++j) {
            vd(ov(k) + j) = 7 * k + j;
            Rd(ov(k) + j) = -k - (double)j;
        }
    f.IntToDescriptor(1, vd, Rd, 0, L, Qc);
    for (int k = 0; k < 3; ++k)
        if (free(k)) {
            ChVectorDynamic<> q = data(k)->GetVariable().State();
            ChVectorDynamic<> fq = data(k)->GetVariable().Force();
            Values(field, 12, k, q, 0, n);
            Values(field, 13, k, fq, 0, n);
        }
    vd.setConstant(0);
    f.IntFromDescriptor(1, vd, 0, L);
    for (int k = 0; k < 3; ++k)
        if (free(k))
            Values(field, 14, k, vd, ov(k), n);
    for (int k = 0; k < 3; ++k) {
        if (auto p = pos3d(k)) {
            ChVector3d vp = p->Vpos();
            std::cout << 2 << ',' << field << ',' << 15 << ',' << k << ',' << vp.x() << ',' << vp.y() << ','
                      << vp.z() << '\n';
        }
        if (auto t = dynamic_cast<ChFieldDataTemperature*>(data(k)))
            std::cout << 2 << ',' << field << ',' << 16 << ',' << k << ',' << t->_dummy_() << ',' << t->T() << '\n';
        if (auto e = dynamic_cast<ChFieldDataElectricPotential*>(data(k)))
            std::cout << 2 << ',' << field << ',' << 16 << ',' << k << ',' << e->_dummy_() << ',' << e->V() << '\n';
    }
    // Removal and iteration.
    f.RemoveNode(nodes[1]);
    std::cout << 3 << ',' << field << ',' << 4 << ',' << f.GetNumNodes() << '\n';
    std::cout << 3 << ',' << field << ',' << 5 << ',' << f.IsNodeAdded(nodes[1]) << '\n';
    int count = 0;
    double sum = 0;
    for (auto it = f.CreateIteratorOnNodes(); !it->is_end(); it->next()) {
        ++count;
        sum += it->get().second.State().sum();
    }
    std::cout << 3 << ',' << field << ',' << 6 << ',' << count << '\n';
    std::cout << 3 << ',' << field << ',' << 7 << ',' << sum << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    Nodes nodes;
    for (int k = 0; k < 3; ++k)
        nodes[k] = chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(3 * k + 1, 3 * k + 2, 3 * k + 3));
    Run<ChFieldScalar>(1, nodes);
    Run<ChFieldVector>(2, nodes);
    Run<ChFieldTemperature>(3, nodes);
    Run<ChFieldElectricPotential>(4, nodes);
    Run<ChFieldDisplacement3D>(5, nodes);
    Run<ChField<ChFieldDataGeneric<2>>>(6, nodes);
    // ChNodeFEAfieldXYZ: the getters, and the copy constructor.
    ChNodeFEAfieldXYZ node(ChVector3d(1, 2, 3));
    node.SetReferencePos(ChVector3d(-4, 5.5, 6));
    node.Relax();
    node.ForceToRest();
    node.SetFixed(true);
    ChNodeFEAfieldXYZ copy(node);
    ChVector3d r = node.GetReferencePos(), c = copy.GetReferencePos();
    std::cout << 4 << ',' << r.x() << ',' << r.y() << ',' << r.z() << ',' << node.IsFixed() << ','
              << node.GetNumCoordsPosLevel() << ',' << node.SupportsCheckpoint() << ',' << c.x() << ',' << c.y() << ','
              << c.z() << '\n';
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/nodes.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/nodes"
"$out/nodes" > "$out/cpp.csv"
