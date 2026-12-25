#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-element-nodes.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv: the node bookkeeping and the ChLoadable interface of the element classes of
# src/chrono/fea. One row per block: class, variant, block code, then the values. The classes are numbered as
# ElementClass::ALL in rust/src/fea/elements/loadable.rs. Variant 0 has free nodes, variant 1 fixes node 1, variant 2
# fixes the last slope of node 0 (classes with slopes only). The BST shell has no fifth node. Node i has the
# position level offset 11 + 7 i and the velocity level offset 3 + 5 i.
# Blocks:
#  0 the constructor values of the nodes, then their rates (a frame node: position and quaternion; velocity and
#    angular velocity in node axes; a field node: position and P; dP/dt)
#  1 GetNumNodes, GetNumCoordsPosLevel, ...Active, GetLoadableNumCoordsPosLevel, ...VelLevel, GetNumFieldCoords,
#    GetNumSubBlocks
#  2 per node GetNodeNumCoordsPosLevel, ...Active, GetSubBlockOffset, GetSubBlockSize, IsSubBlockActive (-1 for the
#    central node of the 9-node brick, where the class reads past its node list) and the index of GetNode(n)
#  3 LoadableGetStateBlockPosLevel at offset 2 of a vector of -1
#  4 LoadableGetStateBlockVelLevel at offset 3 of a vector of -1
#  5 LoadableStateIncrement at the offsets 2 and 3 from the vector of block 3 into a vector of 0.5 with
#    Dv(i) = (-1)^i 0.01 (i + 1)
#  6 LoadableGetVariables as pairs of the node and the proxy of the node
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/nodes.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

// SetupInitial of the ANCF elements is private.
#define private public
#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementBeamIGA.h"
#include "chrono/fea/ChElementBeamTaperedTimoshenko.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementHexaANCF_3813.h"
#include "chrono/fea/ChElementHexaANCF_3813_9.h"
#include "chrono/fea/ChElementHexaANCF_3843.h"
#include "chrono/fea/ChElementHexaCorot_20.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3443.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/ChElementTetraCorot_4.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

static int cls = -1, variant = 0;
static std::vector<double> row;
static void put(double x) { row.push_back(x); }
static void put(const Vec& v) { put(v.x()), put(v.y()), put(v.z()); }
static void emit(int code) {
    std::cout << cls << ',' << variant << ',' << code;
    for (double x : row) std::cout << ',' << x;
    std::cout << '\n';
    row.clear();
}

// Node positions: the first eight at the corners of a skewed box, the others between them. A slope is a unit vector
// with a small tilt. Every coordinate differs from the others.
static Vec Pos(int i) {
    static const int c[8][3] = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}};
    if (i < 8)
        return Vec(c[i][0] + 0.013 * i, 1.1 * c[i][1] - 0.017 * i, 0.9 * c[i][2] + 0.019 * i + 0.01);
    return Vec(0.31 + 0.041 * i, 0.27 - 0.037 * i, 0.12 + 0.029 * i);
}
static Vec Slope(int i, int k) {
    Vec d(0.021 * (i + 1), -0.033 * (i + 2), 0.027 * (i + k));
    d[k - 1] += 1;
    return d;
}
static Vec Rate(int i, int k) { return Vec(0.11 * i + 0.3 * k, -0.2 + 0.05 * i * k, 0.31 - 0.07 * i + 0.013 * k); }

template <class N>
constexpr int Slopes() {
    if constexpr (std::is_base_of_v<ChNodeFEAxyzDDD, N>) return 3;
    else if constexpr (std::is_base_of_v<ChNodeFEAxyzDD, N>) return 2;
    else if constexpr (std::is_base_of_v<ChNodeFEAxyzD, N>) return 1;
    else return 0;
}

struct Entry {
    std::shared_ptr<ChNodeFEAbase> node;
    std::vector<ChVariables*> proxies;
};
static std::vector<Entry> entries;
static std::vector<double> rates;

template <class N>
std::shared_ptr<N> Make(int i) {
    std::shared_ptr<N> n;
    Entry e;
    if constexpr (std::is_same_v<N, ChNodeFEAxyzrot>) {
        ChQuaterniond q(0.8 + 0.01 * i, 0.1 * i, -0.3, 0.2);
        q.Normalize();
        n = std::make_shared<N>(ChFrame<>(Pos(i), q));
        n->SetPosDt(Rate(i, 0));
        n->SetAngVelLocal(Rate(i, 1));
        put(Pos(i)), put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3());
        for (auto v : {Rate(i, 0), Rate(i, 1)}) rates.insert(rates.end(), {v.x(), v.y(), v.z()});
        e.proxies = {&n->Variables()};
    } else if constexpr (std::is_same_v<N, ChNodeFEAxyzP>) {
        n = std::make_shared<N>(Pos(i));
        n->SetFieldVal(3.5 + i);
        n->SetFieldValDt(-1.25 + 0.5 * i);
        put(Pos(i)), put(3.5 + i);
        rates.push_back(-1.25 + 0.5 * i);
        e.proxies = {&n->Variables()};
    } else if constexpr (std::is_same_v<N, ChNodeFEAcurv>) {
        n = std::make_shared<N>(Slope(i, 1), Slope(i, 2), Slope(i, 3));
        n->SetCurvatureXX_dt(Rate(i, 0)), n->SetCurvatureYY_dt(Rate(i, 1)), n->SetCurvatureZZ_dt(Rate(i, 2));
        for (int k = 0; k < 3; k++) {
            put(Slope(i, k + 1));
            Vec v = Rate(i, k);
            rates.insert(rates.end(), {v.x(), v.y(), v.z()});
        }
        e.proxies = {&n->Variables()};
    } else {
        constexpr int s = Slopes<N>();
        if constexpr (s == 0) n = std::make_shared<N>(Pos(i));
        if constexpr (s == 1) n = std::make_shared<N>(Pos(i), Slope(i, 1));
        if constexpr (s == 2) n = std::make_shared<N>(Pos(i), Slope(i, 1), Slope(i, 2));
        if constexpr (s == 3) n = std::make_shared<N>(Pos(i), Slope(i, 1), Slope(i, 2), Slope(i, 3));
        n->SetPosDt(Rate(i, 0));
        e.proxies = {&n->Variables()};
        if constexpr (s >= 1) n->SetSlope1Dt(Rate(i, 1)), e.proxies.push_back(&n->VariablesSlope1());
        if constexpr (s >= 2) n->SetSlope2Dt(Rate(i, 2)), e.proxies.push_back(&n->VariablesSlope2());
        if constexpr (s >= 3) n->SetSlope3Dt(Rate(i, 3)), e.proxies.push_back(&n->VariablesSlope3());
        for (int k = 0; k <= s; k++) {
            put(k ? Slope(i, k) : Pos(i));
            Vec v = Rate(i, k);
            rates.insert(rates.end(), {v.x(), v.y(), v.z()});
        }
        if (variant == 2 && i == 0) {
            if constexpr (s == 1) n->SetSlope1Fixed(true);
            if constexpr (s == 2) n->SetSlope2Fixed(true);
            if constexpr (s == 3) n->SetSlope3Fixed(true);
        }
    }
    n->NodeSetOffsetPosLevel(11 + 7 * i);
    n->NodeSetOffsetVelLevel(3 + 5 * i);
    if (variant == 1 && i == 1) n->SetFixed(true);
    e.node = n;
    entries.push_back(e);
    return n;
}

template <class E>
void Report(E& el) {
    row.insert(row.end(), rates.begin(), rates.end());
    emit(0);
    put(el.GetNumNodes()), put(el.GetNumCoordsPosLevel()), put(el.GetNumCoordsPosLevelActive());
    put(el.GetLoadableNumCoordsPosLevel()), put(el.GetLoadableNumCoordsVelLevel());
    put(el.GetNumFieldCoords()), put(el.GetNumSubBlocks());
    emit(1);
    const int nn = el.GetNumNodes();
    for (int n = 0; n < nn; n++) {
        put(el.GetNodeNumCoordsPosLevel(n)), put(el.GetNodeNumCoordsPosLevelActive(n));
        put(el.GetSubBlockOffset(n)), put(el.GetSubBlockSize(n));
        put(std::is_same_v<E, ChElementHexaANCF_3813_9> && n == 8 ? -1 : (int)el.IsSubBlockActive(n));
        int at = -1;
        for (size_t j = 0; j < entries.size(); j++)
            if (entries[j].node == el.GetNode(n)) at = (int)j;
        put(at);
    }
    emit(2);
    // The vectors have room for the longest block (12 coordinates per node).
    const int len = 12 * nn + 5;
    ChState x(len, nullptr), xn(len, nullptr);
    ChStateDelta w(len, nullptr), dv(len, nullptr);
    x.setConstant(-1), w.setConstant(-1), xn.setConstant(0.5);
    el.LoadableGetStateBlockPosLevel(2, x);
    el.LoadableGetStateBlockVelLevel(3, w);
    for (int i = 0; i < len; i++) put(x(i));
    emit(3);
    for (int i = 0; i < len; i++) put(w(i));
    emit(4);
    for (int i = 0; i < len; i++) dv(i) = (i % 2 ? -0.01 : 0.01) * (i + 1);
    el.LoadableStateIncrement(2, xn, x, 3, dv);
    for (int i = 0; i < len; i++) put(xn(i));
    emit(5);
    std::vector<ChVariables*> vars;
    el.LoadableGetVariables(vars);
    for (auto v : vars) {
        int a = -1, b = -1;
        for (size_t j = 0; j < entries.size(); j++)
            for (size_t k = 0; k < entries[j].proxies.size(); k++)
                if (entries[j].proxies[k] == v) a = (int)j, b = (int)k;
        put(a), put(b);
    }
    emit(6);
}

template <class N, class F>
void Each(F f) {
    cls++;
    for (variant = 0; variant < (Slopes<N>() ? 3 : 2); variant++) {
        entries.clear(), rates.clear(), row.clear();
        f();
    }
}
template <class N, size_t... I>
std::array<std::shared_ptr<N>, sizeof...(I)> Nodes(std::index_sequence<I...>) {
    return {Make<N>((int)I)...};
}
// SetNodes with K nodes of one class, then the set-up of the element.
template <class E, class N, size_t K, class F>
void Fixed(F setup) {
    Each<N>([&] {
        auto el = std::make_shared<E>();
        std::apply([&](auto... n) { el->SetNodes(n...); }, Nodes<N>(std::make_index_sequence<K>()));
        setup(*el);
        Report(*el);
    });
}

int main() {
    std::cout << std::setprecision(17);
    const auto none = [](auto&) {};
    const Vec E(2e6, 1e6, 1.5e6), nu(0.3, 0.25, 0.2), G(5e5, 6e5, 7e5);
    auto beam = std::make_shared<ChMaterialBeamANCF>(1000, E, nu, G, 0.8, 0.85);
    auto shell = std::make_shared<ChMaterialShellANCF>(1000, E, nu, G);
    auto brick = std::make_shared<ChMaterialHexaANCF>(1000, E, nu, G);
    auto solid = std::make_shared<ChContinuumElastic>(1e6, 0.3, 1000);
    const auto beam_setup = [&](auto& e) {
        e.SetDimensions(1, 0.1, 0.2), e.SetMaterial(beam), e.SetupInitial(nullptr);
    };
    const auto shell_setup = [&](auto& e) {
        e.SetDimensions(1, 1.1), e.AddLayer(0.1, 0.2, shell), e.SetupInitial(nullptr);
    };
    Fixed<ChElementCableANCF, ChNodeFEAxyzD, 2>([](auto& e) {
        auto s = std::make_shared<ChBeamSectionCableANCF>();
        s->SetDiameter(0.02), s->SetYoungModulus(1e8), s->SetDensity(1000);
        e.SetSection(s), e.SetupInitial(nullptr);
    });
    Fixed<ChElementBeamANCF_3243, ChNodeFEAxyzDDD, 2>(beam_setup);
    Fixed<ChElementBeamANCF_3333, ChNodeFEAxyzDD, 3>(beam_setup);
    Fixed<ChElementShellANCF_3423, ChNodeFEAxyzD, 4>(shell_setup);
    Fixed<ChElementShellANCF_3443, ChNodeFEAxyzDDD, 4>(shell_setup);
    Fixed<ChElementShellANCF_3833, ChNodeFEAxyzDD, 8>(shell_setup);
    Fixed<ChElementHexaANCF_3813, ChNodeFEAxyz, 8>([&](auto& e) {
        e.SetInertFlexVec(Vec(1, 1.1, 0.9)), e.SetMaterial(solid), e.SetupInitial(nullptr);
    });
    Each<ChNodeFEAxyz>([&] {
        auto el = std::make_shared<ChElementHexaANCF_3813_9>();
        auto n = Nodes<ChNodeFEAxyz>(std::make_index_sequence<8>());
        el->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], Make<ChNodeFEAcurv>(8));
        el->SetDimensions(Vec(1, 1.1, 0.9)), el->SetMaterial(solid), el->SetupInitial(nullptr);
        Report(*el);
    });
    Fixed<ChElementHexaANCF_3843, ChNodeFEAxyzDDD, 8>([&](auto& e) {
        e.SetDimensions(1, 1.1, 0.9), e.SetMaterial(brick), e.SetupInitial(nullptr);
    });
    Fixed<ChElementBeamEuler, ChNodeFEAxyzrot, 2>(none);
    Fixed<ChElementBeamTaperedTimoshenko, ChNodeFEAxyzrot, 2>(none);
    Each<ChNodeFEAxyzrot>([&] {
        auto el = std::make_shared<ChElementBeamIGA>();
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> n;
        for (int i = 0; i < 4; i++) n.push_back(Make<ChNodeFEAxyzrot>(i));
        el->SetNodesGenericOrder(n, {0, 0, 0, 0, 1, 1, 1, 1}, 3);
        Report(*el);
    });
    Fixed<ChElementShellReissner4, ChNodeFEAxyzrot, 4>(none);
    Each<ChNodeFEAxyz>([&] {
        auto el = std::make_shared<ChElementShellBST>();
        auto n = Nodes<ChNodeFEAxyz>(std::make_index_sequence<5>());
        el->SetNodes(n[0], n[1], n[2], n[3], nullptr, n[4]);
        Report(*el);
    });
    Fixed<ChElementTetraCorot_4, ChNodeFEAxyz, 4>(none);
    Fixed<ChElementTetraCorot_4_P, ChNodeFEAxyzP, 4>(none);
    Fixed<ChElementTetraCorot_10, ChNodeFEAxyz, 10>(none);
    Fixed<ChElementHexaCorot_8, ChNodeFEAxyz, 8>(none);
    Fixed<ChElementHexaCorot_20, ChNodeFEAxyz, 20>(none);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/nodes.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/nodes"
"$out/nodes" > "$out/cpp.csv"
