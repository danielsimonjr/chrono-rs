#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ancf-queries.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv: the queries of the ANCF elements that the element replays leave out. One row per block:
# class number (3243, 3333, 3443, 3833, 3843, 3423, 3813, 38139 or 0 for the cable), block code, values. Every element
# is skewed and carries the isotropic material E = 2e6 Pa, nu = 0.3, rho = 1000 kg/m^3 (Rayleigh damping 0 and shear
# factors 0.8 and 0.9 where they exist); the shells have two layers of thickness 0.04 and 0.06 m at the angles 0.2 and
# -0.1 rad and the compact ones the midsurface offset 0.01 m. Lengths: 1, 1.1 and 0.9 m; beam section 0.1 x 0.2 m.
# Blocks:
#  0 reference coordinates, node by node
#  1 current coordinates: x0(i) + 0.02 sin(1.7 i + 0.4); 2 their rates: 0.2 cos(0.9 i)
#  3 the length, thickness and dimension getters in the order of the class; the density of the cable
#  4 the total mass of every node after ComputeNodalMass, from 0.25 kg
#  5 the point (3 coordinates), then the position and the quaternion of EvaluateSectionFrame (EvaluateElementFrame)
#  6 the point, then the two outputs of EvaluateSectionDisplacement (EvaluateElementDisplacement) from (1, 2, 3) and
#    (4, 5, 6)
#  7 xi, then the output of EvaluateSectionStrain from (1, 2, 3) and those of EvaluateSectionForceTorque from (1, 2, 3)
#    and (4, 5, 6): the beams of 3243 and 3333; for the cable the two outputs of EvaluateSectionForceTorque
#  8 of the shell 3423: the point, EvaluateSectionPoint, EvaluateSectionVelNorm from 0, then from (1, 2, 3)
#  9 of the shell 3423: EvaluateDeflection at the reference and at the current coordinates
# 10 of the shell 3423: SaveInternalState at the current coordinates (the numbers of the checkpoint block)
# 11 of the brick 3813: GetElemNum after SetElemNum(7), then GetInitialPos, row by row
# 12 of the brick 3813 with the JacobianType NUMERICAL (the flag is private and has no setter): the internal forces at
#    the current coordinates for the enhanced parameters 0.01 (i + 1), the parameters after it
# 13 of the cable: GetCurrLength
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/queries.cpp" <<'CPP'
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
#define protected public
#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementHexaANCF_3813.h"
#include "chrono/fea/ChElementHexaANCF_3813_9.h"
#include "chrono/fea/ChElementHexaANCF_3843.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3443.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/input_output/ChCheckpointBlock.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Vecs = std::vector<Vec>;

static int cls = 0;
static std::vector<double> row;
static void put(double x) { row.push_back(x); }
static void put(const Vec& v) { put(v.x()), put(v.y()), put(v.z()); }
static void put(const ChQuaterniond& q) { put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3()); }
static void emit(int code) {
    std::cout << cls << ',' << code;
    for (double x : row) std::cout << ',' << x;
    std::cout << '\n';
    row.clear();
}

static const double LX = 1, LY = 1.1, LZ = 0.9;
static const double points[3][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}};

// A reference point for the parameters (x, y, z) in [-1, 1] and the gradient near the axis k.
static Vec P(double x, double y, double z) {
    return Vec(0.5 * LX * x + 0.03 * y - 0.02 * z, 0.5 * LY * y + 0.04 * x * z + 0.01 * x, 0.5 * LZ * z - 0.03 * x + 0.02 * y);
}
static Vec G(int k, int n) {
    Vec d(0.02 * (n + 1), -0.03 * (n % 3) + 0.01, 0.015 * (n % 4) - 0.01);
    d[k] = 1;
    return d;
}

static double& Coordinate(ChNodeFEAxyz& n, int k, int c, bool rate) {
    if (k == 0) return rate ? n.pos_dt[c] : n.pos[c];
    if (k == 1) { auto& m = dynamic_cast<ChNodeFEAxyzD&>(n); return rate ? m.D_dt[c] : m.D[c]; }
    if (k == 2) { auto& m = dynamic_cast<ChNodeFEAxyzDD&>(n); return rate ? m.DD_dt[c] : m.DD[c]; }
    auto& m = dynamic_cast<ChNodeFEAxyzDDD&>(n);
    return rate ? m.DDD_dt[c] : m.DDD[c];
}
template <class N>
static std::shared_ptr<N> Make(const Vec& p, const Vecs& d) {
    if constexpr (std::is_same_v<N, ChNodeFEAxyz>) return std::make_shared<N>(p);
    if constexpr (std::is_same_v<N, ChNodeFEAxyzD>) return std::make_shared<N>(p, d[0]);
    if constexpr (std::is_same_v<N, ChNodeFEAxyzDD>) return std::make_shared<N>(p, d[0], d[1]);
    if constexpr (std::is_same_v<N, ChNodeFEAxyzDDD>) return std::make_shared<N>(p, d[0], d[1], d[2]);
}
template <class N>
struct Nodes {
    std::vector<std::shared_ptr<N>> n;
    int slots = 0;
    void add(const Vec& p, const Vecs& d) { n.push_back(Make<N>(p, d)), slots = 1 + (int)d.size(); }
    template <class F>
    void each(F f) {
        int i = 0;
        for (auto& a : n)
            for (int k = 0; k < slots; k++)
                for (int c = 0; c < 3; c++) f(i++, *a, k, c);
    }
    void reference() {
        each([](int, auto& a, int k, int c) { put(Coordinate(a, k, c, false)); });
        emit(0);
    }
    void move() {
        each([](int i, auto& a, int k, int c) { put(Coordinate(a, k, c, false) += 0.02 * std::sin(1.7 * i + 0.4)); });
        emit(1);
        each([](int i, auto& a, int k, int c) { put(Coordinate(a, k, c, true) = 0.2 * std::cos(0.9 * i)); });
        emit(2);
    }
    template <class E>
    void masses(E& el) {
        for (auto& a : n) a->m_TotalMass = 0.25;
        el.ComputeNodalMass();
        for (auto& a : n) put(a->m_TotalMass);
        emit(4);
    }
};

template <class E, class N>
static std::shared_ptr<E> With(Nodes<N>& s) {
    auto e = std::make_shared<E>();
    auto& n = s.n;
    if constexpr (std::is_same_v<N, ChNodeFEAxyzD> && std::is_same_v<E, ChElementCableANCF>) e->SetNodes(n[0], n[1]);
    else if constexpr (std::is_same_v<E, ChElementBeamANCF_3243>) e->SetNodes(n[0], n[1]);
    else if constexpr (std::is_same_v<E, ChElementBeamANCF_3333>) e->SetNodes(n[0], n[1], n[2]);
    else if constexpr (std::is_same_v<E, ChElementShellANCF_3423> || std::is_same_v<E, ChElementShellANCF_3443>)
        e->SetNodes(n[0], n[1], n[2], n[3]);
    else e->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
    return e;
}

static const double corner[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};

template <class E, class N>
static void Beam(E& el, Nodes<N>& s) {
    for (auto& p : points) {
        Vec a;
        ChQuaterniond q;
        el.EvaluateSectionFrame(p[0], a, q);
        put(p[0]), put(0), put(0), put(a), put(q), emit(5);
        Vec u(1, 2, 3), r(4, 5, 6);
        el.EvaluateSectionDisplacement(p[0], u, r);
        put(p[0]), put(0), put(0), put(u), put(r), emit(6);
        Vec e(1, 2, 3), f(1, 2, 3), t(4, 5, 6);
        el.EvaluateSectionStrain(p[0], e);
        el.EvaluateSectionForceTorque(p[0], f, t);
        put(p[0]), put(e), put(f), put(t), emit(7);
    }
}
template <class E>
static void Shell(E& el) {
    for (auto& p : points) {
        Vec a;
        ChQuaterniond q;
        el.EvaluateSectionFrame(p[0], p[1], a, q);
        put(p[0]), put(p[1]), put(0), put(a), put(q), emit(5);
        Vec u(1, 2, 3), r(4, 5, 6);
        el.EvaluateSectionDisplacement(p[0], p[1], u, r);
        put(p[0]), put(p[1]), put(0), put(u), put(r), emit(6);
    }
}

int main() {
    std::cout << std::setprecision(17);
    auto beam = std::make_shared<ChMaterialBeamANCF>(1000, 2e6, 0.3, 0.8, 0.9);
    auto shell = std::make_shared<ChMaterialShellANCF>(1000, 2e6, 0.3);
    auto brick = std::make_shared<ChMaterialHexaANCF>(1000, 2e6, 0.3);
    auto solid = std::make_shared<ChContinuumElastic>(2e6, 0.3, 1000);
    const auto layers = [&](auto& e) { e.AddLayer(0.04, 0.2, shell), e.AddLayer(0.06, -0.1, shell); };
    {
        cls = 3243;
        Nodes<ChNodeFEAxyzDDD> s;
        for (int i = 0; i < 2; i++) s.add(P(2 * i - 1, 0, 0), {G(0, i), G(1, i), G(2, i)});
        auto el = With<ChElementBeamANCF_3243>(s);
        el->SetDimensions(LX, 0.1, 0.2), el->SetMaterial(beam), el->SetupInitial(nullptr);
        s.reference(), s.move();
        put(el->GetLengthX()), put(el->GetThicknessY()), put(el->GetThicknessZ()), emit(3);
        s.masses(*el), Beam(*el, s);
    }
    {
        cls = 3333;
        Nodes<ChNodeFEAxyzDD> s;
        for (int i = 0; i < 3; i++) s.add(P(i == 2 ? 0.05 : 2 * i - 1, 0, 0), {G(1, i), G(2, i)});
        auto el = With<ChElementBeamANCF_3333>(s);
        el->SetDimensions(LX, 0.1, 0.2), el->SetMaterial(beam), el->SetupInitial(nullptr);
        s.reference(), s.move();
        put(el->GetLengthX()), put(el->GetThicknessY()), put(el->GetThicknessZ()), emit(3);
        s.masses(*el), Beam(*el, s);
    }
    {
        cls = 3443;
        Nodes<ChNodeFEAxyzDDD> s;
        for (int i = 0; i < 4; i++) s.add(P(corner[i][0], corner[i][1], 0), {G(0, i), G(1, i), G(2, i)});
        auto el = With<ChElementShellANCF_3443>(s);
        el->SetDimensions(LX, LY), layers(*el), el->SetMidsurfaceOffset(0.01), el->SetupInitial(nullptr);
        s.reference(), s.move();
        put(el->GetLengthX()), put(el->GetLengthY()), put(el->GetThicknessZ()), emit(3);
        s.masses(*el), Shell(*el);
    }
    {
        cls = 3833;
        Nodes<ChNodeFEAxyzDD> s;
        for (int i = 0; i < 4; i++) s.add(P(corner[i][0], corner[i][1], 0), {G(2, i), 0.1 * G(0, i)});
        const double mid[4][2] = {{0, -1}, {1, 0}, {0, 1}, {-1, 0}};
        for (int i = 0; i < 4; i++) s.add(P(mid[i][0], mid[i][1], 0), {G(2, i + 4), 0.1 * G(1, i)});
        auto el = With<ChElementShellANCF_3833>(s);
        el->SetDimensions(LX, LY), layers(*el), el->SetMidsurfaceOffset(0.01), el->SetupInitial(nullptr);
        s.reference(), s.move();
        put(el->GetLengthX()), put(el->GetLengthY()), put(el->GetThicknessZ()), emit(3);
        s.masses(*el), Shell(*el);
    }
    {
        cls = 3843;
        Nodes<ChNodeFEAxyzDDD> s;
        for (int i = 0; i < 8; i++)
            s.add(P(corner[i % 4][0], corner[i % 4][1], i < 4 ? -1 : 1), {G(0, i), G(1, i), G(2, i)});
        auto el = With<ChElementHexaANCF_3843>(s);
        el->SetDimensions(LX, LY, LZ), el->SetMaterial(brick), el->SetupInitial(nullptr);
        s.reference(), s.move();
        put(el->GetLengthX()), put(el->GetLengthY()), put(el->GetLengthZ()), emit(3);
        s.masses(*el);
        for (auto& p : points) {
            Vec a;
            ChQuaterniond q;
            el->EvaluateElementFrame(p[0], p[1], p[2], a, q);
            put(p[0]), put(p[1]), put(p[2]), put(a), put(q), emit(5);
            Vec u(1, 2, 3), r(4, 5, 6);
            el->EvaluateElementDisplacement(p[0], p[1], p[2], u, r);
            put(p[0]), put(p[1]), put(p[2]), put(u), put(r), emit(6);
        }
    }
    {
        cls = 3423;
        Nodes<ChNodeFEAxyzD> s;
        for (int i = 0; i < 4; i++) s.add(P(corner[i][0], corner[i][1], 0), {G(2, i)});
        auto el = With<ChElementShellANCF_3423>(s);
        el->SetDimensions(LX, LY), layers(*el), el->SetAlphaDamp(0), el->SetupInitial(nullptr);
        ChVectorDynamic<> Fi(24);
        double d0, d1;
        el->Update(), el->ComputeInternalForces(Fi), el->EvaluateDeflection(d0);
        s.reference(), s.move();
        put(el->GetLengthX()), put(el->GetLengthY()), put(el->GetThickness()), emit(3);
        s.masses(*el), Shell(*el);
        for (auto& p : points) {
            Vec a, v, w(1, 2, 3);
            el->EvaluateSectionPoint(p[0], p[1], a);
            el->EvaluateSectionVelNorm(p[0], p[1], v), el->EvaluateSectionVelNorm(p[0], p[1], w);
            put(p[0]), put(p[1]), put(0), put(a), put(v), put(w), emit(8);
        }
        el->Update(), el->ComputeInternalForces(Fi), el->EvaluateDeflection(d1);
        put(d0), put(d1), emit(9);
        ChCheckpointWriter writer;
        el->SaveInternalState(writer);
        for (auto& e : writer.GetEntries()) put(e.value);
        emit(10);
    }
    for (int numeric = 0; numeric < 2; numeric++) {
        cls = 3813;
        Nodes<ChNodeFEAxyz> s;
        for (int i = 0; i < 8; i++) s.add(P(corner[i % 4][0], corner[i % 4][1], i < 4 ? -1 : 1), {});
        auto el = With<ChElementHexaANCF_3813>(s);
        el->SetInertFlexVec(Vec(LX, LY, LZ)), el->SetMaterial(solid), el->SetMooneyRivlin(false);
        el->SetStockAlpha(0, 0, 0, 0, 0, 0, 0, 0, 0), el->SetElemNum(7), el->SetupInitial(nullptr);
        if (numeric == 0) {
            s.reference(), s.move();
            put(el->GetLengthX()), put(el->GetLengthY()), put(el->GetLengthZ()), emit(3);
            put(el->GetElemNum());
            for (int i = 0; i < 8; i++)
                for (int c = 0; c < 3; c++) put(el->GetInitialPos()(i, c));
            emit(11);
        } else {
            s.each([](int i, auto& a, int k, int c) { Coordinate(a, k, c, false) += 0.02 * std::sin(1.7 * i + 0.4); });
            el->m_flag_HE = ChElementHexaANCF_3813::NUMERICAL;
            for (int i = 0; i < 9; i++) el->m_stock_alpha_EAS(i) = 0.01 * (i + 1);
            ChVectorDynamic<> Fi(24);
            el->ComputeInternalForces(Fi);
            for (int i = 0; i < 24; i++) put(Fi(i));
            for (int i = 0; i < 9; i++) put(el->m_stock_alpha_EAS(i));
            emit(12);
        }
    }
    {
        cls = 38139;
        auto el = std::make_shared<ChElementHexaANCF_3813_9>();
        el->SetDimensions(Vec(LX, LY, LZ));
        put(el->GetDimensions()), emit(3);
    }
    {
        cls = 0;
        Nodes<ChNodeFEAxyzD> s;
        for (int i = 0; i < 2; i++) s.add(P(2 * i - 1, 0, 0), {G(0, i)});
        auto el = With<ChElementCableANCF>(s);
        auto section = std::make_shared<ChBeamSectionCableANCF>();
        section->SetDiameter(0.02), section->SetYoungModulus(1e8), section->SetDensity(1000);
        el->SetSection(section), el->SetupInitial(nullptr);
        s.reference(), s.move();
        put(el->GetSection()->Area), put(el->GetSection()->I), put(el->GetSection()->E), put(el->GetSection()->density);
        put(el->GetDensity()), emit(3);
        put(el->GetCurrLength()), emit(13);
        for (auto& p : points) {
            Vec u(1, 2, 3), r(4, 5, 6);
            el->EvaluateSectionDisplacement(p[0], u, r);
            put(p[0]), put(0), put(0), put(u), put(r), emit(6);
            Vec f(1, 2, 3), t(4, 5, 6);
            el->EvaluateSectionForceTorque(p[0], f, t);
            put(p[0]), put(f), put(t), emit(7);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/queries.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/queries"
"$out/queries" > "$out/cpp.csv"
