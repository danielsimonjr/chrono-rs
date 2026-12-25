#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-element-queries.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Headerless OUT/cpp.csv with 17 significant digits: queries of ChElementShellReissner4, ChElementTetraCorot_10 and
# ChElementTetraCorot_4_P that the element replays leave out. The first two columns are the code and the case.
# Reissner shell, case 0 a skew plate of one layer, case 1 a rotated warped plate with rotated nodes and two layers:
#  1 reference x[12] q[16]
#  2 state s, x[12] q[16] v[12] w[12] (local), GetAvgRot, EvaluateGP(0..3), EvaluatePT(0..3), then the rotation matrices
#    (rows) at the Gauss points now (T_i) and in the reference (T_0_i), at the edge points now (T_A) and there (T_0_A),
#    and the internal forces
#  3 state s, u, v: EvaluateSectionPoint, EvaluateSectionDisplacement (two vectors), EvaluateSectionFrame,
#    EvaluateSectionVelNorm of a result that holds (1, 2, 3) before the call
#  4 iGetNumDof, then in state 1 the internal forces after SetAsNeutral alone, the reference positions and rotations of
#    the nodes after it, and the internal forces of state 2 after SetupInitial in state 1
# Quadratic tetrahedron, case 0 straight, case 1 curved edges:
#  5 x[30], E, nu, density of GetMaterial, GetMatrB(0..3) by rows
#  6 r, s, t, ShapeFunctions
#  7 ChElementTetraCorot_4, _10, _4_P (cases 0 to 2) with a material of 1234 kg/m3: GetDensity,
#    IsTetrahedronIntegrationNeeded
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

// SetupInitial, the element axes and the shape functions are not public in every class.
#define private public
#define protected public
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/ChElementTetraCorot_4.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Quat = ChQuaterniond;

static std::vector<double> row;
static void put(double x) { row.push_back(x); }
static void put(const Vec& v) { put(v.x()), put(v.y()), put(v.z()); }
static void put(const Quat& q) { put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3()); }
template <class D>
static void put(const Eigen::MatrixBase<D>& m) {
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++) put(m(i, j));
}
static void emit(int code, int cas) {
    std::cout << code << "," << cas;
    for (double x : row) std::cout << "," << x;
    std::cout << "\n";
    row.clear();
}
static Quat Turn(const Vec& v) {
    Quat q;
    q.SetFromRotVec(v);
    return q;
}

static void Shell(int cas) {
    const Quat rigid = cas ? Turn(Vec(0.3, -0.4, 0.5)) : QUNIT;
    const Vec shift = cas ? Vec(0.2, -0.1, 0.3) : VNULL;
    const Vec flat[4] = {Vec(0.8, 0.7, cas ? 0.02 : 0), Vec(0.05, 0.75, 0), Vec(0, 0, 0), Vec(0.85, -0.05, cas ? 0.01 : 0)};
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> n;
    for (int i = 0; i < 4; i++) {
        Quat q = cas ? rigid * Turn(Vec(0.05 * i, -0.04, 0.03 * (i - 1))) : QUNIT;
        n.push_back(std::make_shared<ChNodeFEAxyzrot>(ChFrame<>(rigid.Rotate(flat[i]) + shift, q)));
    }
    for (auto& a : n) put(a->GetPos());
    for (auto& a : n) put(a->GetRot());
    emit(1, cas);
    auto el = std::make_shared<ChElementShellReissner4>();
    el->SetNodes(n[0], n[1], n[2], n[3]);
    for (int l = 0; l <= cas; l++) {
        auto elastic = std::make_shared<ChElasticityReissnerIsothropic>(l ? 2e6 : 2.1e7, l ? 0.35 : 0.3, 1.0, 0.1);
        auto material = std::make_shared<ChMaterialShellReissner>(elastic);
        material->SetDensity(1200);
        el->AddLayer(l ? 0.02 : 0.04, 0, material);
    }
    el->SetupInitial(nullptr);
    std::vector<Vec> x0;
    std::vector<Quat> q0;
    for (auto& a : n) x0.push_back(a->GetPos()), q0.push_back(a->GetRot());
    auto place = [&](int s) {
        const Quat r = s == 2 ? Turn(Vec(0.4, -0.7, 0.3)) : s == 3 ? Turn(Vec(-1.1, 1.9, 1.2)) : QUNIT;
        const double a = s == 0 ? 0 : s == 1 ? 1 : 3;
        for (int i = 0; i < 4; i++) {
            const Vec& p = x0[i];
            Vec u(0.03 * p.x() * p.y() + 0.01 * p.x(), 0.015 * p.y() - 0.02 * p.x() * p.x(), 0.04 * p.x() * p.y() + 0.02 * p.x());
            n[i]->SetPos(r.Rotate(p + u * a) + (s >= 2 ? Vec(0.3, -0.2, 0.5) : VNULL));
            n[i]->SetRot(r * q0[i] * Turn(Vec(0.02 + 0.01 * i, -0.015 * (i + 1), 0.01 - 0.005 * i) * a));
            n[i]->SetPosDt(Vec(0.1 * (i + 1), -0.05 * i, 0.02) * a);
            n[i]->SetAngVelLocal(Vec(0.3 * (i - 1), 0.1, -0.2 * i) * a);
        }
    };
    ChVectorDynamic<> f(24);
    for (int s = 0; s < 4; s++) {
        place(s);
        el->ComputeInternalForces(f);
        put(s);
        for (auto& a : n) put(a->GetPos());
        for (auto& a : n) put(a->GetRot());
        for (auto& a : n) put(a->GetPosDt());
        for (auto& a : n) put(a->GetAngVelLocal());
        put(el->GetAvgRot());
        for (int i = 0; i < 4; i++) put(el->EvaluateGP(i));
        for (int i = 0; i < 4; i++) put(el->EvaluatePT(i));
        for (int i = 0; i < 4; i++) put(el->T_i[i]);
        for (int i = 0; i < 4; i++) put(el->T_0_i[i]);
        for (int i = 0; i < 4; i++) put(el->T_A[i]);
        for (int i = 0; i < 4; i++) put(el->T_0_A[i]);
        put(f), emit(2, cas);
        for (auto uv : {std::array<double, 2>{0.3, -0.6}, {-1, 1}}) {
            Vec p, d(4, 5, 6), r(7, 8, 9), c, v(1, 2, 3);
            Quat q(0.5, 0.5, 0.5, 0.5);
            put(s), put(uv[0]), put(uv[1]);
            el->EvaluateSectionPoint(uv[0], uv[1], p), put(p);
            el->EvaluateSectionDisplacement(uv[0], uv[1], d, r), put(d), put(r);
            el->EvaluateSectionFrame(uv[0], uv[1], c, q), put(c), put(q);
            el->EvaluateSectionVelNorm(uv[0], uv[1], v), put(v), emit(3, cas);
        }
    }
    put(el->iGetNumDof());
    place(1);
    el->SetAsNeutral();
    el->ComputeInternalForces(f), put(f);
    for (auto& a : n) put(a->GetX0ref().GetPos());
    for (auto& a : n) put(a->GetX0ref().GetRot());
    el->SetupInitial(nullptr);
    place(2);
    el->ComputeInternalForces(f), put(f), emit(4, cas);
}

static void Tetra() {
    auto material = std::make_shared<ChContinuumElastic>(2.1e7, 0.3, 1234);
    for (int cas = 0; cas < 2; cas++) {
        const Vec c[4] = {Vec(0.1, 0.2, -0.1), Vec(1.1, 0.1, 0), Vec(0.2, 1.3, 0.1), Vec(0, 0.3, 0.9)};
        const int edges[6][2] = {{0, 1}, {1, 2}, {2, 0}, {0, 3}, {1, 3}, {2, 3}};
        std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
        for (auto& p : c) n.push_back(std::make_shared<ChNodeFEAxyz>(p));
        for (int e = 0; e < 6; e++) {
            Vec p = (c[edges[e][0]] + c[edges[e][1]]) * 0.5;
            if (cas) p += Vec(0.01 * e, 0.02 - 0.008 * e, -0.012 * (e % 3));
            n.push_back(std::make_shared<ChNodeFEAxyz>(p));
        }
        auto el = std::make_shared<ChElementTetraCorot_10>();
        el->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9]);
        el->SetMaterial(material);
        el->SetupInitial(nullptr);
        for (auto& a : n) put(a->GetPos());
        put(el->GetMaterial()->GetYoungModulus()), put(el->GetMaterial()->GetPoissonRatio()), put(el->GetMaterial()->GetDensity());
        for (int k = 0; k < 4; k++) put(el->GetMatrB(k));
        emit(5, cas);
        if (cas) continue;
        for (auto& p : {Vec(0.1, 0.2, 0.3), Vec(0.5, 0, 0.25), Vec(0, 0, 0)}) {
            ChElementTetraCorot_10::ShapeVector N;
            el->ShapeFunctions(N, p.x(), p.y(), p.z());
            put(p), put(N), emit(6, 0);
        }
        auto four = std::make_shared<ChElementTetraCorot_4>();
        four->SetMaterial(material);
        auto heat = std::make_shared<ChContinuumPoisson3D>();
        heat->SetDensity(1234);
        auto field = std::make_shared<ChElementTetraCorot_4_P>();
        field->SetMaterial(heat);
        ChLoadableUVW* all[3] = {four.get(), el.get(), field.get()};
        for (int k = 0; k < 3; k++) put(all[k]->GetDensity()), put(all[k]->IsTetrahedronIntegrationNeeded()), emit(7, k);
    }
}

int main() {
    std::cout << std::setprecision(17);
    Shell(0), Shell(1), Tetra();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/queries.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/queries"
"$out/queries" > "$out/cpp.csv"
