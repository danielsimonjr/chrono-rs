#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-beam-queries.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv: the settings and queries of ChElementBeam and of its corotational and IGA classes that the
# element replays leave out. One row per block: block code, case, values. A "state" is, for two nodes, position,
# quaternion, velocity and local angular velocity (13 numbers each).
# Blocks of ChElementBeamEuler; case 0 circular ChBeamSectionEulerSimple, 1 rectangular ChBeamSectionEulerAdvanced with
# offsets, 2 ChBeamSectionEulerAdvancedGeneric with offsets:
#  0 the reference poses (position, quaternion) of the two nodes
#  1 the section of GetSection (EA, GJ, EIyy, EIzz, rotation, centroid, shear center, damping alpha and beta),
#    GetDensity, GetRestLength
#  2 step, imposed quaternion (zeros if none), corotation flag, use_numerical_diff_for_KR, rest length, how it was set (0
#    SetupInitial, 1 SetRestLength after it, 2 by building the element from nodes at that distance), state, GetAbsoluteRotation
#    internal forces, ComputeKRMmatricesGlobal(1/64, 1/8, 1) row by row, then for eta = -0.6, 0.25, 1:
#    displacement, rotation vector, position, quaternion, force, torque, axial strain and bending curvatures. The steps of one case share the element, so the
#    imposed rotation of a step turns the axes of the last step without one. Element of how = 2: another one.
#  3 u, v, w, wrench (6), Q (12) and detJ of the volume ComputeNF, detJ of the line ComputeNF
#  4 EvaluateSectionStrain from (1, 2, 3)
# Blocks of ChElementBeamTaperedTimoshenkoFPM (one element, constants in the source):
# 10 u, wrench, N(u)^T F with the shape functions of the class, Q of the line ComputeNF, its detJ and that of the volume
# 11 EvaluateSectionStrain(eta, vector) from (1, 2, 3), then the two vectors of the other overload, at eta = 0.25
# 12 step, imposed quaternion, state, GetAbsoluteRotation, internal forces, force and torque at eta = 0.25
# Blocks of ChElementBeamIGA (cubic span with a nonuniform knot window, 4 Gauss points):
# 20 reference poses, 21 current poses, 22 GetStateBlock
# 23 eta, EvaluateSectionFrame at the reference, then at the current poses
# 24 eta of a Gauss point, its stored strains (6) and stresses (6), direct strain (3), force and torque (6)
# 25 EvaluateSectionDisplacement from (1, 2, 3), (4, 5, 6); EvaluateSectionForceTorque and EvaluateSectionStrain alike
# Blocks of ChElementCableANCF: 30 reference coordinates, 31 current coordinates and rates,
# 32 GetRestLength after SetRestLength(1.02 L), GetMass, internal forces, EvaluateSectionStrain at eta = 0.25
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
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementBeamIGA.h"
#include "chrono/fea/ChElementBeamTaperedTimoshenkoFPM.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChMesh.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Quat = ChQuaterniond;
using Node = std::shared_ptr<ChNodeFEAxyzrot>;

static int cas = 0;
static std::vector<double> row;
static void put(double x) { row.push_back(x); }
static void put(const Vec& v) { put(v.x()), put(v.y()), put(v.z()); }
static void put(const Quat& q) { put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3()); }
static void put(const ChVectorDynamic<>& v) { for (int i = 0; i < v.size(); i++) put(v(i)); }
static void emit(int code) {
    std::cout << code << ',' << cas;
    for (double x : row) std::cout << ',' << x;
    std::cout << '\n';
    row.clear();
}
static Quat Turn(Vec v) { Quat q; q.SetFromRotVec(v); return q; }
static Node MakeNode(Vec p, Quat q) { return std::make_shared<ChNodeFEAxyzrot>(ChFramed(p, q)); }
static void poses(const std::vector<Node>& n) { for (auto& a : n) put(a->GetPos()), put(a->GetRot()); }

// Step k: a common rigid motion, then different small motions of the two nodes, with rates.
static void Move(std::vector<Node> n, const std::vector<ChFramed>& x0, int k) {
    Quat r = Turn(Vec(0.3, -0.5, 0.4) * k);
    Vec t = Vec(0.2, -0.1, 0.3) * k;
    for (int i = 0; i < 2; i++) {
        Vec du(0.004 * (i + 1) * (k + 1), 0.006 * (1 - 2 * i), -0.005 * (k - 1.5 * i));
        Vec dr(0.02 * (2 * i - 1) * (k + 1), 0.03 - 0.05 * i, 0.015 * k - 0.04 * i);
        n[i]->SetPos(t + r.Rotate(x0[i].GetPos() + du));
        n[i]->SetRot(r * Turn(dr) * x0[i].GetRot());
        n[i]->SetPosDt(Vec(0.1 - 0.3 * i, 0.2 * k, -0.15));
        n[i]->SetAngVelLocal(Vec(0.5 * i, -0.4, 0.3 * k));
    }
}
static void state(const std::vector<Node>& n) {
    for (auto& a : n) put(a->GetPos()), put(a->GetRot()), put(a->GetPosDt()), put(a->GetAngVelLocal());
}

static std::shared_ptr<ChBeamSectionEuler> Section(int c) {
    if (c == 0) {
        auto s = std::make_shared<ChBeamSectionEulerSimple>();
        s->SetAsCircularSection(0.035);
        s->SetDensity(1000), s->SetYoungModulus(2e7), s->SetShearModulus(8e6), s->SetRayleighDamping(0.002, 0.125);
        return s;
    }
    if (c == 1) {
        auto s = std::make_shared<ChBeamSectionEulerAdvanced>();
        s->SetAsRectangularSection(0.04, 0.025);
        s->SetDensity(1000), s->SetYoungModulus(2e7), s->SetShearModulus(8e6), s->SetRayleighDamping(0.004, 0.5);
        s->SetSectionRotation(0.37), s->SetCentroid(0.004, -0.007), s->SetShearCenter(-0.01, 0.003);
        return s;
    }
    auto s = std::make_shared<ChBeamSectionEulerAdvancedGeneric>(18000., 1.2, 1.35, 2.5, 0.37, 0.004, -0.007, -0.01, 0.003, 1.125,
                                                                 0.00025, 0.007, -0.004);
    s->SetInertiaJxxPerUnitLengthInMassReference(0.00025);
    s->SetRayleighDamping(0.003, 0.25);
    return s;
}

struct Euler {
    ChMesh mesh;
    std::vector<Node> n;
    std::shared_ptr<ChElementBeamEuler> el;
    Euler(int c, const std::vector<ChFramed>& x0) {
        for (auto& f : x0) n.push_back(std::make_shared<ChNodeFEAxyzrot>(f)), mesh.AddNode(n.back());
        el = std::make_shared<ChElementBeamEuler>();
        el->SetNodes(n[0], n[1]);
        // The end rotations of ChBuilderBeamEuler for an up vector (0, 1, 0).
        ChMatrix33<> r;
        r.SetFromAxisX(x0[1].GetPos() - x0[0].GetPos(), VECT_Y);
        el->SetNodeAreferenceRot(r.GetQuaternion().GetConjugate() * x0[0].GetRot());
        el->SetNodeBreferenceRot(r.GetQuaternion().GetConjugate() * x0[1].GetRot());
        el->SetSection(Section(c));
        mesh.AddElement(el);
        mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
    }
    void step(int k, const std::vector<ChFramed>& x0, int how) {
        Move(n, x0, k);
        el->Update();
        put(k), put(el->m_is_rotation_imposed ? el->m_imposed_rotation : QNULL), put(!el->disable_corotate);
        put(el->use_numerical_diff_for_KR), put(el->GetRestLength()), put(how);
        state(n), put(el->GetAbsoluteRotation());
        ChVectorDynamic<> f(12);
        el->ComputeInternalForces(f), put(f);
        ChMatrixDynamic<> H(12, 12);
        el->ComputeKRMmatricesGlobal(H, 1. / 64, 1. / 8, 1.);
        for (int i = 0; i < 12; i++)
            for (int j = 0; j < 12; j++) put(H(i, j));
        for (double eta : {-0.6, 0.25, 1.}) {
            Vec u, w, p, a, b;
            Quat q;
            el->EvaluateSectionDisplacement(eta, u, w), el->EvaluateSectionFrame(eta, p, q);
            el->EvaluateSectionForceTorque(eta, a, b);
            put(u), put(w), put(p), put(q), put(a), put(b);
            Vec strain(1, 2, 3);
            el->EvaluateSectionStrain(eta, strain);
            put(strain);
        }
        emit(2);
    }
};

static void EulerRows() {
    for (cas = 0; cas < 3; cas++) {
        std::vector<ChFramed> x0{ChFramed(Vec(0.1, -0.2, 0.05), Turn(Vec(0.2, 0.1, -0.1))),
                                 ChFramed(Vec(0.45, -0.05, 0.15), Turn(Vec(-0.1, 0.15, 0.05)))};
        Euler e(cas, x0);
        poses(e.n), emit(0);
        auto s = e.el->GetSection();
        put(s->GetAxialRigidity()), put(s->GetTorsionRigidityX()), put(s->GetBendingRigidityY()), put(s->GetBendingRigidityZ());
        put(s->GetSectionRotation()), put(s->GetCentroidY()), put(s->GetCentroidZ()), put(s->GetShearCenterY());
        put(s->GetShearCenterZ()), put(s->GetRayleighDampingAlpha()), put(s->GetRayleighDampingBeta());
        put(e.el->GetDensity()), put(e.el->GetRestLength()), emit(1);
        double L = e.el->GetRestLength();
        e.step(1, x0, 0);
        e.el->SetImposedRotation(Turn(Vec(0.32, -0.47, 0.41)));
        e.step(2, x0, 0);
        e.el->SetImposedRotation(Turn(Vec(0.6, -1.01, 0.83)));
        e.step(3, x0, 0);
        e.el->use_numerical_diff_for_KR = true;
        e.step(3, x0, 0);
        e.el->use_numerical_diff_for_KR = false;
        e.el->ClearImposedRotation();
        e.step(2, x0, 0);
        e.el->SetDisableCorotate(true);
        e.step(0, x0, 0);
        e.el->SetImposedRotation(Turn(Vec(0.01, 0.02, -0.03)));
        e.step(0, x0, 0);
        e.el->SetDisableCorotate(false);
        e.el->ClearImposedRotation();
        e.el->SetRestLength(1.02 * L);
        e.step(1, x0, 1);
        auto far = x0;
        far[1].SetPos(x0[0].GetPos() + (x0[1].GetPos() - x0[0].GetPos()) * 1.02);
        Euler f(cas, far);
        f.step(1, x0, 2);
        ChVectorDynamic<> F(6), Q(12);
        F << 3, -2, 5, 0.7, -1.1, 0.4;
        double det;
        for (double u : {-1., 0.3}) {
            put(u), put(0.2), put(-0.7), put(F);
            e.el->SetRestLength(L);
            e.el->ComputeNF(u, 0.2, -0.7, Q, det, F, nullptr, nullptr), put(Q), put(det);
            e.el->ComputeNF(u, Q, det, F, nullptr, nullptr), put(det), emit(3);
        }
        Vec v(1, 2, 3);
        e.el->EvaluateSectionStrain(0.25, v), put(v), emit(4);
    }
}

static void Tapered() {
    cas = 0;
    double L = 0.875;
    auto section = [](int end) {
        auto s = std::make_shared<ChBeamSectionTimoshenkoAdvancedGenericFPM>();
        ChMatrix66d K = ChMatrix66d::Zero();
        K.diagonal() << 4000., 1200., 1050., 10., 15., 20.;
        for (int i = 0; i < 6; ++i) {
            if (end) K(i, i) *= .5 + .125 * i;
            for (int j = 0; j < i; ++j) K(i, j) = K(j, i) = (i + j + 1) * .125 * (end ? -1 : 1);
        }
        s->SetStiffnessMatrixFPM(K);
        if (!end) s->SetMassMatrixFPM(2., .025, .04, .003, .02, -.03);
        else s->SetMassMatrixFPM(1., .035, .055, -.006, .01, .04);
        s->SetSectionRotation(end ? .25 : -.375);
        s->SetCentroidY(end ? .04 : -.01), s->SetCentroidZ(end ? -.03 : .02);
        s->SetShearCenterY(end ? -.02 : .03), s->SetShearCenterZ(end ? .05 : -.05);
        return s;
    };
    auto tapered = std::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM>();
    tapered->SetSectionA(section(0)), tapered->SetSectionB(section(1)), tapered->SetLength(L);
    std::vector<ChFramed> x0{ChFramed(VNULL, QUNIT), ChFramed(Vec(L, 0, 0), QUNIT)};
    ChMesh mesh;
    std::vector<Node> n;
    for (auto& f : x0) n.push_back(std::make_shared<ChNodeFEAxyzrot>(f)), mesh.AddNode(n.back());
    auto el = std::make_shared<ChElementBeamTaperedTimoshenkoFPM>();
    el->SetNodes(n[0], n[1]), el->SetTaperedSection(tapered);
    mesh.AddElement(el);
    mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
    ChVectorDynamic<> F(6), Q(12);
    F << 3, -2, 5, 0.7, -1.1, 0.4;
    for (double u : {-1., 0.3, 1.}) {
        ChElementBeamTaperedTimoshenkoFPM::ShapeFunctionGroupFPM NB;
        el->ShapeFunctionsTimoshenkoFPM(NB, u);
        ChVectorDynamic<> documented = std::get<0>(NB).transpose() * F;
        double line, volume;
        Q.setZero();
        el->ComputeNF(u, 0.2, -0.7, Q, volume, F, nullptr, nullptr);
        Q.setZero();
        el->ComputeNF(u, Q, line, F, nullptr, nullptr);
        put(u), put(F), put(documented), put(Q), put(line), put(volume), emit(10);
    }
    auto step = [&](int k) {
        Move(n, x0, k);
        el->Update();
        put(k), put(el->m_is_rotation_imposed ? el->m_imposed_rotation : QNULL), state(n), put(el->GetAbsoluteRotation());
        ChVectorDynamic<> f(12);
        Vec a, b;
        el->ComputeInternalForces(f), put(f);
        el->EvaluateSectionForceTorque(0.25, a, b), put(a), put(b), emit(12);
    };
    step(1);
    Vec v(1, 2, 3), a, b;
    el->EvaluateSectionStrain(0.25, v), el->EvaluateSectionStrain(0.25, a, b);
    put(v), put(a), put(b), emit(11);
    el->SetImposedRotation(Turn(Vec(0.32, -0.47, 0.41)));
    step(2);
    el->SetImposedRotation(Turn(Vec(0.6, -1.01, 0.83)));
    step(3);
    el->ClearImposedRotation();
    step(2);
}

static void Iga() {
    cas = 0;
    std::vector<Node> n;
    ChMesh mesh;
    for (int i = 0; i < 4; i++) {
        double s = i / 3.;
        n.push_back(MakeNode(Vec(s, 0.08 * s * s, -0.05 * s), Turn(Vec(0.07 * s, -0.15 * s * s, 0.12 * s))));
        mesh.AddNode(n.back());
    }
    auto el = std::make_shared<ChElementBeamIGA>();
    el->SetNodesGenericOrder(n, {0, 1, 2, 2, 4, 5, 6, 7}, 3);
    el->SetIntegrationPoints(4, 4);
    auto k = std::make_shared<ChElasticityCosseratGeneric>();
    k->Ematrix().setZero();
    for (int i = 0; i < 6; ++i) k->Ematrix()(i, i) = 64 + 32 * i;
    auto m = std::make_shared<ChInertiaCosseratMassref>(7, -.04, .1, -.56, .35, .09);
    el->SetSection(std::make_shared<ChBeamSectionCosserat>(m, k));
    mesh.AddElement(el);
    mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
    poses(n), emit(20);
    const double etas[] = {-1, -0.35, 0.5, 1};
    std::vector<ChFramed> start;
    for (double eta : etas) { Vec p; Quat q; el->EvaluateSectionFrame(eta, p, q); start.push_back(ChFramed(p, q)); }
    for (int i = 0; i < 4; i++) {
        double s = i / 3.;
        n[i]->SetPos(n[i]->GetX0().GetPos() + Vec(0.05 * s, 0.06, -0.08 * s * s));
        n[i]->SetRot(n[i]->GetX0().GetRot() * Turn(Vec(0.1, -0.05 * s, 0.07 * s)));
    }
    el->Update();
    poses(n), emit(21);
    ChVectorDynamic<> d, f(24);
    el->GetStateBlock(d), put(d), emit(22);
    for (int i = 0; i < 4; i++) {
        Vec p; Quat q;
        el->EvaluateSectionFrame(etas[i], p, q);
        put(etas[i]), put(start[i].GetPos()), put(start[i].GetRot()), put(p), put(q), emit(23);
    }
    el->ComputeInternalForces(f);
    for (int i = 0; i < 4; i++) {
        const double eta = ChQuadrature::GetStaticTables()->Lroots[3][i];
        put(eta);
        put(el->GetStrainE()[i]), put(el->GetStrainK()[i]), put(el->GetStressN()[i]), put(el->GetStressM()[i]);
        Vec strain(1,2,3), force(4,5,6), moment(7,8,9);
        el->EvaluateSectionStrain(eta, strain);
        el->EvaluateSectionForceTorque(eta, force, moment);
        put(strain), put(force), put(moment), emit(24);
    }
    for (int i = 0; i < 2; i++) {
        Vec a(1, 2, 3), b(4, 5, 6);
        if (i) el->EvaluateSectionForceTorque(0.5, a, b); else el->EvaluateSectionDisplacement(0.5, a, b);
        put(a), put(b);
    }
    Vec v(1, 2, 3);
    el->EvaluateSectionStrain(0.5, v), put(v), emit(25);
}

static void Cable() {
    cas = 0;
    auto a = std::make_shared<ChNodeFEAxyzD>(Vec(0, 0, 0), Vec(1, 0.02, -0.01));
    auto b = std::make_shared<ChNodeFEAxyzD>(Vec(0.5, 0.01, 0.02), Vec(1, -0.03, 0.04));
    auto el = std::make_shared<ChElementCableANCF>();
    el->SetNodes(a, b);
    auto section = std::make_shared<ChBeamSectionCableANCF>();
    section->SetDiameter(0.02), section->SetYoungModulus(1e8), section->SetDensity(1000);
    el->SetSection(section), el->SetAlphaDamp(0.01), el->SetupInitial(nullptr);
    put(a->GetPos()), put(a->GetSlope1()), put(b->GetPos()), put(b->GetSlope1()), emit(30);
    b->SetPos(Vec(0.501, 0.015, 0.018)), a->SetSlope1(Vec(1.001, 0.03, -0.012));
    a->SetPosDt(Vec(0.1, 0.2, -0.1)), b->SetSlope1Dt(Vec(-0.2, 0.3, 0.1));
    put(a->GetPos()), put(a->GetSlope1()), put(b->GetPos()), put(b->GetSlope1());
    put(a->GetPosDt()), put(a->GetSlope1Dt()), put(b->GetPosDt()), put(b->GetSlope1Dt()), emit(31);
    el->SetRestLength(1.02 * el->GetRestLength());
    ChVectorDynamic<> f(12);
    el->ComputeInternalForces(f);
    Vec e;
    el->EvaluateSectionStrain(0.25, e);
    put(el->GetRestLength()), put(el->GetMass()), put(f), put(e.x()), put(e.y()), emit(32);
}

int main() {
    std::cout << std::setprecision(17);
    EulerRows(), Tapered(), Iga(), Cable();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/queries.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/queries"
"$out/queries" > "$out/cpp.csv"
