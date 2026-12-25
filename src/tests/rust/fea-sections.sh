#!/usr/bin/env bash
# Build with an existing Chrono_core and write the beam section oracles.
# fea-sections-shape.csv rows: case, line, point, y, z, normal y, normal z.
# Box rows (case 100+k): 100+k, lines, points, ymin, ymax, zmin, zmax.
# fea-sections-cosserat.csv rows: case, sample, values. Sample -1 holds the
# getters of the case; samples 0..2 hold strain6 (or rate6), stress6 and the
# 6x6 tangent (or damping matrix) row major, at three strains. Cases 23
# and 24 add the plastic stress and p_strain_acc; case 24 holds two strains
# below the yield limits.
# fea-sections-tapered.csv rows: tag, values. Tag 0: default FPM section
# stiffness36, mass36, damping bx by bz bt alpha, shear factor; tag 1: the
# average FPM of a tapered section with two defaults; tag 2: its stiffness
# and mass laws at eta = 0.3.
# fea-sections-misc.csv rows: tag, values. Tag 0: rotutils SerCoeff (6 x 9
# row major), SerTrunc (6) and SerThrsh (6). Tag 1: ChGaussPoint(3,
# (0.1, -0.2, 0.3), 0.5): number, local, GetCoordinates before SetCoordinates,
# after SetCoordinates(1.5, -2.5, 3.5) and after SetCoordinates(4, 5, 6),
# weight, MatrB rows and columns (its entry is left uninitialised), Strain 6,
# Stress 6. Tag 2: the sizes SetIntOnLine leaves in an empty vector for 0 to
# 4 points. Tag 3: K (7 x 5, row major); tag 4: rotations R1 and R2 (row
# major); tags 5..8: ComputeCK(K, R1, 2), ComputeKCt(K^T, R1, 2), ComputeCK
# with [R1, R2] and ComputeKCt of K^T with [R1, R2], into zeroed results.
# Tag 9: GetTetrahedronNode(0..3)->GetX0() of a ChElementTetraCorot_10 and
# its Rotation() after UpdateRotation at moved positions; tag 10: the
# Rotation() of a ChElementHexaCorot_8 after UpdateRotation. Tag 11:
# ChElementSpring default GetSpringCoefficient and GetDampingCoefficient,
# both after the setters, and GetNode(0..1)->GetX0(); tag 12: ChElementBar
# default GetArea, GetDensity, GetYoungModulus and GetRayleighDamping, the
# four after the setters, and GetNode(0..1)->GetX0().
# fea-sections-builder.csv rows: case, N, then per node position and
# quaternion (w x y z), then per element the mesh indices of its nodes and
# the reference rotations of nodes A and B. Cases 0..4: TaperedTimoshenko
# from points, from two nodes, from a node to a point, FPM from two nodes,
# Euler from a node to a point. Cable rows (case 5, 6): N, rest length, per
# node position and slope, per element its node indices; case 6 is the
# connectivity builder on a mesh with two nodes, then the nodes and
# node_nbrs lists (each a count and its entries).
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/sections.XXXXXXXX")
cat > "$tmp/probe.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBeamSection.h"
#include "chrono/fea/ChBeamSectionShape.h"
#include "chrono/fea/ChBeamSectionCosserat.h"
#include "chrono/fea/ChBeamSectionTaperedTimoshenkoFPM.h"
#include "chrono/fea/ChRotUtils.h"
#include "chrono/fea/ChGaussIntegrationRule.h"
#include "chrono/fea/ChMatrixCorotation.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementSpring.h"
#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
// SetupInitial of the tetrahedron is private, as in fea-tetra10-corot.sh.
#define private public
#include "chrono/fea/ChElementTetraCorot_10.h"
#undef private
using namespace chrono;
using namespace chrono::fea;

static void shape_rows(std::ostream& out, int c, const ChBeamSectionShape& s, bool box) {
    unsigned total = 0;
    for (unsigned l = 0; l < s.GetNumLines(); ++l) {
        std::vector<ChVector3d> p(s.GetNumPoints(l)), n(s.GetNumPoints(l));
        s.GetPoints(l, p);
        s.GetNormals(l, n);
        total += s.GetNumPoints(l);
        for (unsigned i = 0; i < p.size(); ++i)
            out << c << ',' << l << ',' << i << ',' << p[i].y() << ',' << p[i].z() << ',' << n[i].y() << ','
                << n[i].z() << '\n';
    }
    // The base GetAABB of the polyline increments the line index in its
    // point loop and reads past the lines: only the overrides are called.
    double a = 0, b = 0, cc = 0, d = 0;
    if (box)
        s.GetAABB(a, b, cc, d);
    out << 100 + c << ',' << s.GetNumLines() << ',' << total << ',' << a << ',' << b << ',' << cc << ',' << d << '\n';
}

static void shapes(std::ostream& out) {
    out << std::setprecision(17);
    ChBeamSection base;
    shape_rows(out, 0, *base.GetDrawShape(), true);
    shape_rows(out, 1, ChBeamSectionShapeCircular(0.03), true);
    shape_rows(out, 2, ChBeamSectionShapeCircular(0.025, 3), true);
    shape_rows(out, 3, ChBeamSectionShapeRectangular(0.04, 0.02), true);
    base.SetDrawThickness(0.05, 0.01);
    shape_rows(out, 4, *base.GetDrawShape(), true);
    base.SetDrawCircularRadius(0.02);
    shape_rows(out, 5, *base.GetDrawShape(), true);
    std::vector<std::vector<ChVector3d>> lines = {
        {{0, 0, 0}, {0, 0.02, 0}, {0, 0.02, 0.01}, {0, 0.03, 0.03}},
        {{0, -0.01, -0.02}, {0, -0.03, 0.005}}};
    shape_rows(out, 6, ChBeamSectionShapePolyline(lines), false);
    lines = {{{0, 0.01, 0.01}, {0, -0.02, 0.015}, {0, -0.025, -0.01}, {0, 0.005, -0.03}, {0, 0.02, -0.005}}};
    shape_rows(out, 7, ChBeamSectionShapePolyline(lines), false);
}


static std::ostream* sink;
static void row(int c, int s, const std::vector<double>& v) {
    *sink << c << ',' << s;
    for (double x : v)
        *sink << ',' << x;
    *sink << '\n';
}
static const double strains[3][6] = {{0.002, -0.001, 0.0015, 0.3, -0.2, 0.25},
                                     {-0.004, 0.003, -0.0025, -0.5, 0.45, -0.1},
                                     {0.0005, 0.0002, -0.0001, 0.05, 0.08, -0.06}};
static void elastic(int c, ChElasticityCosserat& law) {
    for (int k = 0; k < 3; ++k) {
        ChVector3d e(strains[k][0], strains[k][1], strains[k][2]), q(strains[k][3], strains[k][4], strains[k][5]), n, m;
        ChMatrix66d K;
        law.ComputeStress(n, m, e, q);
        law.ComputeStiffnessMatrix(K, e, q);
        std::vector<double> v(strains[k], strains[k] + 6);
        for (auto x : {n, m})
            v.insert(v.end(), {x.x(), x.y(), x.z()});
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                v.push_back(K(i, j));
        row(c, k, v);
    }
}
static void damped(int c, ChDampingCosserat& law) {
    for (int k = 0; k < 3; ++k) {
        ChVector3d e(strains[k][0], strains[k][1], strains[k][2]), q(strains[k][3], strains[k][4], strains[k][5]), n, m;
        ChMatrix66d R;
        law.ComputeStress(n, m, e, q);
        law.ComputeDampingMatrix(R, e, q);
        std::vector<double> v(strains[k], strains[k] + 6);
        for (auto x : {n, m})
            v.insert(v.end(), {x.x(), x.y(), x.z()});
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                v.push_back(R(i, j));
        row(c, k, v);
    }
}
static std::vector<double> simple(ChElasticityCosseratSimple& s) {
    return {s.GetArea(), s.GetIyy(), s.GetIzz(), s.GetJ(), s.GetKsy(), s.GetKsz(), s.GetYoungModulus(), s.GetShearModulus()};
}
template <class T>
static std::vector<double> axes(T& s) {
    return {s.GetSectionRotation(), s.GetCentroidY(), s.GetCentroidZ(), s.GetShearRotation(), s.GetShearCenterY(),
            s.GetShearCenterZ()};
}
static std::vector<double> cat(std::vector<double> a, const std::vector<double>& b) {
    a.insert(a.end(), b.begin(), b.end());
    return a;
}
static std::vector<double> inertia(ChInertiaCosseratAdvanced& s) {
    double yy, zz, phi;
    s.GetMainInertiasInMassReference(yy, zz, phi);
    return {s.GetMassPerUnitLength(), s.GetCenterOfMassY(), s.GetCenterOfMassZ(), s.GetInertiaJyyPerUnitLength(),
            s.GetInertiaJzzPerUnitLength(), s.GetInertiaJyzPerUnitLength(), yy, zz, phi};
}
static std::vector<double> uniform(ChInertiaCosseratSimple& s) {
    return {s.GetDensity(), s.GetArea(), s.GetIyy(), s.GetIzz(), s.GetMassPerUnitLength(),
            s.GetInertiaJyyPerUnitLength(), s.GetInertiaJzzPerUnitLength(), s.GetInertiaJxxPerUnitLength()};
}

static void cosserat(std::ostream& out) {
    out << std::setprecision(17);
    sink = &out;
    {
        ChElasticityCosseratSimple s;
        row(0, -1, simple(s));
        elastic(0, s);
    }
    {
        ChElasticityCosseratSimple s;
        s.SetYoungModulus(2e9);
        s.SetShearModulusFromPoisson(0.25);
        s.SetAsRectangularSection(0.03, 0.02);
        s.SetYoungModulus(3e9);  // the shear factors stay those of E = 2e9
        row(1, -1, simple(s));
        elastic(1, s);
    }
    {
        ChElasticityCosseratSimple s;
        s.SetYoungModulus(2e9);
        s.SetShearModulus(7e8);
        s.SetAsCircularSection(0.04);
        row(2, -1, simple(s));
        s.SetKsy(0.7);
        s.SetKsz(0.9);
        s.SetJ(1e-7);
        s.SetArea(1.2e-3);
        s.SetIyy(2e-7);
        s.SetIzz(3e-7);
        row(3, -1, simple(s));
        elastic(3, s);
    }
    {
        ChElasticityCosseratSimple s(2e-7, 3e-7, 1.5e-7, 8e8, 2.1e9, 1.1e-3, 0.8, 0.85);
        row(4, -1, simple(s));
        elastic(4, s);
    }
    {
        ChElasticityCosseratAdvanced s;
        row(5, -1, cat(simple(s), axes(s)));
        elastic(5, s);
    }
    {
        ChElasticityCosseratAdvanced s(2e-7, 3e-7, 1.5e-7, 8e8, 2.1e9, 1.1e-3, 0.8, 0.85, 0.3, 0.01, -0.02, -0.2, 0.004,
                                       0.006);
        row(6, -1, cat(simple(s), axes(s)));
        elastic(6, s);
    }
    {
        ChElasticityCosseratGeneric s;
        elastic(7, s);
    }
    {
        ChElasticityCosseratAdvancedGeneric s;
        row(8, -1, axes(s));
        elastic(8, s);
    }
    {
        ChElasticityCosseratAdvancedGeneric s(2e6, 1e3, 4e2, 5e2, 6e5, 7e5, 0.4, 0.02, -0.01, -0.3, 0.005, 0.003);
        row(9, -1, axes(s));
        elastic(9, s);
    }
    {
        ChElasticityCosseratAdvancedGenericFPM s;
        row(10, -1, axes(s));
        elastic(10, s);
    }
    {
        ChMatrix66d k;
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                k(i, j) = (i == j ? 100. + 50 * i : 0.) + (i + j == 5 ? 3. : 0.);
        ChElasticityCosseratAdvancedGenericFPM s(k, 0.2, 0.01, -0.03, 0.1, 0.002, -0.004);
        s.UpdateStiffnessMatrix();  // documented as the duty of the caller
        row(11, -1, axes(s));
        elastic(11, s);
    }
    {
        ChDampingCosseratLinear d;
        auto re = d.GetDampingCoefficientsRe(), rk = d.GetDampingCoefficientsRk();
        row(12, -1, {re.x(), re.y(), re.z(), rk.x(), rk.y(), rk.z()});
        damped(12, d);
    }
    {
        auto s = std::make_shared<ChElasticityCosseratSimple>();
        s->SetYoungModulus(2e9);
        s->SetShearModulusFromPoisson(0.25);
        s->SetAsRectangularSection(0.03, 0.02);
        ChDampingCosseratRayleigh d(s, 0.01);
        row(13, -1, {d.GetBeta()});
        damped(13, d);
    }
    {
        ChInertiaCosseratSimple s;
        row(14, -1, uniform(s));
        s.SetAsRectangularSection(0.03, 0.02, 7800);
        row(15, -1, uniform(s));
        s.SetAsCircularSection(0.04, 2700);
        s.SetDensity(3000);
        row(16, -1, uniform(s));
        s.SetArea(2e-3);
        s.SetIyy(4e-7);
        s.SetIzz(5e-7);
        row(17, -1, uniform(s));
    }
    {
        ChInertiaCosseratAdvanced s;
        row(18, -1, inertia(s));
        ChInertiaCosseratMassref m;
        row(19, -1, inertia(m));
        m.SetMassPerUnitLength(2);
        m.SetCenterOfMass(0.01, -0.02);
        m.SetInertiasPerUnitLength(0.3, 0.5, -0.05);
        row(20, -1, inertia(m));
    }
    for (int c = 21; c <= 22; ++c) {
        std::unique_ptr<ChBeamSectionCosserat> s;
        if (c == 21)
            s.reset(new ChBeamSectionCosseratEasyRectangular(0.03, 0.02, 2e9, 7e8, 7800));
        else
            s.reset(new ChBeamSectionCosseratEasyCircular(0.04, 2e9, 7e8, 2700));
        double a, b, cc, d;
        s->GetDrawShape()->GetAABB(a, b, cc, d);
        auto in = std::dynamic_pointer_cast<ChInertiaCosseratSimple>(s->GetInertia());
        row(c, -1, {in->GetMassPerUnitLength(), in->GetInertiaJyyPerUnitLength(), in->GetInertiaJzzPerUnitLength(),
                    (double)s->GetDrawShape()->GetNumLines(), a, b, cc, d, (double)!s->GetPlasticity()});
        elastic(c, *s->GetElasticity());
    }
    {
        // A section with a lumped plasticity: the elastic path without a
        // history, then the return mapping from an unloaded history.
        auto k = std::make_shared<ChElasticityCosseratGeneric>();
        k->Ematrix().setZero();
        for (int i = 0; i < 6; ++i)
            k->Ematrix()(i, i) = 1e5 * (1 + i);
        auto p = std::make_shared<ChPlasticityCosseratLumped>();
        ChBeamSectionCosserat s(std::make_shared<ChInertiaCosseratSimple>(), k, p);
        std::vector<std::unique_ptr<ChBeamMaterialInternalData>> st;
        p->CreatePlasticityData(2, st);
        // Case 24: below the yield limits, where the documentation of
        // ComputeStiffnessMatrixElastoplastic promises the elastic matrix
        // but the lumped return mapping always returns true: an elastic
        // strain, and an axial stress just below its limit of 1000.
        static const double below[2][6] = {{1e-4, 2e-4, -1e-4, 1e-3, -1e-3, 5e-4},
                                           {0.0099999995, 0, 0, 0, 0, 0}};
        for (int k2 = 0; k2 < 5; ++k2) {
            const double* sk = k2 < 3 ? strains[k2] : below[k2 - 3];
            ChVector3d e(sk[0], sk[1], sk[2]), q(sk[3], sk[4], sk[5]);
            ChVector3d n, m, n2, m2;
            s.ComputeStress(n, m, e, q);
            st[1]->Copy(*st[0]);
            s.ComputeStress(n2, m2, e, q, st[1].get(), st[0].get());
            ChMatrix66d K;
            s.ComputeStiffnessMatrix(K, e, q, st[0].get());
            std::vector<double> v(sk, sk + 6);
            for (auto x : {n, m, n2, m2})
                v.insert(v.end(), {x.x(), x.y(), x.z()});
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j)
                    v.push_back(K(i, j));
            v.push_back(st[1]->p_strain_acc);
            row(k2 < 3 ? 23 : 24, k2 < 3 ? k2 : k2 - 3, v);
        }
    }
}

static void tapered(std::ostream& out) {
    out << std::setprecision(17);
    auto put = [&](int tag, std::vector<double> v) {
        out << tag;
        for (double x : v)
            out << ',' << x;
        out << '\n';
    };
    auto flat = [](const ChMatrix66d& m) {
        std::vector<double> v;
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                v.push_back(m(i, j));
        return v;
    };
    auto a = std::make_shared<ChBeamSectionTimoshenkoAdvancedGenericFPM>();
    auto b = std::make_shared<ChBeamSectionTimoshenkoAdvancedGenericFPM>();
    auto v = cat(flat(a->GetStiffnessMatrixFPM()), flat(a->GetMassMatrixFPM()));
    auto d = a->GetRayleighDamping();
    v = cat(v, {d.bx, d.by, d.bz, d.bt, d.alpha, a->GetArtificialFactorForShearDamping()});
    put(0, v);
    ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM t;
    t.SetSectionA(a);
    t.SetSectionB(b);
    t.SetLength(2.5);
    t.ComputeAverageSectionParameters();
    ChMatrixDynamic<> M(12, 12);
    t.ComputeInertiaMatrix(M);  // the public path that computes the average FPM
    put(1, flat(t.GetAverageFPM()));
    put(2, cat(flat(t.GetKlawAtPoint(0.3)), flat(t.GetMlawAtPoint(0.3))));
    put(3, {(double)(t.GetSectionA() == a), (double)(t.GetSectionB() == b)});
}

static void misc(std::ostream& out) {
    out << std::setprecision(17) << 0;
    for (int k = 0; k < 6; ++k)
        for (int j = 0; j < 9; ++j)
            out << ',' << rotutils::SerCoeff[k][j];
    for (int k = 0; k < 6; ++k)
        out << ',' << rotutils::SerTrunc[k];
    for (int k = 0; k < 6; ++k)
        out << ',' << rotutils::SerThrsh[k];
    out << '\n';
    ChVector3d local(0.1, -0.2, 0.3);
    ChGaussPoint gp(3, &local, 0.5);
    std::vector<double> v{(double)gp.GetNumber()};
    auto add = [&](const ChVector3d& c) { v = cat(v, {c.x(), c.y(), c.z()}); };
    add(gp.GetLocalCoordinates());
    add(gp.GetCoordinates());
    gp.SetCoordinates(ChVector3d(1.5, -2.5, 3.5));
    add(gp.GetCoordinates());
    gp.SetCoordinates(ChVector3d(4, 5, 6));
    add(gp.GetCoordinates());
    v = cat(v, {gp.GetWeight(), (double)gp.MatrB->rows(), (double)gp.MatrB->cols()});
    for (int i = 0; i < 6; ++i)
        v.push_back(gp.Strain(i));
    for (int i = 0; i < 6; ++i)
        v.push_back(gp.Stress(i));
    out << 1;
    for (double x : v)
        out << ',' << x;
    out << '\n' << 2;
    ChGaussIntegrationRule rule;
    for (int n = 0; n <= 4; ++n) {
        std::vector<ChGaussPoint*> points;
        rule.SetIntOnLine(n, &points);
        out << ',' << points.size();
    }
    out << '\n';
    auto put = [&](int tag, const ChMatrixDynamic<>& m) {
        out << tag;
        for (int i = 0; i < m.rows(); ++i)
            for (int j = 0; j < m.cols(); ++j)
                out << ',' << m(i, j);
        out << '\n';
    };
    ChMatrixDynamic<> K(7, 5);
    for (int i = 0; i < 7; ++i)
        for (int j = 0; j < 5; ++j)
            K(i, j) = 0.1 * (i + 1) - 0.07 * (j + 1) * (j + 1) + 0.013 * i * j;
    put(3, K);
    ChMatrix33<> R1(0.7, ChVector3d(1, 2, 3).GetNormalized());
    ChMatrix33<> R2(-1.3, ChVector3d(-2, 0.5, 1).GetNormalized());
    ChMatrixDynamic<> R(2, 9);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            R(0, 3 * i + j) = R1(i, j);
            R(1, 3 * i + j) = R2(i, j);
        }
    put(4, R);
    ChMatrixDynamic<> Kt = K.transpose();
    std::vector<ChMatrix33<>*> list{&R1, &R2};
    ChMatrixDynamic<> CK = ChMatrixDynamic<>::Zero(7, 5), KC = ChMatrixDynamic<>::Zero(5, 7);
    ChMatrixCorotation::ComputeCK(K, R1, 2, CK);
    put(5, CK);
    ChMatrixCorotation::ComputeKCt(Kt, R1, 2, KC);
    put(6, KC);
    CK.setZero();
    KC.setZero();
    ChMatrixCorotation::ComputeCK(K, list, 2, CK);
    put(7, CK);
    ChMatrixCorotation::ComputeKCt(Kt, list, 2, KC);
    put(8, KC);
    // Current positions: a stretch, a shear and the rotation R1 of p0.
    auto moved = [&](const ChVector3d& p) {
        return R1 * ChVector3d(1.1 * p.x() + 0.05 * p.y(), 0.95 * p.y(), p.z() + 0.02 * p.x());
    };
    std::vector<ChVector3d> tp{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.5, 0, 0},
                               {0.5, 0.5, 0}, {0, 0.5, 0}, {0, 0, 0.5}, {0.5, 0, 0.5}, {0, 0.5, 0.5}};
    std::vector<std::shared_ptr<ChNodeFEAxyz>> tn;
    for (auto& p : tp)
        tn.push_back(std::make_shared<ChNodeFEAxyz>(p));
    auto material = std::make_shared<ChContinuumElastic>(2e9, 0.3, 1000);
    ChElementTetraCorot_10 tetra;
    tetra.SetNodes(tn[0], tn[1], tn[2], tn[3], tn[4], tn[5], tn[6], tn[7], tn[8], tn[9]);
    tetra.SetMaterial(material);
    tetra.SetupInitial(nullptr);
    std::vector<double> v9;
    for (unsigned n = 0; n < 4; ++n) {
        auto x = tetra.GetTetrahedronNode(n)->GetX0();
        v9 = cat(v9, {x.x(), x.y(), x.z()});
    }
    for (auto& n : tn)
        n->SetPos(moved(n->GetX0()));
    tetra.UpdateRotation();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            v9.push_back(tetra.Rotation()(i, j));
    out << 9;
    for (double x : v9)
        out << ',' << x;
    out << '\n';
    std::vector<ChVector3d> hp{{0, 0, 0}, {0, 0, 1}, {1, 0, 1}, {1, 0, 0}, {0, 1, 0}, {0, 1, 1}, {1, 1, 1}, {1, 1, 0}};
    std::vector<std::shared_ptr<ChNodeFEAxyz>> hn;
    for (auto& p : hp)
        hn.push_back(std::make_shared<ChNodeFEAxyz>(p));
    ChElementHexaCorot_8 hexa;
    hexa.SetNodes(hn[0], hn[1], hn[2], hn[3], hn[4], hn[5], hn[6], hn[7]);
    for (auto& n : hn)
        n->SetPos(moved(n->GetX0()));
    hexa.UpdateRotation();
    out << 10;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            out << ',' << hexa.Rotation()(i, j);
    out << '\n';
    auto na = std::make_shared<ChNodeFEAxyz>(ChVector3d(0.1, 0.2, 0.3));
    auto nb = std::make_shared<ChNodeFEAxyz>(ChVector3d(1.2, -0.4, 0.5));
    auto ends = [&](std::vector<double> v, ChElementBase& e) {
        for (unsigned n = 0; n < 2; ++n) {
            auto x = std::static_pointer_cast<ChNodeFEAxyz>(e.GetNode(n))->GetX0();
            v = cat(v, {x.x(), x.y(), x.z()});
        }
        return v;
    };
    ChElementSpring spring;
    std::vector<double> v11{spring.GetSpringCoefficient(), spring.GetDampingCoefficient()};
    spring.SetNodes(na, nb);
    spring.SetSpringCoefficient(250);
    spring.SetDampingCoefficient(0.3);
    v11 = ends(cat(v11, {spring.GetSpringCoefficient(), spring.GetDampingCoefficient()}), spring);
    out << 11;
    for (double x : v11)
        out << ',' << x;
    out << '\n';
    ChElementBar bar;
    auto getters = [&] {
        return std::vector<double>{bar.GetArea(), bar.GetDensity(), bar.GetYoungModulus(), bar.GetRayleighDamping()};
    };
    auto v12 = getters();
    bar.SetNodes(na, nb);
    bar.SetArea(0.02);
    bar.SetDensity(7800);
    bar.SetYoungModulus(2.1e11);
    bar.SetRayleighDamping(0.015);
    v12 = ends(cat(v12, getters()), bar);
    out << 12;
    for (double x : v12)
        out << ',' << x;
    out << '\n';
}

template <class Builder>
static void frames(std::ostream& out, int tag, Builder& builder, int n) {
    out << tag << ',' << n;
    for (auto& node : builder.GetLastBeamNodes()) {
        auto p = node->Frame().GetPos();
        auto q = node->Frame().GetRot();
        out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ','
            << q.e3();
    }
    for (auto& e : builder.GetLastBeamElements()) {
        out << ',' << e->GetNodeA()->GetIndex() - 1 << ',' << e->GetNodeB()->GetIndex() - 1;
        for (auto q : {e->GetNodeAreferenceRot(), e->GetNodeBreferenceRot()})
            out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
    }
    out << '\n';
}

static void builders(std::ostream& out) {
    out << std::setprecision(17);
    const ChVector3d A(0.1, 0.2, -0.3), B(1.5, -0.4, 0.9), Y(0, 1, 0.2);
    auto node = [](std::shared_ptr<ChMesh>& mesh, const ChVector3d& p, double angle, const ChVector3d& axis) {
        auto n = std::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p, QuatFromAngleAxis(angle, axis.GetNormalized())));
        mesh->AddNode(n);
        return n;
    };
    auto tsect = std::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGeneric>();
    auto fsect = std::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM>();
    {
        auto mesh = std::make_shared<ChMesh>();
        ChBuilderBeamTaperedTimoshenko b;
        b.BuildBeam(mesh, tsect, 3, A, B, Y);
        frames(out, 0, b, 3);
    }
    {
        auto mesh = std::make_shared<ChMesh>();
        auto na = node(mesh, A, 0.4, ChVector3d(1, -1, 2)), nb = node(mesh, B, -0.9, ChVector3d(0, 1, 1));
        ChBuilderBeamTaperedTimoshenko b;
        b.BuildBeam(mesh, tsect, 4, na, nb, Y);
        frames(out, 1, b, 4);
    }
    {
        auto mesh = std::make_shared<ChMesh>();
        auto na = node(mesh, A, 0.4, ChVector3d(1, -1, 2));
        ChBuilderBeamTaperedTimoshenko b;
        b.BuildBeam(mesh, tsect, 2, na, B, Y);
        frames(out, 2, b, 2);
    }
    {
        auto mesh = std::make_shared<ChMesh>();
        auto na = node(mesh, A, 0.4, ChVector3d(1, -1, 2)), nb = node(mesh, B, -0.9, ChVector3d(0, 1, 1));
        ChBuilderBeamTaperedTimoshenkoFPM b;
        b.BuildBeam(mesh, fsect, 4, na, nb, Y);
        frames(out, 3, b, 4);
    }
    {
        auto mesh = std::make_shared<ChMesh>();
        auto na = node(mesh, A, 0.4, ChVector3d(1, -1, 2));
        ChBuilderBeamEuler b;
        b.BuildBeam(mesh, std::make_shared<ChBeamSectionEulerSimple>(), 3, na, B, Y);
        frames(out, 4, b, 3);
    }
    auto csect = std::make_shared<ChBeamSectionCableANCF>();
    auto cable = [&](int tag, ChBuilderCableANCF& b, int n) {
        out << tag << ',' << n << ',' << b.GetLastBeamElements()[0]->GetRestLength();
        for (auto& node : b.GetLastBeamNodes()) {
            auto p = node->GetPos();
            auto d = node->GetSlope1();
            out << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << d.x() << ',' << d.y() << ',' << d.z();
        }
        for (auto& e : b.GetLastBeamElements())
            out << ',' << e->GetNodeA()->GetIndex() - 1 << ',' << e->GetNodeB()->GetIndex() - 1;
    };
    {
        auto mesh = std::make_shared<ChMesh>();
        ChBuilderCableANCF b;
        b.BuildBeam(mesh, csect, 4, A, B);
        cable(5, b, 4);
        out << '\n';
    }
    {
        auto mesh = std::make_shared<ChMesh>();
        mesh->AddNode(std::make_shared<ChNodeFEAxyzD>(ChVector3d(0, 0, 0)));
        mesh->AddNode(std::make_shared<ChNodeFEAxyzD>(ChVector3d(1, 0, 0)));
        std::vector<std::vector<int>> nodes{{0, 1}}, nbrs{{0}, {0}};
        ChBuilderCableANCF b;
        b.BuildBeam(mesh, csect, 3, A, B, nodes, nbrs);
        cable(6, b, 3);
        for (auto* lists : {&nodes, &nbrs}) {
            out << ',' << lists->size();
            for (auto& l : *lists) {
                out << ',' << l.size();
                for (int k : l)
                    out << ',' << k;
            }
        }
        out << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc != 6)
        return 1;
    std::ofstream shape(argv[1]), cos(argv[2]), tap(argv[3]), oth(argv[4]), bld(argv[5]);
    if (!shape || !cos || !tap || !oth || !bld)
        return 1;
    builders(bld);
    shapes(shape);
    cosserat(cos);
    tapered(tap);
    misc(oth);
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out/fea-sections-shape.csv" "$out/fea-sections-cosserat.csv" "$out/fea-sections-tapered.csv" "$out/fea-sections-misc.csv" "$out/fea-sections-builder.csv"
awk -F, 'NF!=7 || /nan|inf/ {exit 1}' "$out/fea-sections-shape.csv"
awk -F, '/nan|inf/ || ($2>=0 && NF!=($1>=23 ? 57 : 50)) {exit 1}' "$out/fea-sections-cosserat.csv"
awk -F, '/nan|inf/ {exit 1} END {if (NR!=4) exit 1}' "$out/fea-sections-tapered.csv"
awk -F, '/nan|inf/ {exit 1} END {if (NR!=13) exit 1}' "$out/fea-sections-misc.csv"
awk -F, '/nan|inf/ {exit 1} END {if (NR!=7) exit 1}' "$out/fea-sections-builder.csv"
