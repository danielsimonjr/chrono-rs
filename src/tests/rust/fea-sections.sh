#!/usr/bin/env bash
# Build with an existing Chrono_core and write the beam section oracles.
# fea-sections-shape.csv rows: case, line, point, y, z, normal y, normal z.
# Box rows (case 100+k): 100+k, lines, points, ymin, ymax, zmin, zmax.
# fea-sections-cosserat.csv rows: case, sample, values. Sample -1 holds the
# getters of the case; samples 0..2 hold strain6 (or rate6), stress6 and the
# 6x6 tangent (or damping matrix) row major, at three strains.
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
        for (int k2 = 0; k2 < 3; ++k2) {
            ChVector3d e(strains[k2][0], strains[k2][1], strains[k2][2]), q(strains[k2][3], strains[k2][4], strains[k2][5]);
            ChVector3d n, m, n2, m2;
            s.ComputeStress(n, m, e, q);
            st[1]->Copy(*st[0]);
            s.ComputeStress(n2, m2, e, q, st[1].get(), st[0].get());
            ChMatrix66d K;
            s.ComputeStiffnessMatrix(K, e, q, st[0].get());
            std::vector<double> v(strains[k2], strains[k2] + 6);
            for (auto x : {n, m, n2, m2})
                v.insert(v.end(), {x.x(), x.y(), x.z()});
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j)
                    v.push_back(K(i, j));
            v.push_back(st[1]->p_strain_acc);
            row(23, k2, v);
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 3)
        return 1;
    std::ofstream shape(argv[1]), cos(argv[2]);
    if (!shape || !cos)
        return 1;
    shapes(shape);
    cosserat(cos);
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" "$out/fea-sections-shape.csv" "$out/fea-sections-cosserat.csv"
awk -F, 'NF!=7 || /nan|inf/ {exit 1}' "$out/fea-sections-shape.csv"
awk -F, '/nan|inf/ || ($2>=0 && NF!=($1==23 ? 57 : 50)) {exit 1}' "$out/fea-sections-cosserat.csv"
