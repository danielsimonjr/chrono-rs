#!/usr/bin/env bash
# Usage: bash fea-ancf-3813-9-plastic.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes one headerless CSV file with 17 significant digits to OUT:
#   ancf-3813-9-plastic.csv   ChElementHexaANCF_3813_9 with the Hencky strain formulation: elastic, J2,
#                             Drucker-Prager (types 1, 2, 3) and Drucker-Prager with cap along loaded, unloaded,
#                             reversed and reloaded paths of prescribed nodal coordinates
# Every option that the class leaves uninitialised is set, and the plastic state starts from SetCCPInitial(identity)
# because Chrono's default (zero) has no finite logarithmic strain. Matrices are row-major; the plastic state lists the
# eight Gauss points in the order of the integration loop, each with alpha and then CCPinv (row-major).
# Setting GEN_SYNTAX_ONLY=1 only checks that the generator compiles.
# Records:
#   1 case, law, E, nu, rho, alpha, yield, slope, iterations, tol, friction, dilatancy, type, capBeta, n, x[n], y[n]
#        law: 0 elastic Hencky, 1 J2, 2 Drucker-Prager, 3 Drucker-Prager with cap
#   2 case, x0[33], lenX, lenY, lenZ
#   3 case, step, x[33], v[33], Fi[33], alpha[8], CCPinv[72], H[1089]    H = ComputeKRMmatricesGlobal(1, 0.5, 0)
#   9 case, step, x[33], v[33]          ComputeInternalForces threw; the case stops
#   7 case, entries[84]                 SaveInternalState after the path
#   8 case, x[33], v[33], Fi[33]        a new element after LoadInternalState of record 7, evaluated at the last state
#   6 case, alpha, value, slope          ComputeHardening below, at and inside the table and above it (cap cases)
set -euo pipefail
if (( $# != 2 )); then
    echo "usage: $0 BUILD OUT" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
cat > "$out/ancf-3813-9-plastic.cpp" <<'CPP'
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
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

// SetupInitial is private.
#define private public
#include "chrono/fea/ChElementHexaANCF_3813_9.h"
#include "chrono/fea/ChContinuumMaterial.h"
#include "chrono/fea/ChNodeFEAcurv.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/input_output/ChCheckpointBlock.h"
#undef private

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Elem = ChElementHexaANCF_3813_9;
using Node = ChNodeFEAxyz;
using CNode = ChNodeFEAcurv;

constexpr int NS = 11;      // shape functions
constexpr int N = 3 * NS;   // coordinates of the element

struct Row {
    std::ostream& o;
    explicit Row(std::ostream& stream, int code) : o(stream) { o << code; }
    ~Row() { o << '\n'; }
    Row& operator()(double v) {
        o << ',' << v;
        return *this;
    }
    Row& operator()(const Vec& v) { return (*this)(v.x())(v.y())(v.z()); }
    template <class D>
    Row& operator()(const Eigen::MatrixBase<D>& v) {
        for (int i = 0; i < v.size(); ++i)
            (*this)(v(i));
        return *this;
    }
    Row& Matrix(const ChMatrixDynamic<>& m) {
        for (int i = 0; i < m.rows(); ++i)
            for (int j = 0; j < m.cols(); ++j)
                (*this)(m(i, j));
        return *this;
    }
};

using AX = std::array<double, N>;

static void Put(AX& a, int n, const Vec& u) {
    for (int c = 0; c < 3; ++c)
        a[3 * n + c] = u[c];
}

static Vec Get(const AX& a, int n) {
    return Vec(a[3 * n], a[3 * n + 1], a[3 * n + 2]);
}

struct Law {
    int law;  // 0 elastic, 1 J2, 2 DP, 3 DP cap
    double yield, slope;
    int iterations;
    double tol, friction, dilatancy;
    int type;
    double cap_beta;
    std::vector<double> tx, ty;
};

// One step of a path: scale of the smooth field, axial stretch, dilation, scale of the velocity field.
struct Step {
    double s, ex, ev, vs;
};

struct Case {
    double E, nu, rho, alpha;
    double a, b, c;     // box dimensions
    bool skew;          // shear the box and give it reference curvature
    double amp;         // amplitude of the smooth field
    Law law;
    std::vector<Step> path;
};

static Vec Field(const Vec& p, double amp) {
    return amp * Vec(std::sin(3 * p.x() + p.y()), std::cos(2 * p.y() + 0.5), 0.5 * p.x() * p.y() + std::sin(2 * p.x() + p.z()));
}

static AX Reference(const Case& k) {
    const double a = k.a, b = k.b, c = k.c;
    Vec p[8] = {Vec(0, 0, 0), Vec(a, 0, 0), Vec(a, b, 0), Vec(0, b, 0), Vec(0, 0, c), Vec(a, 0, c), Vec(a, b, c), Vec(0, b, c)};
    AX x{};
    for (int n = 0; n < 8; ++n) {
        Vec q = p[n];
        if (k.skew)
            q = Vec(q.x() + 0.3 * q.z() + 0.02 * q.y(), q.y() + 0.2 * q.z() + 0.1 * q.x(), q.z() + 0.05 * q.x() * q.y() / 0.2);
        Put(x, n, q);
    }
    if (k.skew) {
        Put(x, 8, Vec(0.02, -0.01, 0.015));
        Put(x, 9, Vec(-0.01, 0.03, 0.));
        Put(x, 10, Vec(0.005, 0.01, -0.02));
    }
    return x;
}

static void State(const AX& x0, const Case& k, const Step& st, AX& x, AX& v) {
    for (int n = 0; n < NS; ++n) {
        Vec p = Get(x0, n);
        Vec u = Field(p, st.s * k.amp);
        if (n < 8)
            u += Vec(st.ex * p.x(), 0, 0) + st.ev * p;
        Put(x, n, p + u);
        Put(v, n, Field(p + Vec(0.1, 0.2, 0.), st.vs));
    }
}

struct Nodes {
    std::vector<std::shared_ptr<Node>> xyz;
    std::shared_ptr<CNode> curv;
};

static Nodes MakeNodes(const AX& x) {
    Nodes nodes;
    for (int n = 0; n < 8; ++n)
        nodes.xyz.push_back(std::make_shared<Node>(Get(x, n)));
    nodes.curv = std::make_shared<CNode>(Get(x, 8), Get(x, 9), Get(x, 10));
    return nodes;
}

static void SetNodeStates(const Nodes& nodes, const AX& x, const AX& v) {
    for (int n = 0; n < 8; ++n) {
        nodes.xyz[n]->SetPos(Get(x, n));
        nodes.xyz[n]->SetPosDt(Get(v, n));
    }
    nodes.curv->SetCurvatureXX(Get(x, 8));
    nodes.curv->SetCurvatureYY(Get(x, 9));
    nodes.curv->SetCurvatureZZ(Get(x, 10));
    nodes.curv->SetCurvatureXX_dt(Get(v, 8));
    nodes.curv->SetCurvatureYY_dt(Get(v, 9));
    nodes.curv->SetCurvatureZZ_dt(Get(v, 10));
}

static std::shared_ptr<Elem> MakeElement(const Case& k, const AX& x0, Nodes& nodes) {
    nodes = MakeNodes(x0);
    auto el = std::make_shared<Elem>();
    el->SetNodes(nodes.xyz[0], nodes.xyz[1], nodes.xyz[2], nodes.xyz[3], nodes.xyz[4], nodes.xyz[5], nodes.xyz[6],
                 nodes.xyz[7], nodes.curv);
    el->SetDimensions(Vec(k.a, k.b, k.c));
    el->SetMaterial(std::make_shared<ChContinuumElastic>(k.E, k.nu, k.rho));
    el->SetAlphaDamp(k.alpha);
    el->SetStrainFormulation(Elem::StrainFormulation::Hencky);
    el->SetPlasticity(k.law.law != 0);
    el->SetDruckerPrager(k.law.law >= 2);
    switch (k.law.law) {
        case 2:
            el->SetPlasticityFormulation(Elem::PlasticityFormulation::DruckerPrager);
            break;
        case 3:
            el->SetPlasticityFormulation(Elem::PlasticityFormulation::DruckerPrager_Cap);
            break;
        default:
            el->SetPlasticityFormulation(Elem::PlasticityFormulation::J2);
            break;
    }
    el->SetYieldStress(k.law.yield);
    el->SetHardeningSlope(k.law.slope);
    el->SetDPIterationNo(k.law.iterations);
    el->SetDPYieldTol(k.law.tol);
    el->SetFriction(k.law.friction);
    el->SetDilatancy(k.law.dilatancy);
    el->SetDPType(k.law.type);
    el->SetDPCapBeta(k.law.cap_beta);
    const int n = (int)k.law.tx.size();
    ChMatrixDynamic<double> tx(std::max(n, 1), 1), ty(std::max(n, 1), 1);
    tx.setZero();
    ty.setZero();
    for (int i = 0; i < n; ++i) {
        tx(i, 0) = k.law.tx[i];
        ty(i, 0) = k.law.ty[i];
    }
    el->SetDPVector1(tx);
    el->SetDPVector2(ty);
    el->SetDPVectorSize(n);
    ChMatrixNM<double, 9, 8> ccp;
    ccp.setZero();
    for (int p = 0; p < 8; ++p)
        ccp(0, p) = ccp(4, p) = ccp(8, p) = 1.0;
    el->SetCCPInitial(ccp);
    el->SetupInitial(nullptr);
    return el;
}

static std::vector<Case> Cases() {
    std::vector<Case> cases;
    const Law elastic{0, 0., 0., 1, 1e-8, 0., 0., 1, 1., {}, {}};
    // 0: elastic Hencky, damped, skewed and curved, with a large rotation-free deformation
    cases.push_back({2.0e7, 0.3, 1000., 0.002, 0.4, 0.2, 0.1, true, 0.05, elastic,
                     {{0., 0., 0., 0.}, {0.5, 0.02, 0.01, 0.3}, {1., 0.1, -0.05, 0.5}, {2., -0.15, 0.08, 0.}}});
    // 1: J2 with linear hardening: load, unload, reverse, reload
    {
        Law j2{1, 4.0e5, 2.0e6, 1, 1e-8, 0., 0., 1, 1., {}, {}};
        std::vector<Step> path;
        for (double e : {0., 1e-3, 3e-3, 6e-3, 3e-3, 0., -4e-3, -8e-3, 0., 9e-3})
            path.push_back({e / 6e-3, e, 0., 0.});
        cases.push_back({2.0e8, 0.3, 7800., 0., 0.2, 0.2, 0.2, false, 1e-3, j2, path});
    }
    // 2: perfect J2 (zero slope), skewed and curved, damped with velocities
    {
        Law j2{1, 2.0e5, 0., 1, 1e-8, 0., 0., 1, 1., {}, {}};
        std::vector<Step> path;
        double vs = 0.05;
        for (double e : {0., 2e-3, 5e-3, 8e-3, 4e-3, -2e-3, -9e-3, 1e-2}) {
            path.push_back({e / 5e-3, e, 0., vs});
            vs = -vs;
        }
        cases.push_back({2.0e8, 0.25, 7800., 0.001, 0.4, 0.2, 0.1, true, 1e-3, j2, path});
    }
    // 3-5: Drucker-Prager types 1, 2, 3: shear under pressure onto the cone, unloading, dilation to the apex, reloading
    const double frictions[3] = {30., 25., 35.};
    const double dilatancies[3] = {10., 0., 35.};
    for (int t = 1; t <= 3; ++t) {
        Law dp{2, 2.0e4, (t == 2) ? 0. : 1.0e6, 30, 1e-6, frictions[t - 1], dilatancies[t - 1], t, 1., {}, {}};
        std::vector<Step> path = {{0., 0., 0., 0.},      {0., 0., -2e-3, 0.},    {1., 2e-3, -2e-3, 0.},
                                  {2., 4e-3, -2e-3, 0.}, {1., 2e-3, -1e-3, 0.},  {0., 0., 0., 0.},
                                  {1., 2e-3, 3e-3, 0.},  {-1., -2e-3, -3e-3, 0.}, {2., 4e-3, -3e-3, 0.}};
        cases.push_back({1.0e8, 0.3, 2000., 0., 0.2, 0.2, 0.2, false, 1e-3, dp, path});
    }
    // 6: Drucker-Prager with cap: compression onto the cap and the cone-cap corner, unloading, shear
    {
        Law cap{3, 1.0e5, 1.0e6, 50, 1e-8, 30., 20., 2, 1.2, {0., 0.02, 0.1}, {5.0e5, 8.0e5, 1.2e6}};
        std::vector<Step> path = {{0., 0., 0., 0.},      {0.2, 0., -2e-3, 0.},  {0.3, 0., -5e-3, 0.},
                                  {0.5, 0., -8e-3, 0.},  {3., 3e-3, -8e-3, 0.}, {1., 0., -4e-3, 0.},
                                  {0., 0., 0., 0.},      {4., 4e-3, -3e-3, 0.}, {1., 0., -1.2e-2, 0.},
                                  {2., 2e-3, 1e-3, 0.}};
        cases.push_back({1.0e8, 0.3, 2000., 0., 0.2, 0.2, 0.2, false, 1e-3, cap, path});
    }
    // 7: Drucker-Prager with zero friction and dilatancy (eta and etab replaced by 1e-6), shear type
    {
        Law dp{2, 2.0e4, 1.0e6, 30, 1e-6, 0., 0., 3, 1., {}, {}};
        std::vector<Step> path = {{0., 0., 0., 0.}, {1., 2e-3, -2e-3, 0.}, {2., 4e-3, -2e-3, 0.}, {0., 0., 0., 0.}, {1., 2e-3, 3e-3, 0.}};
        cases.push_back({1.0e8, 0.3, 2000., 0., 0.2, 0.2, 0.2, false, 1e-3, dp, path});
    }
    // 8: the cap law with one iteration and a tolerance below rounding: Chrono throws in the cone return
    {
        Law cap{3, 1.0e5, 1.0e6, 1, 1e-30, 30., 20., 2, 1.2, {0., 0.02, 0.1}, {5.0e5, 8.0e5, 1.2e6}};
        std::vector<Step> path = {{0., 0., 0., 0.}, {3., 6e-3, 0., 0.}};
        cases.push_back({1.0e8, 0.3, 2000., 0., 0.2, 0.2, 0.2, false, 1e-3, cap, path});
    }
    // 9: Drucker-Prager with two iterations and a tolerance below rounding: the first Newton step leaves a residual of
    // rounding size, the second subtracts the cumulative DGamma once more and stops on the signed test Yfunc1 < tol
    {
        Law dp{2, 2.0e4, 1.0e6, 2, 1e-30, 30., 10., 1, 1., {}, {}};
        std::vector<Step> path = {{0., 0., 0., 0.}, {0., 0., -2e-3, 0.}, {1., 2e-3, -2e-3, 0.}, {2., 4e-3, -2e-3, 0.}};
        cases.push_back({1.0e8, 0.3, 2000., 0., 0.2, 0.2, 0.2, false, 1e-3, dp, path});
    }
    // 10: the cap law with an axis ratio below one: the cap ellipse ends before the cone apex, so a state of small
    // pressure is outside the cap (YieldFunc_Cap > 0) yet elastic because the pressure is above the cap centre
    {
        Law cap{3, 1.0e5, 1.0e6, 50, 1e-8, 30., 20., 2, 0.5, {0., 0.02, 0.1}, {5.0e5, 8.0e5, 1.2e6}};
        std::vector<Step> path = {{0., 0., 0., 0.}, {0.3, 3e-4, 0., 0.}, {0.5, 0., -8e-3, 0.}, {0., 0., 0., 0.}};
        cases.push_back({1.0e8, 0.3, 2000., 0., 0.2, 0.2, 0.2, false, 1e-3, cap, path});
    }
    return cases;
}

static void Run(std::ostream& out) {
    out << std::setprecision(17);
    const auto cases = Cases();
    for (size_t ci = 0; ci < cases.size(); ++ci) {
        const Case& k = cases[ci];
        const AX x0 = Reference(k);
        Nodes nodes;
        auto el = MakeElement(k, x0, nodes);
        {
            Row row(out, 1);
            row(double(ci))(double(k.law.law))(k.E)(k.nu)(k.rho)(k.alpha)(k.law.yield)(k.law.slope)(double(k.law.iterations));
            row(k.law.tol)(k.law.friction)(k.law.dilatancy)(double(k.law.type))(k.law.cap_beta)(double(k.law.tx.size()));
            for (double v : k.law.tx)
                row(v);
            for (double v : k.law.ty)
                row(v);
        }
        {
            Row row(out, 2);
            row(double(ci));
            for (double v : x0)
                row(v);
            row(k.a)(k.b)(k.c);
        }
        if (k.law.law == 3) {
            for (double a : {-0.01, 0., 0.01, 0.02, 0.05, 0.1, 0.3}) {
                double val = 0, der = 0;
                el->ComputeHardening(a, val, der);
                Row(out, 6)(double(ci))(a)(val)(der);
            }
        }
        AX x{}, v{};
        bool failed = false;
        for (size_t si = 0; si < k.path.size(); ++si) {
            State(x0, k, k.path[si], x, v);
            SetNodeStates(nodes, x, v);
            ChVectorDynamic<> fi(N);
            try {
                el->ComputeInternalForces(fi);
            } catch (const std::exception&) {
                Row row(out, 9);
                row(double(ci))(double(si));
                for (double a : x)
                    row(a);
                for (double a : v)
                    row(a);
                failed = true;
                break;
            }
            ChMatrixDynamic<> h(N, N);
            el->ComputeKRMmatricesGlobal(h, 1., 0.5, 0.);
            Row row(out, 3);
            row(double(ci))(double(si));
            for (double a : x)
                row(a);
            for (double a : v)
                row(a);
            row(fi);
            for (int p = 0; p < 8; ++p)
                row(el->m_Alpha_Plast(p));
            for (int p = 0; p < 8; ++p)
                for (int c = 0; c < 9; ++c)
                    row(el->m_CCPinv_Plast(c, p));
            row.Matrix(h);
        }
        if (failed)
            continue;
        ChCheckpointWriter writer;
        el->SaveInternalState(writer);
        {
            Row row(out, 7);
            row(double(ci));
            for (const auto& e : writer.GetEntries())
                row(e.value);
        }
        // A fresh element restored from the checkpoint, evaluated at the last state.
        Nodes nodes2;
        auto el2 = MakeElement(k, x0, nodes2);
        ChCheckpointReader reader(writer.GetEntries());
        el2->LoadInternalState(reader);
        SetNodeStates(nodes2, x, v);
        ChVectorDynamic<> fi(N);
        el2->ComputeInternalForces(fi);
        Row row(out, 8);
        row(double(ci));
        for (double a : x)
            row(a);
        for (double a : v)
            row(a);
        row(fi);
    }
}

int main() {
    std::ofstream o("ancf-3813-9-plastic.csv");
    Run(o);
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/ancf-3813-9-plastic.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/ancf-3813-9-plastic.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/ancf-3813-9-plastic"
(cd "$out" && timeout 300 "$out/ancf-3813-9-plastic")
