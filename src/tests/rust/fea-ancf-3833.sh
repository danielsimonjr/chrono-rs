#!/usr/bin/env bash
# Usage: bash fea-ancf-3833.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes two headerless CSV files with 17 significant digits to OUT:
#   ancf-3833-element.csv   ChElementShellANCF_3833 element records
#   ancf-3833-mesh.csv      static and transient mesh problems for both internal force methods
# The 72 coordinates of an element are the position and the two slope vectors (the thickness gradient and the thickness curvature) of the nodes A, B, C, D, E, F, G, H (9 per node); E, F, G, H are the mid-edge nodes of the edges AB, BC, CD, DA.
# The internal force method (0 continuous integration, 1 pre-integration) is a column of the records that depend on it.
# The strain order of the element is (xx, yy, zz, yz, xz, xy). Matrices are row-major.
# The generator makes the private members of the Chrono classes visible so that the rotated matrix of elastic
# coefficients and the shape functions can be written.
# Element records (positions in metres):
#   1 case, layer, kind, thickness, angle, rho, E[3], nu[3], G[3]            layer specification, bottom to top
#   2 case, x0[72], lenX, lenY, alpha, offset, GetDensity, thickness     (lenX and lenY only enter EvaluateSectionFrame)
#   6 case, layer, D[36]                                                     rotated and reordered matrix of the layer
#   4 case, pair, xi, eta, zeta, thickness, zoffset, S[24], Sxi[24], Seta[24], Szeta[24], detJ0
#   3 case, method, state, x[72], v[72], Fi[72], K w[72], R w[72]            w is the probe vector of the generator
#                                  states: 0 reference, 1 rigid motion with velocities, 2 smooth deformation, 3 large
#                                  deformation plus rigid motion, 4 a slightly changed state 2, 5 a change of 1e-9
#   9 case, method, state, K[5184], R[5184]                                  ComputeKRMmatricesGlobal(1,0,0) and (0,1,0)
#   10 case, M[5184]                                                         ComputeKRMmatricesGlobal(0,0,1)
#   8 case, g[3], Fg[72]                                                     ComputeGravityForces
#   7 case, layer, xi, eta, zeta, E[9], S[9], vonMises                      state 3, continuous integration
#   5 case, xi, eta, zeta, F[6], Qi[72], detJ2, Qi3[72], detJ3              ComputeNF at state 2
#   12 case, xi, eta, point[3], velnorm[3], normal[3]                       section functions at state 2
# Mesh records: 10 id, pos[3], D[6], fixed, force[3]; 11 id, nodes[8]; 12 method, id, pos[3], D[6] (DoStaticLinear);
# 13 method, step, time, then (pos[3], D[6], pos_dt[3], D_dt[6]) per node (linearized implicit Euler).
# Setting GEN_SYNTAX_ONLY=1 only checks that the generator compiles.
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
cat > "$out/ancf-3833.cpp" <<'CPP'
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

// The rotated stiffness matrix and the shape functions are private members.
#define private public
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChMaterialShellANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzDD.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#undef private

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Elem = ChElementShellANCF_3833;
using Node = ChNodeFEAxyzDD;

constexpr int NN = 8;       // nodes of the element
constexpr int SLOTS = 3;    // vectors per node: position and two slopes
constexpr int ND = 3 * SLOTS;
constexpr int N = NN * ND;  // coordinates of the element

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

struct LayerSpec {
    int kind;  // 0 isotropic constructor, 1 orthotropic constructor
    double thickness, angle, rho;
    double E[3], nu[3], G[3];
};

using AX = std::array<double, N>;

struct Geometry {
    AX x0;
    double lenX, lenY, alpha, offset;
    std::vector<LayerSpec> layers;
};

static LayerSpec Iso(double t, double angle, double rho, double E, double nu) {
    double G = 0.5 * E / (1 + nu);
    return {0, t, angle, rho, {E, E, E}, {nu, nu, nu}, {G, G, G}};
}

static LayerSpec Ortho(double t, double angle, double rho, Vec E, Vec nu, Vec G) {
    return {1, t, angle, rho, {E.x(), E.y(), E.z()}, {nu.x(), nu.y(), nu.z()}, {G.x(), G.y(), G.z()}};
}

static std::shared_ptr<ChMaterialShellANCF> MakeMaterial(const LayerSpec& s) {
    if (s.kind == 0)
        return std::make_shared<ChMaterialShellANCF>(s.rho, s.E[0], s.nu[0]);
    return std::make_shared<ChMaterialShellANCF>(s.rho, Vec(s.E[0], s.E[1], s.E[2]), Vec(s.nu[0], s.nu[1], s.nu[2]),
                                                 Vec(s.G[0], s.G[1], s.G[2]));
}

static AX Pack(const Vec p[NN], const Vec d1[NN], const Vec d2[NN]) {
    AX x{};
    for (int n = 0; n < NN; ++n) {
        const Vec* s[SLOTS] = {p, d1, d2};
        for (int k = 0; k < SLOTS; ++k)
            for (int c = 0; c < 3; ++c)
                x[ND * n + 3 * k + c] = s[k][n][c];
    }
    return x;
}

// Mid-edge nodes E, F, G, H lie between the corners A-B, B-C, C-D, D-A.
static void MidNodes(Vec p[NN]) {
    p[4] = 0.5 * (p[0] + p[1]);
    p[5] = 0.5 * (p[1] + p[2]);
    p[6] = 0.5 * (p[2] + p[3]);
    p[7] = 0.5 * (p[3] + p[0]);
}

static std::vector<Geometry> Cases() {
    std::vector<Geometry> cases;
    const Vec Z(0, 0, 1), O(0, 0, 0);
    auto plate = [&](double alpha, std::vector<LayerSpec> layers) {
        Vec p[NN] = {Vec(0, 0, 0), Vec(0.5, 0, 0), Vec(0.5, 0.3, 0), Vec(0, 0.3, 0), O, O, O, O};
        MidNodes(p);
        Vec d1[NN] = {Z, Z, Z, Z, Z, Z, Z, Z}, d2[NN] = {O, O, O, O, O, O, O, O};
        return Geometry{Pack(p, d1, d2), 0.5, 0.3, alpha, 0., layers};
    };
    cases.push_back(plate(0., {Iso(0.02, 0., 1000., 2.0e7, 0.3)}));  // 0: flat plate, one layer
    {  // 1: warped skew quadrilateral, tilted thickness gradients with curvature, three layers, damping, offset midsurface
        Vec p[NN] = {Vec(0, 0, 0), Vec(0.5, 0.05, 0.02), Vec(0.55, 0.35, -0.01), Vec(-0.03, 0.3, 0.03), O, O, O, O};
        MidNodes(p);
        p[4] += Vec(0.0, 0.01, 0.008);
        p[5] += Vec(0.01, 0.0, -0.006);
        p[6] += Vec(0.0, -0.01, 0.01);
        p[7] += Vec(-0.01, 0.0, 0.004);
        Vec d1[NN] = {Vec(0.15, -0.1, 1).GetNormalized(), Vec(-0.2, 0.1, 1).GetNormalized(), Vec(0.1, 0.25, 1).GetNormalized(),
                      Vec(-0.1, -0.2, 1).GetNormalized(), Vec(0.05, 0.1, 1).GetNormalized(),   Vec(-0.1, 0.05, 1).GetNormalized(),
                      Vec(0.2, 0.0, 1).GetNormalized(),   Vec(0.0, -0.15, 1).GetNormalized()};
        Vec d2[NN] = {Vec(0.01, 0.02, 0.03), Vec(-0.02, 0.01, 0.0), Vec(0.0, -0.03, 0.02), Vec(0.02, 0.0, -0.01),
                      Vec(0.01, 0.01, 0.01), Vec(-0.01, 0.02, 0.0), Vec(0.0, 0.0, 0.03),   Vec(0.02, -0.02, 0.0)};
        cases.push_back({Pack(p, d1, d2),
                         0.503,
                         0.3,
                         0.01,
                         0.004,
                         {Iso(0.01, 0., 1000., 2.0e7, 0.3),
                          Ortho(0.008, 0.6, 1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6)),
                          Iso(0.012, -0.4, 800., 5.0e6, 0.35)}});
    }
    {  // 2: patch of a cylinder of radius 1, two orthotropic layers
        const double phi = 0.5;
        auto at = [&](double x, double y) { return Vec(std::sin(x), y, std::cos(x) - 1); };
        auto nrm = [&](double x) { return Vec(std::sin(x), 0, std::cos(x)); };
        Vec p[NN] = {at(0, 0), at(phi, 0), at(phi, 0.3), at(0, 0.3), at(phi / 2, 0), at(phi, 0.15), at(phi / 2, 0.3), at(0, 0.15)};
        Vec d1[NN] = {nrm(0), nrm(phi), nrm(phi), nrm(0), nrm(phi / 2), nrm(phi), nrm(phi / 2), nrm(0)};
        Vec d2[NN] = {O, O, O, O, O, O, O, O};
        cases.push_back({Pack(p, d1, d2),
                         phi,
                         0.3,
                         0.005,
                         0.,
                         {Ortho(0.015, 0.3, 1200., Vec(4.0e7, 1.5e7, 1.0e7), Vec(0.28, 0.2, 0.25), Vec(5.0e6, 3.5e6, 3.0e6)),
                          Ortho(0.01, 0.9, 900., Vec(2.0e7, 1.2e7, 0.8e7), Vec(0.3, 0.3, 0.3), Vec(3.0e6, 2.5e6, 2.0e6))}});
    }
    // 3: the plate of case 0 made of two layers of the same material
    cases.push_back(plate(0., {Iso(0.01, 0., 1000., 2.0e7, 0.3), Iso(0.01, 0., 1000., 2.0e7, 0.3)}));
    // 4: the plate of case 0 with a damping coefficient below the threshold of the element
    cases.push_back(plate(5e-11, {Iso(0.02, 0., 1000., 2.0e7, 0.3)}));
    return cases;
}

static Vec Displacement(const Vec& p, double amp) {
    return amp * Vec(std::sin(3 * p.x() + p.y()), std::cos(2 * p.y() + 0.5), 0.5 * p.x() * p.y() + std::sin(2 * p.x()));
}

static Vec SlopeChange(const Vec& p, double amp) {
    return 5 * amp * Vec(std::cos(2 * p.x() + p.y()), 0.5 * std::sin(3 * p.y()), 0.3 * std::cos(p.x() - p.y()));
}

static Vec Get(const AX& a, int n, int slot) {
    return Vec(a[ND * n + 3 * slot], a[ND * n + 3 * slot + 1], a[ND * n + 3 * slot + 2]);
}

static void Put(AX& a, int n, int slot, const Vec& u) {
    for (int c = 0; c < 3; ++c)
        a[ND * n + 3 * slot + c] = u[c];
}

static void MakeState(const AX& x0, int kind, AX& x, AX& v) {
    x = x0;
    v.fill(0.);
    auto rigid = [&](double angle, Vec axis, Vec t, Vec omega, Vec vt) {
        ChQuaterniond q = QuatFromAngleAxis(angle, axis.GetNormalized());
        for (int n = 0; n < NN; ++n) {
            Vec pr = q.Rotate(Get(x, n, 0));
            Vec pv = q.Rotate(Get(v, n, 0));
            Put(x, n, 0, pr + t);
            Put(v, n, 0, pv + vt + Vcross(omega, pr));
            for (int s = 1; s < SLOTS; ++s) {
                Vec dr = q.Rotate(Get(x, n, s));
                Vec dv = q.Rotate(Get(v, n, s));
                Put(x, n, s, dr);
                Put(v, n, s, dv + Vcross(omega, dr));
            }
        }
    };
    auto deform = [&](double amp, double vamp) {
        for (int n = 0; n < NN; ++n) {
            Vec p = Get(x0, n, 0);
            Put(x, n, 0, p + Displacement(p, amp));
            Put(v, n, 0, Displacement(p + Vec(0.1, 0.2, 0.), vamp));
            for (int s = 1; s < SLOTS; ++s) {
                Put(x, n, s, Get(x0, n, s) + SlopeChange(p + Vec(0.1 * s, 0., 0.), amp));
                Put(v, n, s, SlopeChange(p + Vec(0.3, 0.1 * s, 0.), vamp));
            }
        }
    };
    switch (kind) {
        case 0:
            break;
        case 1:
            rigid(0.7, Vec(0.3, -0.5, 0.8), Vec(0.2, -0.1, 0.3), Vec(0.3, -0.2, 0.5), Vec(0.1, 0.2, -0.3));
            break;
        case 2:
            deform(0.04, 0.3);
            break;
        case 3:
            deform(0.12, 0.5);
            rigid(1.2, Vec(-0.4, 0.2, 0.9), Vec(-0.3, 0.5, 0.1), Vec(-0.1, 0.4, 0.2), Vec(0.3, -0.2, 0.1));
            break;
        case 4:
            deform(0.042, 0.31);
            break;
        default:
            deform(1e-9, 0.);
            break;
    }
}

static std::vector<std::shared_ptr<Node>> MakeNodes(const AX& x) {
    std::vector<std::shared_ptr<Node>> nodes;
    for (int n = 0; n < NN; ++n)
        nodes.push_back(std::make_shared<Node>(Get(x, n, 0), Get(x, n, 1), Get(x, n, 2)));
    return nodes;
}

static void SetNodeStates(const std::vector<std::shared_ptr<Node>>& nodes, const AX& x, const AX& v) {
    for (int n = 0; n < NN; ++n) {
        nodes[n]->SetPos(Get(x, n, 0));
        nodes[n]->SetSlope1(Get(x, n, 1));
        nodes[n]->SetSlope2(Get(x, n, 2));
        nodes[n]->SetPosDt(Get(v, n, 0));
        nodes[n]->SetSlope1Dt(Get(v, n, 1));
        nodes[n]->SetSlope2Dt(Get(v, n, 2));
    }
}

static std::shared_ptr<Elem> MakeElement(const std::vector<std::shared_ptr<Node>>& nodes,
                                         const Geometry& g,
                                         Elem::IntFrcMethod method) {
    auto el = std::make_shared<Elem>();
    el->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]);
    el->SetDimensions(g.lenX, g.lenY);
    for (const auto& l : g.layers)
        el->AddLayer(l.thickness, l.angle, MakeMaterial(l));
    el->SetMidsurfaceOffset(g.offset);
    el->SetAlphaDamp(g.alpha);
    el->SetIntFrcCalcMethod(method);
    el->SetupInitial(nullptr);
    return el;
}

static void RunElement(std::ostream& out) {
    out << std::setprecision(17);
    const auto cases = Cases();
    ChVectorDynamic<> w(N);
    for (int i = 0; i < N; ++i)
        w(i) = std::sin(0.7 * i + 0.3) + 0.2 * std::cos(1.3 * i);
    for (size_t ci = 0; ci < cases.size(); ++ci) {
        const Geometry& g = cases[ci];
        auto nodes = MakeNodes(g.x0);
        auto el0 = MakeElement(nodes, g, Elem::IntFrcMethod::ContInt);
        auto el1 = MakeElement(nodes, g, Elem::IntFrcMethod::PreInt);
        std::shared_ptr<Elem> els[2] = {el0, el1};
        for (size_t l = 0; l < g.layers.size(); ++l) {
            const auto& s = g.layers[l];
            Row(out, 1)(double(ci))(double(l))(double(s.kind))(s.thickness)(s.angle)(s.rho)(s.E[0])(s.E[1])(s.E[2])(
                s.nu[0])(s.nu[1])(s.nu[2])(s.G[0])(s.G[1])(s.G[2]);
            ChMatrixNM<double, 6, 6> d = MakeMaterial(s)->Get_E_eps();
            el0->RotateReorderStiffnessMatrix(d, s.angle);
            Row row(out, 6);
            row(double(ci))(double(l));
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j)
                    row(d(i, j));
        }
        {
            Row row(out, 2);
            row(double(ci));
            for (double v : g.x0)
                row(v);
            row(g.lenX)(g.lenY)(g.alpha)(g.offset)(el0->GetDensity())(el0->m_thicknessZ);
        }
        // Shape functions and the reference Jacobian for the whole element and for the first layer.
        {
            const double T = el0->m_thicknessZ, t0 = g.layers[0].thickness;
            const double pairs[2][2] = {{T, g.offset}, {t0, -T / 2 + t0 / 2 + g.offset}};
            const double pts[3][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}};
            for (int pair = 0; pair < 2; ++pair)
                for (const auto& p : pts) {
                    Elem::VectorN s, sx, sy, sz;
                    el0->Calc_Sxi_compact(s, p[0], p[1], p[2], pairs[pair][0], pairs[pair][1]);
                    el0->Calc_Sxi_xi_compact(sx, p[0], p[1], p[2], pairs[pair][0], pairs[pair][1]);
                    el0->Calc_Sxi_eta_compact(sy, p[0], p[1], p[2], pairs[pair][0], pairs[pair][1]);
                    el0->Calc_Sxi_zeta_compact(sz, p[0], p[1], p[2], pairs[pair][0], pairs[pair][1]);
                    Row row(out, 4);
                    row(double(ci))(double(pair))(p[0])(p[1])(p[2])(pairs[pair][0])(pairs[pair][1]);
                    row(s)(sx)(sy)(sz)(el0->Calc_det_J_0xi(p[0], p[1], p[2], pairs[pair][0], pairs[pair][1]));
                }
        }
        {
            ChMatrixDynamic<> m(N, N);
            el0->ComputeKRMmatricesGlobal(m, 0., 0., 1.);
            if (ci < 2)
                Row(out, 10)(double(ci)).Matrix(m);
            ChVectorDynamic<> fg(N);
            const Vec acc(0.3, -0.5, -9.81);
            el0->ComputeGravityForces(fg, acc);
            Row(out, 8)(double(ci))(acc)(fg);
        }
        AX x, v, deformed{}, deformed_v{};
        for (int method = 0; method < 2; ++method) {
            auto& el = els[method];
            for (int state = 0; state < 6; ++state) {
                MakeState(g.x0, state, x, v);
                if (state == 2) {
                    deformed = x;
                    deformed_v = v;
                }
                SetNodeStates(nodes, x, v);
                ChVectorDynamic<> fi(N);
                el->ComputeInternalForces(fi);
                ChMatrixDynamic<> k(N, N), r(N, N);
                el->ComputeKRMmatricesGlobal(k, 1., 0., 0.);
                el->ComputeKRMmatricesGlobal(r, 0., 1., 0.);
                ChVectorDynamic<> kw = k * w, rw = r * w;
                {
                    Row row(out, 3);
                    row(double(ci))(double(method))(double(state));
                    for (double a : x)
                        row(a);
                    for (double a : v)
                        row(a);
                    row(fi)(kw)(rw);
                }
                if (state == 3 && ci == 1) {
                    Row row(out, 9);
                    row(double(ci))(double(method))(double(state));
                    row.Matrix(k).Matrix(r);
                }
            }
        }
        // State 3 again for strain and stress, then state 2 for loads and section functions (continuous integration).
        MakeState(g.x0, 3, x, v);
        SetNodeStates(nodes, x, v);
        const double locs[3][3] = {{0, 0, 0}, {0.3, -0.2, 0.5}, {-0.7, 0.6, -0.4}};
        for (size_t l = 0; l < g.layers.size(); ++l)
            for (const auto& loc : locs) {
                ChMatrix33<> e = el0->GetGreenLagrangeStrain(loc[0], loc[1], loc[2]);
                ChMatrix33<> s = el0->GetPK2Stress(double(l), loc[0], loc[1], loc[2]);
                Row row(out, 7);
                row(double(ci))(double(l))(loc[0])(loc[1])(loc[2]);
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        row(e(i, j));
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        row(s(i, j));
                row(el0->GetVonMissesStress(double(l), loc[0], loc[1], loc[2]));
            }
        SetNodeStates(nodes, deformed, deformed_v);
        const double lp[4][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}, {0.9, 0.4, 0.2}};
        for (const auto& p : lp) {
            ChVectorDynamic<> f(6), q2(N), q3(N);
            f << 1.5, -0.7, 2.2, 0.3, -0.4, 0.9;
            double d2 = 0, d3 = 0;
            el0->ComputeNF(p[0], p[1], q2, d2, f, nullptr, nullptr);
            el0->ComputeNF(p[0], p[1], p[2], q3, d3, f, nullptr, nullptr);
            {
                Row row(out, 5);
                row(double(ci))(p[0])(p[1])(p[2])(f)(q2)(d2)(q3)(d3);
            }
            Vec point, velnorm;
            el0->EvaluateSectionPoint(p[0], p[1], point);
            el0->EvaluateSectionVelNorm(p[0], p[1], velnorm);
            Row(out, 12)(double(ci))(p[0])(p[1])(point)(velnorm)(el0->ComputeNormal(p[0], p[1]));
        }
    }
}

static void RunMesh(std::ostream& out) {
    out << std::setprecision(17);
    for (int phase = 0; phase < 4; ++phase) {
        const int method = phase / 2;
        const bool dynamic = phase % 2 == 1;
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(Vec(0., 0., -9.81));
        sys.SetNumThreads(1, 1, 1);
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        if (dynamic)
            sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        auto mesh = std::make_shared<ChMesh>();
        std::vector<std::shared_ptr<Node>> nodes;
        // Nodes 0..5 are the corners (i, j) at 2 i + j, nodes 6..9 the mid nodes of the horizontal edges,
        // nodes 10..12 the mid nodes of the vertical edges.
        auto add = [&](Vec p, bool fixed, bool loaded) {
            auto node = std::make_shared<Node>(p, Vec(0., 0., 1.), Vec(0., 0., 0.));
            node->SetFixed(fixed);
            if (loaded)
                node->SetForce(Vec(0.2 * (p.y() + 1), 0., 0.8));
            mesh->AddNode(node);
            nodes.push_back(node);
        };
        for (int i = 0; i <= 2; ++i)
            for (int j = 0; j <= 1; ++j)
                add(Vec(0.5 * i, 0.3 * j, 0.01 * i * j), i == 0, i == 2);
        for (int j = 0; j <= 1; ++j)
            for (int e = 0; e < 2; ++e)
                add(Vec(0.5 * e + 0.25, 0.3 * j, 0.005 * (e + 1) * j), false, false);
        for (int i = 0; i <= 2; ++i)
            add(Vec(0.5 * i, 0.15, 0.005 * i), i == 0, i == 2);
        const LayerSpec first = Iso(0.01, 0., 1000., 2.0e7, 0.3);
        const LayerSpec second =
            Ortho(0.01, 0.5, 1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6));
        for (int e = 0; e < 2; ++e) {
            const int ids[8] = {2 * e, 2 * (e + 1), 2 * (e + 1) + 1, 2 * e + 1, 6 + e, 10 + e + 1, 8 + e, 10 + e};
            auto el = std::make_shared<Elem>();
            el->SetNodes(nodes[ids[0]], nodes[ids[1]], nodes[ids[2]], nodes[ids[3]], nodes[ids[4]], nodes[ids[5]],
                         nodes[ids[6]], nodes[ids[7]]);
            el->SetDimensions(0.5, 0.3);
            el->AddLayer(first.thickness, first.angle, MakeMaterial(first));
            el->AddLayer(second.thickness, second.angle, MakeMaterial(second));
            el->SetAlphaDamp(0.01);
            el->SetIntFrcCalcMethod(method == 0 ? Elem::IntFrcMethod::ContInt : Elem::IntFrcMethod::PreInt);
            mesh->AddElement(el);
            if (phase == 0) {
                Row row(out, 11);
                row(double(e));
                for (int id : ids)
                    row(double(id));
            }
        }
        sys.Add(mesh);
        mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        auto put = [&](Row& row, const std::shared_ptr<Node>& n) { row(n->GetPos())(n->GetSlope1())(n->GetSlope2()); };
        if (phase == 0) {
            for (size_t i = 0; i < nodes.size(); ++i) {
                Row row(out, 10);
                row(double(i));
                put(row, nodes[i]);
                row(nodes[i]->IsFixed() ? 1. : 0.)(nodes[i]->GetForce());
            }
        }
        if (!dynamic) {
            if (!sys.DoStaticLinear())
                throw std::runtime_error("Static linear analysis failed");
            for (size_t i = 0; i < nodes.size(); ++i) {
                Row row(out, 12);
                row(double(method))(double(i));
                put(row, nodes[i]);
            }
        } else {
            for (size_t i = 0; i < nodes.size(); ++i)
                if (!nodes[i]->IsFixed()) {
                    nodes[i]->SetPosDt(Vec(0., 0.05 * double(i), 0.1));
                    nodes[i]->SetSlope1Dt(Vec(0.02 * double(i), 0.01, 0.));
                    nodes[i]->SetSlope2Dt(Vec(0.01, 0., 0.02 * double(i)));
                }
            for (int step = 1; step <= 10; ++step) {
                if (!sys.DoStepDynamics(0.002))
                    throw std::runtime_error("Implicit step failed");
                Row row(out, 13);
                row(double(method))(double(step))(sys.GetChTime());
                for (const auto& node : nodes) {
                    put(row, node);
                    row(node->GetPosDt())(node->GetSlope1Dt())(node->GetSlope2Dt());
                }
            }
        }
    }
}

int main() {
    std::ofstream b("ancf-3833-element.csv"), c("ancf-3833-mesh.csv");
    RunElement(b);
    RunMesh(c);
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/ancf-3833.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/ancf-3833.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/ancf-3833"
(cd "$out" && "$out/ancf-3833")
