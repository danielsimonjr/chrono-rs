#!/usr/bin/env bash
# Usage: bash fea-ancf-shell.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes three headerless CSV files with 17 significant digits to OUT:
#   ancf-shell-material.csv   ChMaterialShellANCF matrices of elastic coefficients
#   ancf-shell-element.csv    ChElementShellANCF_3423 element records
#   ancf-shell-mesh.csv       one static and one transient mesh problem
# The 6 strain and stress components are ordered (xx, yy, xy, zz, xz, yz). The 24 coordinates of an element
# are the position and the slope vector of the nodes A, B, C, D. Matrices are row-major.
# The generator makes the private members of the Chrono classes visible so that the matrix of elastic
# coefficients and the EAS parameters can be written.
# Material records: 6 kind, rho, E[3], nu[3], G[3], E_eps[36]  (kind 0 isotropic constructor, 1 orthotropic constructor)
# Element records (positions in metres):
#   1 case, layer, kind, thickness, angle, rho, E[3], nu[3], G[3]       layer specification, bottom to top
#   2 case, x0[24], lenX, lenY, alpha, density, thickness                  geometry and GetDensity
#   3 case, state, x[24], v[24], Fi[24], K[576], R[576], M[576], alphaEAS[15]
#                                  states: 0 reference, 1 rigid motion, 2 smooth deformation, 3 large deformation plus
#                                  rigid motion, 4 a slightly changed state 2, 5 a change of 1e-9 of the reference;
#                                  K, R and M come from ComputeKRMmatricesGlobal(1,0,0), (0,1,0) and (0,0,1) after ComputeInternalForces
#   7 case, state, layer, loc[3], strain[6], stress[6]                    EvaluateSectionStrainStress
#   8 case, g[3], Fg[24]                                                   ComputeGravityForces
#   4 case, x, y, z, N[8], Nx[8], Ny[8], Nz[8], detJ0, normal[3], coordinates[24]
#   5 case, U, V, W, F[6], Qi[24], detJ2, Qi3[24], detJ3, coordinates[24]
# Mesh records: 10 id, pos[3], D[3], fixed, force[3]; 11 id, nodes[4]; 12 id, pos[3], D[3] (DoStaticLinear);
# 13 step, time, then (pos[3], D[3], pos_dt[3], D_dt[3]) per node (linearized implicit Euler).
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
cat > "$out/ancf-shell.cpp" <<'CPP'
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

// The matrix of elastic coefficients and the EAS parameters are private members.
#define private public
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChMaterialShellANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#undef private

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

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

using A24 = std::array<double, 24>;

struct Geometry {
    A24 x0;
    double lenX, lenY, alpha;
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

static A24 Pack(const Vec p[4], const Vec d[4]) {
    A24 x{};
    for (int n = 0; n < 4; ++n)
        for (int c = 0; c < 3; ++c) {
            x[6 * n + c] = p[n][c];
            x[6 * n + 3 + c] = d[n][c];
        }
    return x;
}

static std::vector<Geometry> Cases() {
    std::vector<Geometry> cases;
    {  // flat plate with a unit normal slope
        Vec p[4] = {Vec(0, 0, 0), Vec(0.5, 0, 0), Vec(0.5, 0.3, 0), Vec(0, 0.3, 0)};
        Vec d[4] = {Vec(0, 0, 1), Vec(0, 0, 1), Vec(0, 0, 1), Vec(0, 0, 1)};
        cases.push_back({Pack(p, d), 0.5, 0.3, 0., {Iso(0.02, 0., 1000., 2.0e7, 0.3)}});
    }
    {  // warped skew quadrilateral with tilted slopes, three layers, damping
        Vec p[4] = {Vec(0, 0, 0), Vec(0.5, 0.05, 0.02), Vec(0.55, 0.35, -0.01), Vec(-0.03, 0.3, 0.03)};
        Vec d[4] = {Vec(0.15, -0.1, 1).GetNormalized(), Vec(-0.2, 0.1, 1).GetNormalized(),
                    Vec(0.1, 0.25, 1).GetNormalized(), Vec(-0.1, -0.2, 1).GetNormalized()};
        cases.push_back({Pack(p, d),
                         0.503,
                         0.3,
                         0.01,
                         {Iso(0.01, 0., 1000., 2.0e7, 0.3),
                          Ortho(0.008, 0.6, 1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6)),
                          Iso(0.012, -0.4, 800., 5.0e6, 0.35)}});
    }
    {  // patch of a cylinder of radius 1 with normal slopes, two orthotropic layers
        const double phi = 0.5;
        Vec p[4] = {Vec(0, 0, 0), Vec(std::sin(phi), 0, std::cos(phi) - 1), Vec(std::sin(phi), 0.3, std::cos(phi) - 1),
                    Vec(0, 0.3, 0)};
        Vec d[4] = {Vec(0, 0, 1), Vec(std::sin(phi), 0, std::cos(phi)), Vec(std::sin(phi), 0, std::cos(phi)),
                    Vec(0, 0, 1)};
        cases.push_back({Pack(p, d),
                         0.5,
                         0.3,
                         0.005,
                         {Ortho(0.015, 0.3, 1200., Vec(4.0e7, 1.5e7, 1.0e7), Vec(0.28, 0.2, 0.25), Vec(5.0e6, 3.5e6, 3.0e6)),
                          Ortho(0.01, 0.9, 900., Vec(2.0e7, 1.2e7, 0.8e7), Vec(0.3, 0.3, 0.3), Vec(3.0e6, 2.5e6, 2.0e6))}});
    }
    return cases;
}

static Vec Displacement(const Vec& p, double amp) {
    return amp * Vec(std::sin(3 * p.x() + p.y()), std::cos(2 * p.y() + 0.5), 0.5 * p.x() * p.y() + std::sin(2 * p.x()));
}

static Vec SlopeChange(const Vec& p, double amp) {
    return 5 * amp * Vec(std::cos(2 * p.x() + p.y()), 0.5 * std::sin(3 * p.y()), 0.3 * std::cos(p.x() - p.y()));
}

static void MakeState(const A24& x0, int kind, A24& x, A24& v) {
    x = x0;
    v.fill(0.);
    auto get = [&](int n, int off) { return Vec(x0[6 * n + off], x0[6 * n + off + 1], x0[6 * n + off + 2]); };
    auto put = [&](A24& a, int n, int off, const Vec& u) {
        for (int c = 0; c < 3; ++c)
            a[6 * n + off + c] = u[c];
    };
    auto rigid = [&](double angle, Vec axis, Vec t, Vec omega, Vec vt, bool velocities) {
        ChQuaterniond q = QuatFromAngleAxis(angle, axis.GetNormalized());
        for (int n = 0; n < 4; ++n) {
            Vec p(x[6 * n], x[6 * n + 1], x[6 * n + 2]), d(x[6 * n + 3], x[6 * n + 4], x[6 * n + 5]);
            Vec pv(v[6 * n], v[6 * n + 1], v[6 * n + 2]), dv(v[6 * n + 3], v[6 * n + 4], v[6 * n + 5]);
            Vec pr = q.Rotate(p), dr = q.Rotate(d);
            Vec pvr = q.Rotate(pv), dvr = q.Rotate(dv);
            put(x, n, 0, pr + t);
            put(x, n, 3, dr);
            if (velocities) {
                put(v, n, 0, pvr + vt + Vcross(omega, pr));
                put(v, n, 3, dvr + Vcross(omega, dr));
            }
        }
    };
    auto deform = [&](double amp, double vamp) {
        for (int n = 0; n < 4; ++n) {
            Vec p = get(n, 0);
            put(x, n, 0, p + Displacement(p, amp));
            put(x, n, 3, get(n, 3) + SlopeChange(p, amp));
            put(v, n, 0, Displacement(p + Vec(0.1, 0.2, 0.), vamp));
            put(v, n, 3, SlopeChange(p + Vec(0.3, 0.1, 0.), vamp));
        }
    };
    switch (kind) {
        case 0:
            break;
        case 1:
            rigid(0.7, Vec(0.3, -0.5, 0.8), Vec(0.2, -0.1, 0.3), Vec(0.3, -0.2, 0.5), Vec(0.1, 0.2, -0.3), true);
            break;
        case 2:
            deform(0.04, 0.3);
            break;
        case 3:
            deform(0.12, 0.5);
            rigid(1.2, Vec(-0.4, 0.2, 0.9), Vec(-0.3, 0.5, 0.1), Vec(-0.1, 0.4, 0.2), Vec(0.3, -0.2, 0.1), true);
            break;
        case 4:
            deform(0.042, 0.31);
            break;
        default:
            deform(1e-9, 0.);
            break;
    }
}

static std::vector<std::shared_ptr<ChNodeFEAxyzD>> MakeNodes(const A24& x) {
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
    for (int n = 0; n < 4; ++n)
        nodes.push_back(std::make_shared<ChNodeFEAxyzD>(Vec(x[6 * n], x[6 * n + 1], x[6 * n + 2]),
                                                        Vec(x[6 * n + 3], x[6 * n + 4], x[6 * n + 5])));
    return nodes;
}

static void SetNodeStates(const std::vector<std::shared_ptr<ChNodeFEAxyzD>>& nodes, const A24& x, const A24& v) {
    for (int n = 0; n < 4; ++n) {
        nodes[n]->SetPos(Vec(x[6 * n], x[6 * n + 1], x[6 * n + 2]));
        nodes[n]->SetSlope1(Vec(x[6 * n + 3], x[6 * n + 4], x[6 * n + 5]));
        nodes[n]->SetPosDt(Vec(v[6 * n], v[6 * n + 1], v[6 * n + 2]));
        nodes[n]->SetSlope1Dt(Vec(v[6 * n + 3], v[6 * n + 4], v[6 * n + 5]));
    }
}

static void RunMaterial(std::ostream& out) {
    out << std::setprecision(17);
    const std::vector<LayerSpec> specs = {
        Iso(0.01, 0., 1000., 2.0e7, 0.3),
        Iso(0.01, 0., 2700., 7.0e10, 0.33),
        Ortho(0.01, 0., 1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6)),
        Ortho(0.01, 0., 1800., Vec(1.4e11, 1.0e10, 8.0e9), Vec(0.3, 0.25, 0.4), Vec(5.0e9, 4.0e9, 3.0e9)),
    };
    for (const auto& s : specs) {
        auto m = MakeMaterial(s);
        Row row(out, 6);
        row(double(s.kind))(s.rho)(s.E[0])(s.E[1])(s.E[2])(s.nu[0])(s.nu[1])(s.nu[2])(s.G[0])(s.G[1])(s.G[2]);
        const auto& e = m->Get_E_eps();
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                row(e(i, j));
    }
}

static void RunElement(std::ostream& out) {
    out << std::setprecision(17);
    const auto cases = Cases();
    for (size_t ci = 0; ci < cases.size(); ++ci) {
        const Geometry& g = cases[ci];
        auto nodes = MakeNodes(g.x0);
        auto el = std::make_shared<ChElementShellANCF_3423>();
        el->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
        el->SetDimensions(g.lenX, g.lenY);
        for (const auto& l : g.layers)
            el->AddLayer(l.thickness, l.angle, MakeMaterial(l));
        el->SetAlphaDamp(g.alpha);
        el->SetupInitial(nullptr);
        for (size_t l = 0; l < g.layers.size(); ++l) {
            const auto& s = g.layers[l];
            Row(out, 1)(double(ci))(double(l))(double(s.kind))(s.thickness)(s.angle)(s.rho)(s.E[0])(s.E[1])(s.E[2])(
                s.nu[0])(s.nu[1])(s.nu[2])(s.G[0])(s.G[1])(s.G[2]);
        }
        {
            Row row(out, 2);
            row(double(ci));
            for (double v : g.x0)
                row(v);
            row(g.lenX)(g.lenY)(g.alpha)(el->GetDensity())(el->GetThickness());
        }
        const Vec locs[3] = {Vec(0, 0, 0), Vec(0.3, -0.2, 0.5), Vec(-0.7, 0.6, -0.4)};
        A24 x, v, deformed{};
        for (int state = 0; state < 6; ++state) {
            MakeState(g.x0, state, x, v);
            if (state == 2)
                deformed = x;
            SetNodeStates(nodes, x, v);
            ChVectorDynamic<> fi(24);
            el->ComputeInternalForces(fi);
            ChMatrixDynamic<> k(24, 24), r(24, 24), m(24, 24);
            el->ComputeKRMmatricesGlobal(k, 1., 0., 0.);
            el->ComputeKRMmatricesGlobal(r, 0., 1., 0.);
            el->ComputeKRMmatricesGlobal(m, 0., 0., 1.);
            {
                Row row(out, 3);
                row(double(ci))(double(state));
                for (double a : x)
                    row(a);
                for (double a : v)
                    row(a);
                row(fi);
                row.Matrix(k).Matrix(r).Matrix(m);
                for (int l = 0; l < 3; ++l)
                    for (int a = 0; a < 5; ++a)
                        row(l < int(g.layers.size()) ? el->m_alphaEAS[l](a) : 0.);
            }
            for (size_t l = 0; l < g.layers.size(); ++l)
                for (const auto& loc : locs) {
                    auto ss = el->EvaluateSectionStrainStress(loc, int(l));
                    Row(out, 7)(double(ci))(double(state))(double(l))(loc)(ss.strain)(ss.stress);
                }
        }
        {
            ChVectorDynamic<> fg(24);
            const Vec acc(0.3, -0.5, -9.81);
            el->ComputeGravityForces(fg, acc);
            Row(out, 8)(double(ci))(acc)(fg);
        }
        SetNodeStates(nodes, deformed, v);
        const double pts[4][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}, {0.9, 0.9, 1.0}};
        for (const auto& p : pts) {
            ChElementShellANCF_3423::ShapeVector n, nx, ny, nz;
            el->ShapeFunctions(n, p[0], p[1], p[2]);
            el->ShapeFunctionsDerivativeX(nx, p[0], p[1], p[2]);
            el->ShapeFunctionsDerivativeY(ny, p[0], p[1], p[2]);
            el->ShapeFunctionsDerivativeZ(nz, p[0], p[1], p[2]);
            Row row(out, 4);
            row(double(ci))(p[0])(p[1])(p[2])(n.transpose())(nx.transpose())(ny.transpose())(nz.transpose());
            row(el->Calc_detJ0(p[0], p[1], p[2]))(el->ComputeNormal(p[0], p[1]));
            for (double a : deformed)
                row(a);
        }
        const double lp[4][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}, {0.9, 0.4, 0.2}};
        for (const auto& p : lp) {
            ChVectorDynamic<> f(6), q2(24), q3(24);
            f << 1.5, -0.7, 2.2, 0.3, -0.4, 0.9;
            double d2 = 0, d3 = 0;
            el->ComputeNF(p[0], p[1], q2, d2, f, nullptr, nullptr);
            el->ComputeNF(p[0], p[1], p[2], q3, d3, f, nullptr, nullptr);
            Row row(out, 5);
            row(double(ci))(p[0])(p[1])(p[2])(f)(q2)(d2)(q3)(d3);
            for (double a : deformed)
                row(a);
        }
    }
}

static void RunMesh(std::ostream& out) {
    out << std::setprecision(17);
    for (int phase = 0; phase < 2; ++phase) {
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(Vec(0., 0., -9.81));
        sys.SetNumThreads(1, 1, 1);
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        if (phase == 1)
            sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        auto mesh = std::make_shared<ChMesh>();
        std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
        const int nx = 2, ny = 1;
        for (int i = 0; i <= nx; ++i)
            for (int j = 0; j <= ny; ++j) {
                auto node = std::make_shared<ChNodeFEAxyzD>(Vec(0.5 * i, 0.3 * j, 0.01 * i * j), Vec(0., 0., 1.));
                node->SetFixed(i == 0);
                if (i == nx)
                    node->SetForce(Vec(0.2 * (j + 1), 0., 0.8));
                mesh->AddNode(node);
                nodes.push_back(node);
            }
        const LayerSpec first = Iso(0.01, 0., 1000., 2.0e7, 0.3);
        const LayerSpec second =
            Ortho(0.01, 0.5, 1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6));
        for (int e = 0; e < nx; ++e) {
            auto at = [&](int i, int j) { return nodes[i * (ny + 1) + j]; };
            auto el = std::make_shared<ChElementShellANCF_3423>();
            el->SetNodes(at(e, 0), at(e + 1, 0), at(e + 1, 1), at(e, 1));
            el->SetDimensions(0.5, 0.3);
            el->AddLayer(first.thickness, first.angle, MakeMaterial(first));
            el->AddLayer(second.thickness, second.angle, MakeMaterial(second));
            el->SetAlphaDamp(0.01);
            mesh->AddElement(el);
            if (phase == 0)
                Row(out, 11)(double(e))(double(e * (ny + 1)))(double((e + 1) * (ny + 1)))(double((e + 1) * (ny + 1) + 1))(
                    double(e * (ny + 1) + 1));
        }
        sys.Add(mesh);
        mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        if (phase == 0) {
            for (size_t i = 0; i < nodes.size(); ++i)
                Row(out, 10)(double(i))(nodes[i]->GetPos())(nodes[i]->GetSlope1())(nodes[i]->IsFixed() ? 1. : 0.)(
                    nodes[i]->GetForce());
            if (!sys.DoStaticLinear())
                throw std::runtime_error("Static linear analysis failed");
            for (size_t i = 0; i < nodes.size(); ++i)
                Row(out, 12)(double(i))(nodes[i]->GetPos())(nodes[i]->GetSlope1());
        } else {
            for (size_t i = 0; i < nodes.size(); ++i)
                if (!nodes[i]->IsFixed()) {
                    nodes[i]->SetPosDt(Vec(0., 0.05 * double(i), 0.1));
                    nodes[i]->SetSlope1Dt(Vec(0.02 * double(i), 0.01, 0.));
                }
            for (int step = 1; step <= 10; ++step) {
                if (!sys.DoStepDynamics(0.002))
                    throw std::runtime_error("Implicit step failed");
                Row row(out, 13);
                row(step)(sys.GetChTime());
                for (const auto& node : nodes)
                    row(node->GetPos())(node->GetSlope1())(node->GetPosDt())(node->GetSlope1Dt());
            }
        }
    }
}

int main() {
    std::ofstream a("ancf-shell-material.csv"), b("ancf-shell-element.csv"), c("ancf-shell-mesh.csv");
    RunMaterial(a);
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
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/ancf-shell.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/ancf-shell.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/ancf-shell"
(cd "$out" && "$out/ancf-shell")
