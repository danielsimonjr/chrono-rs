#!/usr/bin/env bash
# Usage: bash fea-ancf-3813-9.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes two headerless CSV files with 17 significant digits to OUT:
#   ancf-3813-9-element.csv   ChElementHexaANCF_3813_9 element records (Green-Lagrange strain formulation)
#   ancf-3813-9-mesh.csv      static and transient mesh problems with a curvature node in each element
# The 33 coordinates of an element are the positions of the corners A..H (bottom layer, then top layer above it,
# counter-clockwise) followed by the curvature vectors rxx, ryy and rzz of the central node. The generator sets every
# option that the class leaves uninitialised (strain formulation, plasticity flags) and runs the six states of a case in
# sequence. Matrices are row-major.
# Setting GEN_SYNTAX_ONLY=1 only checks that the generator compiles.
# Element records:
#   1 case, E, nu, rho, alpha                                              material and structural damping
#   2 case, x0[33], lenX, lenY, lenZ, GetDensity
#   10 case, M[1089]                                                      ComputeKRMmatricesGlobal(0,0,1)
#   8 case, g[3], Fg[33]                                                  ComputeGravityForces
#   3 case, state, x[33], v[33], Fi[33], K[1089], R[1089]                 K and R are ComputeKRMmatricesGlobal(1,0,0) and (0,1,0)
#                                  states: 0 reference, 1 rigid motion, 2 smooth deformation, 3 large deformation plus rigid
#                                  motion, 4 a slightly changed state 2, 5 a change of 1e-9
#   13 case, u, v, w, F[6], Qi[33], detJ                                  ComputeNF
#   4 case, u, v, w, N[11], Nx[11], Ny[11], Nz[11]                         ShapeFunctions and their derivatives
# Mesh records: 10 id, pos[3], fixed, force[3] (corner nodes); 9 id, curvature[9] (central nodes); 11 element, nodes[9];
# 12 id, coordinates (DoStaticLinear); 13 step, time, then (coordinates, velocities) per node (linearized implicit Euler).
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
cat > "$out/ancf-3813-9.cpp" <<'CPP'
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
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAcurv.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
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

struct Spec {
    double E, nu, rho, alpha;
};

using AX = std::array<double, N>;

struct Geometry {
    AX x0;
    double lenX, lenY, lenZ;
    Spec spec;
    double amp;  // scale of the deformations of the states
};

static void Put(AX& a, int n, const Vec& u) {
    for (int c = 0; c < 3; ++c)
        a[3 * n + c] = u[c];
}

static Vec Get(const AX& a, int n) {
    return Vec(a[3 * n], a[3 * n + 1], a[3 * n + 2]);
}

static std::vector<Geometry> Cases() {
    std::vector<Geometry> cases;
    auto box = [&](double a, double b, double c, Vec rxx, Vec ryy, Vec rzz, Spec s, double amp) {
        Vec p[8] = {Vec(0, 0, 0), Vec(a, 0, 0), Vec(a, b, 0), Vec(0, b, 0), Vec(0, 0, c), Vec(a, 0, c), Vec(a, b, c), Vec(0, b, c)};
        AX x{};
        for (int n = 0; n < 8; ++n)
            Put(x, n, p[n]);
        Put(x, 8, rxx);
        Put(x, 9, ryy);
        Put(x, 10, rzz);
        return Geometry{x, a, b, c, s, amp};
    };
    auto skew = [&](Geometry g) {
        // A shear of the box: the reference frame is no longer aligned with the parametric directions.
        for (int n = 0; n < 8; ++n) {
            double x = g.x0[3 * n], y = g.x0[3 * n + 1], z = g.x0[3 * n + 2];
            g.x0[3 * n] = x + 0.3 * z + 0.02 * y;
            g.x0[3 * n + 1] = y + 0.2 * z + 0.1 * x;
            g.x0[3 * n + 2] = z + 0.05 * x * y / 0.2;
        }
        return g;
    };
    const Vec zero(0, 0, 0);
    cases.push_back(box(0.4, 0.2, 0.1, zero, zero, zero, {2.0e7, 0.3, 1000., 0.}, 1.0));  // 0: box, undamped
    cases.push_back(skew(box(0.43, 0.22, 0.11, Vec(0.02, -0.01, 0.015), Vec(-0.01, 0.03, 0.), Vec(0.005, 0.01, -0.02),
                             {3.0e7, 0.35, 1500., 0.002}, 1.0)));                          // 1: skewed, curved, damped
    cases.push_back(box(0.4, 0.2, 0.1, Vec(0.01, 0.0, 0.02), Vec(0., 0.02, -0.01), Vec(0.01, -0.01, 0.01),
                        {1.0e7, 0.25, 1100., 0.}, 0.5));                                   // 2: box with reference curvature
    return cases;
}

static Vec Displacement(const Vec& p, double amp) {
    return amp * Vec(std::sin(3 * p.x() + p.y()), std::cos(2 * p.y() + 0.5), 0.5 * p.x() * p.y() + std::sin(2 * p.x() + p.z()));
}

static void MakeState(const AX& x0, int kind, double scale, AX& x, AX& v) {
    x = x0;
    v.fill(0.);
    // Rigid motion: all eleven vectors rotate; only the eight corners move with the translation.
    auto rigid = [&](double angle, Vec axis, Vec t, Vec omega, Vec vt) {
        ChQuaterniond q = QuatFromAngleAxis(angle, axis.GetNormalized());
        for (int n = 0; n < NS; ++n) {
            Vec pr = q.Rotate(Get(x, n));
            bool corner = n < 8;
            Put(x, n, corner ? pr + t : pr);
            Put(v, n, q.Rotate(Get(v, n)) + (corner ? vt : Vec(0, 0, 0)) + Vcross(omega, pr));
        }
    };
    auto deform = [&](double amp, double vamp) {
        for (int n = 0; n < NS; ++n) {
            Vec p = Get(x0, n);
            Put(x, n, p + Displacement(p, scale * amp));
            Put(v, n, Displacement(p + Vec(0.1, 0.2, 0.), vamp));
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

static void Configure(Elem& el, const Spec& s, double lx, double ly, double lz) {
    el.SetDimensions(Vec(lx, ly, lz));
    el.SetMaterial(std::make_shared<ChContinuumElastic>(s.E, s.nu, s.rho));
    el.SetAlphaDamp(s.alpha);
    el.SetStrainFormulation(Elem::StrainFormulation::GreenLagrange);  // Chrono leaves these options uninitialised
    el.SetPlasticity(false);
    el.SetDruckerPrager(false);
}

static void RunElement(std::ostream& out) {
    out << std::setprecision(17);
    const auto cases = Cases();
    for (size_t ci = 0; ci < cases.size(); ++ci) {
        const Geometry& g = cases[ci];
        Nodes nodes = MakeNodes(g.x0);
        auto el = std::make_shared<Elem>();
        el->SetNodes(nodes.xyz[0], nodes.xyz[1], nodes.xyz[2], nodes.xyz[3], nodes.xyz[4], nodes.xyz[5], nodes.xyz[6],
                     nodes.xyz[7], nodes.curv);
        Configure(*el, g.spec, g.lenX, g.lenY, g.lenZ);
        el->SetupInitial(nullptr);
        Row(out, 1)(double(ci))(g.spec.E)(g.spec.nu)(g.spec.rho)(g.spec.alpha);
        {
            Row row(out, 2);
            row(double(ci));
            for (double v : g.x0)
                row(v);
            row(g.lenX)(g.lenY)(g.lenZ)(el->GetDensity());
        }
        {
            // The stiffness members are uninitialised until the first force evaluation: evaluate at the reference.
            ChVectorDynamic<> f0(N);
            el->ComputeInternalForces(f0);
            ChMatrixDynamic<> m(N, N);
            el->ComputeKRMmatricesGlobal(m, 0., 0., 1.);
            Row(out, 10)(double(ci)).Matrix(m);
            ChVectorDynamic<> fg(N);
            const Vec acc(0.3, -0.5, -9.81);
            el->ComputeGravityForces(fg, acc);
            Row(out, 8)(double(ci))(acc)(fg);
        }
        AX x, v, deformed{}, deformed_v{};
        for (int state = 0; state < 6; ++state) {
            MakeState(g.x0, state, g.amp, x, v);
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
            Row row(out, 3);
            row(double(ci))(double(state));
            for (double a : x)
                row(a);
            for (double a : v)
                row(a);
            row(fi);
            row.Matrix(k).Matrix(r);
        }
        SetNodeStates(nodes, deformed, deformed_v);
        const double lp[5][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}, {0.9, 0.4, 0.2}, {-1, 1, 1}};
        for (const auto& p : lp) {
            ChVectorDynamic<> f(6), q(N);
            f << 1.5, -0.7, 2.2, 0.3, -0.4, 0.9;
            double d = 0;
            el->ComputeNF(p[0], p[1], p[2], q, d, f, nullptr, nullptr);
            Row(out, 13)(double(ci))(p[0])(p[1])(p[2])(f)(q)(d);
            Elem::ShapeVector n, nx, ny, nz;
            el->ShapeFunctions(n, p[0], p[1], p[2]);
            el->ShapeFunctionsDerivativeX(nx, p[0], p[1], p[2]);
            el->ShapeFunctionsDerivativeY(ny, p[0], p[1], p[2]);
            el->ShapeFunctionsDerivativeZ(nz, p[0], p[1], p[2]);
            Row(out, 4)(double(ci))(p[0])(p[1])(p[2])(n)(nx)(ny)(nz);
        }
    }
}

static void RunMesh(std::ostream& out) {
    out << std::setprecision(17);
    for (int phase = 0; phase < 2; ++phase) {
        const bool dynamic = phase == 1;
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(Vec(0., 0., -9.81));
        sys.SetNumThreads(1, 1, 1);
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        if (dynamic)
            sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        auto mesh = std::make_shared<ChMesh>();
        std::vector<std::shared_ptr<Node>> nodes;
        // Node (i, j, k) with i along x (0..2), j along y (0..1) and k along z (0..1) has the number 4 i + 2 j + k.
        for (int i = 0; i <= 2; ++i)
            for (int j = 0; j <= 1; ++j)
                for (int k = 0; k <= 1; ++k) {
                    Vec p(0.25 * i, 0.3 * j, 0.2 * k + 0.01 * i * j);
                    auto node = std::make_shared<Node>(p);
                    node->SetFixed(i == 0);
                    if (i == 2)
                        node->SetForce(Vec(0.2 * (p.y() + 1), 0., 0.8));
                    mesh->AddNode(node);
                    nodes.push_back(node);
                }
        std::vector<std::shared_ptr<CNode>> curv;
        for (int e = 0; e < 2; ++e) {
            auto c = std::make_shared<CNode>(Vec(0.01, 0., 0.), Vec(0., 0.01, 0.), Vec(0., 0., 0.01 * (e + 1)));
            mesh->AddNode(c);
            curv.push_back(c);
        }
        const Spec spec{3.0e7, 0.3, 1500., 0.002};
        for (int e = 0; e < 2; ++e) {
            auto id = [&](int i, int j, int k) { return 4 * (e + i) + 2 * j + k; };
            const int ids[8] = {id(0, 0, 0), id(1, 0, 0), id(1, 1, 0), id(0, 1, 0), id(0, 0, 1), id(1, 0, 1), id(1, 1, 1), id(0, 1, 1)};
            auto el = std::make_shared<Elem>();
            el->SetNodes(nodes[ids[0]], nodes[ids[1]], nodes[ids[2]], nodes[ids[3]], nodes[ids[4]], nodes[ids[5]], nodes[ids[6]],
                         nodes[ids[7]], curv[e]);
            Configure(*el, spec, 0.25, 0.3, 0.2);
            mesh->AddElement(el);
            if (phase == 0) {
                Row row(out, 11);
                row(double(e));
                for (int n : ids)
                    row(double(n));
                row(double(12 + e));
            }
        }
        sys.Add(mesh);
        mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        if (phase == 0) {
            for (size_t i = 0; i < nodes.size(); ++i) {
                Row row(out, 10);
                row(double(i))(nodes[i]->GetPos())(nodes[i]->IsFixed() ? 1. : 0.)(nodes[i]->GetForce());
            }
            for (int e = 0; e < 2; ++e)
                Row(out, 9)(double(12 + e))(curv[e]->GetCurvatureXX())(curv[e]->GetCurvatureYY())(curv[e]->GetCurvatureZZ());
        }
        if (!dynamic) {
            if (!sys.DoStaticLinear())
                throw std::runtime_error("Static linear analysis failed");
            for (size_t i = 0; i < nodes.size(); ++i)
                Row(out, 12)(double(i))(nodes[i]->GetPos());
            for (int e = 0; e < 2; ++e)
                Row(out, 12)(double(12 + e))(curv[e]->GetCurvatureXX())(curv[e]->GetCurvatureYY())(curv[e]->GetCurvatureZZ());
        } else {
            for (size_t i = 0; i < nodes.size(); ++i)
                if (!nodes[i]->IsFixed())
                    nodes[i]->SetPosDt(Vec(0., 0.05 * double(i), 0.1));
            for (int step = 1; step <= 10; ++step) {
                if (!sys.DoStepDynamics(0.002))
                    throw std::runtime_error("Implicit step failed");
                Row row(out, 13);
                row(double(step))(sys.GetChTime());
                for (const auto& node : nodes)
                    row(node->GetPos())(node->GetPosDt());
                for (const auto& c : curv)
                    row(c->GetCurvatureXX())(c->GetCurvatureYY())(c->GetCurvatureZZ())(c->GetCurvatureXX_dt())(
                        c->GetCurvatureYY_dt())(c->GetCurvatureZZ_dt());
            }
        }
    }
}

int main() {
    std::ofstream b("ancf-3813-9-element.csv"), c("ancf-3813-9-mesh.csv");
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
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/ancf-3813-9.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/ancf-3813-9.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/ancf-3813-9"
(cd "$out" && timeout 300 "$out/ancf-3813-9")
