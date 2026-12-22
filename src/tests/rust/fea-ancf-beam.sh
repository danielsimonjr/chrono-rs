#!/usr/bin/env bash
# Usage: bash fea-ancf-beam.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes headerless CSV files with 17 significant digits to OUT:
#   ancf-beam-material.csv         ChMaterialBeamANCF matrices
#   ancf-beam-<class>-element.csv  ChElementBeamANCF_<class> element records, class 3243 and 3333
#   ancf-beam-<class>-mesh.csv     static and transient mesh problems for both internal force methods
# The coordinates of an element are, node by node, the position and the slope vectors. The class 3243 has two nodes
# with four vectors (position and the gradients along x, y and z; 24 coordinates). The class 3333 has three nodes A, B
# and the mid node C with three vectors (position and the gradients along y and z; 27 coordinates).
# The internal force method (0 continuous integration, 1 pre-integration) is a column of the records that depend on it.
# The strain order of the element is (xx, yy, zz, yz, xz, xy). Matrices are row-major.
# The generator makes the private members of the Chrono classes visible so that the matrices of the material and the
# shape functions can be written.
# Material records:
#   1 kind, rho, E[3], nu[3], G[3], k1, k2, D0[6], Dv[9], Eeps[36], EepsNu[36]   kind 0 isotropic, 1 orthotropic
#   2 nu, finite                                                              isotropic nu with k = 0; finite is 1 when Dv is finite
# Element records (positions in metres), N coordinates, NSF shape functions:
#   1 case, kind, rho, E[3], nu[3], G[3], k1, k2                              material of the case
#   2 case, x0[N], lenX, thicknessY, thicknessZ, alpha, GetDensity
#   4 case, xi, eta, zeta, S[NSF], Sxi[NSF], Seta[NSF], Szeta[NSF], detJ0
#   3 case, method, state, x[N], v[N], Fi[N], K w[N], R w[N]                  w is the probe vector of the generator
#                                  states: 0 reference, 1 rigid motion with velocities, 2 smooth deformation, 3 large
#                                  deformation plus rigid motion, 4 a slightly changed state 2, 5 a change of 1e-9
#   9 case, method, state, K[N*N], R[N*N]                                    ComputeKRMmatricesGlobal(1,0,0) and (0,1,0)
#   10 case, M[N*N]                                                          ComputeKRMmatricesGlobal(0,0,1)
#   8 case, g[3], Fg[N]                                                      ComputeGravityForces
#   7 case, xi, eta, zeta, E[9], S[9], vonMises                             state 3, continuous integration
#   5 case, xi, eta, zeta, F[6], Qline[N], detJline, Qvol[N], detJvol        ComputeNF at state 2 (the line form takes xi)
#   12 case, xi, point[3], velocity[3], tangent[3]                          section functions at state 2
# Mesh records: 10 id, x[D], fixed, force[3]; 11 id, nodes[NN]; 12 method, id, x[D] (DoStaticLinear);
# 13 method, step, time, then (x[D], v[D]) per node (linearized implicit Euler).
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
cat > "$out/ancf-beam.cpp" <<'CPP'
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

// The matrices of the material and the shape functions are private members.
#define private public
#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChMaterialBeamANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzDD.h"
#include "chrono/fea/ChNodeFEAxyzDDD.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#undef private

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Vecs = std::vector<double>;

struct Row {
    std::ostream& o;
    explicit Row(std::ostream& stream, int code) : o(stream) { o << code; }
    ~Row() { o << '\n'; }
    Row& operator()(double v) {
        o << ',' << v;
        return *this;
    }
    Row& operator()(const Vec& v) { return (*this)(v.x())(v.y())(v.z()); }
    Row& operator()(const Vecs& v) {
        for (double a : v)
            (*this)(a);
        return *this;
    }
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

struct MatSpec {
    int kind;  // 0 isotropic constructor, 1 orthotropic constructor
    double rho, E[3], nu[3], G[3], k1, k2;
};

static MatSpec Iso(double rho, double E, double nu, double k1, double k2) {
    double G = 0.5 * E / (1 + nu);
    return {0, rho, {E, E, E}, {nu, nu, nu}, {G, G, G}, k1, k2};
}

static MatSpec Ortho(double rho, Vec E, Vec nu, Vec G, double k1, double k2) {
    return {1, rho, {E.x(), E.y(), E.z()}, {nu.x(), nu.y(), nu.z()}, {G.x(), G.y(), G.z()}, k1, k2};
}

static std::shared_ptr<ChMaterialBeamANCF> MakeMaterial(const MatSpec& s) {
    if (s.kind == 0)
        return std::make_shared<ChMaterialBeamANCF>(s.rho, s.E[0], s.nu[0], s.k1, s.k2);
    return std::make_shared<ChMaterialBeamANCF>(s.rho, Vec(s.E[0], s.E[1], s.E[2]), Vec(s.nu[0], s.nu[1], s.nu[2]),
                                                Vec(s.G[0], s.G[1], s.G[2]), s.k1, s.k2);
}

static void MaterialValues(Row& row, const MatSpec& s) {
    row(double(s.kind))(s.rho)(s.E[0])(s.E[1])(s.E[2])(s.nu[0])(s.nu[1])(s.nu[2])(s.G[0])(s.G[1])(s.G[2])(s.k1)(s.k2);
}

// The two classes differ in the nodes and the vectors of a node.
struct T3243 {
    using Elem = ChElementBeamANCF_3243;
    using Node = ChNodeFEAxyzDDD;
    static constexpr int NN = 2;     // nodes of the element
    static constexpr int SLOTS = 4;  // vectors per node: position and three gradients
    static constexpr int NSF = 8;
    static constexpr const char* name = "3243";
    static std::shared_ptr<Node> MakeNode(const Vec* v) { return std::make_shared<Node>(v[0], v[1], v[2], v[3]); }
    static void SetNodes(Elem& el, const std::vector<std::shared_ptr<Node>>& n) { el.SetNodes(n[0], n[1]); }
    static void Set(Node& n, int slot, const Vec& u, bool dt) {
        if (slot == 0)
            dt ? n.SetPosDt(u) : n.SetPos(u);
        else if (slot == 1)
            dt ? n.SetSlope1Dt(u) : n.SetSlope1(u);
        else if (slot == 2)
            dt ? n.SetSlope2Dt(u) : n.SetSlope2(u);
        else
            dt ? n.SetSlope3Dt(u) : n.SetSlope3(u);
    }
    static Vec Get(const Node& n, int slot, bool dt) {
        if (slot == 0)
            return dt ? n.GetPosDt() : n.GetPos();
        if (slot == 1)
            return dt ? n.GetSlope1Dt() : n.GetSlope1();
        if (slot == 2)
            return dt ? n.GetSlope2Dt() : n.GetSlope2();
        return dt ? n.GetSlope3Dt() : n.GetSlope3();
    }
};

struct T3333 {
    using Elem = ChElementBeamANCF_3333;
    using Node = ChNodeFEAxyzDD;
    static constexpr int NN = 3;
    static constexpr int SLOTS = 3;  // position and the gradients along y and z
    static constexpr int NSF = 9;
    static constexpr const char* name = "3333";
    static std::shared_ptr<Node> MakeNode(const Vec* v) { return std::make_shared<Node>(v[0], v[1], v[2]); }
    static void SetNodes(Elem& el, const std::vector<std::shared_ptr<Node>>& n) { el.SetNodes(n[0], n[1], n[2]); }
    static void Set(Node& n, int slot, const Vec& u, bool dt) {
        if (slot == 0)
            dt ? n.SetPosDt(u) : n.SetPos(u);
        else if (slot == 1)
            dt ? n.SetSlope1Dt(u) : n.SetSlope1(u);
        else
            dt ? n.SetSlope2Dt(u) : n.SetSlope2(u);
    }
    static Vec Get(const Node& n, int slot, bool dt) {
        if (slot == 0)
            return dt ? n.GetPosDt() : n.GetPos();
        if (slot == 1)
            return dt ? n.GetSlope1Dt() : n.GetSlope1();
        return dt ? n.GetSlope2Dt() : n.GetSlope2();
    }
};

struct Geometry {
    Vecs x0;
    double lenX, thickY, thickZ, alpha;
    MatSpec material;
};

static Vecs Pack(const std::vector<std::vector<Vec>>& nodes) {
    Vecs x;
    for (const auto& n : nodes)
        for (const Vec& v : n)
            for (int c = 0; c < 3; ++c)
                x.push_back(v[c]);
    return x;
}

// Reference geometries. A node is {position, then its slope vectors}. The gradient along x does not exist for the
// class 3333, whose axis derivative follows from the three positions.
template <class T>
static std::vector<Geometry> Cases();

template <>
std::vector<Geometry> Cases<T3243>() {
    std::vector<Geometry> cases;
    const Vec X(1, 0, 0), Y(0, 1, 0), Z(0, 0, 1);
    auto straight = [&](double len, double alpha, MatSpec m, double ty, double tz) {
        return Geometry{Pack({{Vec(0, 0, 0), X, Y, Z}, {Vec(len, 0, 0), X, Y, Z}}), len, ty, tz, alpha, m};
    };
    cases.push_back(straight(0.8, 0., Iso(1000., 2.0e7, 0.3, 0.83, 0.83), 0.05, 0.03));  // 0: straight, undamped
    cases.push_back({Pack({{Vec(0, 0, 0), Vec(1, 0.2, 0.1).GetNormalized(), Vec(-0.1, 1, 0.05).GetNormalized(),
                            Vec(-0.05, 0.02, 1).GetNormalized()},
                           {Vec(0.78, 0.1, 0.05), Vec(1, -0.1, 0.0).GetNormalized(), Vec(0.1, 1, 0).GetNormalized(),
                            Vec(0, -0.05, 1).GetNormalized()}}),
                     0.79, 0.04, 0.025, 0.01,  // 1: curved and twisted, orthotropic, damped
                     Ortho(1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6), 0.7, 0.7)});
    cases.push_back(straight(0.5, 0.02, Iso(800., 5.0e6, 0.35, 0.9, 0.9), 0.02, 0.04));  // 2: straight, damped
    cases.push_back(straight(0.8, 5e-11, Iso(1000., 2.0e7, 0.3, 0.83, 0.83), 0.05, 0.03));  // 3: damping below the threshold
    // 4: curved and twisted, orthotropic with different shear correction factors (the D0 pairing of Chrono matters)
    cases.push_back({cases[1].x0, 0.79, 0.04, 0.025, 0.01,
                     Ortho(1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6), 0.6, 0.9)});
    return cases;
}

template <>
std::vector<Geometry> Cases<T3333>() {
    std::vector<Geometry> cases;
    const Vec Y(0, 1, 0), Z(0, 0, 1);
    auto straight = [&](double len, double alpha, MatSpec m, double ty, double tz) {
        return Geometry{Pack({{Vec(0, 0, 0), Y, Z}, {Vec(len, 0, 0), Y, Z}, {Vec(0.5 * len, 0, 0), Y, Z}}), len, ty, tz, alpha, m};
    };
    cases.push_back(straight(0.8, 0., Iso(1000., 2.0e7, 0.3, 0.83, 0.83), 0.05, 0.03));
    cases.push_back({Pack({{Vec(0, 0, 0), Vec(-0.1, 1, 0.05).GetNormalized(), Vec(-0.05, 0.02, 1).GetNormalized()},
                           {Vec(0.78, 0.1, 0.05), Vec(0.1, 1, 0).GetNormalized(), Vec(0, -0.05, 1).GetNormalized()},
                           {Vec(0.4, 0.07, 0.035), Vec(0.02, 1, 0.03).GetNormalized(), Vec(-0.02, 0.01, 1).GetNormalized()}}),
                     0.79, 0.04, 0.025, 0.01,
                     Ortho(1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6), 0.7, 0.7)});
    cases.push_back(straight(0.5, 0.02, Iso(800., 5.0e6, 0.35, 0.9, 0.9), 0.02, 0.04));
    cases.push_back(straight(0.8, 5e-11, Iso(1000., 2.0e7, 0.3, 0.83, 0.83), 0.05, 0.03));
    // 4: curved and twisted, orthotropic with different shear correction factors (the D0 pairing of Chrono matters)
    cases.push_back({cases[1].x0, 0.79, 0.04, 0.025, 0.01,
                     Ortho(1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6), 0.6, 0.9)});
    return cases;
}

static Vec Displacement(const Vec& p, double amp) {
    return amp * Vec(std::sin(3 * p.x() + p.y()), std::cos(2 * p.y() + 0.5) + p.z(), 0.5 * p.x() * p.y() + std::sin(2 * p.x()));
}

static Vec SlopeChange(const Vec& p, double amp) {
    return 5 * amp * Vec(std::cos(2 * p.x() + p.y()), 0.5 * std::sin(3 * p.y()), 0.3 * std::cos(p.x() - p.y()));
}

template <class T>
static Vec GetV(const Vecs& a, int n, int slot) {
    const int o = 3 * T::SLOTS * n + 3 * slot;
    return Vec(a[o], a[o + 1], a[o + 2]);
}

template <class T>
static void PutV(Vecs& a, int n, int slot, const Vec& u) {
    for (int c = 0; c < 3; ++c)
        a[3 * T::SLOTS * n + 3 * slot + c] = u[c];
}

template <class T>
static void MakeState(const Vecs& x0, int kind, Vecs& x, Vecs& v) {
    x = x0;
    v.assign(x0.size(), 0.);
    auto rigid = [&](double angle, Vec axis, Vec t, Vec omega, Vec vt) {
        ChQuaterniond q = QuatFromAngleAxis(angle, axis.GetNormalized());
        for (int n = 0; n < T::NN; ++n) {
            Vec pr = q.Rotate(GetV<T>(x, n, 0));
            Vec pv = q.Rotate(GetV<T>(v, n, 0));
            PutV<T>(x, n, 0, pr + t);
            PutV<T>(v, n, 0, pv + vt + Vcross(omega, pr));
            for (int s = 1; s < T::SLOTS; ++s) {
                Vec dr = q.Rotate(GetV<T>(x, n, s));
                Vec dv = q.Rotate(GetV<T>(v, n, s));
                PutV<T>(x, n, s, dr);
                PutV<T>(v, n, s, dv + Vcross(omega, dr));
            }
        }
    };
    auto deform = [&](double amp, double vamp) {
        for (int n = 0; n < T::NN; ++n) {
            Vec p = GetV<T>(x0, n, 0);
            PutV<T>(x, n, 0, p + Displacement(p, amp));
            PutV<T>(v, n, 0, Displacement(p + Vec(0.1, 0.2, 0.), vamp));
            for (int s = 1; s < T::SLOTS; ++s) {
                PutV<T>(x, n, s, GetV<T>(x0, n, s) + SlopeChange(p + Vec(0.1 * s, 0., 0.), amp));
                PutV<T>(v, n, s, SlopeChange(p + Vec(0.3, 0.1 * s, 0.), vamp));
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

template <class T>
static std::vector<std::shared_ptr<typename T::Node>> MakeNodes(const Vecs& x) {
    std::vector<std::shared_ptr<typename T::Node>> nodes;
    for (int n = 0; n < T::NN; ++n) {
        Vec v[T::SLOTS];
        for (int s = 0; s < T::SLOTS; ++s)
            v[s] = GetV<T>(x, n, s);
        nodes.push_back(T::MakeNode(v));
    }
    return nodes;
}

template <class T>
static void SetNodeStates(const std::vector<std::shared_ptr<typename T::Node>>& nodes, const Vecs& x, const Vecs& v) {
    for (int n = 0; n < T::NN; ++n)
        for (int s = 0; s < T::SLOTS; ++s) {
            T::Set(*nodes[n], s, GetV<T>(x, n, s), false);
            T::Set(*nodes[n], s, GetV<T>(v, n, s), true);
        }
}

template <class T>
static std::shared_ptr<typename T::Elem> MakeElement(const std::vector<std::shared_ptr<typename T::Node>>& nodes,
                                                     const Geometry& g,
                                                     typename T::Elem::IntFrcMethod method) {
    auto el = std::make_shared<typename T::Elem>();
    T::SetNodes(*el, nodes);
    el->SetDimensions(g.lenX, g.thickY, g.thickZ);
    el->SetMaterial(MakeMaterial(g.material));
    el->SetAlphaDamp(g.alpha);
    el->SetIntFrcCalcMethod(method);
    el->SetupInitial(nullptr);
    return el;
}

template <class T>
static void RunElement(std::ostream& out) {
    using Elem = typename T::Elem;
    constexpr int N = 3 * T::SLOTS * T::NN;
    out << std::setprecision(17);
    const auto cases = Cases<T>();
    ChVectorDynamic<> w(N);
    for (int i = 0; i < N; ++i)
        w(i) = std::sin(0.7 * i + 0.3) + 0.2 * std::cos(1.3 * i);
    for (size_t ci = 0; ci < cases.size(); ++ci) {
        const Geometry& g = cases[ci];
        auto nodes = MakeNodes<T>(g.x0);
        auto el0 = MakeElement<T>(nodes, g, Elem::IntFrcMethod::ContInt);
        auto el1 = MakeElement<T>(nodes, g, Elem::IntFrcMethod::PreInt);
        std::shared_ptr<Elem> els[2] = {el0, el1};
        {
            Row row(out, 1);
            row(double(ci));
            MaterialValues(row, g.material);
        }
        {
            Row row(out, 2);
            row(double(ci))(g.x0)(g.lenX)(g.thickY)(g.thickZ)(g.alpha)(el0->GetDensity());
        }
        {
            const double pts[4][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}, {0.9, 0.4, 0.2}};
            for (const auto& p : pts) {
                typename Elem::VectorN s, sx, sy, sz;
                el0->Calc_Sxi_compact(s, p[0], p[1], p[2]);
                el0->Calc_Sxi_xi_compact(sx, p[0], p[1], p[2]);
                el0->Calc_Sxi_eta_compact(sy, p[0], p[1], p[2]);
                el0->Calc_Sxi_zeta_compact(sz, p[0], p[1], p[2]);
                Row row(out, 4);
                row(double(ci))(p[0])(p[1])(p[2]);
                row(s)(sx)(sy)(sz)(el0->Calc_det_J_0xi(p[0], p[1], p[2]));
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
        Vecs x, v, deformed, deformed_v;
        for (int method = 0; method < 2; ++method) {
            auto& el = els[method];
            for (int state = 0; state < 6; ++state) {
                MakeState<T>(g.x0, state, x, v);
                if (state == 2) {
                    deformed = x;
                    deformed_v = v;
                }
                SetNodeStates<T>(nodes, x, v);
                ChVectorDynamic<> fi(N);
                el->ComputeInternalForces(fi);
                ChMatrixDynamic<> k(N, N), r(N, N);
                el->ComputeKRMmatricesGlobal(k, 1., 0., 0.);
                el->ComputeKRMmatricesGlobal(r, 0., 1., 0.);
                ChVectorDynamic<> kw = k * w, rw = r * w;
                {
                    Row row(out, 3);
                    row(double(ci))(double(method))(double(state))(x)(v)(fi)(kw)(rw);
                }
                if (state == 3 && ci == 1) {
                    Row row(out, 9);
                    row(double(ci))(double(method))(double(state));
                    row.Matrix(k).Matrix(r);
                }
            }
        }
        // State 3 again for strain and stress, then state 2 for loads and section functions (continuous integration).
        MakeState<T>(g.x0, 3, x, v);
        SetNodeStates<T>(nodes, x, v);
        const double locs[4][3] = {{0, 0, 0}, {0.3, -0.2, 0.5}, {-0.7, 0.6, -0.4}, {0.9, 0.1, -0.8}};
        for (const auto& loc : locs) {
            ChMatrix33<> e = el0->GetGreenLagrangeStrain(loc[0], loc[1], loc[2]);
            ChMatrix33<> s = el0->GetPK2Stress(loc[0], loc[1], loc[2]);
            Row row(out, 7);
            row(double(ci))(loc[0])(loc[1])(loc[2]);
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    row(e(i, j));
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    row(s(i, j));
            row(el0->GetVonMissesStress(loc[0], loc[1], loc[2]));
        }
        SetNodeStates<T>(nodes, deformed, deformed_v);
        const double lp[4][3] = {{0, 0, 0}, {0.5, -0.3, 0.4}, {-0.8, 0.7, -0.6}, {0.9, 0.4, 0.2}};
        for (const auto& p : lp) {
            ChVectorDynamic<> f(6), ql(N), qv(N);
            f << 1.5, -0.7, 2.2, 0.3, -0.4, 0.9;
            double dl = 0, dv = 0;
            el0->ComputeNF(p[0], ql, dl, f, nullptr, nullptr);
            el0->ComputeNF(p[0], p[1], p[2], qv, dv, f, nullptr, nullptr);
            {
                Row row(out, 5);
                row(double(ci))(p[0])(p[1])(p[2])(f)(ql)(dl)(qv)(dv);
            }
            Vec point, vel;
            el0->EvaluateSectionPoint(p[0], point);
            el0->EvaluateSectionVel(p[0], vel);
            Row(out, 12)(double(ci))(p[0])(point)(vel)(el0->ComputeTangent(p[0]));
        }
    }
}

template <class T>
static void RunMesh(std::ostream& out) {
    using Elem = typename T::Elem;
    using Node = typename T::Node;
    out << std::setprecision(17);
    constexpr int D = 3 * T::SLOTS;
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
        // Two elements of a cantilever of length 1: the nodes are at x = 0, 0.25, 0.5, 0.75, 1.
        // The class 3243 has the nodes 0..2 at x = 0, 0.5, 1 and the element i spans the nodes i and i + 1;
        // the class 3333 has the end nodes first and the mid nodes after them.
        auto add = [&](double x, bool fixed, bool loaded) {
            Vec v[T::SLOTS];
            v[0] = Vec(x, 0.0, 0.002 * x * x);
            // The class 3333 stores the gradients along y and z, the class 3243 along x, y and z.
            if constexpr (T::SLOTS == 4) {
                v[1] = Vec(1, 0, 0);
                v[2] = Vec(0, 1, 0);
                v[3] = Vec(0, 0, 1);
            } else {
                v[1] = Vec(0, 1, 0);
                v[2] = Vec(0, 0, 1);
            }
            auto node = T::MakeNode(v);
            node->SetFixed(fixed);
            if (loaded)
                node->SetForce(Vec(0.0, 0.3, -0.8));
            mesh->AddNode(node);
            nodes.push_back(node);
        };
        std::vector<std::vector<int>> elements;
        if (T::NN == 2) {
            add(0.0, true, false);
            add(0.5, false, false);
            add(1.0, false, true);
            elements = {{0, 1}, {1, 2}};
        } else {
            add(0.0, true, false);
            add(0.5, false, false);
            add(0.25, false, false);
            add(1.0, false, true);
            add(0.75, false, true);
            elements = {{0, 1, 2}, {1, 3, 4}};
        }
        const MatSpec mat = Ortho(1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6), 0.7, 0.7);
        for (size_t e = 0; e < elements.size(); ++e) {
            auto el = std::make_shared<Elem>();
            std::vector<std::shared_ptr<Node>> en;
            for (int id : elements[e])
                en.push_back(nodes[id]);
            T::SetNodes(*el, en);
            el->SetDimensions(0.5, 0.05, 0.03);
            el->SetMaterial(MakeMaterial(mat));
            el->SetAlphaDamp(0.01);
            el->SetIntFrcCalcMethod(method == 0 ? Elem::IntFrcMethod::ContInt : Elem::IntFrcMethod::PreInt);
            mesh->AddElement(el);
            if (phase == 0) {
                Row row(out, 11);
                row(double(e));
                for (int id : elements[e])
                    row(double(id));
            }
        }
        sys.Add(mesh);
        mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        auto put = [&](Row& row, const std::shared_ptr<Node>& n, bool dt) {
            for (int s = 0; s < T::SLOTS; ++s)
                row(T::Get(*n, s, dt));
        };
        if (phase == 0) {
            for (size_t i = 0; i < nodes.size(); ++i) {
                Row row(out, 10);
                row(double(i));
                put(row, nodes[i], false);
                row(nodes[i]->IsFixed() ? 1. : 0.)(nodes[i]->GetForce());
            }
        }
        if (!dynamic) {
            if (!sys.DoStaticLinear())
                throw std::runtime_error("Static linear analysis failed");
            for (size_t i = 0; i < nodes.size(); ++i) {
                Row row(out, 12);
                row(double(method))(double(i));
                put(row, nodes[i], false);
            }
        } else {
            for (size_t i = 0; i < nodes.size(); ++i)
                if (!nodes[i]->IsFixed()) {
                    for (int s = 0; s < T::SLOTS; ++s)
                        T::Set(*nodes[i], s, Vec(0.01 * s, 0.05 * double(i), 0.1 + 0.02 * s), true);
                }
            for (int step = 1; step <= 10; ++step) {
                if (!sys.DoStepDynamics(0.002))
                    throw std::runtime_error("Implicit step failed");
                Row row(out, 13);
                row(double(method))(double(step))(sys.GetChTime());
                for (const auto& node : nodes) {
                    put(row, node, false);
                    put(row, node, true);
                }
            }
        }
    }
    (void)D;
}

static void RunMaterial(std::ostream& out) {
    out << std::setprecision(17);
    const MatSpec mats[] = {
        Iso(1000., 2.0e7, 0.3, 0.83, 0.83),
        Iso(1000., 2.0e7, 0.3, 0.8, 0.9),  // different shear correction factors
        Ortho(1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6), 0.7, 0.7),
        Ortho(1500., Vec(3.0e7, 1.0e7, 1.0e7), Vec(0.3, 0.25, 0.2), Vec(4.0e6, 3.0e6, 2.5e6), 0.6, 0.9),  // different factors
        Iso(7800., 2.1e11, 0.3, 1.0, 1.0),
    };
    for (const auto& s : mats) {
        auto m = MakeMaterial(s);
        Row row(out, 1);
        MaterialValues(row, s);
        row(m->m_D0);
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                row(m->m_Dv(i, j));
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                row(m->m_E_eps(i, j));
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
                row(m->m_E_eps_Nu(i, j));
    }
    // nu = 0.5 makes k = 0: Chrono divides by zero. The record is nu and 1 when Dv is finite.
    {
        auto m = MakeMaterial(Iso(1000., 2.0e7, 0.5, 0.83, 0.83));
        bool finite = true;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                finite = finite && std::isfinite(m->m_Dv(i, j));
        Row(out, 2)(0.5)(finite ? 1. : 0.);
    }
}

int main() {
    std::ofstream mat("ancf-beam-material.csv"), a("ancf-beam-3243-element.csv"), b("ancf-beam-3243-mesh.csv"),
        c("ancf-beam-3333-element.csv"), d("ancf-beam-3333-mesh.csv");
    RunMaterial(mat);
    RunElement<T3243>(a);
    RunMesh<T3243>(b);
    RunElement<T3333>(c);
    RunMesh<T3333>(d);
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/ancf-beam.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/ancf-beam.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/ancf-beam"
(cd "$out" && "$out/ancf-beam")
