#!/usr/bin/env bash
# Usage: bash fea-reissner-shell.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes three headerless CSV files with 17 significant digits to OUT:
#   reissner-material.csv   ChMaterialShellReissner layer stresses, tangent and damping matrices
#   reissner-element.csv    ChElementShellReissner4 element records
#   reissner-mesh.csv       one static and one transient mesh problem
# All matrices are row-major, the 12 strain and stress components are ordered
# {eps_u, eps_v, kur_u, kur_v} and {n_u, n_v, m_u, m_v}. The 24 degrees of
# freedom of an element are {x, y, z, rotation about the node axes} of the nodes A, B, C, D.
# Elasticity kinds: 0 ChElasticityReissnerIsothropic(E = p0, nu = p2, alpha = p6, beta = p7);
# 1 ChElasticityReissnerOrthotropic(Ex p0, Ey p1, nu_xy p2, Gxy p3, Gxz p4, Gyz p5, alpha p6, beta p7);
# 2 the orthotropic isotropic-case constructor (E p0, nu p2, alpha p6, beta p7);
# 3 ChElasticityReissnerGeneric with E(i,j) = 4e5 (1 + 0.1 i) on the diagonal and 1e3 / (1 + i + j) elsewhere.
# A positive damping value adds ChDampingReissnerRayleigh with that beta.
# Material records:
#   6 kind, p[8], rho, damping, z_inf, z_sup, angle, strain[12], stress[12], C[144], rate[12], damp_stress[12], R[144]
#     (the last three groups are zero when the damping value is zero)
# Element records (positions in metres, quaternions as w x y z):
#   1 case, layer, thickness, angle, kind, p[8], rho, damping    layer specification (bottom to top)
#   2 case, z_bottom, x[12], q[16], thickness, density, lenX, lenY
#                                  reference geometry; z_bottom is the layer reference (centered when 1e9)
#   3 case, state, x[12], q[16], v[12], w[12], Fi[24], K[576], R[576], M[576]
#                                  states: 0 reference, 1 rigid motion, 2 smooth deformation, 3 large deformation plus rigid motion,
#                                  4 rigid rotation of 2.5 rad plus deformation, 5 node rotations of 1 to 4 rad;
#                                  K, R and M come from ComputeKRMmatricesGlobal(1,0,0), (0,1,0) and (0,0,1) after ComputeInternalForces
#   4 case, x, y, N[4], Nx[4], Ny[4], normal[3]                  ShapeFunctions and ComputeNormal
#   5 case, U, V, W, F[6], Qi[24], detJ2, Qi3[24], detJ3          the two ComputeNF overloads
# Mesh records: 10 id, pos[3], q[4], fixed, force[3], torque[3]; 11 id, nodes[4]; 12 id, pos[3], q[4], v[3], w[3]
# (static solution of DoStaticLinear); 13 step, time, then (pos[3], q[4], v[3], w[3]) per node (linearized
# implicit Euler). Setting GEN_SYNTAX_ONLY=1 only checks that the generator compiles.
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
cat > "$out/reissner.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChMaterialShellReissner.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;
using Quat = ChQuaterniond;

struct Row {
    std::ostream& o;
    explicit Row(std::ostream& stream, int code) : o(stream) { o << code; }
    ~Row() { o << '\n'; }
    Row& operator()(double v) {
        o << ',' << v;
        return *this;
    }
    Row& operator()(const Vec& v) { return (*this)(v.x())(v.y())(v.z()); }
    Row& operator()(const Quat& q) { return (*this)(q.e0())(q.e1())(q.e2())(q.e3()); }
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
    int kind;
    double p[8];
    double rho;
    double damping;
};

static double GenericEntry(int i, int j) {
    return i == j ? 4.0e5 * (1. + 0.1 * i) : 1.0e3 / (1. + i + j);
}

static std::shared_ptr<ChMaterialShellReissner> MakeMaterial(const Spec& s) {
    std::shared_ptr<ChElasticityReissner> elasticity;
    switch (s.kind) {
        case 0:
            elasticity = std::make_shared<ChElasticityReissnerIsothropic>(s.p[0], s.p[2], s.p[6], s.p[7]);
            break;
        case 1:
            elasticity = std::make_shared<ChElasticityReissnerOrthotropic>(s.p[0], s.p[1], s.p[2], s.p[3], s.p[4], s.p[5],
                                                                           s.p[6], s.p[7]);
            break;
        case 2:
            elasticity = std::make_shared<ChElasticityReissnerOrthotropic>(s.p[0], s.p[2], s.p[6], s.p[7]);
            break;
        default: {
            auto generic = std::make_shared<ChElasticityReissnerGeneric>();
            for (int i = 0; i < 12; ++i)
                for (int j = 0; j < 12; ++j)
                    generic->Ematrix()(i, j) = GenericEntry(i, j);
            elasticity = generic;
        }
    }
    std::shared_ptr<ChDampingReissner> damping;
    if (s.damping > 0.)
        damping = std::make_shared<ChDampingReissnerRayleigh>(elasticity, s.damping);
    auto material = std::make_shared<ChMaterialShellReissner>(elasticity, nullptr, damping);
    material->SetDensity(s.rho);
    return material;
}

static const double kPi4 = 0.78539816339744830962;

struct Layer {
    double thickness, angle;
    Spec spec;
};

struct Case {
    std::vector<Layer> layers;
    double z_bottom;  // 1e9: centered
    std::vector<Vec> x;
    std::vector<Quat> q;
};

static Quat FromRotVec(const Vec& v) {
    Quat q;
    q.SetFromRotVec(v);
    return q;
}

static std::vector<Case> Cases() {
    std::vector<Case> cases;
    {
        Case c;
        c.layers = {{0.04, 0., {0, {2.1e7, 0, 0.3, 0, 0, 0, 1.0, 0.1}, 1200., 0.}}};
        c.z_bottom = 1e9;
        c.x = {Vec(1.0, 0.8, 0.02), Vec(0., 0.9, -0.01), Vec(0., 0., 0.), Vec(1.1, 0., 0.01)};
        c.q = {QUNIT, QUNIT, QUNIT, QUNIT};
        cases.push_back(c);
    }
    {
        Case c;
        c.layers = {{0.01, 0., {1, {4.0e7, 1.0e7, 0.28, 3.0e6, 2.5e6, 2.0e6, 0.85, 0.1}, 1600., 0.003}},
                    {0.02, 0., {0, {2.0e6, 0, 0.35, 0, 0, 0, 1.0, 0.1}, 400., 0.}},
                    {0.01, kPi4, {1, {4.0e7, 1.0e7, 0.28, 3.0e6, 2.5e6, 2.0e6, 0.85, 0.1}, 1600., 0.002}}};
        c.z_bottom = -0.01;
        c.x = {Vec(1.3, 0.6, 0.), Vec(0., 0.6, 0.), Vec(0., 0., 0.), Vec(1.2, 0., 0.)};
        c.q = {QUNIT, QUNIT, QUNIT, QUNIT};
        cases.push_back(c);
    }
    {
        Case c;
        c.layers = {{0.03, 0.3, {2, {7.0e7, 0, 0.33, 0, 0, 0, 1.0, 0.1}, 2700., 0.004}}};
        c.z_bottom = 1e9;
        const Quat rigid = FromRotVec(Vec(0.3, -0.4, 0.5));
        const Vec shift(0.2, -0.1, 0.3);
        const Vec x[4] = {Vec(0.8, 0.7, 0.), Vec(0.05, 0.75, 0.), Vec(0., 0., 0.), Vec(0.85, -0.05, 0.01)};
        for (int n = 0; n < 4; ++n) {
            c.x.push_back(rigid.Rotate(x[n]) + shift);
            c.q.push_back(rigid * FromRotVec(Vec(0.05 * n, -0.04, 0.03 * (n - 1))));
        }
        cases.push_back(c);
    }
    {
        Case c;
        c.layers = {{0.02, 0., {3, {0, 0, 0, 0, 0, 0, 0, 0}, 900., 0.005}}};
        c.z_bottom = 1e9;
        c.x = {Vec(1., 1., 0.), Vec(0., 1., 0.), Vec(0., 0., 0.), Vec(1., 0., 0.)};
        c.q = {QUNIT, QUNIT, QUNIT, QUNIT};
        cases.push_back(c);
    }
    return cases;
}

struct Built {
    std::unique_ptr<ChSystemSMC> sys;
    std::shared_ptr<ChMesh> mesh;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    std::shared_ptr<ChElementShellReissner4> el;
};

static Built Build(const Case& c) {
    Built b;
    b.sys = std::make_unique<ChSystemSMC>();
    b.sys->SetGravitationalAcceleration(VNULL);
    b.mesh = std::make_shared<ChMesh>();
    for (int n = 0; n < 4; ++n) {
        auto node = std::make_shared<ChNodeFEAxyzrot>(ChFrame<>(c.x[n], c.q[n]));
        b.mesh->AddNode(node);
        b.nodes.push_back(node);
    }
    b.el = std::make_shared<ChElementShellReissner4>();
    b.el->SetNodes(b.nodes[0], b.nodes[1], b.nodes[2], b.nodes[3]);
    for (const auto& layer : c.layers)
        b.el->AddLayer(layer.thickness, layer.angle, MakeMaterial(layer.spec));
    if (c.z_bottom < 1e8)
        b.el->SetLayerZreference(c.z_bottom);
    b.mesh->AddElement(b.el);
    b.sys->Add(b.mesh);
    b.mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
    return b;
}

static void Place(Built& b, const Case& c, int state) {
    // 0 reference, 1 rigid motion, 2 smooth deformation, 3 large deformation plus rigid motion,
    // 4 rigid rotation of 2.5 rad plus smooth deformation, 5 node rotations of 1 to 4 rad
    const Vec axis = state == 4 ? Vec(0.3, -0.5, 0.8).GetNormalized() * 2.5 : Vec(0.4, -0.7, 0.3);
    const Quat rigid = FromRotVec(axis);
    const double spin = state == 5 ? 40. : 1.;
    const Vec shift(0.3, -0.2, 0.5);
    for (int n = 0; n < 4; ++n) {
        Vec x = c.x[n];
        Quat q = c.q[n];
        Vec v = VNULL, w = VNULL;
        if (state >= 2) {
            const double a = state == 3 ? 3. : 1.;
            const Vec u(0.03 * x.x() * x.y() - 0.02 * x.z() + 0.01 * x.x(), -0.02 * x.x() * x.x() + 0.015 * x.y(),
                        0.04 * x.x() * x.y() - 0.03 * x.y() * x.y() + 0.02 * x.x());
            x = x + u * a;
            q = q * FromRotVec(Vec(0.02 + 0.01 * n, -0.015 * (n + 1), 0.01 * (1. - 0.5 * n)) * (a * spin));
            v = Vec(0.1 * (n + 1), -0.05 * n, 0.02);
            w = Vec(0.3 * (n - 1), 0.1, -0.2 * n) * 0.5;
        }
        if (state == 1 || state == 3 || state == 4) {
            x = rigid.Rotate(x) + shift;
            q = rigid * q;
        }
        b.nodes[n]->SetPos(x);
        b.nodes[n]->SetRot(q);
        b.nodes[n]->SetPosDt(v);
        b.nodes[n]->SetAngVelLocal(w);
    }
}

static void RunMaterial(std::ostream& out) {
    out << std::setprecision(17);
    const std::vector<Spec> specs = {
        {0, {2.1e7, 0, 0.3, 0, 0, 0, 1.0, 0.1}, 1200., 0.},
        {0, {2.1e7, 0, 0.3, 0, 0, 0, 0.85, 0.2}, 1200., 0.004},
        {1, {4.0e7, 1.0e7, 0.28, 3.0e6, 2.5e6, 2.0e6, 0.85, 0.1}, 1600., 0.},
        {1, {4.0e7, 1.0e7, 0.28, 3.0e6, 2.5e6, 2.0e6, 0.85, 0.1}, 1600., 0.003},
        {2, {7.0e7, 0, 0.33, 0, 0, 0, 1.0, 0.1}, 2700., 0.004},
        {3, {0, 0, 0, 0, 0, 0, 0, 0}, 900., 0.005},
    };
    const double zs[][2] = {{-0.02, 0.02}, {-0.02, 0.01}, {0.003, 0.012}, {-0.015, -0.002}};
    const double angles[] = {0., 0.4, kPi4, -1.1};
    for (const auto& s : specs) {
        for (int zi = 0; zi < 4; ++zi) {
            // A damping object caches its stiffness at the first layer it sees, so each row gets a new material.
            auto material = MakeMaterial(s);
            const double angle = angles[zi];
            ChVectorN<double, 12> strain;
            for (int i = 0; i < 12; ++i)
                strain(i) = 1e-3 * std::sin(1.7 * i + 0.3 * zi + 1.) * (i < 6 ? 1. : 10.);
            const Vec eu(strain.segment(0, 3)), ev(strain.segment(3, 3)), ku(strain.segment(6, 3)), kv(strain.segment(9, 3));
            Vec nu, nv, mu, mv;
            material->ComputeStress(nu, nv, mu, mv, eu, ev, ku, kv, zs[zi][0], zs[zi][1], angle);
            ChMatrixDynamic<> C(12, 12);
            C.setZero();
            material->ComputeStiffnessMatrix(C, eu, ev, ku, kv, zs[zi][0], zs[zi][1], angle);
            Row row(out, 6);
            row(s.kind);
            for (double p : s.p)
                row(p);
            row(s.rho)(s.damping)(zs[zi][0])(zs[zi][1])(angle);
            row(strain);
            row(nu)(nv)(mu)(mv);
            row.Matrix(C);
            ChVectorN<double, 12> rate;
            for (int i = 0; i < 12; ++i)
                rate(i) = 0.05 * std::cos(0.9 * i + 0.2 * zi);
            ChVectorN<double, 12> damped = ChVectorN<double, 12>::Zero();
            ChMatrixDynamic<> R(12, 12);
            R.setZero();
            if (s.damping > 0.) {
                const Vec du(rate.segment(0, 3)), dv(rate.segment(3, 3)), dku(rate.segment(6, 3)), dkv(rate.segment(9, 3));
                Vec n1, n2, m1, m2;
                material->GetDamping()->ComputeStress(n1, n2, m1, m2, du, dv, dku, dkv, zs[zi][0], zs[zi][1], angle);
                damped << n1.eigen(), n2.eigen(), m1.eigen(), m2.eigen();
                material->GetDamping()->ComputeDampingMatrix(R, VNULL, VNULL, VNULL, VNULL, zs[zi][0], zs[zi][1], angle);
            }
            row(rate)(damped);
            row.Matrix(R);
        }
    }
}

static void RunElement(std::ostream& out) {
    out << std::setprecision(17);
    const auto cases = Cases();
    for (size_t ci = 0; ci < cases.size(); ++ci) {
        const Case& c = cases[ci];
        for (size_t li = 0; li < c.layers.size(); ++li) {
            const Layer& l = c.layers[li];
            Row row(out, 1);
            row(double(ci))(double(li))(l.thickness)(l.angle)(l.spec.kind);
            for (double p : l.spec.p)
                row(p);
            row(l.spec.rho)(l.spec.damping);
        }
        Built b = Build(c);
        {
            Row row(out, 2);
            row(double(ci))(c.z_bottom);
            for (const auto& x : c.x)
                row(x);
            for (const auto& q : c.q)
                row(q);
            row(b.el->GetThickness())(b.el->GetDensity())(b.el->GetLengthX())(b.el->GetLengthY());
        }
        for (int state = 0; state < 6; ++state) {
            Place(b, c, state);
            ChVectorDynamic<> Fi(24);
            b.el->ComputeInternalForces(Fi);
            ChMatrixDynamic<> K(24, 24), R(24, 24), M(24, 24);
            b.el->ComputeKRMmatricesGlobal(K, 1., 0., 0.);
            b.el->ComputeKRMmatricesGlobal(R, 0., 1., 0.);
            b.el->ComputeKRMmatricesGlobal(M, 0., 0., 1.);
            Row row(out, 3);
            row(double(ci))(double(state));
            for (const auto& node : b.nodes)
                row(node->GetPos());
            for (const auto& node : b.nodes)
                row(node->GetRot());
            for (const auto& node : b.nodes)
                row(node->GetPosDt());
            for (const auto& node : b.nodes)
                row(node->GetAngVelLocal());
            row(Fi);
            row.Matrix(K).Matrix(R).Matrix(M);
        }
        // Shape data and loads at the reference-state element
        Place(b, c, 2);
        ChVectorDynamic<> Fi(24);
        b.el->ComputeInternalForces(Fi);
        const double pts[][3] = {{0.3, -0.2, 0.1}, {-0.8, 0.6, -0.5}, {0., 0., 0.}, {1., 1., 0.4}};
        for (const auto& p : pts) {
            ChElementShellReissner4::ShapeVector N, Nx, Ny;
            b.el->ShapeFunctions(N, p[0], p[1]);
            b.el->ShapeFunctionsDerivativeX(Nx, p[0], p[1]);
            b.el->ShapeFunctionsDerivativeY(Ny, p[0], p[1]);
            const Vec normal = b.el->ComputeNormal(p[0], p[1]);
            {
                Row row(out, 4);
                row(double(ci))(p[0])(p[1]);
                for (int i = 0; i < 4; ++i)
                    row(N(i));
                for (int i = 0; i < 4; ++i)
                    row(Nx(i));
                for (int i = 0; i < 4; ++i)
                    row(Ny(i));
                row(normal);
            }
            ChVectorDynamic<> F(6), Q2(24), Q3(24);
            F << 1.5, -2.5, 0.75, 0.1, -0.2, 0.3;
            double det2 = 0., det3 = 0.;
            b.el->ComputeNF(p[0], p[1], Q2, det2, F, nullptr, nullptr);
            b.el->ComputeNF(p[0], p[1], p[2], Q3, det3, F, nullptr, nullptr);
            Row load(out, 5);
            load(double(ci))(p[0])(p[1])(p[2])(F)(Q2)(det2)(Q3)(det3);
        }
    }
}

static void RunMesh(std::ostream& out) {
    out << std::setprecision(17);
    for (int phase = 0; phase < 2; ++phase) {
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetNumThreads(1, 1, 1);
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        if (phase == 1)
            sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        auto mesh = std::make_shared<ChMesh>();
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
        const int nx = 2, ny = 1;
        for (int i = 0; i <= nx; ++i)
            for (int j = 0; j <= ny; ++j) {
                auto node = std::make_shared<ChNodeFEAxyzrot>(
                    ChFrame<>(Vec(0.5 * i, 0.4 * j, 0.01 * i * j), QUNIT));
                node->SetFixed(i == 0);
                if (i == nx) {
                    node->SetForce(Vec(0.2 * (j + 1), 0., 0.8));
                    node->SetTorque(Vec(0., 0.02, 0.005));
                }
                mesh->AddNode(node);
                nodes.push_back(node);
            }
        const Spec first = {0, {2.0e7, 0, 0.3, 0, 0, 0, 1.0, 0.1}, 1000., 0.004};
        const Spec second = {1, {3.0e7, 1.0e7, 0.3, 4.0e6, 3.0e6, 2.5e6, 0.85, 0.1}, 1500., 0.004};
        for (int e = 0; e < nx; ++e) {
            auto at = [&](int i, int j) { return nodes[i * (ny + 1) + j]; };
            auto el = std::make_shared<ChElementShellReissner4>();
            el->SetNodes(at(e + 1, 1), at(e, 1), at(e, 0), at(e + 1, 0));
            el->AddLayer(0.01, 0., MakeMaterial(first));
            el->AddLayer(0.01, 0.5, MakeMaterial(second));
            mesh->AddElement(el);
            if (phase == 0)
                Row(out, 11)(double(e))(double((e + 1) * (ny + 1) + 1))(double(e * (ny + 1) + 1))(double(e * (ny + 1)))(
                    double((e + 1) * (ny + 1)));
        }
        sys.Add(mesh);
        mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        if (phase == 0) {
            for (size_t i = 0; i < nodes.size(); ++i)
                Row(out, 10)(double(i))(nodes[i]->GetPos())(nodes[i]->GetRot())(nodes[i]->IsFixed() ? 1. : 0.)(
                    nodes[i]->GetForce())(nodes[i]->GetTorque());
            if (!sys.DoStaticLinear())
                throw std::runtime_error("Static linear analysis failed");
            for (size_t i = 0; i < nodes.size(); ++i)
                Row(out, 12)(double(i))(nodes[i]->GetPos())(nodes[i]->GetRot())(nodes[i]->GetPosDt())(
                    nodes[i]->GetAngVelLocal());
        } else {
            for (size_t i = 0; i < nodes.size(); ++i)
                if (!nodes[i]->IsFixed()) {
                    nodes[i]->SetPosDt(Vec(0., 0.05 * double(i), 0.1));
                    nodes[i]->SetAngVelLocal(Vec(0.02 * double(i), 0.01, 0.));
                }
            for (int step = 1; step <= 10; ++step) {
                if (!sys.DoStepDynamics(0.005))
                    throw std::runtime_error("Implicit step failed");
                Row row(out, 13);
                row(step)(sys.GetChTime());
                for (const auto& node : nodes)
                    row(node->GetPos())(node->GetRot())(node->GetPosDt())(node->GetAngVelLocal());
            }
        }
    }
}

int main() {
    std::ofstream a("reissner-material.csv"), b("reissner-element.csv"), c("reissner-mesh.csv");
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
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/reissner.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/reissner.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/reissner"
(cd "$out" && "$out/reissner")
