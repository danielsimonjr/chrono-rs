#!/usr/bin/env bash
# Usage: bash fea-hexa-corot.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Writes five headerless CSV files with 17 significant digits to OUT:
#   hexa8.csv, hexa20.csv          element records of ChElementHexaCorot_8 and _20
#   hexa8-mesh.csv, hexa20-mesh.csv  one static and one transient mesh problem
#   hexa-ancf-material.csv         ChMaterialHexaANCF rows: 14, rho, E[3], nu[3], G[3], D[6][6]
# Every row starts with a record code. N is 8 or 20 nodes, D = 3N. All matrices
# are row-major. Element records (positions in metres, E = 300 Pa, nu = 0.3,
# rho = 8 kg/m3 unless a row says otherwise):
#   0 case, x[3N]                  reference node coordinates of the case
#                                  (case 0: distorted unit cube, case 1: box 2 x 0.5 x 1.5)
#   1 z[3], N[N], J[9], J1[3N], detJ, B[6D]       shape data, case 0
#   2 case, points, E, nu, rho, volume, lumped node mass, K[D*D]
#   3 state, alpha, beta, pos[D], vel[D], A[9], displacement[D], Fi[D]
#   4 state, z[3], strain[6], stress[6]
#   5 state, alpha, beta, kfactor, rfactor, mfactor, H[D*D]
#   6 z[3], F[3], Qi[D], detJ                      ComputeNF
#   7 points, g[3], Q[D]                           ChLoaderGravity
#   8 case, face, points, pressure, detJ, normal[3], Q[12]   ChLoaderPressure
#   9 case, max|K2 - 2 K1| / max|K1|, V2 / V1      ComputeStiffnessMatrix called twice
# Mesh records: 10 id, x[3], fixed, loaded (a tip load of 0.2 and -0.5 N along Y and Z); 11 id, nodes[N]; 12 id, x[3] (static
# solution of DoStaticLinear); 13 step, time, (position[3], velocity[3]) per node
# (linearized implicit Euler). Setting GEN_SYNTAX_ONLY=1 only checks that the
# generator compiles.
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
cat > "$out/hexa.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "chrono/fea/ChElementHexaCorot_20.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChHexahedronFace.h"
#include "chrono/fea/ChLoaderGravity.h"
#include "chrono/fea/ChLoaderPressure.h"
#include "chrono/fea/ChMaterialHexaANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

// Natural-coordinate signs of the 20 nodes of ChElementHexaCorot_20 (the first
// eight are the nodes of ChElementHexaCorot_8). A zero is the edge direction.
static const int S[20][3] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, 1, 1},
                             {-1, 1, 1},   {0, -1, -1}, {1, 0, -1}, {0, 1, -1},  {-1, 0, -1}, {0, -1, 1}, {1, 0, 1},
                             {0, 1, 1},    {-1, 0, 1},  {-1, -1, 0}, {1, -1, 0}, {1, 1, 0},   {-1, 1, 0}};

static Vec Skew(const Vec& p) {
    return Vec(1.2 * p.x() + 0.15 * p.y() - 0.05 * p.z() + 0.04 * p.y() * p.z() + 0.5,
               0.9 * p.y() + 0.1 * p.x() + 0.03 * p.z() * p.x() - 0.2,
               1.1 * p.z() - 0.12 * p.x() + 0.06 * p.x() * p.y() + 0.1);
}

static std::vector<Vec> Lattice(int n, const Vec& size, bool skew) {
    std::vector<Vec> x;
    for (int i = 0; i < n; ++i) {
        Vec p(0.5 * (S[i][0] + 1.) * size.x(), 0.5 * (S[i][1] + 1.) * size.y(), 0.5 * (S[i][2] + 1.) * size.z());
        x.push_back(skew ? Skew(p) : p);
    }
    return x;
}

template <class E>
struct Traits;
template <>
struct Traits<ChElementHexaCorot_8> {
    static constexpr int N = 8;
    static void SetNodes(ChElementHexaCorot_8& e, const std::vector<std::shared_ptr<ChNodeFEAxyz>>& n) {
        e.SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
    }
};
template <>
struct Traits<ChElementHexaCorot_20> {
    static constexpr int N = 20;
    static void SetNodes(ChElementHexaCorot_20& e, const std::vector<std::shared_ptr<ChNodeFEAxyz>>& n) {
        e.SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9], n[10], n[11], n[12], n[13], n[14], n[15],
                   n[16], n[17], n[18], n[19]);
    }
};

struct Row {
    std::ostream& o;
    explicit Row(std::ostream& stream, int code) : o(stream) { o << code; }
    ~Row() { o << '\n'; }
    Row& operator()(double v) {
        o << ',' << v;
        return *this;
    }
    Row& operator()(const Vec& v) { return (*this)(v.x())(v.y())(v.z()); }
    Row& operator()(const ChVectorDynamic<>& v) {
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

template <class E>
struct Setup {
    static constexpr int N = Traits<E>::N;
    std::shared_ptr<ChContinuumElastic> material;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    std::shared_ptr<E> el;
    std::vector<Vec> x0;

    Setup(const std::vector<Vec>& x, int rule, bool stiffness = true) : x0(x) {
        material = std::make_shared<ChContinuumElastic>(300., 0.3, 8.);
        for (const auto& p : x)
            nodes.push_back(std::make_shared<ChNodeFEAxyz>(p));
        el = std::make_shared<E>();
        Traits<E>::SetNodes(*el, nodes);
        el->SetMaterial(material);
        if (rule > 0)
            el->SetIntegrationRule(rule);
        if (stiffness)
            el->ComputeStiffnessMatrix();
    }

    void Place(const std::vector<Vec>& p, const std::vector<Vec>& v) {
        for (int i = 0; i < N; ++i) {
            nodes[i]->SetPos(p[i]);
            nodes[i]->SetPosDt(v[i]);
        }
        el->UpdateRotation();
    }
};

static double MaxAbs(const ChMatrixDynamic<>& m) {
    return m.cwiseAbs().maxCoeff();
}

template <class E>
void RunElement(std::ostream& out) {
    constexpr int N = Traits<E>::N;
    constexpr int D = 3 * N;
    out << std::setprecision(17);
    const auto skewed = Lattice(N, Vec(1., 1., 1.), true);
    const auto box = Lattice(N, Vec(2., 0.5, 1.5), false);
    const int default_rule = N == 8 ? 8 : 27;
    const int reduced_rule = N == 8 ? 1 : 8;
    const int large_rule = N == 8 ? 27 : 64;

    for (int c = 0; c < 2; ++c) {
        const auto& x = c == 0 ? skewed : box;
        Row row(out, 0);
        row(c);
        for (const auto& p : x)
            row(p);
    }

    // Shape data, Jacobian and strain-displacement matrices (case 0).
    {
        Setup<E> s(skewed, 0);
        const double points[][3] = {{0, 0, 0},       {-1, -1, -1},     {1, 1, 1},       {0.3, -0.4, 0.5},
                                    {-0.7, 0.2, 0.9}, {0.55, 0.65, -0.35}, {-0.15, -0.85, 0.05}, {0.9, -0.6, -0.8}};
        for (const auto& z : points) {
            typename E::ShapeVector shape;
            s.el->ShapeFunctions(shape, z[0], z[1], z[2]);
            ChMatrixDynamic<> J(3, 3), J1(3, N), B;
            s.el->ComputeJacobian(J, J1, Vec(z[0], z[1], z[2]));
            double detJ = 0.;
            s.el->ComputeMatrB(B, z[0], z[1], z[2], detJ);
            Row row(out, 1);
            row(z[0])(z[1])(z[2]);
            for (int i = 0; i < N; ++i)
                row(shape(i));
            row.Matrix(J).Matrix(J1)(detJ).Matrix(B);
        }
    }

    // Stiffness, volume and mass for several geometries and integration rules.
    const int rules[][2] = {{0, default_rule}, {0, reduced_rule}, {0, large_rule}, {1, default_rule}, {1, reduced_rule}};
    for (const auto& cr : rules) {
        Setup<E> s(cr[0] == 0 ? skewed : box, cr[1]);
        Row row(out, 2);
        row(cr[0])(cr[1])(300.)(0.3)(8.)(s.el->GetVolume())(s.el->GetVolume() * 8. / N);
        row.Matrix(s.el->GetStiffnessMatrix());
    }

    // The documented use is a single call; a second call adds to the matrix.
    for (int c = 0; c < 2; ++c) {
        Setup<E> s(c == 0 ? skewed : box, 0);
        const ChMatrixDynamic<> k1 = s.el->GetStiffnessMatrix();
        const double v1 = s.el->GetVolume();
        s.el->ComputeStiffnessMatrix();
        const ChMatrixDynamic<> k2 = s.el->GetStiffnessMatrix();
        Row(out, 9)(c)(MaxAbs(k2 - 2. * k1) / MaxAbs(k1))(s.el->GetVolume() / v1);
    }

    // Corotated response, strain, stress and the KRM matrices.
    {
        Setup<E> s(skewed, 0);
        const Vec axis = Vec(1., 2., -2.) / 3.;
        const struct {
            double angle;
            Vec axis;
            double scale;
        } states[] = {{2.3, axis, 0.}, {2.3, axis, 1.}, {0.4, Vec(0., 0., 1.), 2.}};
        const double damping[][2] = {{0., 0.}, {0.7, 0.013}};
        for (int k = 0; k < 3; ++k) {
            const ChQuaternion<> q = QuatFromAngleAxis(states[k].angle, states[k].axis);
            std::vector<Vec> p, v;
            for (int i = 0; i < N; ++i) {
                const Vec& a = s.x0[i];
                const Vec u(0.01 * a.x() + 0.02 * a.y() * a.y(), -0.015 * a.z() + 0.01 * a.x() * a.y(),
                            0.012 * a.x() - 0.008 * a.z() * a.z());
                p.push_back(q.Rotate(a + states[k].scale * u) + Vec(4., -1., 2.));
                v.push_back(Vec(0.3 * std::sin(1. + i), 0.2 * std::cos(2. * i), 0.05 * (i % 7)));
            }
            s.Place(p, v);
            for (const auto& d : damping) {
                s.material->SetRayleighDampingAlpha(d[0]);
                s.material->SetRayleighDampingBeta(d[1]);
                ChVectorDynamic<> displacement, force(D);
                s.el->GetStateBlock(displacement);
                s.el->ComputeInternalForces(force);
                Row row(out, 3);
                row(k)(d[0])(d[1]);
                for (const auto& a : p)
                    row(a);
                for (const auto& a : v)
                    row(a);
                const auto& A = s.el->Rotation();
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        row(A(i, j));
                row(displacement)(force);
            }
            s.material->SetRayleighDampingAlpha(0.7);
            s.material->SetRayleighDampingBeta(0.013);
            if (k == 1) {
                const double z[][3] = {{0, 0, 0}, {0.3, -0.4, 0.5}, {-1, 1, 1}, {0.6, 0.2, -0.9}};
                for (const auto& q3 : z) {
                    const auto strain = s.el->GetStrain(q3[0], q3[1], q3[2]);
                    const auto stress = s.el->GetStress(q3[0], q3[1], q3[2]);
                    Row row(out, 4);
                    row(k)(q3[0])(q3[1])(q3[2]);
                    for (int i = 0; i < 6; ++i)
                        row(strain(i));
                    for (int i = 0; i < 6; ++i)
                        row(stress(i));
                }
                const double factors[][5] = {{0., 0., 1., 0., 0.}, {0.7, 0.013, 1., 0., 0.}, {0.7, 0.013, 0.5, 0.25, 2.},
                                             {0., 0., 1., 1., 1.}};
                for (const auto& f : factors) {
                    s.material->SetRayleighDampingAlpha(f[0]);
                    s.material->SetRayleighDampingBeta(f[1]);
                    ChMatrixDynamic<> H(D, D);
                    s.el->ComputeKRMmatricesGlobal(H, f[2], f[3], f[4]);
                    Row(out, 5)(k)(f[0])(f[1])(f[2])(f[3])(f[4]).Matrix(H);
                }
            }
        }
    }

    // Nodal loads, gravity and face pressure.
    {
        Setup<E> s(skewed, 0);
        const double z[][3] = {{0, 0, 0}, {0.3, -0.4, 0.5}, {-1, -1, 1}};
        for (const auto& q : z) {
            ChVectorDynamic<> F(3), Qi(D);
            F << 1., 2., -3.;
            double detJ = 0.;
            s.el->ComputeNF(q[0], q[1], q[2], Qi, detJ, F, nullptr, nullptr);
            Row(out, 6)(q[0])(q[1])(q[2])(1.)(2.)(-3.)(Qi)(detJ);
        }
        for (int points = 1; points <= 3; ++points) {
            auto loader = std::make_shared<ChLoaderGravity>(s.el);
            loader->SetNumIntPoints(points);
            const Vec g(0.4, -0.3, -9.81);
            loader->SetGravitationalAcceleration(g);
            loader->ComputeQ(nullptr, nullptr);
            Row(out, 7)(points)(g)(loader->Q);
        }
    }
    for (int c = 0; c < 2; ++c) {
        Setup<E> s(c == 0 ? skewed : box, 0);
        for (int face_id = 0; face_id < 6; ++face_id) {
            auto face = std::make_shared<ChHexahedronFace>(s.el, static_cast<char>(face_id));
            ChVectorDynamic<> Qi(12), F(3);
            F << 1., 1., 1.;
            double detJ = 0.;
            face->ComputeNF(0.3, -0.2, Qi, detJ, F, nullptr, nullptr);
            const Vec normal = face->ComputeNormal(0.3, -0.2);
            for (int points = 1; points <= 3; ++points) {
                auto loader = std::make_shared<ChLoaderPressure>(face);
                loader->SetPressure(2.5);
                loader->SetIntegrationPoints(points);
                loader->ComputeQ(nullptr, nullptr);
                Row(out, 8)(c)(face_id)(points)(2.5)(detJ)(normal)(loader->Q);
            }
        }
    }
}

template <class E>
void RunMesh(std::ostream& out) {
    constexpr int N = Traits<E>::N;
    out << std::setprecision(17);
    const int steps = N == 8 ? 1 : 2, count = N == 8 ? 3 : 2;
    const int nx = count * steps, ny = steps, nz = steps;
    for (int phase = 0; phase < 2; ++phase) {
        auto material = std::make_shared<ChContinuumElastic>(2.0e4, 0.3, 1.0);
        material->SetRayleighDampingAlpha(0.1);
        material->SetRayleighDampingBeta(0.002);
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(Vec(0., 0., -9.81));
        sys.SetNumThreads(1, 1, 1);
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        if (phase == 1)
            sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        auto mesh = std::make_shared<ChMesh>();
        std::map<std::array<int, 3>, int> ids;
        std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
        for (int i = 0; i <= nx; ++i)
            for (int j = 0; j <= ny; ++j)
                for (int k = 0; k <= nz; ++k) {
                    const int odd = (i % 2) + (j % 2) + (k % 2);
                    if (N == 20 && odd > 1)
                        continue;
                    auto node = std::make_shared<ChNodeFEAxyz>(
                        Skew(Vec(double(i) / steps, double(j) / steps, double(k) / steps)));
                    node->SetFixed(i == 0);
                    node->SetMass(0.);
                    if (i == nx)
                        node->SetForce(Vec(0., 0.2, -0.5));
                    mesh->AddNode(node);
                    ids[{i, j, k}] = int(nodes.size());
                    nodes.push_back(node);
                }
        for (int e = 0; e < count; ++e) {
            std::vector<std::shared_ptr<ChNodeFEAxyz>> element_nodes;
            std::vector<int> numbers;
            for (int n = 0; n < N; ++n) {
                std::array<int, 3> at;
                for (int a = 0; a < 3; ++a)
                    at[a] = (a == 0 ? e * steps : 0) + steps * (1 + S[n][a]) / 2;
                numbers.push_back(ids.at(at));
                element_nodes.push_back(nodes[numbers.back()]);
            }
            auto el = std::make_shared<E>();
            Traits<E>::SetNodes(*el, element_nodes);
            el->SetMaterial(material);
            mesh->AddElement(el);
            if (phase == 0) {
                Row row(out, 11);
                row(e);
                for (int id : numbers)
                    row(id);
            }
        }
        sys.Add(mesh);
        mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        if (phase == 0) {
            for (size_t i = 0; i < nodes.size(); ++i)
                Row(out, 10)(double(i))(nodes[i]->GetPos())(nodes[i]->IsFixed() ? 1. : 0.)(nodes[i]->GetForce() == VNULL ? 0. : 1.);
            if (!sys.DoStaticLinear())
                throw std::runtime_error("Static linear analysis failed");
            for (size_t i = 0; i < nodes.size(); ++i)
                Row(out, 12)(double(i))(nodes[i]->GetPos());
        } else {
            for (int step = 1; step <= 10; ++step) {
                if (!sys.DoStepDynamics(0.01))
                    throw std::runtime_error("Implicit step failed");
                Row row(out, 13);
                row(step)(sys.GetChTime());
                for (const auto& node : nodes)
                    row(node->GetPos())(node->GetPosDt());
            }
        }
    }
}

// Elasticity matrix of ChMaterialHexaANCF: rho, E[3], nu[3], G[3], D[6][6].
// The isotropic constructor is called for the first row.
void RunAncfMaterial(std::ostream& out) {
    out << std::setprecision(17);
    const double young[][3] = {{1.0e5, 1.0e5, 1.0e5}, {2.0e5, 1.0e5, 5.0e4}, {1.5e5, 1.5e5, 3.0e4}, {7.0e4, 9.0e4, 1.1e5}};
    const double poisson[][3] = {{0.3, 0.3, 0.3}, {0.2, 0.25, 0.3}, {0.3, 0.1, 0.1}, {0.15, 0.2, 0.25}};
    const double shear[][3] = {{1.0e5 * 0.5 / 1.3, 1.0e5 * 0.5 / 1.3, 1.0e5 * 0.5 / 1.3}, {3e4, 2e4, 1e4}, {5.0e4, 1.2e4, 1.2e4}, {2.5e4, 3.0e4, 4.0e4}};
    for (int i = 0; i < 4; ++i) {
        const Vec E(young[i][0], young[i][1], young[i][2]), nu(poisson[i][0], poisson[i][1], poisson[i][2]),
            G(shear[i][0], shear[i][1], shear[i][2]);
        ChMaterialHexaANCF material = i == 0 ? ChMaterialHexaANCF(7800., 1.0e5, 0.3) : ChMaterialHexaANCF(7800. + i, E, nu, G);
        Row row(out, 14);
        row(7800. + (i == 0 ? 0 : i))(E)(nu)(G);
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c)
                row(material.Get_D()(r, c));
    }
}

int main() {
    std::ofstream a("hexa8.csv"), b("hexa20.csv"), c("hexa8-mesh.csv"), d("hexa20-mesh.csv"), f("hexa-ancf-material.csv");
    RunAncfMaterial(f);
    RunElement<ChElementHexaCorot_8>(a);
    RunElement<ChElementHexaCorot_20>(b);
    RunMesh<ChElementHexaCorot_8>(c);
    RunMesh<ChElementHexaCorot_20>(d);
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/hexa.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/hexa.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/hexa"
(cd "$out" && "$out/hexa")
