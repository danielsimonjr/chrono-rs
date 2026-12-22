#!/usr/bin/env bash
# Usage: bash fea-cable-element.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv is headerless with 17 significant digits. The first field is
# the record kind, the second the case:
#   0 setup:   rest length, GetDensity, mass matrix[12][12], gravity forces[12]
#   1 state:   state, q[12], v[12], internal forces[12],
#              H(1, 0, 0)[12][12], H(0.3, 0.7, 0.2)[12][12]
#   2 section: state, eta, point[3], quaternion[4], velocity[3], strain x, y
#   3 load:    u, force[3], line Qi[12], line detJ, volume Qi[12], volume detJ
#   4 shape:   xi, N[4], Nd[4], Ndd[4]
# Case 0: SetDiameter, no damping, straight. Case 1: SetArea and SetInertia,
# SetAlphaDamp(0.05), curved reference. Case 2: alpha 1e-11, below the
# damping threshold. Case 3: default section, SetAlphaDamp(-0.02), which
# Chrono accepts as negative damping. Matrices are row-major.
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
cat > "$out/cable.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

// SetupInitial is private; the mesh calls it in a full system.
#define private public
#include "chrono/fea/ChElementCableANCF.h"
#undef private

using namespace chrono;
using namespace chrono::fea;

static std::ostream& out = std::cout;
static void vec(const ChVector3d& p) { out << ',' << p.x() << ',' << p.y() << ',' << p.z(); }

struct State {
    ChVector3d q[4], v[4];
};

int main() {
    out << std::setprecision(17);
    std::vector<std::shared_ptr<ChBeamSectionCableANCF>> sections;
    std::vector<double> alphas = {0, 0.05, 1e-11, -0.02};
    std::vector<std::vector<ChVector3d>> refs = {
        {{0, 0, 0}, {1, 0, 0}, {0.5, 0, 0}, {1, 0, 0}},
        {{0.1, 0.2, -0.1}, {0.8, 0.6, 0}, {0.9, 0.5, 0.2}, {0.6, -0.3, 0.74161984870956632}},
        {{0, 0, 0}, {0, 0, 1}, {0, 0, 2}, {0, 0, 1}},
        {{1, 1, 1}, {0.70710678118654757, 0.70710678118654757, 0}, {1.3, 1.3, 1}, {0.70710678118654757, 0.70710678118654757, 0}},
    };
    {
        auto s = std::make_shared<ChBeamSectionCableANCF>();
        s->SetDiameter(0.02);
        s->SetYoungModulus(2e8);
        s->SetDensity(7800);
        sections.push_back(s);
        s = std::make_shared<ChBeamSectionCableANCF>();
        s->SetArea(3e-4);
        s->SetInertia(1e-8);
        s->SetYoungModulus(1e9);
        s->SetDensity(1500);
        s->SetRayleighDamping(0.2);
        sections.push_back(s);
        s = std::make_shared<ChBeamSectionCableANCF>();
        s->SetDiameter(0.05);
        s->SetYoungModulus(5e6);
        s->SetDensity(900);
        sections.push_back(s);
        sections.push_back(std::make_shared<ChBeamSectionCableANCF>());
    }
    for (int c = 0; c < 4; c++) {
        auto& r = refs[c];
        auto a = std::make_shared<ChNodeFEAxyzD>(r[0], r[1]);
        auto b = std::make_shared<ChNodeFEAxyzD>(r[2], r[3]);
        ChElementCableANCF el;
        el.SetNodes(a, b);
        el.SetSection(sections[c]);
        el.SetAlphaDamp(alphas[c]);
        el.SetupInitial(nullptr);
        double L = el.GetRestLength();

        out << 0 << ',' << c << ',' << L << ',' << el.GetDensity();
        ChMatrixDynamic<> M(12, 12);
        el.ComputeMmatrixGlobal(M);
        for (int i = 0; i < 12; i++)
            for (int j = 0; j < 12; j++)
                out << ',' << M(i, j);
        ChVectorDynamic<> Fg(12);
        el.ComputeGravityForces(Fg, ChVector3d(0.2, -9.81, 0.3));
        for (int i = 0; i < 12; i++)
            out << ',' << Fg(i);
        out << '\n';

        // States: reference at rest, deformed and moving, rigid quarter turn
        // with spin, straight stretch with slope rates.
        ChMatrix33<> R(CH_PI_2, ChVector3d(0, 0, 1));
        std::vector<State> states(4);
        for (int k = 0; k < 4; k++) {
            states[0].q[k] = r[k];
            states[0].v[k] = VNULL;
        }
        states[1] = states[0];
        states[1].q[0] += ChVector3d(0.01, -0.02, 0.005);
        states[1].q[1] += ChVector3d(0.05, 0.1, -0.07);
        states[1].q[2] += ChVector3d(0.04, 0.03, -0.02);
        states[1].q[3] += ChVector3d(-0.1, 0.2, 0.05);
        states[1].v[0] = ChVector3d(0.3, -0.1, 0.2);
        states[1].v[1] = ChVector3d(-0.4, 0.5, 0.1);
        states[1].v[2] = ChVector3d(0.1, 0.2, -0.3);
        states[1].v[3] = ChVector3d(0.2, -0.6, 0.4);
        for (int k = 0; k < 4; k++) {
            states[2].q[k] = R * r[k] + (k % 2 == 0 ? ChVector3d(0.3, -0.2, 0.1) : VNULL);
            states[2].v[k] = Vcross(ChVector3d(0, 0, 2), states[2].q[k]);
        }
        ChVector3d chord = r[2] - r[0];
        states[3].q[0] = r[0];
        states[3].q[1] = chord.GetNormalized() * 1.2;
        states[3].q[2] = r[0] + chord * 1.2;
        states[3].q[3] = chord.GetNormalized() * 1.2;
        states[3].v[0] = VNULL;
        states[3].v[1] = chord.GetNormalized() * 0.5;
        states[3].v[2] = chord * 0.3;
        states[3].v[3] = chord.GetNormalized() * -0.25;

        for (int s = 0; s < 4; s++) {
            const auto& st = states[s];
            a->SetPos(st.q[0]);
            a->SetSlope1(st.q[1]);
            b->SetPos(st.q[2]);
            b->SetSlope1(st.q[3]);
            a->SetPosDt(st.v[0]);
            a->SetSlope1Dt(st.v[1]);
            b->SetPosDt(st.v[2]);
            b->SetSlope1Dt(st.v[3]);
            out << 1 << ',' << c << ',' << s;
            for (int k = 0; k < 4; k++)
                vec(st.q[k]);
            for (int k = 0; k < 4; k++)
                vec(st.v[k]);
            ChVectorDynamic<> Fi(12);
            el.ComputeInternalForces(Fi);
            for (int i = 0; i < 12; i++)
                out << ',' << Fi(i);
            for (auto f : {std::vector<double>{1, 0, 0}, std::vector<double>{0.3, 0.7, 0.2}}) {
                ChMatrixDynamic<> H(12, 12);
                el.ComputeKRMmatricesGlobal(H, f[0], f[1], f[2]);
                for (int i = 0; i < 12; i++)
                    for (int j = 0; j < 12; j++)
                        out << ',' << H(i, j);
            }
            out << '\n';
            for (double eta : {-1.0, -0.3, 0.5, 1.0}) {
                ChVector3d p, lv, av, strain(7, 8, 9);
                ChQuaternion<> q;
                el.EvaluateSectionFrame(eta, p, q);
                el.EvaluateSectionVelocity(eta, lv, av);
                el.EvaluateSectionStrain(eta, strain);
                out << 2 << ',' << c << ',' << s << ',' << eta;
                vec(p);
                out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                vec(lv);
                out << ',' << strain.x() << ',' << strain.y() << '\n';
            }
        }
        for (double u : {-1.0, -0.2, 0.6, 1.0}) {
            ChVectorDynamic<> F(3);
            F << 1.5, -2.0, 0.25;
            ChVectorDynamic<> Q(12), Qv(12);
            double det, detv;
            el.ComputeNF(u, Q, det, F, nullptr, nullptr);
            el.ComputeNF(u, 0.3, -0.4, Qv, detv, F, nullptr, nullptr);
            out << 3 << ',' << c << ',' << u << ',' << F(0) << ',' << F(1) << ',' << F(2);
            for (int i = 0; i < 12; i++)
                out << ',' << Q(i);
            out << ',' << det;
            for (int i = 0; i < 12; i++)
                out << ',' << Qv(i);
            out << ',' << detv << '\n';
        }
        for (double xi : {0.0, 0.25, 0.7, 1.0}) {
            ChElementCableANCF::ShapeVector N, Nd, Ndd;
            el.ShapeFunctions(N, xi);
            el.ShapeFunctionsDerivatives(Nd, xi);
            el.ShapeFunctionsDerivatives2(Ndd, xi);
            out << 4 << ',' << c << ',' << xi;
            for (auto* v : {&N, &Nd, &Ndd})
                for (int i = 0; i < 4; i++)
                    out << ',' << (*v)(i);
            out << '\n';
        }
    }
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/cable.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/cable.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/cable"
"$out/cable" > "$out/cpp.csv"
