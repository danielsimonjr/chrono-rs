#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-materials.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits, three row kinds:
#  0, kind, young, poisson, density argument, G, lambda, K, P-wave, density,
#     poisson and lambda after SetShearModulus(0.45 E), lambda after
#     SetYoungModulus(2 E)                                  (kind 1 StVenant, 2 Neo-Hookean)
#  1, young, poisson, mu0, mu1, alpha0, alpha1, kappa       (Ogden SetAsEquivalentNeoHookean)
#  2, material, p[8], F[9 row-major], l[9], velocity gradient needed,
#     S[6], C[36], D[36], base-class difference tangent[36] (zero where the
#     material has no ComputeElasticStress)
# Materials: 1 StVenant (E, nu), 2 Neo-Hookean (E, nu), 3 Ogden (kappa, n,
# mu0, alpha0, mu1, alpha1, mu2, alpha2), 4 ViscoLinear (volumetric,
# deviatoric), 5 ViscoNewton (same), 6 Parallel StVenant (E, nu) +
# ViscoLinear (p2, p3), 7 Parallel Neo-Hookean (E, nu) + ViscoNewton (p2, p3),
# 8 Parallel StVenant (E, nu) + Ogden equivalent to Neo-Hookean (p2, p3).
# Voigt order xx, yy, zz, yz, xz, xy; S has tensor shear, C and D act on
# engineering strain.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/materials.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressNeoHookean.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressOgden.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressParallel.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoLinear.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h"

using namespace chrono;
using namespace chrono::fea;

template <class T>
void Elastic(int kind, double E, double nu, double rho) {
    T m(E, nu, rho);
    std::cout << 0 << ',' << kind << ',' << E << ',' << nu << ',' << rho << ',' << m.GetShearModulus() << ','
              << m.GetLameFirstParam() << ',' << m.GetBulkModulus() << ',' << m.GetPWaveModulus() << ','
              << m.GetDensity();
    m.SetShearModulus(0.45 * E);
    std::cout << ',' << m.GetPoissonRatio() << ',' << m.GetLameFirstParam();
    m.SetYoungModulus(2 * E);
    std::cout << ',' << m.GetLameFirstParam() << '\n';
}

struct Case {
    int kind;
    std::array<double, 8> p;
};

std::shared_ptr<ChMaterial3DStress> Make(const Case& c) {
    const auto& p = c.p;
    auto visco = [](int kind, double vol, double dev) -> std::shared_ptr<ChMaterial3DStress> {
        if (kind == 4) {
            auto m = chrono_types::make_shared<ChMaterial3DStressViscoLinear>();
            m->SetVolumetricDamping(vol);
            m->SetDeviatoricDamping(dev);
            return m;
        }
        auto m = chrono_types::make_shared<ChMaterial3DStressViscoNewton>();
        m->SetVolumetricDamping(vol);
        m->SetDeviatoricDamping(dev);
        return m;
    };
    switch (c.kind) {
        case 1: return chrono_types::make_shared<ChMaterial3DStressStVenant>(p[0], p[1]);
        case 2: return chrono_types::make_shared<ChMaterial3DStressNeoHookean>(p[0], p[1]);
        case 3: {
            auto m = chrono_types::make_shared<ChMaterial3DStressOgden>();
            m->SetKappa(p[0]);
            m->CoefficientsMu().clear();
            m->CoefficientsAlpha().clear();
            for (int i = 0; i < (int)p[1]; ++i) {
                m->CoefficientsMu().push_back(p[2 + 2 * i]);
                m->CoefficientsAlpha().push_back(p[3 + 2 * i]);
            }
            return m;
        }
        case 4: case 5: return visco(c.kind, p[0], p[1]);
        default: {
            auto m = chrono_types::make_shared<ChMaterial3DStressParallel>();
            if (c.kind == 7)
                m->SetMaterialA(chrono_types::make_shared<ChMaterial3DStressNeoHookean>(p[0], p[1]));
            else
                m->SetMaterialA(chrono_types::make_shared<ChMaterial3DStressStVenant>(p[0], p[1]));
            if (c.kind == 8) {
                auto o = chrono_types::make_shared<ChMaterial3DStressOgden>();
                o->SetAsEquivalentNeoHookean(p[2], p[3]);
                m->SetMaterialB(o);
            } else {
                m->SetMaterialB(visco(c.kind == 6 ? 4 : 5, p[2], p[3]));
            }
            return m;
        }
    }
}

ChMatrix33d Rows(std::array<double, 9> v) {
    ChMatrix33d m;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            m(i, j) = v[3 * i + j];
    return m;
}

void Put(const ChMatrix33d& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            std::cout << ',' << m(i, j);
}

int main() {
    std::cout << std::setprecision(17);
    for (double nu : {0.3, 0.0, -0.5, 0.49}) {
        Elastic<ChMaterial3DStressStVenant>(1, 2.0e5, nu, 7800);
        Elastic<ChMaterial3DStressNeoHookean>(2, 1.0e6, nu, 1200);
    }
    for (auto [E, nu] : std::vector<std::pair<double, double>>{{1e6, 0.3}, {3e5, 0.0}, {2e7, 0.45}}) {
        ChMaterial3DStressOgden m;
        m.SetAsEquivalentNeoHookean(E, nu);
        std::cout << 1 << ',' << E << ',' << nu << ',' << m.CoefficientsMu()[0] << ',' << m.CoefficientsMu()[1] << ','
                  << m.CoefficientsAlpha()[0] << ',' << m.CoefficientsAlpha()[1] << ',' << m.GetKappa() << '\n';
    }
    const ChMatrix33d rot(QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()));
    const ChMatrix33d general = Rows({1.1, 0.2, -0.05, -0.1, 0.95, 0.15, 0.03, -0.12, 1.05});
    std::vector<ChMatrix33d> deformations{
        ChMatrix33d::Identity(),
        rot,
        Rows({1.2, 0, 0, 0, 1, 0, 0, 0, 1}),
        Rows({0.9, 0, 0, 0, 0.9, 0, 0, 0, 0.9}),
        general,
        rot * general,
        Rows({0.8, -0.3, 0.1, 0.25, 1.1, -0.2, -0.15, 0.05, 0.7}),
    };
    std::vector<ChMatrix33d> gradients{ChMatrix33d::Zero(), Rows({0.3, -1.2, 0.5, 0.7, -0.4, 0.9, -0.6, 0.2, 0.1})};
    std::vector<Case> cases{
        {1, {2.0e5, 0.3}},
        {1, {7.0e4, -0.2}},
        {2, {1.0e6, 0.45}},
        {2, {5.0e5, 0.0}},
        {3, {1.0e6 / (3 * (1 - 0.6)), 2, 1.0e6 / (2 * 1.3) / 2, 2, -1.0e6 / (2 * 1.3) / 2, -2}},
        {3, {2.0e7, 3, 6.3e5, 1.3, 1.2e3, 5.0, -1.0e4, -2.0}},
        {4, {150, 40}},
        {5, {150, 40}},
        {5, {-20, 65}},
        {6, {2.0e5, 0.3, 150, 40}},
        {7, {1.0e6, 0.45, 150, 40}},
        {8, {2.0e5, 0.3, 1.0e6, 0.3}},
    };
    for (size_t c = 0; c < cases.size(); ++c) {
        auto m = Make(cases[c]);
        auto data = m->CreateMaterialPointData();
        for (const auto& F : deformations) {
            for (const auto& l : gradients) {
                ChStressTensor<> S;
                ChMatrixNM<double, 6, 6> C, D, N;
                C.setZero();
                D.setConstant(7);
                N.setZero();
                m->ComputeStress(S, F, &l, data.get(), nullptr);
                m->ComputeTangentModulus(C, &D, F, &l, data.get(), nullptr);
                if (auto h = std::dynamic_pointer_cast<ChMaterial3DHyperelastic>(m))
                    h->ChMaterial3DHyperelastic::ComputeElasticTangentModulus(N, F.transpose() * F);
                std::cout << 2 << ',' << cases[c].kind;
                for (double v : cases[c].p)
                    std::cout << ',' << v;
                Put(F);
                Put(l);
                std::cout << ',' << m->IsSpatialVelocityGradientNeeded();
                for (int i = 0; i < 6; ++i)
                    std::cout << ',' << S(i);
                for (const auto* M : {&C, &D, &N})
                    for (int i = 0; i < 6; ++i)
                        for (int j = 0; j < 6; ++j)
                            std::cout << ',' << (*M)(i, j);
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/materials.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/materials"
"$out/materials" > "$out/cpp.csv"
