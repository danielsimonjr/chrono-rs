#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-kirchhoff.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv: operation code, argument count, arguments, then the
# outputs of ChMaterialShellKirchhoff and its elasticity, damping and
# plasticity classes. Elasticity e is 0 ChElasticityKirchhoffIsothropic(70,
# 0.3), 1 ChElasticityKirchhoffOrthotropic(50, 20, 0.25, 8), 2
# ChElasticityKirchhoffOrthotropic(40, 0.2) and 3 ChElasticityKirchhoffGeneric
# with Ematrix (i, j) = 10 [i == j] + 0.5 (i + 1) - 0.25 j. Operations:
#  0 e zi zs angle eps kur: ComputeStress (n, m)
#  1 e zi zs angle eps kur: ComputeStiffnessMatrix (36, row major)
#  2 e zi zs angle eps kur: the base ChElasticityKirchhoff::ComputeStiffnessMatrix (forward difference)
#  3 e: the getters (isotropic E, nu; orthotropic Ex, Ey, nu_xy, nu_yx, G_xy; generic Ematrix)
# 10 e beta zi zs angle zi' zs' angle' deps dkur: a material with ChDampingKirchhoffRayleigh(e, beta): GetBeta,
#    the damping stress of the first and second layer, ComputeDampingMatrix and the base forward difference
#    ChDampingKirchhoff::ComputeDampingMatrix of the second, then SetBeta(2 beta), GetBeta and its stress again
# 20 e zi zs angle eps kur acc: a material with the plasticity of this file: ComputeStress with data (n, m,
#    new accumulated flow), the return mapping flag, ComputeStress without data, ComputeStiffnessMatrix with
#    and without data, nr_yeld_tolerance, nr_yeld_maxiters and the count of CreatePlasticityData(3)
# The plasticity: the elastic trial; above n_11 = 1 + 2 acc the excess e goes to n_11 = yield + 0.25 e,
# m_22 halves and the flow grows by 0.5 e.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/kirchhoff.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChMaterialShellKirchhoff.h"

using namespace chrono;
using namespace chrono::fea;

class TestPlasticity : public ChPlasticityKirchhoff {
  public:
    bool ComputeStressWithReturnMapping(ChVector3d& n, ChVector3d& m, ChShellKirchhoffInternalData& data_new, const ChVector3d& eps,
                                        const ChVector3d& kur, const ChShellKirchhoffInternalData& data, const double z_inf,
                                        const double z_sup, const double angle) override {
        section->GetElasticity()->ComputeStress(n, m, eps, kur, z_inf, z_sup, angle);
        double yield = 1 + 2 * data.p_strain_acc;
        if (n.x() > yield) {
            double excess = n.x() - yield;
            n.x() = yield + 0.25 * excess;
            m.y() = m.y() * 0.5;
            data_new.p_strain_acc = data.p_strain_acc + 0.5 * excess;
            return true;
        }
        data_new.Copy(data);
        return false;
    }
};

static std::vector<double> row;
static void put(double x) { row.push_back(x); }
static void put(const ChVector3d& v) { put(v.x()); put(v.y()); put(v.z()); }
static void put(const ChMatrix66d& m) {
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) put(m(i, j));
}
static void emit(int op, const std::vector<double>& args) {
    std::cout << op << "," << args.size();
    for (double a : args) std::cout << "," << a;
    for (double a : row) std::cout << "," << a;
    std::cout << "\n";
    row.clear();
}

static std::shared_ptr<ChElasticityKirchhoff> Elasticity(int e) {
    if (e == 0) return std::make_shared<ChElasticityKirchhoffIsothropic>(70, 0.3);
    if (e == 1) return std::make_shared<ChElasticityKirchhoffOrthotropic>(50, 20, 0.25, 8);
    if (e == 2) return std::make_shared<ChElasticityKirchhoffOrthotropic>(40, 0.2);
    auto g = std::make_shared<ChElasticityKirchhoffGeneric>();
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) g->Ematrix()(i, j) = 10 * (i == j) + 0.5 * (i + 1) - 0.25 * j;
    return g;
}

int main() {
    std::cout << std::setprecision(17);
    const double layers[][3] = {{-0.5, 0.5, 0}, {0.1, 0.4, 0.4}, {-0.6, -0.2, -1.1}, {-0.25, 0.25, 0.7}};
    const double strains[][6] = {{0.01, -0.02, 0.005, 0.3, -0.1, 0.2}, {-0.004, 0.003, -0.008, -0.05, 0.25, 0.1}};
    for (int e = 0; e < 4; e++) {
        auto el = Elasticity(e);
        for (auto& l : layers)
            for (auto& s : strains) {
                ChVector3d eps(s[0], s[1], s[2]), kur(s[3], s[4], s[5]), n, m;
                std::vector<double> args = {double(e), l[0], l[1], l[2], s[0], s[1], s[2], s[3], s[4], s[5]};
                el->ComputeStress(n, m, eps, kur, l[0], l[1], l[2]);
                put(n), put(m), emit(0, args);
                ChMatrix66d K;
                el->ComputeStiffnessMatrix(K, eps, kur, l[0], l[1], l[2]);
                put(K), emit(1, args);
                el->ChElasticityKirchhoff::ComputeStiffnessMatrix(K, eps, kur, l[0], l[1], l[2]);
                put(K), emit(2, args);
            }
        if (e == 0) {
            auto iso = std::static_pointer_cast<ChElasticityKirchhoffIsothropic>(el);
            put(iso->GetYoungModulus()), put(iso->GetPoissonRatio());
        } else if (e < 3) {
            auto o = std::static_pointer_cast<ChElasticityKirchhoffOrthotropic>(el);
            put(o->GetYoungModulusX()), put(o->GetYoungModulusY()), put(o->GetPoissonRatioXY()), put(o->GetPoissonRatioYX()),
                put(o->GetShearModulusXY());
        } else {
            put(std::static_pointer_cast<ChElasticityKirchhoffGeneric>(el)->Ematrix());
        }
        emit(3, {double(e)});
        // Rayleigh damping: two layers in a row on a fresh material.
        for (int k = 0; k < 2; k++) {
            auto el2 = Elasticity(e);
            double beta = 0.01 + 0.02 * k;
            auto damping = std::make_shared<ChDampingKirchhoffRayleigh>(el2, beta);
            ChMaterialShellKirchhoff material(el2, nullptr, damping);
            auto& a = layers[k];
            auto& b = layers[2 + k];
            auto& s = strains[k];
            ChVector3d de(s[0], s[1], s[2]), dk(s[3], s[4], s[5]), n, m;
            put(damping->GetBeta());
            damping->ComputeStress(n, m, de, dk, a[0], a[1], a[2]);
            put(n), put(m);
            damping->ComputeStress(n, m, de, dk, b[0], b[1], b[2]);
            put(n), put(m);
            ChMatrix66d R;
            damping->ComputeDampingMatrix(R, de, dk, b[0], b[1], b[2]);
            put(R);
            damping->ChDampingKirchhoff::ComputeDampingMatrix(R, de, dk, b[0], b[1], b[2]);
            put(R);
            damping->SetBeta(2 * beta);
            put(damping->GetBeta());
            damping->ComputeStress(n, m, de, dk, b[0], b[1], b[2]);
            put(n), put(m);
            emit(10, {double(e), beta, a[0], a[1], a[2], b[0], b[1], b[2], s[0], s[1], s[2], s[3], s[4], s[5]});
        }
        // Plasticity through the material: an elastic and a plastic strain at two flows.
        const double pstrains[][6] = {{0.001, 0.0005, -0.0002, 0.01, -0.02, 0.005}, {0.08, -0.01, 0.02, 0.4, 0.3, -0.2}};
        for (auto& s : pstrains)
            for (double acc : {0.0, 0.75}) {
                auto el3 = Elasticity(e);
                auto plasticity = std::make_shared<TestPlasticity>();
                ChMaterialShellKirchhoff material(el3, plasticity);
                auto& l = layers[1];
                ChVector3d eps(s[0], s[1], s[2]), kur(s[3], s[4], s[5]), n, m;
                ChShellKirchhoffInternalData data, data_new;
                data.p_strain_acc = acc;
                material.ComputeStress(n, m, eps, kur, l[0], l[1], l[2], &data_new, &data);
                put(n), put(m), put(data_new.p_strain_acc);
                ChShellKirchhoffInternalData scratch;
                put(plasticity->ComputeStressWithReturnMapping(n, m, scratch, eps, kur, data, l[0], l[1], l[2]) ? 1 : 0);
                material.ComputeStress(n, m, eps, kur, l[0], l[1], l[2]);
                put(n), put(m);
                ChMatrix66d K;
                material.ComputeStiffnessMatrix(K, eps, kur, l[0], l[1], l[2], &data);
                put(K);
                material.ComputeStiffnessMatrix(K, eps, kur, l[0], l[1], l[2]);
                put(K);
                put(plasticity->nr_yeld_tolerance), put(plasticity->nr_yeld_maxiters);
                std::vector<std::unique_ptr<ChShellKirchhoffInternalData>> list;
                plasticity->CreatePlasticityData(3, list);
                put(double(list.size()));
                emit(20, {double(e), l[0], l[1], l[2], s[0], s[1], s[2], s[3], s[4], s[5], acc});
            }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/kirchhoff.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/kirchhoff"
"$out/kirchhoff" > "$out/cpp.csv"
