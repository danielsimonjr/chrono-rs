#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-continuum.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv: operation code, argument count, arguments, outputs; and OUT/fea-continuum-K.json, the
# ArchiveOutJSON of material K under the name "material". Materials: 0 ChContinuumElastic(200, 0.3, 7800) with
# Rayleigh alpha 0.1 and beta 0.02, 1 ChContinuumPlasticVonMises(150, 0.25, 2000, 0.01, 0.02), 2
# ChContinuumDruckerPrager(100, 0.2, 1800, 0.05, 0.3, 0.1). Tensors in the ChTensors order XX, YY, ZZ, YZ, XZ, XY.
#  0 k: density, E, nu, G, Lamé, bulk, P-wave, alpha, beta and the 36 stress-strain entries
#  1: a fresh ChContinuumElastic(200, 0.3, 7800) after SetYoungModulus(250), SetPoissonRatio(0.35),
#     SetShearModulus(100), SetDensity(900): E, nu, G, Lamé and the matrix after each setter, then the density
#  2 k strain: ComputeElasticStress, then ComputeElasticStrain of that stress
#  3 k strain inc lastel lastpl: ComputeYieldFunction of the elastic stress of strain, ComputePlasticStrainFlow
#    of strain, ComputeReturnMapping (materials 1 and 2). After the four mixed cases of each material: a shear
#    scaled to 1 - 1e-9 and 1 + 1e-9 of the yield (inside and outside, for the yield function and for the trial
#    elastic strain of the return), a uniaxial trial strain exactly on the Von Mises strain yield, a small
#    trial strain well inside, and a hydrostatic strain (the zero-deviator branch of the Drucker-Prager flow)
#  4 k: the plastic getters (Von Mises: elastic yield, plastic yield, flow rate; Drucker-Prager: elastic yield,
#    internal friction, dilatancy, hardening limit, hardening speed, flow rate) before and after the setters
#    (Von Mises SetElasticYield(0.015), SetPlasticYield(0.03), SetPlasticFlowRate(2.5); Drucker-Prager
#    SetElasticYield(0.06), SetInternalFriction(0.25), SetDilatancy(0.05), SetHardeningLimit(0.08),
#    SetHardeningSpeed(0.3), SetPlasticFlowRate(1.5)), then for Drucker-Prager SetFromMohrCoulomb(0.5, 0.02,
#    true) and (0.5, 0.02, false), each friction and yield
#  5 k: the density, E, nu and the plastic getters of 4 of a default ChContinuumPlasticVonMises or DruckerPrager
#  6: ChContinuumElastic(200, 0.3, 7800) after an entry (0, 1) of GetStressStrainMatrix() is set to 12.5: the matrix, the
#     matrix after SetDensity(900), the matrix after SetPoissonRatio(0.3), and the stress of the strain
#     (0.001, 0, 0, 0, 0, 0) with the changed matrix
#  7: the density of a default ChContinuumMaterial and after SetDensity(1234.5); fea-continuum-3.json is its archive
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/continuum.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/fea/ChContinuumMaterial.h"
#include "chrono/serialization/ChArchiveJSON.h"

using namespace chrono;
using namespace chrono::fea;

static std::vector<double> row;
static void put(double x) { row.push_back(x); }
template <class T>
static void put6(const T& t) {
    for (int i = 0; i < 6; i++) put(t(i));
}
static void emit(int op, const std::vector<double>& args) {
    std::cout << op << "," << args.size();
    for (double a : args) std::cout << "," << a;
    for (double a : row) std::cout << "," << a;
    std::cout << "\n";
    row.clear();
}
static void elastic(ChContinuumElastic& e) {
    put(e.GetYoungModulus()), put(e.GetPoissonRatio()), put(e.GetShearModulus()), put(e.GetLameFirstParam());
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) put(e.GetStressStrainMatrix()(i, j));
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    std::string dir = argv[1];
    ChContinuumElastic el(200, 0.3, 7800);
    el.SetRayleighDampingAlpha(0.1);
    el.SetRayleighDampingBeta(0.02);
    ChContinuumPlasticVonMises vm(150, 0.25, 2000, 0.01, 0.02);
    ChContinuumDruckerPrager dp(100, 0.2, 1800, 0.05, 0.3, 0.1);
    ChContinuumElastic* mats[3] = {&el, &vm, &dp};
    for (int k = 0; k < 3; k++) {
        auto& m = *mats[k];
        put(m.GetDensity()), put(m.GetYoungModulus()), put(m.GetPoissonRatio()), put(m.GetShearModulus()),
            put(m.GetLameFirstParam()), put(m.GetBulkModulus()), put(m.GetPWaveModulus()), put(m.GetRayleighDampingAlpha()),
            put(m.GetRayleighDampingBeta());
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 6; j++) put(m.GetStressStrainMatrix()(i, j));
        emit(0, {double(k)});
    }
    {
        ChContinuumElastic e(200, 0.3, 7800);
        e.SetYoungModulus(250);
        elastic(e);
        e.SetPoissonRatio(0.35);
        elastic(e);
        e.SetShearModulus(100);
        elastic(e);
        e.SetDensity(900);
        put(e.GetDensity());
        emit(1, {});
    }
    const double strains[][6] = {{0.001, -0.0004, 0.0002, 0.0003, -0.0001, 0.0005},
                                 {0.02, 0.018, 0.019, 0.0005, 0.0002, -0.0003},
                                 {0.004, -0.006, 0.001, 0.003, 0.002, -0.004},
                                 {0.0001, 0.00005, -0.00002, 0.00001, 0.0, 0.00002}};
    for (int k = 0; k < 3; k++)
        for (auto& s : strains) {
            ChStrainTensor<> strain;
            for (int i = 0; i < 6; i++) strain(i) = s[i];
            ChStressTensor<> stress;
            mats[k]->ComputeElasticStress(stress, strain);
            put6(stress);
            ChStrainTensor<> back;
            mats[k]->ComputeElasticStrain(back, stress);
            put6(back);
            emit(2, {double(k), s[0], s[1], s[2], s[3], s[4], s[5]});
        }
    auto plastic_row = [&](int k, const ChStrainTensor<>& strain, const ChStrainTensor<>& inc,
                           const ChStrainTensor<>& lastel, const ChStrainTensor<>& lastpl) {
        auto* p = static_cast<ChContinuumElastoplastic*>(mats[k]);
        ChStrainTensor<> flow;
        ChStressTensor<> stress;
        mats[k]->ComputeElasticStress(stress, strain);
        put(p->ComputeYieldFunction(stress));
        p->ComputePlasticStrainFlow(flow, strain);
        put6(flow);
        p->ComputeReturnMapping(flow, inc, lastel, lastpl);
        put6(flow);
        std::vector<double> args = {double(k)};
        for (auto* t : {&strain, &inc, &lastel, &lastpl})
            for (int i = 0; i < 6; i++) args.push_back((*t)(i));
        emit(3, args);
    };
    for (int k = 1; k < 3; k++) {
        for (int a = 0; a < 4; a++) {
            ChStrainTensor<> strain, inc, lastel, lastpl;
            for (int i = 0; i < 6; i++) {
                strain(i) = strains[a][i];
                inc(i) = 0.5 * strains[(a + 1) % 4][i];
                lastel(i) = strains[(a + 2) % 4][i];
                lastpl(i) = 0.1 * strains[(a + 3) % 4][i];
            }
            plastic_row(k, strain, inc, lastel, lastpl);
        }
        auto* p = static_cast<ChContinuumElastoplastic*>(mats[k]);
        double yield = k == 1 ? vm.GetElasticYield() : dp.GetElasticYield();
        ChStrainTensor<> zero, shear;
        zero.setZero();
        shear.setZero();
        shear.SetXY(0.001);
        ChStressTensor<> unit;
        mats[k]->ComputeElasticStress(unit, shear);
        // The yield measure of the unit shear: the stress yield function plus the yield, and for the Von Mises
        // return the equivalent strain (the Drucker-Prager return works on the stress).
        double on_stress = p->ComputeYieldFunction(unit) + yield;
        double on_return = k == 1 ? shear.GetEquivalentVonMises() : on_stress;
        for (double side : {1 - 1e-9, 1 + 1e-9}) {
            ChStrainTensor<> strain = shear * (side * yield / on_stress);
            ChStrainTensor<> trial = shear * (side * yield / on_return);
            plastic_row(k, strain, zero, trial, zero);
        }
        ChStrainTensor<> uniaxial;
        uniaxial.setZero();
        uniaxial.XX() = yield;
        plastic_row(k, uniaxial, zero, uniaxial, zero);
        ChStrainTensor<> small;
        for (int i = 0; i < 6; i++) small(i) = 0.01 * strains[3][i];
        plastic_row(k, small, small, small, zero);
        ChStrainTensor<> hydro;
        hydro.setZero();
        hydro.XX() = hydro.YY() = hydro.ZZ() = 0.001;
        plastic_row(k, hydro, zero, hydro, zero);
    }
    {
        ChContinuumPlasticVonMises v(150, 0.25, 2000, 0.01, 0.02);
        put(v.GetElasticYield()), put(v.GetPlasticYield()), put(v.GetPlasticFlowRate());
        v.SetElasticYield(0.015), v.SetPlasticYield(0.03), v.SetPlasticFlowRate(2.5);
        put(v.GetElasticYield()), put(v.GetPlasticYield()), put(v.GetPlasticFlowRate());
        emit(4, {1});
        ChContinuumDruckerPrager d(100, 0.2, 1800, 0.05, 0.3, 0.1);
        auto dump = [&]() {
            put(d.GetElasticYield()), put(d.GetInternalFriction()), put(d.GetDilatancy()), put(d.GetHardeningLimit()),
                put(d.GetHardeningSpeed()), put(d.GetPlasticFlowRate());
        };
        dump();
        d.SetElasticYield(0.06), d.SetInternalFriction(0.25), d.SetDilatancy(0.05), d.SetHardeningLimit(0.08),
            d.SetHardeningSpeed(0.3), d.SetPlasticFlowRate(1.5);
        dump();
        d.SetFromMohrCoulomb(0.5, 0.02, true);
        put(d.GetInternalFriction()), put(d.GetElasticYield());
        d.SetFromMohrCoulomb(0.5, 0.02, false);
        put(d.GetInternalFriction()), put(d.GetElasticYield());
        emit(4, {2});
    }
    {
        ChContinuumPlasticVonMises v;
        put(v.GetDensity()), put(v.GetYoungModulus()), put(v.GetPoissonRatio());
        put(v.GetElasticYield()), put(v.GetPlasticYield()), put(v.GetPlasticFlowRate()), emit(5, {1});
        ChContinuumDruckerPrager d;
        put(d.GetDensity()), put(d.GetYoungModulus()), put(d.GetPoissonRatio());
        put(d.GetElasticYield()), put(d.GetInternalFriction()), put(d.GetDilatancy()), put(d.GetHardeningLimit()),
            put(d.GetHardeningSpeed()), put(d.GetPlasticFlowRate()), emit(5, {2});
    }
    {
        ChContinuumElastic e(200, 0.3, 7800);
        auto dump = [&]() {
            for (int i = 0; i < 6; i++)
                for (int j = 0; j < 6; j++) put(e.GetStressStrainMatrix()(i, j));
        };
        ChStrainTensor<> strain;
        strain.setZero();
        strain.XX() = 0.001;
        ChStressTensor<> stress;
        e.GetStressStrainMatrix()(0, 1) = 12.5, dump();
        e.ComputeElasticStress(stress, strain);
        e.SetDensity(900), dump();
        e.SetPoissonRatio(0.3), dump();
        put6(stress), emit(6, {});
    }
    ChContinuumMaterial base;
    put(base.GetDensity());
    base.SetDensity(1234.5);
    put(base.GetDensity()), emit(7, {});
    for (int k = 0; k < 4; k++) {
        std::ofstream file(dir + "/fea-continuum-" + std::to_string(k) + ".json");
        ChArchiveOutJSON archive(file);
        if (k == 0) archive << CHNVP(el, "material");
        if (k == 1) archive << CHNVP(vm, "material");
        if (k == 2) archive << CHNVP(dp, "material");
        if (k == 3) archive << CHNVP(base, "material");
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/continuum.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/continuum"
"$out/continuum" "$out" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//' "$out"/fea-continuum-?.json
