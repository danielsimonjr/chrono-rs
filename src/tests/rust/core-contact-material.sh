#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-contact-material.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/cpp.csv; every row starts with a tag, a strategy and two
# material indices.
#   tag 0: ChContactMaterialCompositeNSC; both NSC materials (static, sliding,
#          rolling and spinning friction, restitution, cohesion, dampingf,
#          compliance, complianceT, complianceRoll, complianceSpin), then the
#          eleven composite members in the same order.
#   tag 1: ChContactMaterialCompositeSMC; both SMC materials (static,
#          sliding, rolling and spinning friction, restitution, Young's
#          modulus, Poisson ratio, constant adhesion, DMT and Perko adhesion,
#          kn, kt, gn, gt), then E_eff, G_eff, mu_eff, muRoll_eff,
#          muSpin_eff, cr_eff, adhesion_eff, adhesionMultDMT_eff,
#          adhesionSPerko_eff, kn, kt, gn, gt.
#   tag 2: defaults. NSC and SMC materials, ChContactMaterialData default
#          and explicit (mu cr Y nu kn gn kt gt), the NSC and SMC materials
#          CreateMaterial makes from each, and the ChContactMethod codes of
#          DefaultMaterial(NSC), DefaultMaterial(SMC) and both creations.
#   tag 3: the default-constructed NSC and SMC composites.
# Strategy 0 is ChContactMaterialCompositionStrategy. Strategy 1 overrides
# every law: friction max, cohesion sum, restitution mean, damping max,
# compliance min, adhesion multiplier sum, stiffness min, damping
# coefficient max.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-contact-material.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChContactMaterialSMC.h"

using namespace chrono;

class Overrides : public ChContactMaterialCompositionStrategy {
  public:
    float CombineFriction(float a1, float a2) const override { return std::max<float>(a1, a2); }
    float CombineCohesion(float a1, float a2) const override { return a1 + a2; }
    float CombineRestitution(float a1, float a2) const override { return (a1 + a2) / 2; }
    float CombineDamping(float a1, float a2) const override { return std::max<float>(a1, a2); }
    float CombineCompliance(float a1, float a2) const override { return std::min<float>(a1, a2); }
    float CombineAdhesionMultiplier(float a1, float a2) const override { return a1 + a2; }
    float CombineStiffnessCoefficient(float a1, float a2) const override { return std::min<float>(a1, a2); }
    float CombineDampingCoefficient(float a1, float a2) const override { return std::max<float>(a1, a2); }
};

std::vector<double> row;
void put(double x) { row.push_back(x); }
void flush() {
    for (size_t i = 0; i < row.size(); ++i)
        std::cout << (i ? "," : "") << row[i];
    std::cout << '\n';
    row.clear();
}

void put(const ChContactMaterial& m) {
    for (float v : {m.static_friction, m.sliding_friction, m.rolling_friction, m.spinning_friction, m.restitution})
        put(v);
}
void put(const ChContactMaterialNSC& m) {
    put(static_cast<const ChContactMaterial&>(m));
    for (float v : {m.cohesion, m.dampingf, m.compliance, m.complianceT, m.complianceRoll, m.complianceSpin})
        put(v);
}
void put(const ChContactMaterialSMC& m) {
    put(static_cast<const ChContactMaterial&>(m));
    for (float v : {m.young_modulus, m.poisson_ratio, m.constant_adhesion, m.adhesionMultDMT, m.adhesionSPerko,
                    m.kn, m.kt, m.gn, m.gt})
        put(v);
}
void put(const ChContactMaterialCompositeNSC& c) {
    for (float v : {c.static_friction, c.sliding_friction, c.rolling_friction, c.spinning_friction, c.restitution,
                    c.cohesion, c.dampingf, c.compliance, c.complianceT, c.complianceRoll, c.complianceSpin})
        put(v);
}
void put(const ChContactMaterialCompositeSMC& c) {
    for (float v : {c.E_eff, c.G_eff, c.mu_eff, c.muRoll_eff, c.muSpin_eff, c.cr_eff, c.adhesion_eff,
                    c.adhesionMultDMT_eff, c.adhesionSPerko_eff, c.kn, c.kt, c.gn, c.gt})
        put(v);
}
void put(const ChContactMaterialData& d) {
    for (float v : {d.mu, d.cr, d.Y, d.nu, d.kn, d.gn, d.kt, d.gt})
        put(v);
}

std::shared_ptr<ChContactMaterialNSC> nsc(std::vector<float> v) {
    auto m = std::make_shared<ChContactMaterialNSC>();
    if (v.empty())
        return m;
    m->SetStaticFriction(v[0]);
    m->SetSlidingFriction(v[1]);
    m->SetRollingFriction(v[2]);
    m->SetSpinningFriction(v[3]);
    m->SetRestitution(v[4]);
    m->SetCohesion(v[5]);
    m->SetDampingF(v[6]);
    m->SetCompliance(v[7]);
    m->SetComplianceT(v[8]);
    m->SetComplianceRolling(v[9]);
    m->SetComplianceSpinning(v[10]);
    return m;
}

std::shared_ptr<ChContactMaterialSMC> smc(std::vector<float> v) {
    auto m = std::make_shared<ChContactMaterialSMC>();
    if (v.empty())
        return m;
    m->SetStaticFriction(v[0]);
    m->SetSlidingFriction(v[1]);
    m->SetRollingFriction(v[2]);
    m->SetSpinningFriction(v[3]);
    m->SetRestitution(v[4]);
    m->SetYoungModulus(v[5]);
    m->SetPoissonRatio(v[6]);
    m->SetAdhesion(v[7]);
    m->SetAdhesionMultDMT(v[8]);
    m->SetAdhesionSPerko(v[9]);
    m->SetKn(v[10]);
    m->SetKt(v[11]);
    m->SetGn(v[12]);
    m->SetGt(v[13]);
    return m;
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<std::shared_ptr<ChContactMaterialNSC>> nscs = {
        nsc({}),
        nsc({0.3f, 0.25f, 0.001f, 0.002f, 0.7f, 5, 0.01f, 1e-5f, 2e-5f, 3e-4f, 4e-4f}),
        nsc({0.9f, 0.8f, 0.004f, 0.0005f, 0.1f, 0.5f, 0.03f, 2e-7f, 0, 1e-3f, 0}),
        nsc({0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}),
        nsc({1.5f, 1.2f, 0.02f, 0.03f, 1, 100, 1e-3f, 1e-9f, 3e-9f, 1e-2f, 2e-2f}),
    };
    std::vector<std::shared_ptr<ChContactMaterialSMC>> smcs = {
        smc({}),
        smc({0.3f, 0.25f, 0.001f, 0.002f, 0.7f, 2e7f, 0.3f, 5, 0.1f, 0.01f, 1e5f, 3e4f, 50, 10}),
        smc({0.9f, 0.8f, 0.004f, 0.0005f, 0.1f, 7e10f, 0.25f, 0, 2, 0.3f, 3e6f, 1e6f, 1, 0.5f}),
        smc({0, 0, 0, 0, 0, 1e3f, -0.5f, 0, 0, 0, 0, 0, 0, 0}),
        smc({1.5f, 1.2f, 0.02f, 0.03f, 1, 1e9f, 0.49f, 100, 1e-3f, 1e-9f, 1e8f, 2e8f, 1e3f, 2e3f}),
    };
    ChContactMaterialCompositionStrategy plain;
    Overrides custom;
    const ChContactMaterialCompositionStrategy* strategies[] = {&plain, &custom};
    for (int s = 0; s < 2; ++s) {
        auto* strategy = const_cast<ChContactMaterialCompositionStrategy*>(strategies[s]);
        for (size_t i = 0; i < nscs.size(); ++i)
            for (size_t j = 0; j < nscs.size(); ++j) {
                put(0), put(s), put(i), put(j);
                put(*nscs[i]), put(*nscs[j]);
                put(ChContactMaterialCompositeNSC(strategy, nscs[i], nscs[j]));
                flush();
            }
        for (size_t i = 0; i < smcs.size(); ++i)
            for (size_t j = 0; j < smcs.size(); ++j) {
                put(1), put(s), put(i), put(j);
                put(*smcs[i]), put(*smcs[j]);
                put(ChContactMaterialCompositeSMC(strategy, smcs[i], smcs[j]));
                flush();
            }
    }

    ChContactMaterialData plain_data;
    ChContactMaterialData data(0.35f, 0.15f, 3.5e8f, 0.27f, 7e4f, 12.5f, 6e4f, 7.25f);
    auto method = [](const std::shared_ptr<ChContactMaterial>& m) { return static_cast<int>(m->GetContactMethod()); };
    put(2), put(0), put(0), put(0);
    put(ChContactMaterialNSC()), put(ChContactMaterialSMC());
    put(plain_data), put(data);
    for (const ChContactMaterialData* d : {&plain_data, &data}) {
        put(*std::static_pointer_cast<ChContactMaterialNSC>(d->CreateMaterial(ChContactMethod::NSC)));
        put(*std::static_pointer_cast<ChContactMaterialSMC>(d->CreateMaterial(ChContactMethod::SMC)));
    }
    put(method(ChContactMaterial::DefaultMaterial(ChContactMethod::NSC)));
    put(method(ChContactMaterial::DefaultMaterial(ChContactMethod::SMC)));
    put(method(data.CreateMaterial(ChContactMethod::NSC)));
    put(method(data.CreateMaterial(ChContactMethod::SMC)));
    flush();

    put(3), put(0), put(0), put(0);
    put(ChContactMaterialCompositeNSC()), put(ChContactMaterialCompositeSMC());
    flush();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/cpp.csv"
mv "$tmp/cpp.csv" "$out/cpp.csv"
