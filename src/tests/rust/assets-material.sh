#!/usr/bin/env bash
# Usage: bash assets-material.sh BUILD OUT (shared Chrono_core)
# Defaults, setters and getters of ChVisualMaterial. Each row is one step:
#   step, ambient rgb, diffuse rgb, specular rgb, emissive rgb, emissive power,
#   specular exponent, opacity, illumination, fresnel exp, max, min,
#   roughness, metallic, anisotropy, specular workflow, texture scale xy,
#   class id, instance id, BSDF type, use Hapke, Hapke w, b, c, B_s0, h_s, phi, theta_p
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-material.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/assets/ChVisualMaterial.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void row(int step, const ChVisualMaterial& m) {
    std::cout << step;
    for (auto c : {m.GetAmbientColor(), m.GetDiffuseColor(), m.GetSpecularColor(), m.GetEmissiveColor()})
        std::cout << ',' << (double)c.R << ',' << (double)c.G << ',' << (double)c.B;
    auto s = m.GetTextureScale();
    for (double v : {(double)m.GetEmissivePower(), (double)m.GetSpecularExponent(), (double)m.GetOpacity(),
                     (double)m.GetIllumination(), (double)m.GetFresnelExp(), (double)m.GetFresnelMax(),
                     (double)m.GetFresnelMin(), (double)m.GetRoughness(), (double)m.GetMetallic(),
                     (double)m.GetAnisotropy(), (double)m.GetUseSpecularWorkflow(), (double)s.x(), (double)s.y(),
                     (double)m.GetClassID(), (double)m.GetInstanceID(), (double)(int)m.GetBSDF(),
                     (double)m.GetUseHapke(), (double)m.GetHapkeW(), (double)m.GetHapkeB(), (double)m.GetHapkeC(),
                     (double)m.GetHapkeBs0(), (double)m.GetHapkeHs(), (double)m.GetHapkePhi(),
                     (double)m.GetHapkeRoughness()})
        std::cout << ',' << v;
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    ChVisualMaterial m;
    row(0, m);
    m.SetAmbientColor({0.1f, 0.3f, 0.7f});
    m.SetDiffuseColor({0.9f, 0.5f, 0.25f});
    m.SetSpecularColor({0.6f, 0.6f, 0.4f});
    m.SetEmissiveColor({0.05f, 0.2f, 0.8f});
    m.SetEmissivePower(3.5f);
    m.SetSpecularExponent(250.f);
    m.SetOpacity(0.35f);
    m.SetIllumination(7);
    m.SetFresnelExp(12.5f);
    m.SetFresnelMax(0.8f);
    m.SetFresnelMin(0.1f);
    m.SetRoughness(0.45f);
    m.SetMetallic(0.3f);
    m.SetAnisotropy(0.6f);
    m.SetUseSpecularWorkflow(false);
    m.SetTextureScale(2.5f, 0.75f);
    m.SetClassID(12);
    m.SetInstanceID(345);
    row(1, m);
    // Ignored values: each setter leaves the material unchanged.
    m.SetAmbientColor({1.5f, 0.f, 0.f});
    m.SetDiffuseColor({-0.1f, 0.f, 0.f});
    m.SetSpecularColor({0.f, 2.f, 0.f});
    m.SetEmissiveColor({0.f, 0.f, -1.f});
    m.SetSpecularExponent(1001.f);
    m.SetOpacity(1.2f);
    m.SetIllumination(11);
    m.SetIllumination(-1);
    row(2, m);
    // Clamped values.
    m.SetFresnelExp(0.2f);
    m.SetFresnelMax(1.7f);
    m.SetFresnelMin(-0.4f);
    m.SetRoughness(0.f);
    m.SetMetallic(3.f);
    m.SetAnisotropy(-2.f);
    row(3, m);
    m.SetFresnelExp(5000.f);
    m.SetRoughness(2.f);
    m.SetMetallic(-1.f);
    m.SetAnisotropy(1.5f);
    m.SetSpecularExponent(0.f);
    m.SetOpacity(0.f);
    m.SetIllumination(0);
    m.SetIllumination(10);
    row(4, m);
    m.SetBSDF(BSDFType::HAPKE);
    m.SetHapkeParameters(0.3f, 0.25f, 0.6f, 1.1f, 0.06f, 0.4f, 0.35f);
    row(5, m);
    m.SetBSDF(BSDFType::VDBVOL);
    row(6, m);
    // SetEmissivePower checks nothing; the other setters check the single
    // precision value, so a double just outside a limit can round onto it.
    m.SetEmissivePower(-1.5f);
    m.SetSpecularExponent(1000.00001);
    m.SetOpacity(1.00000001);
    m.SetAmbientColor(ChColor((float)1.00000001, 0.5f, (float)-1e-50));
    row(7, m);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
