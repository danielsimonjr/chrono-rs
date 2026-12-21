#!/usr/bin/env bash
# Usage: bash field-plasticity.sh BUILD OUT [chrono_rs.wasm]
# Exercise the actual ChContinuumPlasticVonMises return map and elastic stress.
# field-plasticity.csv columns are path, step, increment[6], total[6], elastic[6],
# plastic[6], stress[6], equivalent stress, recoverable energy, dissipated work.
# Use engineering shear for strains, in xx yy zz xy yz xz order throughout.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/field-plasticity.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/fea/ChContinuumMaterial.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>

using namespace chrono;
using namespace chrono::fea;
using Strain = ChStrainTensor<>;
using Stress = ChStressTensor<>;

Strain strain(double x, double y, double z, double xy, double yz, double xz) {
    Strain e;
    e.XX() = x;
    e.YY() = y;
    e.ZZ() = z;
    e.SetXY(xy / 2);
    e.SetYZ(yz / 2);
    e.SetXZ(xz / 2);
    return e;
}

// ChStrainTensor stores tensorial shear, so a work contraction counts it twice.
double work(const Stress& s, const Strain& e) {
    return s.XX() * e.XX() + s.YY() * e.YY() + s.ZZ() * e.ZZ() +
           2 * (s.GetXY() * e.GetXY() + s.GetYZ() * e.GetYZ() + s.GetXZ() * e.GetXZ());
}

void tensor(std::ostream& out, const ChVoigtTensor<>& t, double shear = 2) {
    out << ',' << t.XX() << ',' << t.YY() << ',' << t.ZZ()
        << ',' << shear * t.GetXY() << ',' << shear * t.GetYZ() << ',' << shear * t.GetXZ();
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    ChContinuumPlasticVonMises material(2.5e8, 0.25, 1000, 0.015);
    for (int path = 0; path < 3; ++path) {
        Strain total, elastic, plastic;
        Stress stress;
        total.setZero();
        elastic.setZero();
        plastic.setZero();
        stress.setZero();
        double dissipated = 0;
        double external = 0;
        int step = 0;
        auto advance = [&](const Strain& delta, int count) {
            for (int i = 0; i < count; ++i) {
                Strain flow;
                material.ComputeReturnMapping(flow, delta, elastic, plastic);
                total += delta;
                elastic += delta;
                elastic -= flow;
                plastic += flow;
                external += 0.5 * work(stress, delta);
                material.ComputeElasticStress(stress, elastic);
                external += 0.5 * work(stress, delta);
                // These energies are computed from the returned tensors.
                const double energy = 0.5 * work(stress, elastic);
                dissipated += work(stress, flow);
                // The two proportional paths hit the yield points exactly.
                // Trapezoidal stress integration is exact on each linear leg.
                if (path < 2 && std::abs(energy + dissipated - external) > 1e-8)
                    throw std::runtime_error("cycle work balance");
                csv << path << ',' << ++step;
                tensor(csv, delta);
                tensor(csv, total);
                tensor(csv, elastic);
                tensor(csv, plastic);
                tensor(csv, stress, 1);
                csv << ',' << stress.GetEquivalentVonMises() << ',' << energy << ',' << dissipated << '\n';
            }
        };

        if (path < 2) {
            // 8 increments to yield, 8 more into plastic flow. Reverse through
            // zero stress (step 24), then yield in compression and unload.
            const Strain direction = path == 0 ? strain(0.01, -0.005, -0.005, 0, 0, 0)
                                               : strain(0, 0, 0, 0.01, -0.01, 0.01);
            advance(direction / 8, 16);
            advance(-direction / 8, 32);
            advance(direction / 8, 8);
        } else {
            // Changing confinement and shear plane, then unload elastically.
            advance(strain(0.002, 0.002, 0.002, 0, 0, 0), 8);
            advance(strain(0.002, -0.001, -0.001, 0.003, -0.001, 0.002), 8);
            advance(strain(-0.003, 0.001, -0.002, -0.002, 0.004, -0.003), 8);
            advance(-elastic / 8, 8);
        }
        if (stress.norm() > 1e-7 || !(plastic.norm() > 0 && dissipated > 0))
            throw std::runtime_error("missing residual strain or incomplete unloading");
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/field-plasticity.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/field_plasticity.mjs" "$3" "$out/field-plasticity.csv"
fi
