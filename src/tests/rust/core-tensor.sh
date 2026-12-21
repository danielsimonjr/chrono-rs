#!/usr/bin/env bash
# Usage: bash core-tensor.sh BUILD OUT (configured Chrono build with Eigen)
# Headerless cpp.csv: physical Voigt[6], matrix[9], engineering strain[6],
# deviator[6], I1..I3, J1..J3, von Mises, hydrostatic mean, octahedral shear,
# principal values[3] ascending, rotated Voigt[6], rotated engineering strain[6],
# stress work against the prescribed engineering strain. Matrices are row-major.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/tensor.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChTensors.h"

using namespace chrono;
using Six = std::array<double, 6>;

int main() {
    ChMatrix33d rotation;
    rotation << .36, -.8, .48, .48, .6, .64, -.8, 0., .6;
    ChStrainEngTensor<> strain;
    strain << .125, -.25, .0625, .5, -.75, .25;
    std::cout << std::setprecision(17);
    for (Six data : {Six{}, Six{3., 3., 3., 0., 0., 0.}, Six{-4., 0., 0., 0., 0., 0.},
                     Six{0., 0., 0., 2., 0., 0.}, Six{0., 0., 0., 0., -3., 0.},
                     Six{0., 0., 0., 0., 0., 4.}, Six{7., -3., 5., .5, -.25, 1.5},
                     Six{-.25, .625, -.125, .375, .5, -1.}}) {
        ChStressTensor<> stress, deviator;
        for (int i = 0; i < 6; ++i)
            stress(i) = data[i];
        const auto work = stress.dot(strain);
        ChMatrix33d matrix;
        stress.ConvertToMatrix(matrix);
        ChStrainEngTensor<> engineering;
        engineering.ConvertFromMatrix(matrix);
        stress.GetDeviatoricPart(deviator);
        double a, b, c;
        ChVector3d u, v, w;
        stress.ComputePrincipalStressesDirections(a, b, c, u, v, w);

        auto append = [](const auto& tensor) {
            for (int i = 0; i < 6; ++i)
                std::cout << ',' << tensor(i);
        };
        std::cout << stress(0);
        for (int i = 1; i < 6; ++i)
            std::cout << ',' << stress(i);
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                std::cout << ',' << matrix(i, j);
        append(engineering);
        append(deviator);
        for (double x : {stress.GetInvariant_I1(), stress.GetInvariant_I2(), stress.GetInvariant_I3(),
                         stress.GetInvariant_J1(), stress.GetInvariant_J2(), stress.GetInvariant_J3(),
                         stress.GetEquivalentVonMises(), stress.GetEquivalentMeanHydrostatic(),
                         stress.GetEquivalentOctahedralDeviatoric(), a, b, c})
            std::cout << ',' << x;
        stress.Rotate(rotation);
        engineering.Rotate(rotation);
        append(stress);
        append(engineering);
        std::cout << ',' << work << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/tensor.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tensor"
"$out/tensor" > "$out/cpp.csv"
