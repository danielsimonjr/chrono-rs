#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-tensor-ops.sh BUILD OUT [WASM]
# cpp.csv fields 0..4: kind (stress, strain, engineering strain), case,
# edited matrix row, column, physical value. 5..28: input, edited storage,
# physical components and deviator storage (6 each). 29..38: trace,
# octahedral normal/shear, von Mises, I1..3, J1..3. 39..42: closed-form
# result valid, principal values (zeros if undefined). 43..61: ascending
# principal values, directions (row-major), rotated storage, self contraction.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/operations.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <type_traits>
#include "chrono/core/ChTensors.h"
using namespace chrono;

struct Example {
    int row, col;
    double value;
    std::array<double, 6> input;
};

template<class T>
void run(int kind) {
    const Example cases[] = {
        {0, 0, 0., {}},
        {1, 1, 4., {4., 0., 4., 0., 0., 0.}},
        {2, 2, -3., {-1., -1., 2., 0., 0., 0.}},
        {1, 2, 1.5, {1., -2., 5., 7., .5, .25}},
        {2, 1, -.75, {.1, .2, .3, 0., .42, -.875}},
        {0, 2, .25, {3., 3., -1., 1.25, -4., .75}},
        {2, 0, -4.5, {0., 0., 0., 0., -3., 0.}},
        {0, 1, 2., {1., 2., 3., 4., 5., 6.}},
        {1, 0, -3.25, {-.25, .125, 3., -2., 1., 4.}},
        {0, 0, 1., {-1., 2., 3., .5, .25, 0.}},
        {1, 1, -2., {3., 1., 4., 4., 0., 2.}},
        {2, 2, .5, {0., -.375, .75, .125, -.25, .75}},
    };
    ChMatrix33d rotation;
    rotation << .36, -.8, .48, .48, .6, .64, -.8, 0., .6;
    int index = 0;
    for (const auto& ex : cases) {
        ChVectorN<double, 6> raw;
        for (int i=0; i<6; ++i) raw(i) = ex.input[i];
        const T initial(raw * 1.);
        T tensor;
        if (tensor.squaredNorm() != 0.) throw std::runtime_error("nonzero default");
        tensor = initial * 1.;
        if (ex.row == ex.col) {
            if (ex.row == 0) tensor.XX() = ex.value;
            if (ex.row == 1) tensor.YY() = ex.value;
            if (ex.row == 2) tensor.ZZ() = ex.value;
        } else if (ex.row + ex.col == 1) tensor.SetXY(ex.value);
        else if (ex.row + ex.col == 2) tensor.SetXZ(ex.value);
        else tensor.SetYZ(ex.value);
        const auto& t = tensor;
        T dev;
        t.GetDeviatoricPart(dev);
        ChMatrix33d matrix;
        t.ConvertToMatrix(matrix);
        ChStressTensor<> stress;
        ChStrainEngTensor<> strain;
        stress.ConvertFromMatrix(matrix);
        strain.ConvertFromMatrix(matrix);
        matrix(1,0) = 77.; matrix(2,0) = -12.; matrix(2,1) = 88.;
        T upper;
        upper.ConvertFromMatrix(matrix);
        if ((upper - t).squaredNorm() != 0.) throw std::runtime_error("upper triangle differs");
        double p, q, r, a, b, c;
        ChVector3d u,v,w;
        if constexpr (std::is_same_v<T, ChStressTensor<>>) {
            tensor.ComputePrincipalStresses(p,q,r);
            tensor.ComputePrincipalStressesDirections(a,b,c,u,v,w);
        } else {
            tensor.ComputePrincipalStrains(p,q,r);
            tensor.ComputePrincipalStrainsDirections(a,b,c,u,v,w);
        }
        const bool valid = std::isfinite(p) && std::isfinite(q) && std::isfinite(r);
        if (!valid) {
            std::cerr << "Undefined C++ closed form for type " << kind << ", case " << index << '\n';
            p = q = r = 0.;
        }
        auto append = [](const auto& column) {
            for (int i=0; i<6; ++i) std::cout << ',' << column(i);
        };
        std::cout << kind << ',' << index++ << ',' << ex.row << ',' << ex.col << ',' << ex.value;
        append(initial);
        append(t);
        for (double x : {t.XX(),t.YY(),t.ZZ(),t.GetYZ(),t.GetXZ(),t.GetXY()}) std::cout << ',' << x;
        append(dev);
        for (double x : {t.GetVolumetricPart(),t.GetEquivalentOctahedralNormal(),
                         t.GetEquivalentOctahedralDeviatoric(),t.GetEquivalentVonMises(),
                         t.GetInvariant_I1(),t.GetInvariant_I2(),t.GetInvariant_I3(),
                         t.GetInvariant_J1(),t.GetInvariant_J2(),t.GetInvariant_J3(),
                         double(valid),p,q,r,a,b,c})
            std::cout << ',' << x;
        for (int i=0; i<3; ++i) std::cout << ',' << u[i] << ',' << v[i] << ',' << w[i];
        tensor.Rotate(rotation);
        append(tensor);
        std::cout << ',' << stress.dot(strain) << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run<ChStressTensor<>>(0);
    run<ChStrainTensor<>>(1);
    run<ChStrainEngTensor<>>(2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/operations.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/operations"
"$out/operations" > "$out/cpp.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/core_tensor_ops.mjs" "$3" "$out/cpp.csv"
fi
