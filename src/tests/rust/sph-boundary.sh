#!/usr/bin/env bash
# bash sph-boundary.sh BUILD OUT
# Reference values of the SPH boundary methods of chrono_fsi/sph. The generator compiles the REAL upstream kernels on the
# host, unchanged, with the 64-bit Real, and calls each once per marker with blockIdx set by the loop:
#   SphForceWCSPH.cu (cut out with sed): calcKernelSupport_D, CfdAdamiBC_D, CrmAdamiBC_D, CfdHolmesBC_D, CrmHolmesBC_D
#   SphGeneral.cuh (included): W3h, InvEos, Distance
# The file itself cannot be included, because it includes thrust. The cut-out kernels run unchanged.
# Rows (first field is the tag):
#  40 cfg, kernel, h, h_mult, eps, g(3), eos(0 Tait,1 isothermal), rho0, Cs, base pressure, periods(3)
#  41 cfg, i, pos(3), vel(3), rhoPresMu(4), tau diag(3), tau off(3), bce acceleration(3)     input state of marker i
#  42 cfg, i, support all, support identical                                                  calcKernelSupport_D
#  43 cfg, i, vel(3), rho, p                  CfdAdamiBC_D      44 cfg, i, vel(3), tau diag(3), tau off(3)   CrmAdamiBC_D
#  45 cfg, i, vel(3), rho, p                  CfdHolmesBC_D     46 cfg, i, vel(3), tau diag(3), tau off(3)   CrmHolmesBC_D
# The neighbor list of marker i is i, then every other marker j with |Distance(x_i, x_j)|^2 < (h_mult h)^2 in index order.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/shim/chrono_fsi/sph"
cat > "$tmp/shim/chrono_fsi/sph/ChFsiConfigSPH.h" <<'H'
#pragma once
#include "chrono/ChConfig.h"
#define CHRONO_SPH_USE_DOUBLE
H
sph="$root/src/chrono_fsi/sph/physics"
{
cat <<'CPP'
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <initializer_list>
#include <vector>
// The device code calls abs() on a Real. CUDA provides the floating overload. On the host the global abs() would bind to int abs(int).
using std::abs;
using std::isfinite;
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/physics/SphMarkerType.cuh"
struct Dim3 { unsigned x = 0, y = 0, z = 0; };
static Dim3 blockIdx, blockDim, threadIdx;
namespace chrono { namespace fsi { namespace sph {
CPP
for k in calcKernelSupport_D CfdAdamiBC_D CrmAdamiBC_D CfdHolmesBC_D CrmHolmesBC_D; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphForceWCSPH.cu"
done
echo '}}}'
cat <<'CPP'
using namespace chrono::fsi::sph;
static_assert(sizeof(Real) == 8, "the reference needs the 64-bit Real");
static std::ofstream csv;
static void row(int tag, std::initializer_list<double> v) {
    csv << tag;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
struct Lcg {
    unsigned long long s = 777;
    double next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return double(s >> 11) / 9007199254740992.0; }
    double in(double a, double b) { return a + (b - a) * next(); }
};
struct Cfg { KernelType kernel; EosType eos; double base; double px; Real3 g; };
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    Lcg rnd;
    const Cfg cfgs[] = {{KernelType::CUBIC_SPLINE, EosType::TAIT, 0, 0, mR3(0, 0, -9.81)},
                        {KernelType::QUINTIC_SPLINE, EosType::ISOTHERMAL, 0, 0.09, mR3(1.5, 0, -9.81)},
                        {KernelType::WENDLAND, EosType::TAIT, 101325, 0, mR3(0, 0, 0)}};
    const double d0 = 0.02;
    std::vector<Real3> pos;
    std::vector<double> code;
    for (int k = 0; k < 3; ++k)
        for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i) {
                pos.push_back(mR3((i + 0.5) * d0 + rnd.in(-0.1, 0.1) * d0, (j + 0.5) * d0 + rnd.in(-0.1, 0.1) * d0, (k + 0.5) * d0 + rnd.in(-0.1, 0.1) * d0));
                code.push_back(-1);
            }
    for (int k = 0; k < 2; ++k)
        for (int j = -1; j < 5; ++j)
            for (int i = -1; i < 5; ++i) {
                pos.push_back(mR3((i + 0.5) * d0, (j + 0.5) * d0, -(k + 0.5) * d0));
                code.push_back(0);
            }
    for (int k = 0; k < 4; ++k)
        for (int j = 0; j < 2; ++j) {
            pos.push_back(mR3(4.5 * d0, (j + 1.5) * d0, (k + 0.5) * d0));
            code.push_back(1);
        }
    const int n = int(pos.size());
    std::vector<Real3> vel(n), tauD(n), tauO(n), acc(n);
    std::vector<Real4> rpm(n);
    for (int i = 0; i < n; ++i) {
        const double pr = rnd.in(500, 3000);
        vel[i] = mR3(rnd.in(-0.5, 0.5), rnd.in(-0.5, 0.5), rnd.in(-0.5, 0.5));
        rpm[i] = mR4(1000 * (1 + rnd.in(-0.01, 0.01)), pr, 0, code[i]);
        tauD[i] = mR3(-pr + rnd.in(-200, 200), -pr * 0.8 + rnd.in(-200, 200), -pr * 1.2 + rnd.in(-200, 200));
        tauO[i] = mR3(rnd.in(-300, 300), rnd.in(-300, 300), rnd.in(-300, 300));
        acc[i] = code[i] > 0.5 ? mR3(rnd.in(-2, 2), rnd.in(-2, 2), rnd.in(-2, 2)) : mR3(0, 0, 0);
    }
    int id = 0;
    for (const Cfg& c : cfgs) {
        paramsD.kernel_type = c.kernel;
        paramsD.eos_type = c.eos;
        paramsD.base_pressure = c.base;
        paramsD.h = 0.024;
        paramsD.ooh = Real(1) / paramsD.h;
        paramsD.h_multiplier = c.kernel == KernelType::QUINTIC_SPLINE ? 3 : 2;
        paramsD.epsMinMarkersDis = 0.01;
        paramsD.gravity = c.g;
        paramsD.rho0 = 1000;
        paramsD.Cs = 30;
        paramsD.x_periodic = c.px > 0;
        paramsD.y_periodic = paramsD.z_periodic = false;
        paramsD.boxDims = mR3(c.px, 0, 0);
        row(40, {double(id), double(int(c.kernel)), paramsD.h, paramsD.h_multiplier, paramsD.epsMinMarkersDis, c.g.x, c.g.y, c.g.z, double(int(c.eos)), paramsD.rho0, paramsD.Cs, c.base, c.px, 0, 0});
        std::vector<uint> start(n + 1, 0), list;
        const double R = double(paramsD.h_multiplier * paramsD.h);
        std::vector<Real4> posRad(n);
        for (int i = 0; i < n; ++i) posRad[i] = mR4(pos[i].x, pos[i].y, pos[i].z, 0.5 * paramsD.h);
        for (int i = 0; i < n; ++i) {
            start[i] = uint(list.size());
            list.push_back(uint(i));
            for (int j = 0; j < n; ++j) {
                if (j == i) continue;
                const Real3 dd = Distance(pos[i], pos[j]);
                if (dd.x * dd.x + dd.y * dd.y + dd.z * dd.z < R * R) list.push_back(uint(j));
            }
        }
        start[n] = uint(list.size());
        for (int i = 0; i < n; ++i)
            row(41, {double(id), double(i), pos[i].x, pos[i].y, pos[i].z, vel[i].x, vel[i].y, vel[i].z, rpm[i].x, rpm[i].y, rpm[i].z, rpm[i].w, tauD[i].x, tauD[i].y, tauD[i].z, tauO[i].x, tauO[i].y,
                     tauO[i].z, acc[i].x, acc[i].y, acc[i].z});
        bool err = false;
        blockDim.x = 1;
        std::vector<Real2> support(n, Real2{0, 0});
        for (int i = 0; i < n; ++i) {
            blockIdx.x = i;
            calcKernelSupport_D(posRad.data(), rpm.data(), support.data(), start.data(), list.data(), uint(n));
            row(42, {double(id), double(i), support[i].x, support[i].y});
        }
        {   // Each method works on its own copy of the state.
            std::vector<Real4> r = rpm;
            std::vector<Real3> v = vel;
            for (int i = 0; i < n; ++i) { blockIdx.x = i; CfdAdamiBC_D(start.data(), list.data(), posRad.data(), uint(n), acc.data(), r.data(), v.data(), &err); }
            for (int i = 0; i < n; ++i) row(43, {double(id), double(i), v[i].x, v[i].y, v[i].z, r[i].x, r[i].y});
        }
        {
            std::vector<Real4> r = rpm;
            std::vector<Real3> v = vel, td = tauD, to = tauO;
            for (int i = 0; i < n; ++i) { blockIdx.x = i; CrmAdamiBC_D(start.data(), list.data(), posRad.data(), uint(n), acc.data(), r.data(), v.data(), td.data(), to.data(), &err); }
            for (int i = 0; i < n; ++i) row(44, {double(id), double(i), v[i].x, v[i].y, v[i].z, td[i].x, td[i].y, td[i].z, to[i].x, to[i].y, to[i].z});
        }
        {
            std::vector<Real4> r = rpm;
            std::vector<Real3> v = vel;
            for (int i = 0; i < n; ++i) { blockIdx.x = i; CfdHolmesBC_D(start.data(), list.data(), posRad.data(), support.data(), uint(n), acc.data(), r.data(), v.data(), &err); }
            for (int i = 0; i < n; ++i) row(45, {double(id), double(i), v[i].x, v[i].y, v[i].z, r[i].x, r[i].y});
        }
        {
            std::vector<Real4> r = rpm;
            std::vector<Real3> v = vel, td = tauD, to = tauO;
            for (int i = 0; i < n; ++i) { blockIdx.x = i; CrmHolmesBC_D(start.data(), list.data(), posRad.data(), support.data(), uint(n), acc.data(), r.data(), v.data(), td.data(), to.data(), &err); }
            for (int i = 0; i < n; ++i) row(46, {double(id), double(i), v[i].x, v[i].y, v[i].z, td[i].x, td[i].y, td[i].z, to[i].x, to[i].y, to[i].z});
        }
        ++id;
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$tmp/shim" -I"$root/src" -I"$build" "$tmp/host.cpp" -o "$tmp/host"
"$tmp/host" "$out/sph-boundary.csv" > /dev/null
