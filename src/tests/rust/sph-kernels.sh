#!/usr/bin/env bash
# bash sph-kernels.sh BUILD OUT
# Reference values of the pointwise functions of chrono_fsi/sph/physics/SphGeneral.cuh.
# The generator includes the REAL header on the host and calls these upstream functions unchanged:
#   W3h, GradW3h (and the four kernels behind them), Eos, InvEos, FerrariCi, MinimumImageShift,
#   Distance (Modify_Local_PosB), calcGridPos, reduceGridIndex, calcGridHash, calcCellID, getCellPos,
#   getCenterCellID, RotationMatrixFromQuaternion, InverseRotate_By_RotationMatrix_DeviceHost.
# The header compiles on the host because chrono/gpu/ChGpuPrimitives.h defines __host__, __device__ and the
# vector types when CUDA is absent. The only addition is the stub ChFsiConfigSPH.h below, which selects the
# 64-bit Real (CHRONO_SPH_USE_DOUBLE). The kernel, gradient and Eos functions receive the exact doubles that
# the Rust replay builds. Each row starts with a tag, then the inputs, then the result:
#  1 kernel,h,d,W                         2 kernel,h,dx,dy,dz,gx,gy,gz
#  3 eos,rho0,cs,base,rho,p               4 eos,rho0,cs,base,p,rho
#  5 rho0,vmax,rho,ci                     6 dist,period,shift
#  7 a(3),b(3),periods(3),eps,h,dist(3),moved b(3)
#  8 origin(3),cell,p(3),cellpos(3)       9 n(3),flags,cell(3),hash
# 10 n(3),cell(3),id (cell count if outside)  11 i,n,periodic,reduced   12 trial,ub,cellpos
# 13 counts(8),thread,id                  14 w,x,y,z,matrix(9)
# 15 w,x,y,z,r(3),rotated(3)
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
cat > "$tmp/host.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <cmath>
#include <cstdlib>
// The device code calls abs() and isfinite() on a Real. CUDA provides the floating overloads. On the host the global
// abs() would bind to int abs(int) and cut the whole q < 1 gradient of the quadratic and cubic kernels to zero.
using std::abs;
using std::isfinite;
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
using namespace chrono::fsi::sph;
static_assert(sizeof(Real) == 8, "the reference needs the 64-bit Real");
static std::ofstream csv;
static void row(int tag, std::initializer_list<double> v) {
    csv << tag;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
static int3 I3(int x, int y, int z) { return int3{x, y, z}; }
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const KernelType kernels[4] = {KernelType::QUADRATIC, KernelType::CUBIC_SPLINE, KernelType::QUINTIC_SPLINE, KernelType::WENDLAND};
    const double hs[3] = {0.025, 0.5, 1.0};
    const double qs[] = {0,        1e-12,    5e-11,    2e-10,    5e-9,     2e-8,     1e-7,     0.3,      0.999999, 1,
                         1.000001, 1.5,      1.999999, 2,        2.000001, 2.5,      2.999999, 3,        3.5};
    const double dirs[3][3] = {{1, 0, 0}, {0.6, 0.8, 0}, {0.2672612419124244, 0.5345224838248488, 0.8017837257372732}};
    for (int k = 0; k < 4; ++k)
        for (double h : hs) {
            Real ooh = Real(1) / h;
            for (double q : qs) {
                double d = q * h;
                row(1, {double(k), h, d, W3h(kernels[k], d, ooh)});
                for (const auto& u : dirs) {
                    Real3 r = mR3(d * u[0], d * u[1], d * u[2]);
                    Real3 g = GradW3h(kernels[k], r, ooh);
                    row(2, {double(k), h, r.x, r.y, r.z, g.x, g.y, g.z});
                }
            }
            row(1, {double(k), h, -0.3 * h, W3h(kernels[k], -0.3 * h, ooh)});
            row(2, {double(k), h, 0, 0, 0, 0, 0, 0});
        }
    // Equations of state: the Tait inverse takes both signs of the power.
    const struct { double rho0, cs, base; } eos_set[3] = {{1000, 10, 0}, {1000, 20, 250}, {1.2, 340, 101325}};
    for (int e = 0; e < 2; ++e)
        for (const auto& s : eos_set) {
            paramsD.rho0 = s.rho0;
            paramsD.Cs = s.cs;
            paramsD.base_pressure = s.base;
            const EosType type = e == 0 ? EosType::TAIT : EosType::ISOTHERMAL;
            for (double f : {0.0, 0.5, 0.9, 0.99, 1.0, 1.01, 1.1, 1.5, -0.5}) {
                double rho = f * s.rho0;
                row(3, {double(e), s.rho0, s.cs, s.base, rho, Eos(rho, type)});
            }
            const double b = s.rho0 * s.cs * s.cs / 7;
            for (double p : {s.base - 3 * b, s.base - 2 * b, s.base - b, s.base - 0.5 * b, s.base, s.base + 0.1 * b, s.base + b, s.base + 10 * b, 0.0, -1e3, 1e5})
                row(4, {double(e), s.rho0, s.cs, s.base, p, InvEos(p, type)});
        }
    for (double rho0 : {1.0, 1000.0})
        for (double vmax : {0.5, 2.0, 10.0}) {
            paramsD.rho0 = rho0;
            paramsD.v_Max = vmax;
            for (double f : {0.9, 1.0, 1.05, 1.3}) row(5, {rho0, vmax, f * rho0, FerrariCi(f * rho0)});
        }
    // Minimum image: no period, within half, at the half, beyond, many periods, both signs.
    for (double period : {0.0, -1.0, 1.0, 2.5})
        for (double dist : {0.0, 0.2, 0.5, -0.5, 0.5000001, -0.7, 1.25, 1.5, -1.5, 3.7, -7.3, 12.5, 1e-9, 1e6 + 0.3})
            row(6, {dist, period, MinimumImageShift(dist, period)});
    // Distance: all axis combinations of periodicity, overlap and far images.
    struct Pair { Real3 a, b; };
    const Pair pairs[] = {{mR3(0.1, 0.2, 0.3), mR3(0.4, 0.2, 0.3)},   {mR3(0.1, 0.2, 0.3), mR3(0.1, 0.2, 0.3)},
                          {mR3(0.1, 0.2, 0.3), mR3(4.9, 0.2, 0.3)},   {mR3(0.1, 0.2, 0.3), mR3(0.1, 2.7, 0.3)},
                          {mR3(0.1, 0.2, 0.3), mR3(0.1, 0.2, 7.1)},   {mR3(0.1, 0.2, 0.3), mR3(-10.0, 2.7, -7.1)},
                          {mR3(-2.4, 1.1, 0.0), mR3(2.4, -1.2, 0.5)}, {mR3(1, 1, 1), mR3(1 + 1e-5, 1, 1)}};
    const double periods[][3] = {{0, 0, 0}, {5, 0, 0}, {0, 3, 0}, {0, 0, 7.5}, {5, 3, 7.5}, {5, 3, 0}};
    for (const auto& p : periods)
        for (double eps : {0.01, 0.5})
            for (const auto& pr : pairs) {
                const double h = 0.1;
                paramsD.x_periodic = p[0] > 0;
                paramsD.y_periodic = p[1] > 0;
                paramsD.z_periodic = p[2] > 0;
                paramsD.boxDims = mR3(p[0], p[1], p[2]);
                paramsD.epsMinMarkersDis = eps;
                paramsD.h = h;
                Real3 b = pr.b;
                Real3 d = Modify_Local_PosB(b, pr.a);
                Real3 d2 = Distance(pr.a, pr.b);
                if (d.x != d2.x || d.y != d2.y || d.z != d2.z) return 2;
                row(7, {pr.a.x, pr.a.y, pr.a.z, pr.b.x, pr.b.y, pr.b.z, p[0], p[1], p[2], eps, h, d.x, d.y, d.z, b.x, b.y, b.z});
            }
    // Grid: positions inside, on the faces and outside, with periodic and clamped axes.
    paramsD.worldOrigin = mR3(-1.0, -2.0, 0.5);
    paramsD.cellSize = mR3(0.25, 0.25, 0.25);
    paramsD.gridSize = I3(6, 5, 4);
    const Real3 pts[] = {mR3(-0.9, -1.9, 0.6), mR3(-1.0, -2.0, 0.5), mR3(0.4999, -0.76, 1.4), mR3(0.5, -0.75, 1.5), mR3(-3.1, 7.7, -2.0), mR3(9.3, -9.9, 6.4)};
    for (const auto& p : pts) {
        int3 g = calcGridPos(p);
        row(8, {-1.0, -2.0, 0.5, 0.25, p.x, p.y, p.z, double(g.x), double(g.y), double(g.z)});
    }
    for (int flags = 0; flags < 8; ++flags) {
        paramsD.x_periodic = flags & 1;
        paramsD.y_periodic = flags & 2;
        paramsD.z_periodic = flags & 4;
        for (int3 c : {I3(0, 0, 0), I3(5, 4, 3), I3(-1, -1, -1), I3(6, 5, 4), I3(-13, 11, 9), I3(14, -7, -9), I3(2, 3, 1)})
            row(9, {6, 5, 4, double(flags), double(c.x), double(c.y), double(c.z), double(calcGridHash(c))});
        for (int n : {1, 3, 8})
            for (int i : {-17, -8, -3, -1, 0, 2, 7, 8, 25}) row(11, {double(i), double(n), double(flags & 1), double(reduceGridIndex(i, n, flags & 1))});
    }
    for (int3 c : {I3(0, 0, 0), I3(5, 4, 3), I3(2, 3, 1), I3(6, 0, 0), I3(-1, 2, 2), I3(0, 5, 0), I3(1, 1, 4)})
        row(10, {6, 5, 4, double(c.x), double(c.y), double(c.z), double(calcCellID(c))});
    for (int ub : {1, 4, 9})
        for (int t : {-1, 0, 1, ub - 1, ub, ub + 1}) row(12, {double(t), double(ub), double(getCellPos(t, ub))});
    const uint counts[][8] = {{3, 3, 5, 9, 9, 9, 12, 20}, {1, 2, 3, 4, 5, 6, 7, 8}, {0, 0, 0, 0, 0, 0, 0, 5}, {4, 8, 12, 16, 20, 24, 28, 32}};
    for (const auto& c : counts)
        for (uint t : {0u, 1u, 2u, 3u, 4u, 5u, 8u, 9u, 15u, 31u}) row(13, {double(c[0]), double(c[1]), double(c[2]), double(c[3]), double(c[4]), double(c[5]), double(c[6]), double(c[7]), double(t), double(getCenterCellID(c, t))});
    // Quaternions (w, x, y, z) of unit length, a non-unit one and the identity.
    const double quats[][4] = {{1, 0, 0, 0}, {0.7071067811865476, 0.7071067811865476, 0, 0}, {0.5, 0.5, 0.5, 0.5}, {0.9238795325112867, 0, 0.3826834323650898, 0}, {0.18257418583505536, 0.3651483716701107, 0.5477225575051661, 0.7302967433402214}, {2, 0, 0, 0}};
    for (const auto& q : quats) {
        Real3 a1, a2, a3;
        RotationMatrixFromQuaternion(a1, a2, a3, mR4(q[0], q[1], q[2], q[3]));
        row(14, {q[0], q[1], q[2], q[3], a1.x, a1.y, a1.z, a2.x, a2.y, a2.z, a3.x, a3.y, a3.z});
        for (const auto& r : {mR3(1, 0, 0), mR3(0.3, -1.2, 2.5)}) {
            Real3 v = InverseRotate_By_RotationMatrix_DeviceHost(a1, a2, a3, r);
            row(15, {q[0], q[1], q[2], q[3], r.x, r.y, r.z, v.x, v.y, v.z});
        }
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$tmp/shim" -I"$root/src" -I"$build" "$tmp/host.cpp" -o "$tmp/host"
"$tmp/host" "$out/sph-kernels.csv" > /dev/null
