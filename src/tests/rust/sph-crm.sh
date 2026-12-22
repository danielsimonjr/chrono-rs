#!/usr/bin/env bash
# bash sph-crm.sh BUILD OUT
# Reference values of the CRM (granular) SPH path of chrono_fsi/sph. The generator compiles the REAL upstream code
# on the host, unchanged, with the 64-bit Real (CHRONO_SPH_USE_DOUBLE):
#   SphGeneral.cuh (included): Strain_Rate, Tensor_Norm, Sym_Tensor_Norm, Inertia_num, mu_I, mu_eff,
#                              Herschel_Bulkley_stress, Herschel_Bulkley_mu_eff, W3h, GradW3h, Distance
#   SphForceWCSPH.cu (cut out with sed): CrmCalcDvDt_D and the kernel CrmCalcRHS_D, called once per particle with
#                              blockIdx set by the loop
#   SphFluidDynamics.cu (cut out with sed): TauEulerStep (MU_OF_I and MCC stress update, free surface, cohesion)
# The files themselves cannot be included, because they include thrust. The cut-out bodies run unchanged.
# Rows (first field is the tag):
#  19 cfg, rheology(0 MU_OF_I,1 MCC), viscosity(0 LAMINAR,1 UNILATERAL,2 BILATERAL), kernel, delta_sph, d0, h, h_mult,
#     mass, rho0, Cs, delta, eps, art_visc, G, K, nu, mu_s, mu_2, I0, diam, coh, M, kappa, lambda, fs_thresh, g(3), body(3)
#  21 cfg, i, pos(3), vel(3), rhoPresMu(4), tau diag(3), tau off(3), pcEvSv(3)    input state of particle i
#     The neighbor list of marker i is i, then every other marker j with |x_i - x_j|^2 < (h_mult h)^2 in index order.
#  20 cfg, i, derivVelRho(4), dTau diag(3), dTau off(3), pcEvSv.y, free surface, nabla_r, courant dt, acceleration dt
#  23 cfg, i, dT, close, tau diag(3), tau off(3), rho_p(2), pcEvSv(3), error     TauEulerStep after the RHS
#  24 cfg, dT, close, dTau diag(3), dTau off(3), d_rho, tau diag(3), tau off(3), rho_p(2), pcEvSv(3), then the
#     same 11 outputs and the error flag: a stand-alone stress case
#  26 strain rate: g1(3),g2(3),g3(3),value       27 tensor norm: T(9),value        28 sym tensor norm: a(3),b(3),value
#  29 inertia: rate,rho,p,diam,value             30 mu_I: law,I,mu_s,mu_2,I0,b,value
#  31 mu_eff: rate,p,mu_I,mu_max,value           32 HB stress: rate,k,n,tau0,value  33 HB mu_eff: rate,k,n,tau0,mu_max,value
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
#include <fstream>
#include <iomanip>
#include <initializer_list>
#include <vector>
#include "chrono/utils/ChConstants.h"
// The device code calls abs() and isfinite() on a Real. CUDA provides the floating overloads. On the host the global
// abs() would bind to int abs(int) and cut the whole q < 1 gradient of the quadratic and cubic kernels to zero.
using std::abs;
using std::isfinite;
#include "chrono_fsi/sph/physics/SphGeneral.cuh"
#include "chrono_fsi/sph/physics/SphMarkerType.cuh"
struct Dim3 { unsigned x = 0, y = 0, z = 0; };
static Dim3 blockIdx, blockDim, threadIdx;
namespace chrono { namespace fsi { namespace sph {
CPP
sed -n '/^__device__ inline Real4 CrmCalcDvDt_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__global__ void CrmCalcRHS_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__device__ void TauEulerStep(/,/^}/p' "$sph/SphFluidDynamics.cu"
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
    unsigned long long s = 12345;
    double next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return double(s >> 11) / 9007199254740992.0; }
    double in(double a, double b) { return a + (b - a) * next(); }
};
struct Cfg { RheologyCRM rheo; ViscosityMethod visc; KernelType kernel; bool delta; double coh, art; };
static void apply(const Cfg& c) {
    paramsD.rheology_model_crm = c.rheo;
    paramsD.viscosity_method = c.visc;
    paramsD.kernel_type = c.kernel;
    paramsD.use_delta_sph = c.delta;
    paramsD.Coh_coeff = c.coh;
    paramsD.artificial_viscosity = c.art;
    paramsD.d0 = 0.02;
    paramsD.d0_multiplier = 1.2;
    paramsD.h = 0.024;
    paramsD.ooh = Real(1) / paramsD.h;
    paramsD.h_multiplier = c.kernel == KernelType::QUINTIC_SPLINE ? 3 : 2;
    paramsD.rho0 = 1700;
    paramsD.markerMass = 1700 * 0.02 * 0.02 * 0.02;
    paramsD.Cs = 40;
    paramsD.density_delta = 0.1;
    paramsD.epsMinMarkersDis = 0.01;
    const double E = 2e6, nu = 0.3;
    paramsD.E_young = E;
    paramsD.Nu_poisson = nu;
    paramsD.G_shear = E / (2 * (1 + nu));
    paramsD.INV_G_shear = 1 / paramsD.G_shear;
    paramsD.K_bulk = E / (3 * (1 - 2 * nu));
    paramsD.mu_fric_s = 0.7;
    paramsD.mu_fric_2 = 0.95;
    paramsD.mu_I0 = 0.04;
    paramsD.ave_diam = 0.005;
    paramsD.mcc_M = 1.1;
    paramsD.mcc_kappa = 0.02;
    paramsD.mcc_lambda = 0.12;
    paramsD.free_surface_threshold = 2.4;
    paramsD.gravity = mR3(0, 0, -9.81);
    paramsD.bodyForce3 = mR3(0.5, 0, 0);
    paramsD.x_periodic = paramsD.y_periodic = paramsD.z_periodic = false;
    paramsD.boxDims = mR3(0, 0, 0);
}
static void param_row(int id, const Cfg& c) {
    row(19, {double(id), double(c.rheo == RheologyCRM::MCC), double(int(c.visc)), double(int(c.kernel)), double(c.delta), paramsD.d0, paramsD.h, paramsD.h_multiplier,
             paramsD.markerMass, paramsD.rho0, paramsD.Cs, paramsD.density_delta, paramsD.epsMinMarkersDis, paramsD.artificial_viscosity, paramsD.G_shear, paramsD.K_bulk,
             paramsD.Nu_poisson, paramsD.mu_fric_s, paramsD.mu_fric_2, paramsD.mu_I0, paramsD.ave_diam, paramsD.Coh_coeff, paramsD.mcc_M, paramsD.mcc_kappa, paramsD.mcc_lambda,
             paramsD.free_surface_threshold, paramsD.gravity.x, paramsD.gravity.y, paramsD.gravity.z, paramsD.bodyForce3.x, paramsD.bodyForce3.y, paramsD.bodyForce3.z});
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    Lcg rnd;
    const Cfg cfgs[] = {
        {RheologyCRM::MU_OF_I, ViscosityMethod::ARTIFICIAL_UNILATERAL, KernelType::CUBIC_SPLINE, true, 0, 0.02},
        {RheologyCRM::MCC, ViscosityMethod::ARTIFICIAL_BILATERAL, KernelType::CUBIC_SPLINE, false, 0, 0.05},
        {RheologyCRM::MU_OF_I, ViscosityMethod::ARTIFICIAL_BILATERAL, KernelType::QUINTIC_SPLINE, true, 150, 0.02},
        {RheologyCRM::MCC, ViscosityMethod::LAMINAR, KernelType::WENDLAND, true, 0, 0.02},
    };
    // Particle block: 4 x 4 x 3 granular markers, a two-layer wall plate below and eight rigid BCE markers at the side.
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
    std::vector<Real3> vel(n), tauD(n), tauO(n), pcEvSv(n);
    std::vector<Real4> rhoPresMu(n);
    for (int i = 0; i < n; ++i) {
        const Real3 p = pos[i];
        vel[i] = mR3(0.3 * p.z / d0 * 0.1 + rnd.in(-0.02, 0.02), 0.2 * p.x + rnd.in(-0.02, 0.02), -0.1 * p.y + rnd.in(-0.02, 0.02));
        if (code[i] != -1) vel[i] = mR3(0, 0, 0);
        const double pr = rnd.in(500, 3000);
        rhoPresMu[i] = mR4(1700 * (1 + rnd.in(-0.005, 0.005)), pr, 0, code[i]);
        tauD[i] = mR3(-pr + rnd.in(-200, 200), -pr * 0.8 + rnd.in(-200, 200), -pr * 1.2 + rnd.in(-200, 200));
        tauO[i] = mR3(rnd.in(-300, 300), rnd.in(-300, 300), rnd.in(-300, 300));
        pcEvSv[i] = mR3(rnd.in(1000, 6000), 0, rnd.in(1.4, 1.9));
    }
    int id = 0;
    for (const Cfg& c : cfgs) {
        apply(c);
        param_row(id, c);
        // Neighbor list: every marker within the kernel support, the marker itself first.
        std::vector<uint> start(n + 1, 0), list;
        const double R = double(paramsD.h_multiplier * paramsD.h);
        for (int i = 0; i < n; ++i) {
            start[i] = uint(list.size());
            list.push_back(uint(i));
            for (int j = 0; j < n; ++j) {
                if (j == i) continue;
                const double dx = pos[i].x - pos[j].x, dy = pos[i].y - pos[j].y, dz = pos[i].z - pos[j].z;
                if (dx * dx + dy * dy + dz * dz < R * R) list.push_back(uint(j));
            }
        }
        start[n] = uint(list.size());
        std::vector<Real4> posRad(n), derivVelRho(n, mR4(0, 0, 0, 0));
        for (int i = 0; i < n; ++i) posRad[i] = mR4(pos[i].x, pos[i].y, pos[i].z, 0.5 * paramsD.h);
        std::vector<Real3> dTauD(n, mR3(0, 0, 0)), dTauO(n, mR3(0, 0, 0)), pc = pcEvSv;
        std::vector<uint> fs(n, 0);
        std::vector<Real> nabla(n, 0), courant(n, 0), accdt(n, 0);
        bool err = false;
        blockDim.x = 1;
        for (int i = 0; i < n; ++i) {
            blockIdx.x = i;
            CrmCalcRHS_D(posRad.data(), vel.data(), rhoPresMu.data(), tauD.data(), tauO.data(), start.data(), list.data(), uint(n), derivVelRho.data(), dTauD.data(), dTauO.data(),
                         pc.data(), fs.data(), nabla.data(), courant.data(), accdt.data(), &err);
        }
        if (err) return 3;
        for (int i = 0; i < n; ++i) {
            row(21, {double(id), double(i), pos[i].x, pos[i].y, pos[i].z, vel[i].x, vel[i].y, vel[i].z, rhoPresMu[i].x, rhoPresMu[i].y, rhoPresMu[i].z, rhoPresMu[i].w, tauD[i].x, tauD[i].y, tauD[i].z,
                     tauO[i].x, tauO[i].y, tauO[i].z, pcEvSv[i].x, pcEvSv[i].y, pcEvSv[i].z});
            row(20, {double(id), double(i), derivVelRho[i].x, derivVelRho[i].y, derivVelRho[i].z, derivVelRho[i].w, dTauD[i].x, dTauD[i].y, dTauD[i].z, dTauO[i].x, dTauO[i].y, dTauO[i].z,
                     pc[i].y, double(fs[i]), nabla[i], courant[i], accdt[i]});
        }
        for (double dT : {1e-5, 1e-3})
            for (int i = 0; i < n; ++i) {
                if (code[i] != -1) continue;
                // A small block is nearly all free surface. Run each flagged particle again as an interior one.
                for (int mode = 0; mode < 2; ++mode) {
                    if (mode == 1 && fs[i] != 1) continue;
                    Real3 td = tauD[i], to = tauO[i], pcs = pc[i];
                    Real4 rp = rhoPresMu[i];
                    bool e = false;
                    const bool close = mode == 0 && fs[i] == 1;
                    TauEulerStep(dT, dTauD[i], dTauO[i], derivVelRho[i].w, close, td, to, rp, pcs, &e);
                    row(23, {double(id), double(i), dT, double(close), td.x, td.y, td.z, to.x, to.y, to.z, rp.x, rp.y, pcs.x, pcs.y, pcs.z, double(e)});
                }
            }
        // Stand-alone stress cases that reach the branches of TauEulerStep: tension, elastic, yielding, tiny q, near the free surface.
        if (c.rheo == RheologyCRM::MCC || id == 0 || id == 2)
            for (int k = 0; k < 160; ++k) {
                const double scale = std::pow(10.0, rnd.in(2.0, 5.5));
                const double sh = 1.0;
                const double p0 = k % 7 == 0 ? -0.5 * scale : scale;
                const bool pure = k % 4 == 0;  // pure volumetric trial stress: q = 0, the q -> 0 guard of the return mapping
                Real3 td = pure ? mR3(-p0, -p0, -p0) : mR3(-p0 * rnd.in(0.8, 1.2), -p0 * rnd.in(0.8, 1.2), -p0 * rnd.in(0.8, 1.2));
                Real3 to = pure ? mR3(0, 0, 0) : mR3(sh * scale * rnd.in(-0.6, 0.6), sh * scale * rnd.in(-0.6, 0.6), sh * scale * rnd.in(-0.6, 0.6));
                const double uniform = rnd.in(-1, 1) * scale * 10;
                Real3 dd = pure ? mR3(uniform, uniform, uniform) : mR3(rnd.in(-1, 1) * scale * 10, rnd.in(-1, 1) * scale * 10, rnd.in(-1, 1) * scale * 10);
                Real3 dof = pure ? mR3(0, 0, 0) : mR3(rnd.in(-1, 1) * scale * 10 * sh, rnd.in(-1, 1) * scale * 10 * sh, rnd.in(-1, 1) * scale * 10 * sh);
                const double drho = rnd.in(-5, 5);
                const double dT = k % 3 == 0 ? 1e-4 : 1e-3;
                const bool close = k % 11 == 0;
                Real4 rp = mR4(1700, 0, 0, -1);
                Real3 pcs = mR3(pure ? 0.3 * p0 : rnd.in(200, 8000), rnd.in(-0.5, 0.5), rnd.in(1.0, 2.0));
                const Real3 td0 = td, to0 = to, pcs0 = pcs;
                bool e = false;
                TauEulerStep(dT, dd, dof, drho, close, td, to, rp, pcs, &e);
                row(24, {double(id), dT, double(close), dd.x, dd.y, dd.z, dof.x, dof.y, dof.z, drho, td0.x, td0.y, td0.z, to0.x, to0.y, to0.z, 1700, 0, pcs0.x, pcs0.y, pcs0.z, td.x, td.y,
                         td.z, to.x, to.y, to.z, rp.x, rp.y, pcs.x, pcs.y, pcs.z, double(e)});
            }
        ++id;
    }
    // Rheology helpers of SphGeneral.cuh.
    apply(cfgs[0]);
    for (int k = 0; k < 40; ++k) {
        Real3 g1 = mR3(rnd.in(-3, 3), rnd.in(-3, 3), rnd.in(-3, 3)), g2 = mR3(rnd.in(-3, 3), rnd.in(-3, 3), rnd.in(-3, 3)), g3 = mR3(rnd.in(-3, 3), rnd.in(-3, 3), rnd.in(-3, 3));
        row(26, {g1.x, g1.y, g1.z, g2.x, g2.y, g2.z, g3.x, g3.y, g3.z, Strain_Rate(g1, g2, g3)});
        Real T[9];
        for (Real& t : T) t = rnd.in(-5, 5);
        row(27, {T[0], T[1], T[2], T[3], T[4], T[5], T[6], T[7], T[8], Tensor_Norm(T)});
        Real3 a = mR3(rnd.in(-5, 5), rnd.in(-5, 5), rnd.in(-5, 5)), b = mR3(rnd.in(-5, 5), rnd.in(-5, 5), rnd.in(-5, 5));
        row(28, {a.x, a.y, a.z, b.x, b.y, b.z, Sym_Tensor_Norm(a, b)});
        const double sr = std::pow(10.0, rnd.in(-3, 3)), rho = rnd.in(1000, 2000), p = k % 5 == 0 ? rnd.in(-100, 0) : std::pow(10.0, rnd.in(0, 5)), dia = rnd.in(0.001, 0.01);
        row(29, {sr, rho, p, dia, Inertia_num(sr, rho, p, dia)});
        const double I = std::pow(10.0, rnd.in(-4, 3));
        for (FrictionLaw law : {FrictionLaw::CONSTANT, FrictionLaw::LINEAR, FrictionLaw::NONLINEAR}) {
            paramsD.mu_of_I = law;
            paramsD.mu_fric_s = rnd.in(0.3, 0.8);
            paramsD.mu_fric_2 = paramsD.mu_fric_s + rnd.in(0.1, 0.5);
            paramsD.mu_I0 = rnd.in(0.01, 0.3);
            paramsD.mu_I_b = rnd.in(0.1, 2);
            row(30, {double(int(law)), I, paramsD.mu_fric_s, paramsD.mu_fric_2, paramsD.mu_I0, paramsD.mu_I_b, mu_I(sr, I)});
        }
        paramsD.mu_max = std::pow(10.0, rnd.in(0, 4));
        const double mi = rnd.in(0.2, 1.0);
        row(31, {sr, p, mi, paramsD.mu_max, mu_eff(sr, p, mi)});
        const double hk = rnd.in(0.1, 10), hn = rnd.in(0.3, 1.5), ht = rnd.in(0, 50);
        row(32, {sr, hk, hn, ht, Herschel_Bulkley_stress(sr, hk, hn, ht)});
        row(33, {sr, hk, hn, ht, paramsD.mu_max, Herschel_Bulkley_mu_eff(sr, hk, hn, ht)});
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$tmp/shim" -I"$root/src" -I"$build" "$tmp/host.cpp" -o "$tmp/host"
"$tmp/host" "$out/sph-crm.csv" > /dev/null
