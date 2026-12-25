#!/usr/bin/env bash
# bash sph-shifting.sh BUILD OUT
# Reference values of the particle shifting and the density re-initialisation of chrono_fsi/sph. The generator compiles
# the REAL upstream code on the host, unchanged, with the 64-bit Real (CHRONO_SPH_USE_DOUBLE):
#   SphForceWCSPH.cu (cut out with sed): ShiftingAccumulateNeighborContrib, Calc_Shifting_D (one instantiation per
#                              shifting method) and calcRho_kernel
#   SphFluidDynamics.cu (cut out with sed): collideCellDensityReInit and ReCalcDensityD_F1
#   SphGeneral.cuh (included): W3h, GradW3h, Distance, Eos, calcGridPos, calcGridHash
# Each kernel runs once per marker with blockIdx set by the loop.
# Rows (first field is the tag):
#  60 cfg, method(1 PPST,2 XSPH,3 PPST_XSPH,4 DIFFUSION,5 DIFFUSION_XSPH), kernel, h, h_mult, d0, mass, eps, xsph eps,
#     ppst push, ppst pull, diffusion A, AFSM, AFST, dT, rho0, eos(0 Tait,1 isothermal), Cs, periods(3)
#  61 cfg, i, pos(3), vel(3), rhoPresMu(4), position divergence                     input state of marker i
#     The neighbor list of marker i is i, then every other marker j with |Distance(x_i, x_j)|^2 < (h_mult h)^2 in index order.
#  62 cfg, i, shifting velocity(3)                   Calc_Shifting_D (0 for markers that are not fluid)
#  63 cfg, i, density with density_reinit 0, density with density_reinit 1     calcRho_kernel on a copy of the state
#  64 cfg, i, density of ReCalcDensityD_F1, the denominator of collideCellDensityReInit that the kernel drops: the cases
#     without a periodic axis, on a grid of cells of 0.05 m (a periodic axis would need three cells)
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
{
sph_host_prologue
echo 'namespace chrono { namespace fsi { namespace sph {'
echo 'template <ShiftingMethod SHIFT>'
sed -n '/^__device__ void ShiftingAccumulateNeighborContrib(/,/^}/p' "$sph/SphForceWCSPH.cu"
echo 'template <ShiftingMethod SHIFT>'
sed -n '/^__global__ void Calc_Shifting_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__global__ void calcRho_kernel(/,/^}/p' "$sph/SphForceWCSPH.cu"
echo 'struct { size_t numAllMarkers; } countersD;'
sed -n '/^__device__ void collideCellDensityReInit(/,/^}/p' "$sph/SphFluidDynamics.cu"
echo '__global__ void'
sed -n '/^ReCalcDensityD_F1(/,/^}/p' "$sph/SphFluidDynamics.cu"
echo '}}}'
sph_host_epilogue
cat <<'CPP'
struct Cfg { ShiftingMethod method; KernelType kernel; EosType eos; double push, pull, px; };
template <ShiftingMethod S>
static void shift(std::vector<Real3>& out, std::vector<Real4>& posRad, std::vector<Real3>& vel, std::vector<Real4>& rpm,
                  const std::vector<uint>& start, const std::vector<uint>& list, const std::vector<Real>& div, bool* err) {
    for (uint i = 0; i < uint(out.size()); ++i) {
        blockIdx.x = i;
        Calc_Shifting_D<S>(out.data(), posRad.data(), vel.data(), rpm.data(), start.data(), list.data(), uint(out.size()), div.data(), err);
    }
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    Lcg rnd(9091);
    const Cfg cfgs[] = {{ShiftingMethod::PPST, KernelType::CUBIC_SPLINE, EosType::TAIT, 3, 1, 0},
                        {ShiftingMethod::XSPH, KernelType::QUINTIC_SPLINE, EosType::ISOTHERMAL, 3, 1, 0.09},
                        {ShiftingMethod::PPST_XSPH, KernelType::WENDLAND, EosType::TAIT, 0.01, 0.005, 0},
                        {ShiftingMethod::DIFFUSION, KernelType::CUBIC_SPLINE, EosType::ISOTHERMAL, 3, 1, 0.09},
                        {ShiftingMethod::DIFFUSION_XSPH, KernelType::QUADRATIC, EosType::TAIT, 3, 1, 0}};
    const double d0 = 0.02;
    std::vector<Real3> pos;
    std::vector<double> code;
    for (int k = 0; k < 3; ++k)
        for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i) {
                pos.push_back(mR3((i + 0.5) * d0 + rnd.in(-0.15, 0.15) * d0, (j + 0.5) * d0 + rnd.in(-0.15, 0.15) * d0, (k + 0.5) * d0 + rnd.in(-0.15, 0.15) * d0));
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
            code.push_back(1 + k % 3);
        }
    // An isolated fluid marker and a pair of coincident fluid markers.
    pos.push_back(mR3(1, 1, 1));
    code.push_back(-1);
    pos.push_back(mR3(0.5, 0.5, 0.5));
    code.push_back(-1);
    pos.push_back(mR3(0.5, 0.5, 0.5));
    code.push_back(-1);
    // A ghost and a helper marker inside the fluid: fluid, but not SPH particles.
    pos.push_back(mR3(2.1 * d0, 1.9 * d0, 2.05 * d0));
    code.push_back(-2);
    pos.push_back(mR3(1.05 * d0, 2.1 * d0, 1.1 * d0));
    code.push_back(-3);
    const int n = int(pos.size());
    std::vector<Real3> vel(n);
    std::vector<Real4> rpm(n);
    std::vector<Real> div(n);
    for (int i = 0; i < n; ++i) {
        vel[i] = mR3(rnd.in(-0.5, 0.5), rnd.in(-0.5, 0.5), rnd.in(-0.5, 0.5));
        rpm[i] = mR4(1000 * (1 + rnd.in(-0.01, 0.01)), rnd.in(500, 3000), 0, code[i]);
        div[i] = rnd.in(1.5, 3.4);
    }
    vel[5] = mR3(0, 0, 0);  // a fluid marker at rest: PPST and diffusion vanish
    div[6] = 2.0;           // exactly at the lower anchor of the taper
    int id = 0;
    for (const Cfg& c : cfgs) {
        paramsD.kernel_type = c.kernel;
        paramsD.eos_type = c.eos;
        paramsD.h = 0.024;
        paramsD.ooh = Real(1) / paramsD.h;
        paramsD.h_multiplier = c.kernel == KernelType::QUINTIC_SPLINE ? 3 : 2;
        paramsD.d0 = d0;
        paramsD.rho0 = 1000;
        paramsD.markerMass = paramsD.rho0 * d0 * d0 * d0;
        paramsD.Cs = 30;
        paramsD.base_pressure = 0;
        paramsD.epsMinMarkersDis = 0.01;
        paramsD.shifting_xsph_eps = 0.5;
        paramsD.shifting_ppst_push = c.push;
        paramsD.shifting_ppst_pull = c.pull;
        paramsD.shifting_diffusion_A = 1;
        paramsD.shifting_diffusion_AFSM = 2.9;
        paramsD.shifting_diffusion_AFST = 2;
        paramsD.dT = 1e-4;
        paramsD.x_periodic = c.px > 0;
        paramsD.y_periodic = paramsD.z_periodic = false;
        paramsD.boxDims = mR3(c.px, 0, 0);
        paramsD.worldOrigin = mR3(-1, -1, -1);
        paramsD.cellSize = mR3(0.05, 0.05, 0.05);
        row(60, {double(id), double(int(c.method)), double(int(c.kernel)), paramsD.h, paramsD.h_multiplier, d0, paramsD.markerMass, paramsD.epsMinMarkersDis,
                 paramsD.shifting_xsph_eps, c.push, c.pull, paramsD.shifting_diffusion_A, paramsD.shifting_diffusion_AFSM, paramsD.shifting_diffusion_AFST, paramsD.dT,
                 paramsD.rho0, double(int(c.eos)), paramsD.Cs, c.px, 0, 0});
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
            row(61, {double(id), double(i), pos[i].x, pos[i].y, pos[i].z, vel[i].x, vel[i].y, vel[i].z, rpm[i].x, rpm[i].y, rpm[i].z, rpm[i].w, div[i]});
        bool err = false;
        blockDim.x = 1;
        std::vector<Real3> out(n, mR3(0));
        switch (c.method) {
            case ShiftingMethod::PPST: shift<ShiftingMethod::PPST>(out, posRad, vel, rpm, start, list, div, &err); break;
            case ShiftingMethod::XSPH: shift<ShiftingMethod::XSPH>(out, posRad, vel, rpm, start, list, div, &err); break;
            case ShiftingMethod::PPST_XSPH: shift<ShiftingMethod::PPST_XSPH>(out, posRad, vel, rpm, start, list, div, &err); break;
            case ShiftingMethod::DIFFUSION: shift<ShiftingMethod::DIFFUSION>(out, posRad, vel, rpm, start, list, div, &err); break;
            default: shift<ShiftingMethod::DIFFUSION_XSPH>(out, posRad, vel, rpm, start, list, div, &err); break;
        }
        for (int i = 0; i < n; ++i) row(62, {double(id), double(i), out[i].x, out[i].y, out[i].z});
        std::vector<Real4> rho0 = rpm, rho1 = rpm;
        for (int i = 0; i < n; ++i) {
            blockIdx.x = i;
            std::vector<Real4> old0 = rpm, old1 = rpm;
            calcRho_kernel(posRad.data(), rho0.data(), old0.data(), start.data(), list.data(), uint(n), 0);
            calcRho_kernel(posRad.data(), rho1.data(), old1.data(), start.data(), list.data(), uint(n), 1);
        }
        for (int i = 0; i < n; ++i) row(63, {double(id), double(i), rho0[i].x, rho1[i].x});
        if (c.px == 0) {
            paramsD.gridSize = int3{60, 60, 60};
            std::vector<std::vector<int>> cells(60 * 60 * 60);
            for (int i = 0; i < n; ++i) cells[calcGridHash(calcGridPos(pos[i]))].push_back(i);
            std::vector<uint> cellStart(cells.size(), 0xffffffff), cellEnd(cells.size(), 0), order;
            for (size_t k = 0; k < cells.size(); ++k) {
                if (cells[k].empty()) continue;
                cellStart[k] = uint(order.size());
                for (int i : cells[k]) order.push_back(uint(i));
                cellEnd[k] = uint(order.size());
            }
            std::vector<Real4> sp(n), sr(n), dummy(n);
            std::vector<Real3> sv(n);
            for (int k = 0; k < n; ++k) { sp[k] = posRad[order[k]]; sr[k] = rpm[order[k]]; sv[k] = vel[order[k]]; }
            countersD.numAllMarkers = n;
            std::vector<double> sum(n), volume(n);
            for (int k = 0; k < n; ++k) {
                blockIdx.x = k;
                ReCalcDensityD_F1(dummy.data(), sp.data(), sv.data(), sr.data(), order.data(), cellStart.data(), cellEnd.data());
                Real a = 0, b = 0;
                const int3 g = calcGridPos(mR3(sp[k]));
                for (int z = -1; z <= 1; z++)
                    for (int y = -1; y <= 1; y++)
                        for (int x = -1; x <= 1; x++)
                            collideCellDensityReInit(a, b, int3{g.x + x, g.y + y, g.z + z}, k, mR3(sp[k]), sp.data(), sv.data(), sr.data(), cellStart.data(), cellEnd.data());
                sum[order[k]] = dummy[k].x;
                volume[order[k]] = b;
            }
            for (int i = 0; i < n; ++i) row(64, {double(id), double(i), sum[i], volume[i]});
        }
        ++id;
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
sph_host_run sph-shifting.csv
