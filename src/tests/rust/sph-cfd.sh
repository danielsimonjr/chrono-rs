#!/usr/bin/env bash
# bash sph-cfd.sh BUILD OUT
# Reference values of the fluid (CFD) right-hand side of chrono_fsi/sph. The generator compiles the REAL upstream code
# on the host, unchanged, with the 64-bit Real (CHRONO_SPH_USE_DOUBLE):
#   SphForceWCSPH.cu (cut out with sed): calc_G_Matrix, calc_A_Matrix, calc_L_Matrix, GradientOperator,
#                              LaplacianOperator, CfdCalcDvDt_D and the kernel CfdCalcRHS_D
#   SphExactLinearSolvers.cuh (included): inv6xdelta_mn
#   SphGeneral.cuh (included): W3h, GradW3h, Distance
# Each kernel runs once per marker with blockIdx set by the loop.
# Rows (first field is the tag):
#  50 cfg, kernel, viscosity(0 LAMINAR,1 UNILATERAL), delta_sph, consistent gradient, consistent laplacian, h, h_mult,
#     mass, volume0, rho0, mu0, Cs, delta, eps, art_visc, fs_thresh, g(3), body(3), periods(3)
#  51 cfg, i, pos(3), vel(3), rhoPresMu(4)                                          input state of marker i
#     The neighbor list of marker i is i, then every other marker j with |Distance(x_i, x_j)|^2 < (h_mult h)^2 in index order.
#  52 cfg, i, derivVelRho(4), free surface, nabla_r, courant dt, acceleration dt      CfdCalcRHS_D (dt 0 if not fluid,
#     acceleration dt -1 where the C++ value is infinite: a fluid marker without acceleration)
#  53 cfg, i, G(9), L finite, L(9)   calc_G_Matrix, then calc_A_Matrix and calc_L_Matrix (only configurations with both
#     flags). Where inv6xdelta_mn divides zero by zero (a column of zeros), L is NaN: the flag is 0 and the nine values are printed as 0.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
{
sph_host_prologue
echo '#include "chrono_fsi/sph/math/SphExactLinearSolvers.cuh"'
echo 'namespace chrono { namespace fsi { namespace sph {'
for k in calc_G_Matrix calc_A_Matrix calc_L_Matrix; do
    sed -n "/^__device__ __inline__ void $k(/,/^}/p" "$sph/SphForceWCSPH.cu"
done
sed -n '/^__device__ inline Real3 GradientOperator(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__device__ inline Real4 LaplacianOperator(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__device__ inline Real4$/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__global__ void CfdCalcRHS_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
echo '}}}'
sph_host_epilogue
cat <<'CPP'
struct Cfg { KernelType kernel; ViscosityMethod visc; bool delta, grad, lap; double px; Real3 g, body; double mass; };
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    Lcg rnd(4242);
    // The mass factors of the third and fourth case move det L of some markers above 1.1 and below 0.9.
    const Cfg cfgs[] = {
        {KernelType::CUBIC_SPLINE, ViscosityMethod::LAMINAR, false, false, false, 0, mR3(0, 0, -9.81), mR3(0.5, 0, 0), 1},
        {KernelType::QUINTIC_SPLINE, ViscosityMethod::ARTIFICIAL_UNILATERAL, true, false, false, 0.09, mR3(0, 0, -9.81), mR3(0, 0, 0), 1},
        {KernelType::WENDLAND, ViscosityMethod::LAMINAR, true, true, true, 0, mR3(0, 0, -9.81), mR3(0, 0.3, 0), 0.995},
        {KernelType::CUBIC_SPLINE, ViscosityMethod::ARTIFICIAL_UNILATERAL, false, true, true, 0.09, mR3(0, 0, 0), mR3(0, 0, 0), 1.02},
        {KernelType::QUADRATIC, ViscosityMethod::LAMINAR, false, true, false, 0, mR3(0, 0, -9.81), mR3(0, 0, 0), 1},
        {KernelType::CUBIC_SPLINE, ViscosityMethod::LAMINAR, true, false, true, 0.09, mR3(0, 0, -9.81), mR3(0, 0, 0), 1}};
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
    // Six fluid markers with five neighbors each: the 6x6 system of inv6xdelta_mn is singular.
    const double cluster[6][3] = {{0, 0, 0}, {0.021, 0.004, -0.003}, {-0.005, 0.019, 0.002}, {0.003, -0.006, 0.02}, {0.013, 0.012, 0.011}, {-0.008, 0.007, 0.014}};
    for (const auto& c : cluster) {
        pos.push_back(mR3(0.3 + c[0], 0.3 + c[1], 0.3 + c[2]));
        code.push_back(-1);
    }
    // A dense sheet in the plane z = 0.7: its kernel sum passes the test of the corrected rates, but L does not exist.
    for (int j = 0; j < 3; ++j)
        for (int i = 0; i < 3; ++i) {
            pos.push_back(mR3(0.7 + 0.007 * i, 0.7 + 0.008 * j, 0.7));
            code.push_back(-1);
        }
    const int n = int(pos.size());
    std::vector<Real3> vel(n);
    std::vector<Real4> rpm(n);
    for (int i = 0; i < n; ++i) {
        vel[i] = mR3(rnd.in(-0.5, 0.5), rnd.in(-0.5, 0.5), rnd.in(-0.5, 0.5));
        rpm[i] = mR4(1000 * (1 + rnd.in(-0.01, 0.01)), rnd.in(500, 3000), 0, code[i]);
    }
    int id = 0;
    for (const Cfg& c : cfgs) {
        paramsD.kernel_type = c.kernel;
        paramsD.viscosity_method = c.visc;
        paramsD.use_delta_sph = c.delta;
        paramsD.use_consistent_gradient_discretization = c.grad;
        paramsD.use_consistent_laplacian_discretization = c.lap;
        paramsD.h = 0.024;
        paramsD.ooh = Real(1) / paramsD.h;
        paramsD.h_multiplier = c.kernel == KernelType::QUINTIC_SPLINE ? 3 : 2;
        paramsD.rho0 = 1000;
        paramsD.volume0 = d0 * d0 * d0;
        paramsD.markerMass = c.mass * paramsD.rho0 * paramsD.volume0;
        paramsD.mu0 = 0.5;
        paramsD.Cs = 30;
        paramsD.density_delta = 0.1;
        paramsD.epsMinMarkersDis = 0.01;
        paramsD.artificial_viscosity = 0.05;
        paramsD.free_surface_threshold = 2.4;
        paramsD.gravity = c.g;
        paramsD.bodyForce3 = c.body;
        paramsD.x_periodic = c.px > 0;
        paramsD.y_periodic = paramsD.z_periodic = false;
        paramsD.boxDims = mR3(c.px, 0, 0);
        paramsD.worldOrigin = mR3(-1, -1, -1);
        paramsD.cellSize = mR3(0.05, 0.05, 0.05);
        row(50, {double(id), double(int(c.kernel)), double(int(c.visc)), double(c.delta), double(c.grad), double(c.lap), paramsD.h, paramsD.h_multiplier, paramsD.markerMass,
                 paramsD.volume0, paramsD.rho0, paramsD.mu0, paramsD.Cs, paramsD.density_delta, paramsD.epsMinMarkersDis, paramsD.artificial_viscosity,
                 paramsD.free_surface_threshold, c.g.x, c.g.y, c.g.z, c.body.x, c.body.y, c.body.z, c.px, 0, 0});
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
        for (int i = 0; i < n; ++i) row(51, {double(id), double(i), pos[i].x, pos[i].y, pos[i].z, vel[i].x, vel[i].y, vel[i].z, rpm[i].x, rpm[i].y, rpm[i].z, rpm[i].w});
        bool err = false;
        blockDim.x = 1;
        std::vector<Real4> deriv(n, mR4(0));
        std::vector<uint> fs(n, 0);
        std::vector<Real> div(n, 0), cdt(n, 0), adt(n, 0);
        for (int i = 0; i < n; ++i) {
            blockIdx.x = i;
            CfdCalcRHS_D(deriv.data(), posRad.data(), vel.data(), rpm.data(), start.data(), list.data(), uint(n), fs.data(), div.data(), cdt.data(), adt.data(), &err);
            row(52, {double(id), double(i), deriv[i].x, deriv[i].y, deriv[i].z, deriv[i].w, double(fs[i]), div[i], cdt[i], std::isinf(adt[i]) ? -1.0 : adt[i]});
        }
        if (c.grad && c.lap) {
            for (int i = 0; i < n; ++i) {
                if (rpm[i].w > -0.5 && rpm[i].w < 0.5) continue;
                blockIdx.x = i;
                Real G[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, L[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1}, A[27] = {0};
                calc_G_Matrix(posRad.data(), rpm.data(), G, start.data(), list.data(), uint(n));
                calc_A_Matrix(posRad.data(), rpm.data(), A, G, start.data(), list.data(), uint(n));
                calc_L_Matrix(posRad.data(), rpm.data(), A, L, G, start.data(), list.data(), uint(n));
                bool ok = true;
                for (Real x : L) ok = ok && std::isfinite(x);
                if (!ok) for (Real& x : L) x = 0;
                row(53, {double(id), double(i), G[0], G[1], G[2], G[3], G[4], G[5], G[6], G[7], G[8], double(ok), L[0], L[1], L[2], L[3], L[4], L[5], L[6], L[7], L[8]});
            }
        }
        ++id;
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
sph_host_run sph-cfd.csv
