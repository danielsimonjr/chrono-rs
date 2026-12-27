#!/usr/bin/env bash
# bash sph-parts.sh BUILD OUT   (shared Chrono_core build)
# Reference of single functions of the SPH solver of Chrono::FSI, each called on its own: the kernels of the implicit step
# (SphGeneral.cu, SphForceISPH.cu) with those that no compiled step launches, the pair operators and the unused helpers
# of SphForceWCSPH.cu, and the copies between the original and the sorted arrays (SphCollisionSystem.cu,
# SphFluidDynamics.cu). The functions are cut out of the REAL sources with sed and compiled unchanged with the 64-bit Real
# (see sph-host.sh); each __global__ kernel runs once per marker in index order. calc_A_tensor stores 27 values at a
# stride of 9 (SphGeneral.cu:123): the driver hands it the tensor array shifted by 18 per marker, so that each marker writes
# its own 27 values, where calc_L_tensor reads them.
# Rows (c the scene, i a marker, n an entry of the neighbor lists; the list of marker i is i, then every other marker j
# with |Distance(x_i, x_j)| < h_mult h in index order):
#  70 c, kernel, h, h_mult, d0_mult, rho0, marker mass, eps, period x, dt, omega, HB k, n, tau0, mu_max
#  71 c, i, pos(3), vel(3), rho, p, mu, code, tau diag(3), tau off(3), predicted velocity(3), b3(3), b1
#  72 c, i, rho, volume              calcRho_kernel (a ghost marker keeps rho and the initial volume 1e-3)
#  73 c, n, A_G(3), A_L, A_f         Function_Gradient_Laplacian_Operator, conservative form
#  92 c, form, n, finite, A_G(3), A_L       the other forms of Function_Gradient_Laplacian_Operator, for the lists of every
#     third marker: 1 to 3 conservative with gradient_type and laplacian_type (1, 1), (2, 2) and (3, 0), 4 not conservative
#     with the tensors of rows 74 and 76; zeros where a value is not finite
#  74 c, i, G(9), normal(3)          calcNormalizedRho_Gi_fillInMatrixIndices, not for ghost markers
#  75 c, i, A(27)                    calc_A_tensor
#  76 c, i, finite, L(6)             calc_L_tensor, fluid particles (six zeros where the C++ gives NaN)
#  77 c, i, mu, mu of the non-Newtonian model, strain rate, stress norm      Viscosity_correction
#  78 c, i, rho, p, mu, written, vis_vel(3), XSPH(3)     UpdateDensity (written 0 where vis_vel is left alone)
#  79 c, i, p_old, vel(3)            Initialize_Variables from p_old = -7
#  80 c, i, V(3), q, res V, res q    two sweeps of Jacobi_SOR_Iter and Update_AND_Calc_Res from zero with the matrix 5 on
#     the diagonal and (j mod 3 - 1) / 10 in column j, relaxed by omega; res of the second sweep
#  81 c, mean of b1, least pressure (Real4_y_min, real_min from 1e9), sum of Real4_x (real_sum)
#  82 c, i, b1 minus its mean (my_Functor), p minus the least pressure (my_Functor_real4y)
#  83 kernel, h, mass, G(9), L(9) (32-bit values), separation(3), f_A, f_B, rho_B, GradientOperator(3), LaplacianOperator(4)
#  84 kernel, viscosity, delta, h, mass, Cs, density delta, eps, artificial viscosity, d0, separation(3), A and B: vel(3),
#     rho, p, code, tau diag(3), tau off(3); CrmCalcDvDt_D(4), max_vel_diff
#  85 a, b, c, d, CubicSolve(3)
#  86 row 1(3), row 2(3), CubicEigen(3)
#  87 p, separation(3), box(3), pressure drop(3), p after modifyPressure
#  88 problem (0 CFD, 1 CRM), k, original index, pos(3), vel(3), rho, p, mu, code, tau diag(3), tau off(3), pcEvSv(3),
#     activity      reorderDataD of scene 0 in the order of row 90 (pcEvSv = (i, 2 i, 3 i), activity i mod 3)
#  89 group, i, pos(3), vel(3), rho, p, mu, code, tau diag(3), tau off(3), derivVelRho(4), sr_tau_I_mu_i(4)
#     CopySortedToOriginalISPH_D of all but the last five sorted markers of scene 0 into arrays of -1; the sorted arrays
#     hold twice the values of row 71, derivVelRho = (k, k+1, k+2, k+3), sr_tau_I_mu_i = -derivVelRho
#  90 k, original index, indexOfIndex, identityOfIndex, fluid, walls       calIndexOfIndex
#  91 kind (0 wall, 1 body, 2 segment, 3 triangle), values(18), V(3), acceleration(3), local position or element coordinates(3)     BCE_Vel_Acc; values of a body:
#     quaternion(4), velocity(3), acceleration(3), angular velocity(3), angular acceleration(3), 0, 0; of a mesh: node
#     velocities(9), node accelerations(9)
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
wcsph="$sph/SphForceWCSPH.cu" isph="$sph/SphForceISPH.cu" general="$sph/SphGeneral.cu"
{
sph_host_prologue
cat <<'CPP'
#include <memory>
#include "chrono_fsi/sph/math/SphExactLinearSolvers.cuh"
namespace chrono { namespace fsi { namespace sph {
// SphGeneral.cuh declares countersD for device compilers only: a stand-in with the counts that the kernels read.
static struct { size_t numAllMarkers, numFluidMarkers, numBoundaryMarkers, numMesh1DMarkers; } countersD;
CPP
for k in calc_A_tensor; do sed -n "/^__global__ void\$/{N;/$k(/!d;:a;N;/\n}\$/!ba;p}" "$general"; done
for k in calc_L_tensor calcRho_kernel calcNormalizedRho_Gi_fillInMatrixIndices Function_Gradient_Laplacian_Operator Jacobi_SOR_Iter \
    Update_AND_Calc_Res Initialize_Variables UpdateDensity; do
    sed -n "/^__global__ void $k(/,/^}/p" "$general"
done
for s in real_min real_sum my_Functor my_Functor_real4y; do sed -n "/^struct $s {/,/^};/p" "$isph"; done
for s in Real4_x Real4_y_min; do sed -n "/^struct $s {/,/^};/p" "$sph/SphForce.cuh"; done
sed -n '/^__device__ void BCE_Vel_Acc(/,/^}/p' "$isph"
sed -n '/^__global__ void Viscosity_correction(/,/^}/p' "$isph"
sed -n '/^__global__ void calIndexOfIndex(/,/^}/p; /^__device__ __inline__ void modifyPressure(/,/^}/p' "$wcsph"
for k in 'Real3 CubicSolve' 'Real3 CubicEigen' 'Real3 GradientOperator' 'Real4 LaplacianOperator' 'Real4 CrmCalcDvDt_D'; do
    sed -n "/^__device__ inline $k(/,/^}/p" "$wcsph"
done
sed -n '/^__global__ void reorderDataD(/,/^}/p' "$sph/SphCollisionSystem.cu"
sed -n '/^__global__ void CopySortedToOriginalISPH_D(/,/^}/p' "$sph/SphFluidDynamics.cu"
echo '}}}'
sph_host_epilogue
cat <<'CPP'
template <class F> static void launch(size_t n, F f) {
    blockDim.x = 1;
    for (size_t i = 0; i < n; i++) { blockIdx.x = unsigned(i); f(); }
}
struct Row {
    std::vector<double> v;
    Row& operator<<(double x) { v.push_back(x); return *this; }
    Row& operator<<(Real3 x) { v.insert(v.end(), {x.x, x.y, x.z}); return *this; }
    Row& operator<<(Real4 x) { v.insert(v.end(), {x.x, x.y, x.z, x.w}); return *this; }
    ~Row() {
        for (size_t i = 0; i < v.size(); i++) csv << (i ? "," : "") << v[i];
        csv << '\n';
    }
};
static Row put(int tag) { Row r; r << tag; return r; }
struct Cfg { KernelType kernel; double h, mult, px; };

int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    Lcg rnd(977);
    auto rv = [&](double a) { double x = rnd.in(-a, a), y = rnd.in(-a, a), z = rnd.in(-a, a); return mR3(x, y, z); };
    paramsD = ChFsiParamsSPH();
    const double d0 = 0.02;
    std::vector<Real3> pos;
    std::vector<double> code;
    for (int k = 0; k < 3; ++k)
        for (int j = 0; j < 3; ++j)
            for (int i = 0; i < 3; ++i) { pos.push_back(mR3((i + 0.5) * d0, (j + 0.5) * d0, (k + 0.5) * d0) + rv(0.1 * d0)); code.push_back(-1); }
    pos.push_back(mR3(1, 1, 1)); code.push_back(-1);  // an isolated particle
    pos.push_back(mR3(0.5, 0.5, 0.5)); code.push_back(-1);  // a pair along one axis: its tensors are singular
    pos.push_back(mR3(0.515, 0.5, 0.5)); code.push_back(-1);
    pos.push_back(mR3(2.1 * d0, 1.4 * d0, 2.05 * d0)); code.push_back(-2);  // a ghost and a helper marker
    pos.push_back(mR3(1.05 * d0, 2.1 * d0, 1.1 * d0)); code.push_back(-3);
    const size_t fluid = pos.size();
    for (int j = 0; j < 4; ++j)
        for (int i = 0; i < 4; ++i) { pos.push_back(mR3(i * d0, j * d0, -0.5 * d0)); code.push_back(0); }
    pos.push_back(mR3(2, 2, 2)); code.push_back(0);  // an isolated wall marker
    const size_t walls = pos.size() - fluid;
    for (int k = 0; k < 6; ++k) { pos.push_back(mR3(3.4 * d0, (0.7 + k % 2) * d0, (0.6 + k / 2) * d0)); code.push_back(1 + k % 3); }
    const size_t n = pos.size();
    countersD.numAllMarkers = n;
    countersD.numFluidMarkers = fluid;
    countersD.numBoundaryMarkers = walls;
    std::vector<Real3> vel(n), td(n), to(n), pred(n), b3(n);
    std::vector<Real4> rpm(n);
    std::vector<Real> b1(n);
    for (size_t i = 0; i < n; ++i) {
        vel[i] = rv(0.5);
        rpm[i] = mR4(1000 * (1 + rnd.in(-0.05, 0.05)), rnd.in(-500, 3000), rnd.in(0.5, 2), code[i]);
        td[i] = rv(800); to[i] = rv(300); pred[i] = rv(1); b3[i] = rv(2);
        b1[i] = rnd.in(-3, 5);
    }
    // At rest with its surroundings: a strain rate below the yield limit.
    vel[27] = vel[28] = vel[29] = mR3(0.1, 0.2, 0.3);
    const Cfg cfgs[] = {{KernelType::CUBIC_SPLINE, 0.024, 2, 0}, {KernelType::QUINTIC_SPLINE, 0.02, 3, 0.09}, {KernelType::WENDLAND, 0.026, 2, 0}};
    int c = 0;
    for (const Cfg& g : cfgs) {
        paramsD.kernel_type = g.kernel;
        paramsD.h = g.h; paramsD.ooh = 1 / g.h; paramsD.h_multiplier = g.mult;
        paramsD.d0_multiplier = g.h / d0;
        paramsD.rho0 = 1000; paramsD.markerMass = 1000 * d0 * d0 * d0;
        paramsD.epsMinMarkersDis = 0.01;
        paramsD.x_periodic = g.px > 0; paramsD.y_periodic = paramsD.z_periodic = false;
        paramsD.boxDims = mR3(g.px, 0, 0);
        paramsD.dT = 1e-3;
        paramsD.PPE_relaxation = 0.7;
        paramsD.Conservative_Form = true; paramsD.gradient_type = 0; paramsD.laplacian_type = 0;
        paramsD.HB_k = 0.8; paramsD.HB_n = 0.6; paramsD.HB_tau0 = 2; paramsD.mu_max = 1.1; paramsD.HB_sr0 = 1;
        put(70) << c << int(g.kernel) << g.h << g.mult << paramsD.d0_multiplier << 1000 << paramsD.markerMass << 0.01 << g.px << 1e-3 << 0.7 << 0.8 << 0.6 << 2 << 1.1;
        for (size_t i = 0; i < n; ++i) put(71) << c << i << pos[i] << vel[i] << rpm[i] << td[i] << to[i] << pred[i] << b3[i] << b1[i];
        std::vector<uint> start(n + 1, 0), list;
        const double R = g.h * g.mult;
        std::vector<Real4> pr(n);
        for (size_t i = 0; i < n; ++i) pr[i] = mR4(pos[i], g.h);
        for (size_t i = 0; i < n; ++i) {
            start[i] = uint(list.size());
            list.push_back(uint(i));
            for (size_t j = 0; j < n; ++j) {
                if (j == i) continue;
                const Real3 dd = Distance(pos[i], pos[j]);
                if (dd.x * dd.x + dd.y * dd.y + dd.z * dd.z < R * R) list.push_back(uint(j));
            }
        }
        start[n] = uint(list.size());
        bool err = false;
        std::vector<Real4> r1 = rpm;
        std::vector<Real> V(n, 1e-3), G(9 * n, 0), L(6 * n, 0), A(27 * n + 27, 0);
        launch(n, [&] { calcRho_kernel(pr.data(), r1.data(), V.data(), list.data(), start.data(), &err); });
        for (size_t i = 0; i < n; ++i) put(72) << c << i << r1[i].x << V[i];
        std::vector<Real3> normal(n, mR3(0));
        launch(n, [&] { calcNormalizedRho_Gi_fillInMatrixIndices(pr.data(), vel.data(), r1.data(), V.data(), G.data(), normal.data(), list.data(), start.data(), &err); });
        for (size_t i = 0; i < n; ++i) {
            if (code[i] == -2) continue;
            Row r = put(74);
            r << c << i;
            for (int k = 0; k < 9; ++k) r << G[9 * i + k];
            r << normal[i];
        }
        launch(n, [&] { calc_A_tensor(A.data() + 18 * blockIdx.x, G.data(), pr.data(), r1.data(), V.data(), list.data(), start.data(), &err); });
        launch(n, [&] { calc_L_tensor(A.data(), L.data(), G.data(), pr.data(), r1.data(), V.data(), list.data(), start.data(), &err); });
        for (size_t i = 0; i < n; ++i) {
            Row r = put(75);
            r << c << i;
            for (int k = 0; k < 27; ++k) r << A[27 * i + k];
        }
        for (size_t i = 0; i < n; ++i) {
            if (code[i] != -1) continue;
            bool ok = true;
            for (int k = 0; k < 6; ++k) ok = ok && std::isfinite(L[6 * i + k]);
            Row r = put(76);
            r << c << i << ok;
            for (int k = 0; k < 6; ++k) r << (ok ? L[6 * i + k] : 0);
        }
        std::vector<Real> AL(list.size(), 0), Af(list.size(), 0);
        std::vector<Real3> AG(list.size(), mR3(0));
        launch(n, [&] { Function_Gradient_Laplacian_Operator(pr.data(), vel.data(), r1.data(), V.data(), G.data(), L.data(), AL.data(), AG.data(), Af.data(), list.data(), start.data(), &err); });
        for (size_t e = 0; e < list.size(); ++e) put(73) << c << e << AG[e] << AL[e] << Af[e];
        for (int form = 1; form < 5; ++form) {
            paramsD.Conservative_Form = form < 4;
            paramsD.gradient_type = form % 4;
            paramsD.laplacian_type = form % 3;
            std::vector<Real> al(list.size(), 0), af(list.size(), 0);
            std::vector<Real3> ag(list.size(), mR3(0));
            launch(n, [&] { Function_Gradient_Laplacian_Operator(pr.data(), vel.data(), r1.data(), V.data(), G.data(), L.data(), al.data(), ag.data(), af.data(), list.data(), start.data(), &err); });
            for (size_t i = 0; i < n; i += 3)
                for (uint e = start[i]; e < start[i + 1]; ++e) {
                    const bool ok = std::isfinite(ag[e].x + ag[e].y + ag[e].z + al[e]);
                    put(92) << c << form << e << ok << (ok ? ag[e] : mR3(0)) << (ok ? al[e] : 0);
                }
        }
        paramsD.Conservative_Form = true; paramsD.gradient_type = 0; paramsD.laplacian_type = 0;
        std::vector<Real4> v0 = rpm, v1 = rpm, sr(n, mR4(0));
        const int4 none = int4{0, 0, 0, 0};
        for (int law = 0; law < 2; ++law) {
            paramsD.non_newtonian = law;
            launch(n, [&] { Viscosity_correction(pr.data(), vel.data(), (law ? v1 : v0).data(), rpm.data(), td.data(), to.data(), sr.data(), AL.data(), AG.data(), Af.data(), V.data(),
                                                 list.data(), start.data(), none, nullptr, n, 1e-3, 0, &err); });
        }
        for (size_t i = 0; i < n; ++i) put(77) << c << i << v0[i].z << v1[i].z << sr[i].x << sr[i].y;
        // UpdateDensity walks the 27 cells around a marker: every marker lies in the middle cell of a 3 x 3 x 3 grid.
        paramsD.gridSize = int3{3, 3, 3};
        paramsD.cellSize = mR3(10, 10, 10);
        paramsD.worldOrigin = mR3(-13, -13, -13);
        paramsD.boxDims = mR3(g.px, 0, 0);
        paramsD.minBounds = int3{0, 0, 0};
        paramsD.maxBounds = int3{2, 2, 2};
        paramsD.x_periodic = g.px > 0;
        std::vector<uint> cs(27, 0), ce(27, 0);
        ce[13] = uint(n);
        const Real3 unset = mR3(12345, 0, 0);
        std::vector<Real4> u;
        std::vector<Real3> vis, xs;
        // One marker at a time on fresh arrays: the kernel changes the density that the later threads read.
        for (size_t i = 0; i < n; ++i) {
            u = rpm; vis.assign(n, unset); xs.assign(n, mR3(0));
            blockDim.x = 1; blockIdx.x = unsigned(i);
            UpdateDensity(vis.data(), xs.data(), vel.data(), pr.data(), u.data(), V.data(), cs.data(), ce.data(), &err);
            const bool w = vis[i].x != unset.x;
            put(78) << c << i << u[i].x << u[i].y << u[i].z << w << (w ? vis[i] : mR3(0)) << xs[i];
        }
        std::vector<Real> p_old(n, -7);
        std::vector<Real3> v2 = vel;
        launch(n, [&] { Initialize_Variables(rpm.data(), p_old.data(), v2.data(), pred.data(), &err); });
        for (size_t i = 0; i < n; ++i) put(79) << c << i << p_old[i] << v2[i];
        std::vector<Real> M(list.size()), qo(n, 0), qn(n, 0), resv(n), resq(n);
        std::vector<Real3> vo(n, mR3(0)), vn(n, mR3(0));
        for (size_t i = 0; i < n; ++i)
            for (uint e = start[i]; e < start[i + 1]; ++e) M[e] = e == start[i] ? 5.0 : (int(list[e] % 3) - 1) / 10.0;
        for (int s = 0; s < 2; ++s) {
            for (int three = 0; three < 2; ++three) {
                launch(n, [&] { Jacobi_SOR_Iter(rpm.data(), M.data(), vo.data(), vn.data(), b3.data(), qo.data(), qn.data(), b1.data(), list.data(), start.data(), three, &err); });
                launch(n, [&] { Update_AND_Calc_Res(rpm.data(), vo.data(), vn.data(), qo.data(), qn.data(), (three ? resv : resq).data(), three, &err); });
            }
        }
        for (size_t i = 0; i < n; ++i) put(80) << c << i << vn[i] << qn[i] << resv[i] << resq[i];
        Real mean = 0, least = 1e9, sum = 0;
        for (size_t i = 0; i < n; ++i) {
            mean = real_sum()(mean, b1[i]);
            least = real_min()(least, Real4_y_min()(rpm[i]));
            sum = real_sum()(sum, Real4_x(paramsD.rho0)(rpm[i]));
        }
        mean /= n;
        put(81) << c << mean << least << sum;
        for (size_t i = 0; i < n; ++i) {
            Real x = b1[i];
            Real4 r = rpm[i];
            my_Functor minus_mean(mean);
            my_Functor_real4y minus_least(least);
            minus_mean(x);
            minus_least(r);
            put(82) << c << i << x << r.y;
        }
        ++c;
    }
    // Pairs.
    const KernelType kernels[] = {KernelType::QUADRATIC, KernelType::CUBIC_SPLINE, KernelType::QUINTIC_SPLINE, KernelType::WENDLAND};
    paramsD.x_periodic = false;
    for (int t = 0; t < 40; ++t) {
        paramsD.kernel_type = kernels[t % 4];
        paramsD.h = rnd.in(0.02, 0.03); paramsD.ooh = 1 / paramsD.h;
        paramsD.markerMass = rnd.in(0.005, 0.01);
        float Gf[9], Lf[9];
        for (int k = 0; k < 9; ++k) { Gf[k] = float(rnd.in(-1, 1) + (k % 4 == 0)); Lf[k] = float(rnd.in(-1, 1) + (k % 4 == 0)); }
        const Real3 r = rv(0.02);
        const double fa = rnd.in(-3, 3), fb = rnd.in(-3, 3), rho = rnd.in(900, 1100);
        const Real4 z = mR4(0), B = mR4(rho, 0, 0, -1);
        Row o = put(83);
        o << int(paramsD.kernel_type) << paramsD.h << paramsD.markerMass;
        for (float x : Gf) o << x;
        for (float x : Lf) o << x;
        o << r << fa << fb << rho << GradientOperator(Gf, r, z, z, fa, fb, z, B) << LaplacianOperator(Gf, Lf, r, z, z, fa, fb, z, B);
    }
    const ViscosityMethod visc[] = {ViscosityMethod::LAMINAR, ViscosityMethod::ARTIFICIAL_UNILATERAL, ViscosityMethod::ARTIFICIAL_BILATERAL};
    for (int t = 0; t < 72; ++t) {
        paramsD.kernel_type = kernels[t % 4];
        paramsD.viscosity_method = visc[t % 3];
        paramsD.use_delta_sph = t % 2;
        paramsD.h = 0.024; paramsD.ooh = 1 / paramsD.h; paramsD.d0 = d0;
        paramsD.markerMass = 0.0136; paramsD.Cs = 12; paramsD.density_delta = 0.1; paramsD.epsMinMarkersDis = 0.01; paramsD.artificial_viscosity = 0.3;
        const double codes[] = {-1, 0, 1, 2};
        const Real3 r = rv(0.02), va = rv(1), vb = rv(1);
        const Real4 A = mR4(rnd.in(1600, 1800), rnd.in(0, 900), 0, codes[t % 5 == 4 ? 1 + t % 3 : 0]), B = mR4(rnd.in(1600, 1800), rnd.in(0, 900), 0, codes[t % 7 == 6 || t % 10 == 9 ? 1 + t % 2 : 0]);
        const Real3 ta = rv(900), oa = rv(300), tb = rv(900), ob = rv(300);
        Real most = 0.01;
        const Real dd = length(r);
        const Real4 out = CrmCalcDvDt_D(1 / W3h(paramsD.kernel_type, d0, paramsD.ooh), W3h(paramsD.kernel_type, dd, paramsD.ooh), GradW3h(paramsD.kernel_type, r, paramsD.ooh), r, dd, 1 / dd,
                                        mR4(0), mR4(0), va, vb, A, B, ta, oa, tb, ob, &most);
        put(84) << t % 4 << t % 3 << t % 2 << paramsD.h << paramsD.markerMass << paramsD.Cs << paramsD.density_delta << paramsD.epsMinMarkersDis << paramsD.artificial_viscosity << d0 << r
                << va << A.x << A.y << A.w << ta << oa << vb << B.x << B.y << B.w << tb << ob << out << most;
    }
    // Cubics from three real roots, with a double root, with complex roots, and the rejected coefficients.
    auto cubic = [&](double a, double b, double cc, double d) { put(85) << a << b << cc << d << CubicSolve(a, b, cc, d); };
    for (int t = 0; t < 40; ++t) {
        const double a = rnd.in(0.5, 3), x = rnd.in(-4, 4), y = rnd.in(-4, 4), z = rnd.in(-4, 4);
        cubic(a, -a * (x + y + z), a * (x * y + y * z + z * x), -a * x * y * z);
    }
    cubic(1, -7, 14, -8); cubic(1, 7, 14, 8);
    cubic(1, -4, 5, -2); cubic(1, 4, 5, 2); cubic(1, -5, 8, -4); cubic(1, 3, 3, 1); cubic(1, -3, 3, -1);
    cubic(1, 1, 1, 1); cubic(2, 0, -8, 1); cubic(2, 1, 0, -1); cubic(2, 1, -4, 0);
    for (int t = 0; t < 20; ++t) {
        const Real3 p = rv(3), q = rv(3);
        put(86) << p << q << CubicEigen(mR4(p, 0.3), mR4(q, -0.2), mR4(rv(3), 0.1));
    }
    paramsD.boxDims = mR3(1, 2, 3);
    paramsD.delta_pressure = mR3(10, 200, 3000);
    for (int t = 0; t < 27; ++t) {
        const Real3 r = mR3((t % 3 - 1) * 0.6, (t / 3 % 3 - 1) * 1.1, (t / 9 - 1) * 1.6);
        Real4 B = mR4(1000, 50, 0, -1);
        modifyPressure(B, r);
        put(87) << 50 << r << paramsD.boxDims << paramsD.delta_pressure << B.y;
    }
    // Copies: the order takes the markers in steps of 7 (coprime to their number).
    std::vector<uint> order(n), index(n), identity(n);
    for (size_t k = 0; k < n; ++k) order[k] = uint((7 * k + 3) % n);
    launch(n, [&] { calIndexOfIndex(index.data(), identity.data(), order.data()); });
    for (size_t k = 0; k < n; ++k) put(90) << k << order[k] << index[k] << identity[k] << fluid << walls;
    std::vector<Real4> pr(n);
    std::vector<Real3> pc(n);
    std::vector<int32_t> act(n);
    for (size_t i = 0; i < n; ++i) { pr[i] = mR4(pos[i], 0.024); pc[i] = mR3(i, 2.0 * i, 3.0 * i); act[i] = int32_t(i % 3); }
    for (int crm = 0; crm < 2; ++crm) {
        paramsD.physics_problem = crm ? PhysicsProblem::CRM : PhysicsProblem::CFD;
        std::vector<Real4> sp(n, mR4(0)), sr(n, mR4(0));
        std::vector<Real3> sv(n, mR3(0)), sd(n, mR3(0)), so(n, mR3(0)), sc(n, mR3(0));
        std::vector<int32_t> sa(n, 0);
        launch(n, [&] { reorderDataD(order.data(), sp.data(), sv.data(), sr.data(), sd.data(), so.data(), sc.data(), sa.data(), pr.data(), vel.data(), rpm.data(), td.data(), to.data(), pc.data(), act.data(), uint(n)); });
        for (size_t k = 0; k < n; ++k) put(88) << crm << k << order[k] << mR3(sp[k]) << sv[k] << sr[k] << sd[k] << so[k] << sc[k] << sa[k];
    }
    for (int g = 0; g < 7; ++g) {
        std::vector<Real4> sp(n), sr(n), dv(n), st(n), op(n, mR4(-1)), orr(n, mR4(-1)), od(n, mR4(-1)), os(n, mR4(-1));
        std::vector<Real3> sv(n), sd(n), so(n), ov(n, mR3(-1)), ot(n, mR3(-1)), oo(n, mR3(-1));
        for (size_t k = 0; k < n; ++k) {
            const uint i = order[k];
            sp[k] = mR4(2 * pos[i], 0.024); sv[k] = 2 * vel[i]; sr[k] = mR4(2 * rpm[i].x, 2 * rpm[i].y, 2 * rpm[i].z, rpm[i].w); sd[k] = 2 * td[i]; so[k] = 2 * to[i];
            dv[k] = mR4(k, k + 1, k + 2, k + 3); st[k] = mR4(-double(k), -double(k + 1), -double(k + 2), -double(k + 3));
        }
        launch(n, [&] { CopySortedToOriginalISPH_D(MarkerGroupImpl(g), sp.data(), sv.data(), sr.data(), sd.data(), so.data(), dv.data(), st.data(), uint(n - 5), op.data(), ov.data(), orr.data(),
                                                   ot.data(), oo.data(), od.data(), os.data(), order.data()); });
        for (size_t i = 0; i < n; ++i) put(89) << g << i << mR3(op[i]) << ov[i] << orr[i] << ot[i] << oo[i] << od[i] << os[i];
    }
    // BCE_Vel_Acc: marker 0 a wall, 1 of a body, 2 on a segment, 3 on a triangle.
    paramsD.Apply_BC_U = false;
    countersD.numMesh1DMarkers = 1;
    uint map[] = {0, 1, 2, 3}, solid[] = {0};
    const int4 portion = int4{0, 1, 2, 4};
    uint2 seg{0, 1};
    uint3 tri{0, 1, 2}, mesh{0, 0, 0};
    for (int t = 0; t < 10; ++t) {
        Real4 q = mR4(rnd.in(-1, 1), rnd.in(-1, 1), rnd.in(-1, 1), rnd.in(-1, 1));
        const double s = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        q = mR4(q.x / s, q.y / s, q.z / s, q.w / s);
        Real3 p = rv(1), v = rv(1), a = rv(5), w = rv(4), al = rv(9), local = rv(0.3);
        Real3 nv[3] = {rv(1), rv(1), rv(1)}, na[3] = {rv(5), rv(5), rv(5)};
        const double l0 = rnd.in(0, 0.5), l1 = rnd.in(0, 0.5);
        Real3 coords = mR3(l0, l1, 0.01);
        for (int kind = 0; kind < 4; ++kind) {
            Real3 acc = mR3(-1), vp = mR3(-1);
            BCE_Vel_Acc(kind, acc, vp, pr.data(), portion, map, &q, &local, &p, &v, &w, &a, &al, solid, nv, na, nv, na, &seg, &mesh, &coords, &tri, &mesh, &coords);
            Row r = put(91);
            r << kind;
            if (kind < 2) r << q << v << a << w << al << 0 << 0;
            else r << nv[0] << nv[1] << nv[2] << na[0] << na[1] << na[2];
            r << vp << acc;
            r << (kind < 2 ? local : coords);
        }
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
sph_host_run sph-parts.csv
