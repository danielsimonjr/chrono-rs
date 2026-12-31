#!/usr/bin/env bash
# bash sph-dynamics.sh BUILD OUT
# Reference values of the per-marker update kernels of chrono_fsi/sph. The generator compiles the REAL upstream code on
# the host, unchanged, with the 64-bit Real (CHRONO_SPH_USE_DOUBLE):
#   SphFluidDynamics.cu (cut out with sed): inAABB, checkActivityD, UpdateActivityD, PositionEulerStep,
#     PositionMidpointStep, VelocityEulerStep, DensityEulerStep, TauEulerStep (compiled, not run), EulerStep_D,
#     MidpointStep_D, ApplyInletBoundaryX_D, ApplyPeriodicBoundaryX_D, ApplyPeriodicBoundaryY_D, ApplyPeriodicBoundaryZ_D
#   SphDataManager.cuh (cut out with sed): struct ActiveDomain
#   SphGeneral.cuh (included): Eos
# The host has no countersD (SphGeneral.cuh declares it for device compilers only): a stand-in with the four counts
# that the kernels read takes its place. Each kernel runs once per marker with blockIdx set by the loop, on a copy of
# the input state.
# Rows (first field is the tag):
#  70 cfg, eos(0 Tait,1 isothermal), rho0, Cs, base pressure, dT, free flow duration, time, has_ad, periodic(3),
#     origin(3), dims(3), cMin(3), cMax(3), delta pressure(3), V_in.x, x_in
#  71 kind(0 body,1 1-D node,2 2-D node), inverted, a_min(3), a_max(3), e_min(3), e_max(3)     the active domains
#  72 cfg, i, pos(3), vel(3), rhoPresMu(4), xsph velocity(3), derivVelRho(4), activity      input state of marker i
#  73 cfg, i, activity, extended activity, vel(3)          UpdateActivityD
#  74 cfg, i, pos(3), vel(3), rho, p                        EulerStep_D       75 the same for MidpointStep_D
#  76 cfg, i, pos(3), vel(3), p                             ApplyInletBoundaryX_D
#  77 cfg, i, pos(3), p   ApplyPeriodicBoundaryX_D          78 Y      79 Z
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
{
sph_host_prologue
echo 'namespace chrono { namespace fsi { namespace sph {'
sed -n '/^struct ActiveDomain {/,/^};/p' "$sph/SphDataManager.cuh"
echo 'struct { size_t numFsiBodies, numFsiNodes1D, numFsiNodes2D, numAllMarkers; } countersD;'
sed -n '/^__device__ int32_t inAABB(/,/^}/p' "$sph/SphFluidDynamics.cu"
sed -n '/^__device__ void checkActivityD(/,/^}/p' "$sph/SphFluidDynamics.cu"
sed -n '/^__device__ static unsigned int domainGuardPrintCountD/p' "$sph/SphFluidDynamics.cu"
echo 'static unsigned int atomicAdd(unsigned int* address, unsigned int value) { unsigned int old = *address; *address += value; return old; }'
sed -n '/^__global__ void UpdateActivityD(/,/^}/p' "$sph/SphFluidDynamics.cu"
for f in PositionEulerStep PositionMidpointStep VelocityEulerStep DensityEulerStep TauEulerStep; do
    sed -n "/^__device__ void $f(/,/^}/p" "$sph/SphFluidDynamics.cu"
done
for k in EulerStep_D MidpointStep_D ApplyInletBoundaryX_D ApplyPeriodicBoundaryX_D ApplyPeriodicBoundaryY_D ApplyPeriodicBoundaryZ_D; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphFluidDynamics.cu"
done
echo '}}}'
sph_host_epilogue
cat <<'CPP'
struct Cfg { EosType eos; double base, time; bool has_ad, px, py, pz; double x_in; };
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    Lcg rnd(2718);
    const int n = 60;
    std::vector<Real4> pos(n), rpm(n), deriv(n);
    std::vector<Real3> vel(n), xsph(n);
    std::vector<int32_t> act(n);
    for (int i = 0; i < n; ++i) {
        pos[i] = mR4(rnd.in(-0.15, 1.15), rnd.in(-0.15, 1.15), rnd.in(-0.15, 1.15), 0.012);
        vel[i] = mR3(rnd.in(-1, 1), rnd.in(-1, 1), rnd.in(-1, 1));
        const double code = i % 6 == 4 ? 0 : (i % 6 == 5 ? 1 : (i % 12 == 3 ? -2 : -1));
        rpm[i] = mR4(1000 * (1 + rnd.in(-0.02, 0.02)), rnd.in(-500, 3000), 0, code);
        xsph[i] = mR3(rnd.in(-0.05, 0.05), rnd.in(-0.05, 0.05), rnd.in(-0.05, 0.05));
        deriv[i] = mR4(rnd.in(-20, 20), rnd.in(-20, 20), rnd.in(-20, 20), rnd.in(-3000, 3000));
        act[i] = i % 5 == 3 ? 0 : (i % 7 == 2 ? -1 : 1);
    }
    // A marker exactly on a domain face and one exactly on an active box corner.
    pos[0] = mR4(1, 0.5, 0.5, 0.012);
    pos[1] = mR4(0.2, 0.2, 0.2, 0.012);
    const int nb = 3, n1 = 2, n2 = 1;
    std::vector<ActiveDomain> ad(nb + n1 + n2);
    for (size_t k = 0; k < ad.size(); ++k) {
        const Real3 c = mR3(rnd.in(0.1, 0.9), rnd.in(0.1, 0.9), rnd.in(0.1, 0.9));
        const double a = rnd.in(0.1, 0.3), e = a + rnd.in(0.02, 0.1);
        ad[k].inverted = k == 1;
        ad[k].a_min = c - mR3(a, a, a);
        ad[k].a_max = c + mR3(a, a, a);
        ad[k].e_min = c - mR3(e, e, e);
        ad[k].e_max = c + mR3(e, e, e);
    }
    ad[0].a_min = mR3(0.2, 0.2, 0.2);
    for (size_t k = 0; k < ad.size(); ++k) {
        const double kind = k < nb ? 0 : (k < nb + n1 ? 1 : 2);
        row(71, {kind, double(ad[k].inverted), ad[k].a_min.x, ad[k].a_min.y, ad[k].a_min.z, ad[k].a_max.x, ad[k].a_max.y, ad[k].a_max.z,
                 ad[k].e_min.x, ad[k].e_min.y, ad[k].e_min.z, ad[k].e_max.x, ad[k].e_max.y, ad[k].e_max.z});
    }
    countersD.numFsiBodies = nb;
    countersD.numFsiNodes1D = n1;
    countersD.numFsiNodes2D = n2;
    countersD.numAllMarkers = n;
    const Cfg cfgs[] = {{EosType::TAIT, 0, 1.0, true, false, false, false, 0.2},
                        {EosType::ISOTHERMAL, 0, 0.1, true, true, false, true, -0.5},
                        {EosType::TAIT, 101325, 1.0, false, false, true, false, -2}};
    int id = 0;
    blockDim.x = 1;
    for (const Cfg& c : cfgs) {
        paramsD.physics_problem = PhysicsProblem::CFD;
        paramsD.eos_type = c.eos;
        paramsD.rho0 = 1000;
        paramsD.Cs = 20;
        paramsD.base_pressure = c.base;
        paramsD.free_flow_duration = 0.5;
        paramsD.x_periodic = c.px;
        paramsD.y_periodic = c.py;
        paramsD.z_periodic = c.pz;
        paramsD.worldOrigin = mR3(0, 0, 0);
        paramsD.boxDims = mR3(1, 1, 1);
        paramsD.cMin = mR3(0, 0, 0);
        paramsD.cMax = mR3(1, 1, 1);
        paramsD.delta_pressure = mR3(5, 6, 7);
        paramsD.V_in = mR3(0.3, 0, 0);
        paramsD.x_in = c.x_in;  // the kernel keeps the pressure of the markers below -x_in
        const double dT = 1e-3;
        row(70, {double(id), double(int(c.eos)), paramsD.rho0, paramsD.Cs, c.base, dT, paramsD.free_flow_duration, c.time, double(c.has_ad), double(c.px), double(c.py),
                 double(c.pz), 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1, 1, 5, 6, 7, 0.3, c.x_in});
        for (int i = 0; i < n; ++i)
            row(72, {double(id), double(i), pos[i].x, pos[i].y, pos[i].z, vel[i].x, vel[i].y, vel[i].z, rpm[i].x, rpm[i].y, rpm[i].z, rpm[i].w, xsph[i].x, xsph[i].y,
                     xsph[i].z, deriv[i].x, deriv[i].y, deriv[i].z, deriv[i].w, double(act[i])});
        bool err = false;
        {
            std::vector<Real3> v = vel;
            std::vector<int32_t> a(n), e(n);
            for (int i = 0; i < n; ++i) {
                blockIdx.x = i;
                UpdateActivityD(pos.data(), v.data(), nullptr, nullptr, nullptr, c.has_ad, ad.data(), ad.data() + nb, ad.data() + nb + n1, a.data(), e.data(), rpm.data(), c.time);
            }
            for (int i = 0; i < n; ++i) row(73, {double(id), double(i), double(a[i]), double(e[i]), v[i].x, v[i].y, v[i].z});
        }
        for (int tag : {74, 75}) {
            std::vector<Real4> p = pos, r = rpm;
            std::vector<Real3> v = vel, t1(n), t2(n), t3(n), d1(n), d2(n);
            std::vector<uint> fs(n, 0);
            for (int i = 0; i < n; ++i) {
                blockIdx.x = i;
                if (tag == 74)
                    EulerStep_D(p.data(), v.data(), r.data(), t1.data(), t2.data(), t3.data(), xsph.data(), deriv.data(), d1.data(), d2.data(), fs.data(), act.data(), uint(n), dT, &err);
                else
                    MidpointStep_D(p.data(), v.data(), r.data(), t1.data(), t2.data(), t3.data(), xsph.data(), deriv.data(), d1.data(), d2.data(), fs.data(), act.data(), uint(n), dT, &err);
            }
            for (int i = 0; i < n; ++i) row(tag, {double(id), double(i), p[i].x, p[i].y, p[i].z, v[i].x, v[i].y, v[i].z, r[i].x, r[i].y});
        }
        {
            std::vector<Real4> p = pos, r = rpm;
            std::vector<Real3> v = vel;
            for (int i = 0; i < n; ++i) { blockIdx.x = i; ApplyInletBoundaryX_D(p.data(), v.data(), r.data(), uint(n)); }
            for (int i = 0; i < n; ++i) row(76, {double(id), double(i), p[i].x, p[i].y, p[i].z, v[i].x, v[i].y, v[i].z, r[i].y});
        }
        for (int tag : {77, 78, 79}) {
            std::vector<Real4> p = pos, r = rpm;
            for (int i = 0; i < n; ++i) {
                blockIdx.x = i;
                if (tag == 77) ApplyPeriodicBoundaryX_D(p.data(), r.data(), uint(n));
                if (tag == 78) ApplyPeriodicBoundaryY_D(p.data(), r.data(), uint(n));
                if (tag == 79) ApplyPeriodicBoundaryZ_D(p.data(), r.data(), uint(n));
            }
            for (int i = 0; i < n; ++i) row(tag, {double(id), double(i), p[i].x, p[i].y, p[i].z, r[i].y});
        }
        ++id;
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
sph_host_run sph-dynamics.csv
