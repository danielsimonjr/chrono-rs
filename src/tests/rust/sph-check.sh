#!/usr/bin/env bash
# bash sph-check.sh BUILD OUT   (shared Chrono_core build)
# Reference of CheckSPHParameters, SetContainerDim, GetContainerDim, the default domain of Initialize and AddBoxSPH. The
# REAL member functions InitParams, CheckSPHParameters, SetContainerDim, GetContainerDim and AddBoxSPH and the lines of
# Initialize that set the default limits are cut out of src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp with sed and compiled
# unchanged in a stand-in class with the real ChFsiParamsSPH.h (64-bit Real) and ChUtilsSamplers.h.
# Rows (texts are written as their byte codes):
#   1 case, problem (0 CFD, 1 CRM), implicit, non-Newtonian, viscosity, mu0, rheology, mcc M, kappa, lambda, v_lambda,
#     cMin, cMax, h, d0 multiplier, kernel, layers, shifting method, xsph eps, ppst push, ppst pull; case 0 is InitParams
#   7 case, column of row 1, kind: that parameter was NaN (0) or infinite (1), written as 0 in row 1; before its row 1
#   2 case, bytes of what()        3 case, bytes of one warning
#   4 container dimensions, h, cMin, cMax of Initialize, GetContainerDim
#   5 case, d0, center, half dimensions, points; then 6 case, x, y, z
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
system="$root/src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp"
cut() { sed -n "/^$1/,/^}/p" "$system"; }
{
sph_host_prologue
cat <<'CPP'
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include "chrono/utils/ChUtilsSamplers.h"
#include "chrono_fsi/sph/ChFsiParamsSPH.h"
using std::cerr;
using std::cout;
using std::endl;
namespace chrono::fsi::sph {
struct ChFsiFluidSystemSPH {
    struct SoilProperties {};
    struct ParticlePropertiesCallback {};
    std::shared_ptr<ChFsiParamsSPH> m_paramsH = std::make_shared<ChFsiParamsSPH>();
    bool m_is_initialized = false;
    std::vector<ChVector3d> particles;
    // SetElasticSPH does not touch the parameters that CheckSPHParameters reads, but for the rheology.
    void SetCrmSPH(const SoilProperties&) { m_paramsH->rheology_model_crm = RheologyCRM::MU_OF_I; m_paramsH->non_newtonian = false; }
    void AddSPHParticle(const ChVector3d& p, std::shared_ptr<ParticlePropertiesCallback>) { particles.push_back(p); }
    void InitParams();
    void CheckSPHParameters();
    void SetContainerDim(const ChVector3d& box_dim);
    ChVector3d GetContainerDim() const;
    void AddBoxSPH(const ChVector3d& boxCenter, const ChVector3d& boxHalfDim, std::shared_ptr<ParticlePropertiesCallback> params_cb);
    void DefaultLimits();
};
CPP
cut 'void ChFsiFluidSystemSPH::InitParams()'
cut 'void ChFsiFluidSystemSPH::CheckSPHParameters()'
cut 'void ChFsiFluidSystemSPH::SetContainerDim('
cut 'ChVector3d ChFsiFluidSystemSPH::GetContainerDim()'
cut 'void ChFsiFluidSystemSPH::AddBoxSPH('
echo 'void ChFsiFluidSystemSPH::DefaultLimits() {'
awk '/^    if \(m_paramsH->use_default_limits\) \{/ {on = 1} on; on && /^    \}/ {exit}' "$system"
echo '}'
echo '}'
sph_host_epilogue
cat <<'CPP'
using chrono::ChVector3d;
static void bytes(int tag, int c, const std::string& s) {
    csv << tag << ',' << c;
    for (unsigned char b : s) csv << ',' << int(b);
    csv << '\n';
}
template <typename F> static void check(int c, F change) {
    ChFsiFluidSystemSPH s;
    s.InitParams();
    auto& p = *s.m_paramsH;
    p.boxDims = mR3(0);
    p.cMin = p.cMax = mR3(0);
    p.mcc_M = p.mcc_kappa = p.mcc_lambda = p.mcc_v_lambda = 0;
    change(p);
    p.boxDims = p.cMax - p.cMin;  // DeriveDomainGridQuantities
    std::vector<double> values{double(c), double(p.physics_problem == PhysicsProblem::CRM), double(p.integration_scheme == IntegrationScheme::IMPLICIT_SPH), double(p.non_newtonian),
            double(int(p.viscosity_method)), p.mu0, double(int(p.rheology_model_crm)), p.mcc_M, p.mcc_kappa, p.mcc_lambda, p.mcc_v_lambda, p.cMin.x, p.cMin.y, p.cMin.z,
            p.cMax.x, p.cMax.y, p.cMax.z, p.h, p.d0_multiplier, double(int(p.kernel_type)), double(p.num_bce_layers), double(int(p.shifting_method)),
            p.shifting_xsph_eps, p.shifting_ppst_push, p.shifting_ppst_pull};
    for (size_t i = 0; i < values.size(); i++)
        if (!std::isfinite(values[i])) {
            row(7, {double(c), double(i + 1), double(std::isinf(values[i]))});
            values[i] = 0;
        }
    csv << 1;
    for (double v : values) csv << ',' << v;
    csv << '\n';
    std::ostringstream text;
    auto* old = std::cerr.rdbuf(text.rdbuf());
    std::string what;
    try {
        s.CheckSPHParameters();
    } catch (const std::exception& e) {
        what = e.what();
    }
    std::cerr.rdbuf(old);
    std::istringstream lines(text.str());
    const std::string head = "WARNING: ";
    for (std::string line; std::getline(lines, line);)
        if (what.empty() && line.rfind(head, 0) == 0) bytes(3, c, line.substr(head.size()));
    if (!what.empty()) bytes(2, c, what);
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    using P = ChFsiParamsSPH;
    const double nan = std::numeric_limits<double>::quiet_NaN(), inf = std::numeric_limits<double>::infinity();
    int c = 0;
    check(c++, [](P&) {});
    auto fluid = [](P& p) { p.physics_problem = PhysicsProblem::CFD; };
    auto mcc = [](P& p, double m, double k, double l, double v) {
        p.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
        p.rheology_model_crm = RheologyCRM::MCC;
        p.mcc_M = m; p.mcc_kappa = k; p.mcc_lambda = l; p.mcc_v_lambda = v;
    };
    check(c++, [](P& p) { p.integration_scheme = IntegrationScheme::IMPLICIT_SPH; });
    check(c++, [](P& p) { p.non_newtonian = true; });
    for (auto v : {ViscosityMethod::LAMINAR, ViscosityMethod::ARTIFICIAL_UNILATERAL, ViscosityMethod::ARTIFICIAL_BILATERAL}) {
        check(c++, [&](P& p) { p.viscosity_method = v; });
        check(c++, [&](P& p) { fluid(p); p.viscosity_method = v; });
        check(c++, [&](P& p) { fluid(p); p.viscosity_method = v; p.integration_scheme = IntegrationScheme::IMPLICIT_SPH; p.non_newtonian = true; p.mu0 = 1; mcc(p, 0, 0, 0, 0); p.viscosity_method = v; });
    }
    for (double mu : {0.0010000001, 0.25, 1e7, -1.}) check(c++, [&](P& p) { p.mu0 = mu; });
    // The Cam-Clay preconditions in their order, and the two arms of the narrow gap.
    const double sets[][4] = {{0.8, 0.01, 0.045, 2.3}, {0, 0.01, 0.045, 2.3}, {-0.5, 0.01, 0.045, 2.3}, {0.8, 0, 0.045, 2.3}, {0.8, -1e-8, 0.045, 2.3}, {0.8, 0.045, 0.01, 2.3},
                              {0.8, 0.01, 0.01, 2.3}, {0.8, 0.01, 0.045, 0}, {0.8, 0.01, 0.045, -1234567.8}, {0, 0, 0, 0}, {-1, 0.01, 0.045, -1}, {0.8, 1e-7, 1e-6, 2.3},
                              {0.8, 0.0449551, 0.045, 2.3}, {0.8, 0.0449549, 0.045, 2.3}, {0.8, 9.999, 10, 2.3}, {nan, 0.01, 0.045, 2.3}, {0.8, inf, nan, 2.3}, {0.8, 0.01, inf, 2.3},
                              {0.8, 0.01, 0.045, nan}};
    for (auto& s : sets) check(c++, [&](P& p) { mcc(p, s[0], s[1], s[2], s[3]); });
    check(c++, [&](P& p) { mcc(p, 0.8, 0.045, 0.01, 2.3); p.rheology_model_crm = RheologyCRM::MU_OF_I; });
    // A domain far from the origin, one side at a time, and just inside the limit 4 L + 20 h.
    for (int side = 0; side < 6; side++)
        for (double beyond : {-1e-6, 1e-6}) check(c++, [&](P& p) {
            fluid(p);
            Real lo[3] = {-0.5, -1, -0.25}, hi[3] = {0.5, 1, 0.25};
            const int k = side % 3;
            const Real length = hi[k] - lo[k], limit = 4 * length + 20 * p.h + beyond;
            if (side < 3) { lo[k] = -limit; hi[k] = -limit + length; } else { hi[k] = limit; lo[k] = limit - length; }
            p.cMin = mR3(lo[0], lo[1], lo[2]);
            p.cMax = mR3(hi[0], hi[1], hi[2]);
        });
    for (auto kernel : {KernelType::QUADRATIC, KernelType::CUBIC_SPLINE, KernelType::QUINTIC_SPLINE, KernelType::WENDLAND})
        for (double m : {0.99, 1., 1.5, 1.51}) check(c++, [&](P& p) { fluid(p); p.kernel_type = kernel; p.d0_multiplier = m; p.h = m * p.d0; });
    for (int n : {0, 2, 3, 4}) check(c++, [&](P& p) { fluid(p); p.num_bce_layers = n; });
    for (auto m : {ShiftingMethod::NONE, ShiftingMethod::PPST, ShiftingMethod::XSPH, ShiftingMethod::PPST_XSPH, ShiftingMethod::DIFFUSION, ShiftingMethod::DIFFUSION_XSPH})
        for (int changed = 0; changed < 5; changed++) check(c++, [&](P& p) {
            fluid(p);
            p.shifting_method = m;
            if (changed == 1 || changed == 4) p.shifting_xsph_eps = 0.25;
            if (changed == 2 || changed == 4) p.shifting_ppst_push = 2;
            if (changed == 3) p.shifting_ppst_pull = 0.5;
        });
    // Everything at once: the order of the warnings.
    check(c++, [&](P& p) {
        mcc(p, 0.8, 0.0449999, 0.045, 2.3);
        p.viscosity_method = ViscosityMethod::ARTIFICIAL_UNILATERAL;
        p.mu0 = 0.5; p.d0_multiplier = 1.6; p.num_bce_layers = 1; p.shifting_ppst_push = 9;
        p.cMin = mR3(100, 0, 0); p.cMax = mR3(101, 1, 1);
    });
    for (auto dim : {ChVector3d(1, 2, 3), ChVector3d(0, 0, 0), ChVector3d(0.3, 0, 1e3)})
        for (double h : {0.012, 0.3}) {
            ChFsiFluidSystemSPH s;
            s.InitParams();
            s.m_paramsH->h = h;
            s.SetContainerDim(dim);
            s.DefaultLimits();
            auto &a = s.m_paramsH->cMin, &b = s.m_paramsH->cMax;
            auto g = s.GetContainerDim();
            row(4, {dim.x(), dim.y(), dim.z(), h, a.x, a.y, a.z, b.x, b.y, b.z, g.x(), g.y(), g.z()});
        }
    c = 0;
    const ChVector3d boxes[][2] = {{{0, 0, 0}, {0.1, 0.1, 0.1}}, {{0.3, -0.2, 0.5}, {0.13, 0.07, 0.24}}, {{0, 0, 0.1}, {0.1, 0.02, 0}}, {{1, 2, 3}, {0, 0, 0}}};
    for (double d0 : {0.05, 0.08})
        for (auto& b : boxes) {
            ChFsiFluidSystemSPH s;
            s.InitParams();
            s.m_paramsH->d0 = d0;
            s.AddBoxSPH(b[0], b[1], nullptr);
            row(5, {double(c), d0, b[0].x(), b[0].y(), b[0].z(), b[1].x(), b[1].y(), b[1].z(), double(s.particles.size())});
            for (auto& p : s.particles) row(6, {double(c), p.x(), p.y(), p.z()});
            c++;
        }
}
CPP
} > "$tmp/check.cpp"
"$compiler" -std=c++17 -O2 -I"$tmp/shim" -I"$root/src" -I"$build" -I"$eigen" -isystem "$root/src/chrono_thirdparty" "$tmp/check.cpp" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/check"
"$tmp/check" "$out/sph-check.csv"
