#!/usr/bin/env bash
# bash sph-output.sh BUILD OUT   (shared Chrono_core build)
# Reference of the SPH data types, definitions and output files: ChFsiDataTypesSPH.h, ChFsiPrintUtilsSPH.h and
# ChFsiDefinitionsSPH.h are included unchanged (64-bit Real); SaveFileCFD, SaveAllCFD, SaveFileCRM, SaveAllCRM,
# SaveAllSolid and writeParticleFileCSV of SphUtilsPrint.cu, and GetMarkerRange, GetPositions, GetVelocities,
# GetSphAccelerations, GetForces, GetProperties, GetStressDiagonal and GetStressOffDiagonal of SphDataManager.cu are cut
# out of the REAL sources with sed and compiled unchanged, as are in_box and FindParticlesInBox of SphDataManager.cu and
# FindParticlesInBox, GetPhysicsProblemString and GetSphIntegrationSchemeString of ChFsiFluidSystemSPH.cpp. Host vectors stand in for the thrust vectors.
# Rows (texts are written as their byte codes):
#   1 group, values: 0 Rheology, 1 SolverType, 2 PeriodicSide, 3 OutputLevel, 4 MarkerGroup, 5 BCType, 6 bytes of Real,
#     Real_max, largest uint
#   2 side flags, x, y, z of BC_NONE, BC_X_PERIODIC, BC_Y_PERIODIC, BC_Z_PERIODIC, BC_ALL_PERIODIC
#   3 kind (0 real, 1 int), components; then 4 bytes of operator<< (real only), 5 bytes of printStruct
#   6 marker data: position, h, velocity, derivVelRho (4), rhoPresMu (4), tauXxYyZz, tauXyXzYz, pcEvSv, srTauMu (4)
#   7 problem (0 CFD, 1 CRM), level, implicit, frame, fluid, walls, bodies, meshes; then per file 8 bytes of its name, 9 its text
#   10 bytes of the text of writeParticleFileCSV
#   11 group, fluid, walls, marker mass, implicit, first, last marker of the range; then 12 what, values: 0 positions,
#      1 velocities, 2 accelerations, 3 forces, 4 properties, 5 and 6 the stresses
#   16 group, frame position (3) and quaternion (4), box size (3); then 17 the indices that FindParticlesInBox returns
#   18 kind (0 physics problem, 1 integration scheme), value, bytes of its string
#   13 kind (0 body, 1 1D node, 2 2D node), time, values; then 14 bytes of the header, 15 bytes of the line
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
print="$root/src/chrono_fsi/sph/utils/SphUtilsPrint.cu"
{
cat <<'CPP'
#include <cmath>
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
using std::abs;
using std::isfinite;
#include "chrono/core/ChFrame.h"
#include "chrono/utils/ChUtils.h"
#include "chrono_fsi/sph/ChFsiDataTypesSPH.h"
#include "chrono_fsi/sph/ChFsiDefinitionsSPH.h"
#include "chrono_fsi/sph/ChFsiPrintUtilsSPH.h"
#include "chrono_fsi/sph/math/SphCustomMath.cuh"
namespace thrust {
template <typename T> using host_vector = std::vector<T>;
template <typename T> using device_vector = std::vector<T>;
using std::copy;
using std::transform;
struct device_tag {};
static const device_tag device;
template <typename T> struct counting_iterator {
    T i;
    explicit counting_iterator(T i) : i(i) {}
};
template <typename T, typename S, typename O, typename P>
O copy_if(device_tag, counting_iterator<T> first, counting_iterator<T> last, S stencil, O out, P pred) {
    for (T i = first.i; i != last.i; ++i, ++stencil)
        if (pred(*stencil)) *out++ = i;
    return out;
}
}
#undef __device__
#define __device__
namespace chrono { namespace fsi { namespace sph {
struct Params { IntegrationScheme integration_scheme; Real markerMass; PhysicsProblem physics_problem = PhysicsProblem::CFD; };
struct Counters { size_t numFluidMarkers, startBoundaryMarkers, startRigidMarkers, numAllMarkers; };
struct Markers {
    thrust::device_vector<Real4> posRadD, rhoPresMuD;
    thrust::device_vector<Real3> velMasD, tauXxYyZzD, tauXyXzYzD;
};
class FsiDataManager {
  public:
    std::pair<size_t, size_t> GetMarkerRange(MarkerGroup group) const;
    std::vector<Real3> GetPositions(MarkerGroup group);
    std::vector<Real3> GetVelocities(MarkerGroup group);
    std::vector<Real3> GetSphAccelerations(MarkerGroup group);
    std::vector<Real3> GetForces(MarkerGroup group);
    std::vector<Real3> GetProperties(MarkerGroup group);
    std::vector<Real3> GetStressDiagonal(MarkerGroup group);
    std::vector<Real3> GetStressOffDiagonal(MarkerGroup group);
    std::vector<int> FindParticlesInBox(MarkerGroup group, const Real3& hsize, const Real3& pos, const Real3& ax, const Real3& ay, const Real3& az);
    Params* paramsH;
    Counters* countersH;
    Markers* sphMarkers_D;
    thrust::device_vector<Real4> derivVelRhoOriginalD;
};
struct ChFsiFluidSystemSPH {
    std::vector<int> FindParticlesInBox(const ChFrame<>& frame, const ChVector3d& size, MarkerGroup group);
    std::string GetPhysicsProblemString() const;
    std::string GetSphIntegrationSchemeString() const;
    FsiDataManager* m_data_mgr;
    Params* m_paramsH;
};
CPP
sed -n '/^struct extract_scale_functor {/,/^};/p; /^std::pair<size_t, size_t> FsiDataManager::GetMarkerRange/,/^\/\/ Predicate selecting the markers/p' "$sph/SphDataManager.cu"
sed -n '/^struct in_box {/,/^};/p; /^std::vector<int> FsiDataManager::FindParticlesInBox/,/^}/p' "$sph/SphDataManager.cu"
for f in 'std::vector<int> ChFsiFluidSystemSPH::FindParticlesInBox' 'std::string ChFsiFluidSystemSPH::GetPhysicsProblemString' \
    'std::string ChFsiFluidSystemSPH::GetSphIntegrationSchemeString'; do
    sed -n "/^$f(/,/^}/p" "$root/src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp"
done
for f in SaveFileCFD SaveAllCFD SaveFileCRM SaveAllCRM SaveAllSolid; do sed -n "/^void $f(/,/^}/p" "$print"; done
sed -n '/^void writeParticleFileCSV(const std::string& outfilename,/,/^}/p' "$print"
echo 'static void write_headers(const std::string& dir, size_t numRigids, size_t numNodes1D, size_t numNodes2D) {'
echo '    const std::string delim = ",";'
sed -n '/^    if (create_files) {/,/^    }$/p' "$print" | sed '1s/if (create_files)//'
cat <<'CPP'
}
}}}
using namespace chrono::fsi::sph;
static std::ofstream csv;
static void bytes(int tag, const std::string& s) {
    csv << tag;
    for (unsigned char ch : s) csv << ',' << int(ch);
    csv << '\n';
}
static void values(int tag, const std::vector<double>& v) {
    csv << tag;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
static bool slurp(const std::string& file, std::string& text) {
    std::ifstream in(file);
    if (!in) return false;
    std::stringstream s;
    s << in.rdbuf();
    text = s.str();
    in.close();
    std::remove(file.c_str());
    return true;
}
template <typename S> static std::string printed(S s) {
    std::stringstream out;
    auto* old = std::cout.rdbuf(out.rdbuf());
    printStruct(s);
    std::cout.rdbuf(old);
    return out.str();
}
template <typename S> static std::string streamed(const S& s) { std::stringstream out; out << s; return out.str(); }
struct Lcg {
    unsigned long long s;
    explicit Lcg(unsigned long long seed) : s(seed) {}
    double next() { s = s * 6364136223846793005ULL + 1442695040888963407ULL; return double(s >> 11) / 9007199254740992.0; }
    double in(double a, double b) { return a + (b - a) * next(); }
};
int main(int, char** argv) {
    static_assert(sizeof(Real) == 8, "the reference needs the 64-bit Real");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    auto e = [](auto x) { return double(int(x)); };
    values(1, {0, e(Rheology::INERTIA_RHEOLOGY), e(Rheology::NONLOCAL_FLUIDITY)});
    values(1, {1, e(SolverType::JACOBI), e(SolverType::BICGSTAB), e(SolverType::GMRES), e(SolverType::CR), e(SolverType::CG), e(SolverType::SAP)});
    values(1, {2, e(PeriodicSide::NONE), e(PeriodicSide::X), e(PeriodicSide::Y), e(PeriodicSide::Z), e(PeriodicSide::ALL)});
    values(1, {3, e(OutputLevel::STATE), e(OutputLevel::STATE_PRESSURE), e(OutputLevel::CFD_FULL), e(OutputLevel::CRM_FULL)});
    values(1, {4, e(MarkerGroup::FLUID), e(MarkerGroup::SOLID), e(MarkerGroup::ALL)});
    values(1, {5, e(BCType::NONE), e(BCType::PERIODIC), e(BCType::INLET_OUTLET)});
    values(1, {6, double(sizeof(Real)), Real_max, double(std::numeric_limits<uint>::max())});
    auto bc = [&](int sides, const BoundaryConditions& b) { values(2, {double(sides), e(b.x), e(b.y), e(b.z)}); };
    bc(PeriodicSide::NONE, BC_NONE);
    bc(PeriodicSide::X, BC_X_PERIODIC);
    bc(PeriodicSide::Y, BC_Y_PERIODIC);
    bc(PeriodicSide::Z, BC_Z_PERIODIC);
    bc(PeriodicSide::ALL, BC_ALL_PERIODIC);
    std::vector<std::vector<double>> reals = {{0.1, -2.5}, {1234567, 0.000012345}, {1, -0.0, 1e100}, {1.0 / 3, 999999.5, 5e-324},
                                              {0.5, -1e-20, 7, 123456.5}, {double(Real_max), -1, 2.0 / 3, 0}};
    for (auto& v : reals) {
        csv << "3,0";
        for (double x : v) csv << ',' << x;
        csv << '\n';
        if (v.size() == 2) { Real2 r{v[0], v[1]}; bytes(4, streamed(r)); bytes(5, printed(r)); }
        if (v.size() == 3) { Real3 r{v[0], v[1], v[2]}; bytes(4, streamed(r)); bytes(5, printed(r)); }
        if (v.size() == 4) { Real4 r{v[0], v[1], v[2], v[3]}; bytes(4, streamed(r)); bytes(5, printed(r)); }
    }
    std::vector<std::vector<int>> ints = {{3, -4}, {0, 2147483647, -2147483647 - 1}, {1, 20, -300, 4000}};
    for (auto& v : ints) {
        csv << "3,1";
        for (int x : v) csv << ',' << x;
        csv << '\n';
        if (v.size() == 2) { int2 r; r.x = v[0]; r.y = v[1]; bytes(5, printed(r)); }
        if (v.size() == 3) { int3 r; r.x = v[0]; r.y = v[1]; r.z = v[2]; bytes(5, printed(r)); }
        if (v.size() == 4) { int4 r; r.x = v[0]; r.y = v[1]; r.z = v[2]; r.w = v[3]; bytes(5, printed(r)); }
    }
    // Fluid 0-4 (one with a boundary code, which writeParticleFileCSV skips), walls 5-7, two bodies 8-9 and 10-11, meshes 12-13.
    const int nf = 5, nw = 3, nb = 4, nm = 2, n = nf + nw + nb + nm;
    Lcg rng(20250711);
    Markers m;
    thrust::host_vector<Real4> acc, sr;
    thrust::host_vector<Real3> pc;
    const double scales[] = {1, 1e-7, 1e6, 0};
    for (int i = 0; i < n; i++) {
        double sc = scales[i % 4], w = i < nf ? (i == 2 ? 0 : -1) : i < nf + nw ? 0 : i < nf + nw + nb ? 1 : 2;
        auto r3 = [&](double s) { Real3 r; r.x = s * rng.in(-1, 1); r.y = s * rng.in(-1, 1); r.z = s * rng.in(-1, 1); return r; };
        auto r4 = [&](double s, double last) { Real3 r = r3(s); return mR4(r, last); };
        m.posRadD.push_back(r4(2, 0.0125));
        m.velMasD.push_back(r3(sc));
        acc.push_back(r4(9.81 * sc, rng.in(-5, 5)));
        m.rhoPresMuD.push_back(mR4(1000 * rng.in(0.9, 1.1), i == 1 ? 0 : 1e5 * rng.in(-1, 1), 0.001 * rng.in(1, 2), w));
        m.tauXxYyZzD.push_back(r3(1e4));
        m.tauXyXzYzD.push_back(r3(1e3 * sc));
        pc.push_back(r3(1e3));
        sr.push_back(r4(10 * sc, rng.in(0, 1)));
        auto &p = m.posRadD[i], &a = acc[i], &q = m.rhoPresMuD[i], &s = sr[i];
        auto &v = m.velMasD[i], &t = m.tauXxYyZzD[i], &o = m.tauXyXzYzD[i], &c = pc[i];
        values(6, {p.x, p.y, p.z, p.w, v.x, v.y, v.z, a.x, a.y, a.z, a.w, q.x, q.y, q.z, q.w, t.x, t.y, t.z, o.x, o.y, o.z,
                   c.x, c.y, c.z, s.x, s.y, s.z, s.w});
    }
    const std::string dir = argv[2];
    std::string text;
    for (int problem = 0; problem < 2; problem++)
        for (int level = 0; level < 4; level++)
            for (int implicit = 0; implicit < 2 - problem; implicit++)
                for (int solids = 0; solids < 3; solids++) {
                    // No solid, bodies alone, or bodies and meshes; the walls take the markers left out. Frame 0 or 7.
                    int frame = solids == 1 ? 7 : 0, bodies = solids ? nb : 0, meshes = solids == 2 ? nm : 0;
                    int walls = n - nf - bodies - meshes, first = nf + walls;
                    thrust::host_vector<int4> ref, fea;
                    ref.push_back(::make_int4(0, nf, -1, -1));
                    ref.push_back(::make_int4(nf, first, 0, 0));
                    if (bodies) { ref.push_back(::make_int4(first, first + 2, 1, 0)); ref.push_back(::make_int4(first + 2, first + 4, 1, 1)); }
                    // ConstructReferenceArray puts the meshes in both arrays.
                    if (meshes) for (auto* array : {&ref, &fea}) array->push_back(::make_int4(first + bodies, n, 2, 1));
                    values(7, {double(problem), double(level), double(implicit), double(frame), nf, double(walls), double(bodies), double(meshes)});
                    if (problem == 0) SaveAllCFD(dir, frame, OutputLevel(level), implicit != 0, m.posRadD, m.velMasD, acc, m.rhoPresMuD, sr, ref, fea);
                    else SaveAllCRM(dir, frame, OutputLevel(level), m.posRadD, m.velMasD, acc, m.rhoPresMuD, m.tauXxYyZzD, m.tauXyXzYzD, pc, ref, fea);
                    for (std::string kind : {"others", "fluid", "boundary", "rigidBCE", "feaBCE", "flexBCE"}) {
                        std::string name = kind + std::to_string(frame) + ".csv";
                        if (slurp(dir + "/" + name, text)) { bytes(8, name); bytes(9, text); }
                    }
                }
    thrust::host_vector<int4> ref = {::make_int4(0, nf, -1, -1), ::make_int4(nf, nf + nw, 0, 0)};
    writeParticleFileCSV(dir + "/p.csv", m.posRadD, m.velMasD, m.rhoPresMuD, ref);
    slurp(dir + "/p.csv", text);
    bytes(10, text);
    for (int implicit = 0; implicit < 2; implicit++)
        for (int g = 0; g < 3; g++) {
            Params params{implicit ? IntegrationScheme::IMPLICIT_SPH : IntegrationScheme::RK2, 0.0375};
            Counters counters{size_t(nf), size_t(nf), size_t(nf + nw), size_t(n)};
            FsiDataManager d;
            d.paramsH = &params;
            d.countersH = &counters;
            d.sphMarkers_D = &m;
            d.derivVelRhoOriginalD = acc;
            auto group = MarkerGroup(g);
            auto range = d.GetMarkerRange(group);
            values(11, {double(g), nf, nw, params.markerMass, double(implicit), double(range.first), double(range.second)});
            std::vector<std::vector<Real3>> all = {d.GetPositions(group), d.GetVelocities(group), d.GetSphAccelerations(group), d.GetForces(group),
                                                   d.GetProperties(group), d.GetStressDiagonal(group), d.GetStressOffDiagonal(group)};
            for (size_t k = 0; k < all.size(); k++) {
                std::vector<double> flat = {double(k)};
                for (auto& r : all[k]) { flat.push_back(r.x); flat.push_back(r.y); flat.push_back(r.z); }
                values(12, flat);
            }
        }
    {
        Params params{IntegrationScheme::RK2, 0.0375};
        Counters counters{size_t(nf), size_t(nf), size_t(nf + nw), size_t(n)};
        FsiDataManager d;
        d.paramsH = &params;
        d.countersH = &counters;
        d.sphMarkers_D = &m;
        ChFsiFluidSystemSPH sys{&d, &params};
        Lcg box(77);
        for (int k = 0; k < 24; k++) {
            // Turned boxes, one of zero size, and boxes with marker k on a corner, which counts as inside.
            chrono::ChVector3d at(box.in(-1, 1), box.in(-1, 1), box.in(-1, 1)), size(box.in(1, 4), box.in(1, 4), box.in(1, 4));
            chrono::ChQuaternion<> q(box.in(-1, 1), box.in(-1, 1), box.in(-1, 1), box.in(-1, 1));
            q.Normalize();
            if (k == 0) size = chrono::ChVector3d(0, 0, 0);
            if (k >= 12) {
                const auto& p = m.posRadD[k - 12];
                at = chrono::ChVector3d(0, 0, 0);
                q = chrono::ChQuaternion<>(1, 0, 0, 0);
                size = 2.0 * chrono::ChVector3d(std::abs(p.x), std::abs(p.y), std::abs(p.z));
            }
            for (int g = 0; g < 3; g++) {
                values(16, {double(g), at.x(), at.y(), at.z(), q.e0(), q.e1(), q.e2(), q.e3(), size.x(), size.y(), size.z()});
                auto found = sys.FindParticlesInBox(chrono::ChFrame<>(at, q), size, MarkerGroup(g));
                values(17, std::vector<double>(found.begin(), found.end()));
            }
        }
        auto label = [&](int kind, int value, const std::string& s) {
            csv << "18," << kind << ',' << value;
            for (unsigned char ch : s) csv << ',' << int(ch);
            csv << '\n';
        };
        for (auto p : {PhysicsProblem::CFD, PhysicsProblem::CRM}) { params.physics_problem = p; label(0, int(p), sys.GetPhysicsProblemString()); }
        for (auto s : {IntegrationScheme::EULER, IntegrationScheme::RK2, IntegrationScheme::VERLET, IntegrationScheme::SYMPLECTIC, IntegrationScheme::IMPLICIT_SPH}) {
            params.integration_scheme = s;
            label(1, int(s), sys.GetSphIntegrationSchemeString());
        }
    }
    // One body and one node of each kind per time.
    write_headers(dir, 1, 1, 1);
    std::vector<std::string> names = {"FSI_body0.csv", "FSI_1Dnode0.csv", "FSI_2Dnode0.csv"}, headers;
    for (auto& name : names) { slurp(dir + "/" + name, text); headers.push_back(text); }
    for (double time : {0.0, 0.0125, 1234567.0}) {
        auto r3 = [&](double s) { Real3 r; r.x = s * rng.in(-1, 1); r.y = s * rng.in(-1, 1); r.z = s * rng.in(-1, 1); return r; };
        std::vector<Real3> b = {r3(3), r3(1e-3), r3(1e4), r3(20)}, n1 = {r3(1), r3(2), r3(1e-9)}, n2 = {r3(1), r3(2), r3(1e7)};
        Real4 q = mR4(rng.in(-1, 1), rng.in(-1, 1), rng.in(-1, 1), rng.in(-1, 1));
        SaveAllSolid(dir, ",", time, {b[0]}, {q}, {b[1]}, {b[2]}, {b[3]}, {n1[0]}, {n1[1]}, {n1[2]}, {n2[0]}, {n2[1]}, {n2[2]});
        for (int k = 0; k < 3; k++) {
            std::vector<double> v = {double(k), time};
            auto put = [&](const Real3& r) { v.push_back(r.x); v.push_back(r.y); v.push_back(r.z); };
            if (k == 0) { put(b[0]); v.insert(v.end(), {q.x, q.y, q.z, q.w}); put(b[1]); put(b[2]); put(b[3]); }
            else for (auto& r : k == 1 ? n1 : n2) put(r);
            values(13, v);
            bytes(14, headers[k]);
            slurp(dir + "/" + names[k], text);
            bytes(15, text);
        }
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$tmp/shim" -I"$root/src" -I"$build" -I"$eigen" "$tmp/host.cpp" -o "$tmp/host" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
mkdir "$tmp/files"
"$tmp/host" "$out/sph-output.csv" "$tmp/files" > /dev/null
