#!/usr/bin/env bash
# bash sph-markers.sh BUILD OUT   (shared Chrono_core build)
# Reference of the marker types and of the small functions of Chrono::FSI around the marker arrays. SphMarkerType.cuh
# and SphCustomMath.cuh are included unchanged with the 64-bit Real (see sph-host.sh). Cut out of the
# REAL sources with sed and compiled unchanged: the conversions of SphUtilsTypeConvert.cuh, ConstructReferenceArray, AddSphParticle, SetCounters, GetPositions and
# GetVelocities by index (SphDataManager.cu), the functors and clearRow of SphForce.cuh, the four CopySortedToOriginal
# functions (SphForce.cu), computeGridSize (SphUtilsDevice.cu) and the node directions of SphFsiInterface.cu, whose kernel
# launches become loops over the threads. thrust is a stand-in header over the standard library: std::vector for the vectors,
# std::stable_sort for sort_by_key and a sum in order for reduce_by_key. FsiDataManager is a stand-in with the members read.
# Rows (first field is the tag):
#   1 code, MarkerType as an integer, GetMarkerCode of that type
#   2 case, marker code                                       the markers of each case in order
#   3 case, start, end, code, phase                           referenceArray
#   4 case, start, end, code, phase                           referenceArray_FEA
#   5 case, helper, ghost, fluid, wall, rigid, 1-D, 2-D, BCE and all markers, first wall, rigid, 1-D and 2-D marker
#   6 dimension, i, pos(3), dir(3)                            nodes with calculateDirectionsMesh1D / 2D
#   7 dimension, node(3)                                      the elements (the third node of a segment is -1)
#   8 k, byte                                                 the text of printDirectionsMesh1D
#   9 a(4), b(4), compare_Real4_x, _y, _z, _w
#  10 invalid, x, equal_invalid
#  11 a, x, y, saxpy_functor, square_functor of x
#  12 rhoPresMu(4), Real4_y, Real4_z, Real4_boundary
#  13 start, end, matrix(5), right-hand side(3), matrix(5) and Bi after clearRow (Bi the first component), Bi(3) after clearRow3
#  14 a(3), sgn(3)
#  15 pos(3), user_BC_U(3)
#  16 Real2(2), ToChVector(3), vector(3), m, ToReal4(4), int(3), ToUint3(3)
#  17 k, index, sorted(4), Invasive_R4(4), NonInvasive_R4(4), Invasive_R3(3), NonInvasive_R3(3), sorted R4 after Invasive(4)
#  18 k, index, GetPositions(3), GetVelocities(3)            of the values sorted(1..3) and original R3 of row 17
#  19 problem (0 CFD, 1 CRM mu(I), 2 CRM MCC), pos(3), rho, p, mu, vel(3), tau diag(3), tau off(3), pc, h, marker of
#     AddSphParticle: posRad(4), vel(3), rhoPresMu(4), tau diag(3), tau off(3), pcEvSv(3) (zeros for the empty arrays)
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
cut() { sed -n "/^$2/,/^}/p" "$1"; }
launch='s/\(calcDir[12]D\)<<<numBlocks, numThreads>>>(\(.*\));/launch(numBlocks, numThreads, [\&] { \1(\2); });/'
{
sph_host_prologue
cat <<'CPP'
#include <algorithm>
#include <iostream>
#include <memory>
#include <numeric>
#include <sstream>
#include "chrono/core/ChVector2.h"
#include "chrono/geometry/ChGeometry.h"
namespace thrust {
struct Policy {};
static const Policy host, device;
template <class T> using host_vector = std::vector<T>;
template <class T> using device_vector = std::vector<T>;
template <class T> T* raw_pointer_cast(T* p) { return p; }
template <class I, class T> void fill(I a, I b, T v) { std::fill(a, b, v); }
template <class I, class O> O copy(I a, I b, O o) { return std::copy(a, b, o); }
template <class I, class O, class F> O transform(I a, I b, O o, F f) { return std::transform(a, b, o, f); }
template <class M, class I, class O> void gather(Policy, M a, M b, I from, O to) { for (; a != b; ++a) *to++ = from[*a]; }
template <class K, class V> void sort_by_key(K a, K b, V v) {
    const size_t n = b - a;
    std::vector<size_t> order(n);
    std::iota(order.begin(), order.end(), size_t(0));
    std::stable_sort(order.begin(), order.end(), [&](size_t i, size_t j) { return a[i] < a[j]; });
    std::vector<typename std::iterator_traits<K>::value_type> keys(a, b);
    std::vector<typename std::iterator_traits<V>::value_type> values(v, v + n);
    for (size_t i = 0; i < n; i++) { a[i] = keys[order[i]]; v[i] = values[order[i]]; }
}
template <class K, class V, class L, class W, class P, class F>
std::pair<L, W> reduce_by_key(K a, K b, V v, L keys, W values, P same, F add) {
    while (a != b) {
        auto key = *a;
        auto sum = *v;
        for (++a, ++v; a != b && same(key, *a); ++a, ++v) sum = add(sum, *v);
        *keys++ = key;
        *values++ = sum;
    }
    return {keys, values};
}
template <class K, class V, class L, class W, class P>
std::pair<L, W> reduce_by_key(Policy, K a, K b, V v, L keys, W values, P same) {
    return reduce_by_key(a, b, v, keys, values, same, std::plus<>());
}
}
namespace chrono { namespace fsi { namespace sph {
using thrust::host_vector;
struct Markers { std::vector<Real4> posRadH, rhoPresMuH, posRadD; std::vector<Real3> velMasH, tauXxYyZzH, tauXyXzYzH, pcEvSvH, velMasD; };
struct MeshState { std::vector<Real3> pos, dir; };
CPP
sed -n '/^struct Counters {/,/^};/p' "$sph/SphDataManager.cuh"
cat <<'CPP'
struct FsiDataManager {
    std::shared_ptr<ChFsiParamsSPH> paramsH = std::make_shared<ChFsiParamsSPH>();
    std::shared_ptr<Counters> countersH = std::make_shared<Counters>();
    std::shared_ptr<Markers> sphMarkers_H = std::make_shared<Markers>(), sphMarkers_D = sphMarkers_H;
    std::shared_ptr<MeshState> fsiMesh1DState_D = std::make_shared<MeshState>(), fsiMesh2DState_D = std::make_shared<MeshState>();
    std::vector<int2> flex1D_Nodes_D;
    std::vector<int3> flex2D_Nodes_D;
    std::vector<int4> referenceArray, referenceArray_FEA;
    void AddSphParticle(Real3 pos, Real rho, Real pres, Real mu, Real3 vel, Real3 tau_diag, Real3 tau_offdiag, Real pc);
    Real3 InitialCamClayState(Real pressure, Real pc) const;
    void SetCounters(unsigned, unsigned, unsigned, unsigned, unsigned, unsigned, unsigned);
    void ConstructReferenceArray();
    std::vector<Real3> GetPositions(const std::vector<int>& indices);
    std::vector<Real3> GetVelocities(const std::vector<int>& indices);
};
struct SphForce {
    using V3 = thrust::device_vector<Real3>;
    using V4 = thrust::device_vector<Real4>;
    using Index = thrust::device_vector<uint>;
    static void CopySortedToOriginal_Invasive_R3(V3&, V3&, const Index&);
    static void CopySortedToOriginal_NonInvasive_R3(V3&, const V3&, const Index&);
    static void CopySortedToOriginal_Invasive_R4(V4&, V4&, const Index&);
    static void CopySortedToOriginal_NonInvasive_R4(V4&, V4&, const Index&);
};
template <class F> static void launch(uint blocks, uint threads, F f) {
    blockDim.x = threads;
    for (blockIdx.x = 0; blockIdx.x < blocks; blockIdx.x++)
        for (threadIdx.x = 0; threadIdx.x < threads; threadIdx.x++) f();
}
CPP
grep -E '^#define (I1CAST|mI2CAST|mI3CAST|mR3CAST)\(' "$root/src/chrono_fsi/sph/utils/SphUtilsDevice.cuh"
echo 'using std::min;'
sed -n '/^\/\/ --- FSI -> Chrono/,/^\/\/\/ @}/p' "$root/src/chrono_fsi/sph/utils/SphUtilsTypeConvert.cuh"
cut "$root/src/chrono_fsi/sph/utils/SphUtilsDevice.cu" 'void computeGridSize('
d="$sph/SphDataManager.cu"
cut "$d" 'void FsiDataManager::AddSphParticle('
cut "$d" 'Real3 FsiDataManager::InitialCamClayState('
cut "$d" 'void FsiDataManager::SetCounters('
sed -n '/^struct sphTypeCompEqual {/,/^};/p; /^struct extract_functor {/,/^};/p' "$d"
cut "$d" 'void FsiDataManager::ConstructReferenceArray('
cut "$d" 'std::vector<Real3> FsiDataManager::GetPositions(const std::vector<int>& indices)'
cut "$d" 'std::vector<Real3> FsiDataManager::GetVelocities(const std::vector<int>& indices)'
sed -n '/^struct compare_Real4_x {/,/^\/\/\/ @addtogroup/p' "$sph/SphForce.cuh"
sed -n '/^void SphForce::CopySortedToOriginal_/,/^}/p' "$sph/SphForce.cu"
sed -n '/^__global__ void calcDir1D(/,/^}  \/\/ namespace sph/p' "$sph/SphFsiInterface.cu" | sed "$launch; \$d"
echo '}}}'
sph_host_epilogue
cat <<'CPP'
static void put(std::initializer_list<double> v) {
    const char* sep = "";
    for (double x : v) { csv << sep << x; sep = ","; }
    csv << '\n';
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    Lcg rnd(4711);
    auto rv = [&](double a) { double x = rnd.in(-a, a), y = rnd.in(-a, a), z = rnd.in(-a, a); return mR3(x, y, z); };
    for (double code : {-9., -3., -2.5, -2.4, -2., -1.5, -1.4, -1., -0.5, -0.4, 0., 0.5, 0.6, 1., 1.5, 1.6, 2., 2.5, 2.6, 3., 8.}) {
        const MarkerType t = GetMarkerType(code);
        put({1, code, double(t), GetMarkerCode(t)});
    }
    const std::vector<std::vector<double>> cases = {
        {-1, -1, -1, 0, 0},
        {-3, -3, -2, -1, -1, -1, 0, 1, 1, 2, 2, 2, 3},
        {-2, -1, 0, 0, 1, 1, 3, 3},
        {-1, 0, -1, 2, 1, 2, 0},
        {-1},
    };
    for (size_t c = 0; c < cases.size(); c++) {
        FsiDataManager m;
        for (double code : cases[c]) {
            // Runs compare the code alone.
            m.sphMarkers_H->rhoPresMuH.push_back(mR4(rnd.in(900, 1100), 1, 2, code));
            put({2, double(c), code});
        }
        m.ConstructReferenceArray();
        for (const int4& r : m.referenceArray) put({3, double(c), double(r.x), double(r.y), double(r.z), double(r.w)});
        for (const int4& r : m.referenceArray_FEA) put({4, double(c), double(r.x), double(r.y), double(r.z), double(r.w)});
        m.SetCounters(0, 0, 0, 0, 0, 0, 0);
        const Counters& n = *m.countersH;
        put({5, double(c), double(n.numHelperMarkers), double(n.numGhostMarkers), double(n.numFluidMarkers), double(n.numBoundaryMarkers), double(n.numRigidMarkers),
             double(n.numMesh1DMarkers), double(n.numMesh2DMarkers), double(n.numBceMarkers), double(n.numAllMarkers), double(n.startBoundaryMarkers),
             double(n.startRigidMarkers), double(n.startMesh1DMarkers), double(n.startMesh2DMarkers)});
    }
    {
        FsiDataManager m;
        auto &one = *m.fsiMesh1DState_D, &two = *m.fsiMesh2DState_D;
        for (int i = 0; i < 6; i++) one.pos.push_back(mR3(0.1 * i, 0.02 * i * i, 0) + rv(0.01));
        m.flex1D_Nodes_D = {int2{0, 1}, int2{1, 2}, int2{3, 2}, int2{3, 4}, int2{4, 5}, int2{1, 4}};
        // Triangles of very different size around common nodes.
        for (int i = 0; i < 9; i++) two.pos.push_back(mR3((i % 3) * (i % 3) * 0.2, (i / 3) * 0.3, 0) + rv(0.05));
        for (int i : {0, 1, 3, 4}) { m.flex2D_Nodes_D.push_back(int3{i, i + 1, i + 3}); m.flex2D_Nodes_D.push_back(int3{i + 4, i + 3, i + 1}); }
        one.dir.resize(one.pos.size());
        two.dir.resize(two.pos.size());
        calculateDirectionsMesh1D(m);
        calculateDirectionsMesh2D(m);
        for (size_t i = 0; i < one.pos.size(); i++) put({6, 1, double(i), one.pos[i].x, one.pos[i].y, one.pos[i].z, one.dir[i].x, one.dir[i].y, one.dir[i].z});
        for (size_t i = 0; i < two.pos.size(); i++) put({6, 2, double(i), two.pos[i].x, two.pos[i].y, two.pos[i].z, two.dir[i].x, two.dir[i].y, two.dir[i].z});
        for (const int2& e : m.flex1D_Nodes_D) put({7, 1, double(e.x), double(e.y), -1});
        for (const int3& e : m.flex2D_Nodes_D) put({7, 2, double(e.x), double(e.y), double(e.z)});
        std::ostringstream text;
        auto* old = std::cout.rdbuf(text.rdbuf());
        printDirectionsMesh1D(m);
        std::cout.rdbuf(old);
        const std::string s = text.str();
        for (size_t k = 0; k < s.size(); k++) put({8, double(k), double(s[k])});
    }
    for (int t = 0; t < 12; t++) {
        const Real4 a = mR4(rv(1), rnd.in(-1, 1)), b = t % 4 == 3 ? a : mR4(rv(1), rnd.in(-1, 1));
        put({9, a.x, a.y, a.z, a.w, b.x, b.y, b.z, b.w, double(compare_Real4_x()(a, b)), double(compare_Real4_y()(a, b)), double(compare_Real4_z()(a, b)),
             double(compare_Real4_w()(a, b))});
        const uint bad = t % 2 ? 4294967295u : 7, x = t % 3 ? bad : 5;
        put({10, double(bad), double(x), double(equal_invalid(bad)(x))});
        const double p = rnd.in(-3, 3), q = rnd.in(-3, 3), r = rnd.in(-3, 3);
        put({11, p, q, r, saxpy_functor(p)(q, r), square_functor<Real>()(q)});
        const Real4 m = mR4(rnd.in(900, 1100), rnd.in(-5, 5), rnd.in(0, 1), t % 6 - 3);
        put({12, m.x, m.y, m.z, m.w, Real4_y()(m), Real4_z()(m), double(Real4_boundary()(m))});
        Real M[5], N[5], in[5], B[2] = {7, 8};
        for (int k = 0; k < 5; k++) M[k] = N[k] = in[k] = rnd.in(1, 2);
        Real3 v = rv(1), C[2] = {v, v};
        B[1] = v.x;
        const uint s = t % 4, e = s + (t % 3 == 2 ? 0 : 1 + t % 2);
        clearRow(1, s, e, M, B);
        clearRow3(1, s, e, N, C);
        for (int k = 0; k < 5; k++) if (M[k] != N[k]) return 1;
        put({13, double(s), double(e), in[0], in[1], in[2], in[3], in[4], v.x, v.y, v.z, M[0], M[1], M[2], M[3], M[4], B[1], C[1].x, C[1].y, C[1].z});
        const Real3 g = t < 2 ? mR3(t ? -0.0 : 0.0, 1, -1) : rv(1), h = sgn(g);
        put({14, g.x, g.y, g.z, h.x, h.y, h.z});
        const Real3 at = mR3(t % 3 == 0 ? (t % 2 ? 0.5 : -0.5) : rnd.in(-1, 1), rnd.in(-1, 1), t % 4 == 0 ? 1.025 : rnd.in(0.9, 1.2)), u = user_BC_U(at);
        put({15, at.x, at.y, at.z, u.x, u.y, u.z});
        const Real2 two = mR2(rnd.in(-1, 1), rnd.in(-1, 1));
        const chrono::ChVector3d from = ToChVector(two), w(rnd.in(-1, 1), rnd.in(-1, 1), rnd.in(-1, 1));
        const Real4 four = ToReal4(w, p);
        const chrono::ChVector3i n(t, 3 * t, t % 5 == 4 ? -t : 1000 * t);
        const uint3 un = ToUint3(n);
        put({16, two.x, two.y, from.x(), from.y(), from.z(), w.x(), w.y(), w.z(), p, four.x, four.y, four.z, four.w, double(n.x()), double(n.y()), double(n.z()), double(un.x), double(un.y), double(un.z)});
    }
    {
        const size_t n = 12;
        std::vector<uint> index(n);
        std::vector<Real4> sorted(n), kept, a(n), b(n);
        std::vector<Real3> sorted3(n), c(n), d(n);
        for (size_t k = 0; k < n; k++) { index[k] = uint((5 * k + 2) % n); sorted[k] = mR4(rv(1), rnd.in(0, 1)); sorted3[k] = mR3(sorted[k]); }
        kept = sorted;
        SphForce::CopySortedToOriginal_NonInvasive_R4(b, sorted, index);
        SphForce::CopySortedToOriginal_NonInvasive_R3(d, sorted3, index);
        SphForce::CopySortedToOriginal_Invasive_R3(c, sorted3, index);
        SphForce::CopySortedToOriginal_Invasive_R4(a, sorted, index);
        for (size_t k = 0; k < n; k++)
            put({17, double(k), double(index[k]), kept[k].x, kept[k].y, kept[k].z, kept[k].w, a[k].x, a[k].y, a[k].z, a[k].w, b[k].x, b[k].y, b[k].z, b[k].w, c[k].x, c[k].y, c[k].z,
                 d[k].x, d[k].y, d[k].z, sorted[k].x, sorted[k].y, sorted[k].z, sorted[k].w});
        FsiDataManager m;
        m.sphMarkers_D->posRadD = kept;
        m.sphMarkers_D->velMasD = c;
        const std::vector<int> list = {3, 11, 0, 3, 7};
        const auto x = m.GetPositions(list), v = m.GetVelocities(list);
        for (size_t k = 0; k < list.size(); k++) put({18, double(k), double(list[k]), x[k].x, x[k].y, x[k].z, v[k].x, v[k].y, v[k].z});
    }
    for (int t = 0; t < 9; t++) {
        FsiDataManager m;
        ChFsiParamsSPH& p = *m.paramsH;
        p.physics_problem = t % 3 ? PhysicsProblem::CRM : PhysicsProblem::CFD;
        p.rheology_model_crm = t % 3 == 2 ? RheologyCRM::MCC : RheologyCRM::MU_OF_I;
        p.h = 0.12; p.mcc_lambda = 0.05; p.mcc_kappa = 0.01; p.mcc_v_lambda = 2;
        const Real3 at = mR3(0.05 * (t % 3) + 0.05, 0.05, 0.05), v = rv(1), diag = rv(900), off = rv(300);
        const double rho = rnd.in(1600, 1800), pr = rnd.in(500, 900), mu = rnd.in(0.01, 0.2), pc = pr + rnd.in(100, 900);
        m.AddSphParticle(at, rho, pr, mu, v, diag, off, pc);
        const Markers& s = *m.sphMarkers_H;
        const Real3 none = mR3(0), td = s.tauXxYyZzH.empty() ? none : s.tauXxYyZzH[0], to = s.tauXyXzYzH.empty() ? none : s.tauXyXzYzH[0], e = s.pcEvSvH.empty() ? none : s.pcEvSvH[0];
        const Real4 x = s.posRadH[0], r = s.rhoPresMuH[0];
        const Real3 w = s.velMasH[0];
        put({19, double(t % 3), at.x, at.y, at.z, rho, pr, mu, v.x, v.y, v.z, diag.x, diag.y, diag.z, off.x, off.y, off.z, pc, p.h, x.x, x.y, x.z, x.w, w.x, w.y, w.z, r.x, r.y, r.z, r.w,
             td.x, td.y, td.z, to.x, to.y, to.z, e.x, e.y, e.z});
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
flags=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
CPATH="$flags${CPATH:+:$CPATH}" sph_host_run sph-markers.csv
