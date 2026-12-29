#!/usr/bin/env bash
# bash sph-grid.sh BUILD OUT
# Reference values of the neighbor search of chrono_fsi/sph. The generator compiles the REAL upstream kernels of
# SphCollisionSystem.cu on the host, unchanged, with the 64-bit Real (cut out with sed, see sph-host.sh):
#   fillActiveListD, calcHashD, findCellStartEndD, OriginalToSortedD, reorderDataD, neighborSearchNum, neighborSearchID
# and runs them in the order of SphCollisionSystem::ArrangeData and NeighborSearch, one thread at a time in
# index order with blockDim 1. Thrust documents sort_by_key as not stable; its CUDA backend sorts 32-bit keys with a
# radix sort, which is stable, and the order of the markers in a cell rests on that. The host uses std::stable_sort.
# thrust::exclusive_scan is std::exclusive_scan.
# Rows (first field is the tag, c the case):
#  70 c, origin(3), cell size(3), grid size(3), periodic(3), h, h_multiplier, eps, box dims(3), markers, active
#  71 c, i, position(3), code (-1 fluid, 0 boundary), active (0 or 1)
#  72 c, k, hash, original index           the sorted arrays gridMarkerHashD and gridMarkerIndexD
#  73 c, cell, start, end                  cellStartD and cellEndD of every cell with start < end
#  74 c, k, offset, list...                numNeighborsPerPart after the scan and the list of sorted marker k
# A boundary marker three cells outside the x axis makes neighborSearchNum skip the marker itself while
# neighborSearchID writes it: its last list entry spills into the slot of the next marker (compiled_quirks). On the
# device that write races with the next marker, which writes itself there; for the last marker it is out of bounds.
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
{
sph_host_prologue
echo '#include <climits>'
echo 'namespace chrono { namespace fsi { namespace sph {'
echo 'static uint sharedHash[2];  // the dynamic shared memory of findCellStartEndD, one thread per block'
echo 'static void __syncthreads() {}'
sed -n '/^struct ActivityScanOp {/,/^};/p' "$sph/SphFluidDynamics.cu"
for k in fillActiveListD calcHashD findCellStartEndD OriginalToSortedD reorderDataD neighborSearchNum neighborSearchID; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphCollisionSystem.cu" | sed 's/extern __shared__ uint sharedHash\[\];.*//'
done
echo '}}}'
sph_host_epilogue
cat <<'CPP'
#include <algorithm>
#include <climits>
#include <numeric>
struct Case { Real3 cmin, cmax; bool px; };
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    // A serial left fold alone would miss a negative flag on the left of
    // a partial reduction. Check both groupings and preserve partial sums.
    const ActivityScanOp scan;
    for (int a : {-1, 0, 1, 2})
        for (int b : {-1, 0, 1, 2})
            for (int c : {-1, 0, 1, 2}) {
                int expected = std::max(0, a) + std::max(0, b) + std::max(0, c);
                if (scan(scan(a, b), c) != expected || scan(a, scan(b, c)) != expected) {
                    std::fprintf(stderr, "activity scan grouping failed for %d %d %d\n", a, b, c);
                    return 1;
                }
            }
    {
        const std::vector<int32_t> flags{0, -1, 1, 1};
        std::vector<uint> prefix(flags.size()), listed(flags.size(), UINT_MAX);
        std::exclusive_scan(flags.begin(), flags.end(), prefix.begin(), 0, scan);
        blockDim.x = 1;
        for (uint i = 0; i < flags.size(); ++i) {
            blockIdx.x = i;
            fillActiveListD(prefix.data(), flags.data(), listed.data(), uint(flags.size()));
        }
        if (prefix != std::vector<uint>{0, 0, 0, 1} || prefix.back() + (flags.back() == 1) != 2 ||
            listed != std::vector<uint>{2, 3, UINT_MAX, UINT_MAX}) {
            std::fprintf(stderr, "mixed marker activity scan failed\n");
            return 1;
        }
    }
    Lcg rnd(4242);
    const Case cases[] = {{mR3(0, 0, 0), mR3(0.3, 0.24, 0.18), false}, {mR3(-0.1, 0, 0), mR3(0.1, 0.12, 0.12), true}};
    int id = 0;
    for (const Case& c : cases) {
        paramsD.h = 0.02;
        paramsD.h_multiplier = 2;
        paramsD.epsMinMarkersDis = 0.01;
        paramsD.x_periodic = c.px;
        paramsD.y_periodic = paramsD.z_periodic = false;
        // DeriveDomainGridQuantities
        paramsD.boxDims = c.cmax - c.cmin;
        Real r = paramsD.h_multiplier * paramsD.h;
        paramsD.gridSize.x = (int)floor(paramsD.boxDims.x / r);
        paramsD.gridSize.y = (int)floor(paramsD.boxDims.y / r);
        paramsD.gridSize.z = (int)floor(paramsD.boxDims.z / r);
        paramsD.worldOrigin = c.cmin;
        paramsD.cellSize = mR3(paramsD.boxDims.x / paramsD.gridSize.x, paramsD.boxDims.y / paramsD.gridSize.y, paramsD.boxDims.z / paramsD.gridSize.z);
        paramsD.minBounds.x = c.px ? INT_MIN : 0;
        paramsD.minBounds.y = paramsD.minBounds.z = 0;
        paramsD.maxBounds.x = c.px ? INT_MAX : paramsD.gridSize.x - 1;
        paramsD.maxBounds.y = paramsD.gridSize.y - 1;
        paramsD.maxBounds.z = paramsD.gridSize.z - 1;
        // Markers: a jittered fluid block, two wall layers below the domain, a solid column, and (non-periodic) a
        // boundary marker three cells outside x.
        std::vector<Real4> pos, rpm;
        std::vector<int32_t> act;
        const Real d0 = 0.02;
        Real3 L = paramsD.boxDims;
        for (Real z = 0.5 * d0; z < 0.6 * L.z; z += d0)
            for (Real y = 0.5 * d0; y < L.y; y += d0)
                for (Real x = 0.5 * d0; x < L.x; x += d0) {
                    Real3 p = c.cmin + mR3(x + rnd.in(-0.2, 0.2) * d0, y + rnd.in(-0.2, 0.2) * d0, z + rnd.in(-0.2, 0.2) * d0);
                    pos.push_back(mR4(p.x, p.y, p.z, 0.01));
                    rpm.push_back(mR4(1000, 0, 0, -1));
                }
        for (int k = 0; k < 2; k++)
            for (Real y = 0.5 * d0; y < L.y; y += d0)
                for (Real x = 0.5 * d0; x < L.x; x += d0) {
                    Real3 p = c.cmin + mR3(x, y, -(k + 0.5) * d0);
                    pos.push_back(mR4(p.x, p.y, p.z, 0.01));
                    rpm.push_back(mR4(1000, 0, 0, 0));
                }
        for (int k = 0; k < 4; k++) {
            Real3 p = c.cmin + mR3(0.5 * L.x, 0.5 * L.y, (k + 0.5) * d0);
            pos.push_back(mR4(p.x, p.y, p.z, 0.01));
            rpm.push_back(mR4(1000, 0, 0, 1));
        }
        if (!c.px) {
            Real3 p = c.cmin + mR3(-2.5 * paramsD.cellSize.x, 0.3 * L.y, 0.3 * L.z);
            pos.push_back(mR4(p.x, p.y, p.z, 0.01));
            rpm.push_back(mR4(1000, 0, 0, 0));
        }
        const uint n = (uint)pos.size();
        for (uint i = 0; i < n; i++) act.push_back(i % 13 == 7 ? 0 : 1);
        // fillActiveListD with the prefix sum of the activity flags
        std::vector<uint> prefix(n), activeList(n, 0);
        std::exclusive_scan(act.begin(), act.end(), prefix.begin(), 0, scan);
        blockDim.x = 1;
        for (uint i = 0; i < n; i++) { blockIdx.x = i; fillActiveListD(prefix.data(), act.data(), activeList.data(), n); }
        const uint numActive = prefix[n - 1] + (act[n - 1] == 1);
        row(70, {double(id), c.cmin.x, c.cmin.y, c.cmin.z, paramsD.cellSize.x, paramsD.cellSize.y, paramsD.cellSize.z, double(paramsD.gridSize.x),
                 double(paramsD.gridSize.y), double(paramsD.gridSize.z), double(c.px), 0, 0, paramsD.h, paramsD.h_multiplier, paramsD.epsMinMarkersDis,
                 L.x, L.y, L.z, double(n), double(numActive)});
        for (uint i = 0; i < n; i++) row(71, {double(id), double(i), pos[i].x, pos[i].y, pos[i].z, rpm[i].w, double(act[i])});
        // calcHashD
        std::vector<uint> hash(numActive), index(numActive);
        bool err = false;
        for (uint g = 0; g < numActive; g++) { blockIdx.x = g; calcHashD(hash.data(), index.data(), activeList.data(), pos.data(), rpm.data(), numActive, &err); }
        if (err) { std::fprintf(stderr, "calcHashD failed\n"); return 1; }
        // thrust::sort_by_key
        std::vector<uint> perm(numActive);
        std::iota(perm.begin(), perm.end(), 0u);
        std::stable_sort(perm.begin(), perm.end(), [&](uint a, uint b) { return hash[a] < hash[b]; });
        std::vector<uint> sh(numActive), si(numActive);
        for (uint k = 0; k < numActive; k++) { sh[k] = hash[perm[k]]; si[k] = index[perm[k]]; }
        for (uint k = 0; k < numActive; k++) row(72, {double(id), double(k), double(sh[k]), double(si[k])});
        // findCellStartEndD
        const uint numCells = uint(paramsD.gridSize.x * paramsD.gridSize.y * paramsD.gridSize.z);
        std::vector<uint> cellStart(numCells, 0), cellEnd(numCells, 0);
        sharedHash[0] = 0;
        for (uint k = 0; k < numActive; k++) { blockIdx.x = k; findCellStartEndD(cellStart.data(), cellEnd.data(), sh.data(), si.data(), numActive); }
        for (uint cell = 0; cell < numCells; cell++)
            if (cellStart[cell] < cellEnd[cell]) row(73, {double(id), double(cell), double(cellStart[cell]), double(cellEnd[cell])});
        // OriginalToSortedD and reorderDataD
        std::vector<uint> toSorted(n, 0);
        for (uint k = 0; k < numActive; k++) { blockIdx.x = k; OriginalToSortedD(toSorted.data(), si.data(), numActive); }
        std::vector<Real4> sortedPos(numActive), sortedRpm(numActive);
        std::vector<Real3> vel(n, mR3(0)), sortedVel(numActive), tau(n, mR3(0)), sortedTau(numActive);
        std::vector<int32_t> sortedAct(numActive);
        for (uint k = 0; k < numActive; k++) {
            blockIdx.x = k;
            reorderDataD(si.data(), sortedPos.data(), sortedVel.data(), sortedRpm.data(), sortedTau.data(), sortedTau.data(), sortedTau.data(),
                         sortedAct.data(), pos.data(), vel.data(), rpm.data(), tau.data(), tau.data(), tau.data(), act.data(), numActive);
        }
        for (uint i = 0; i < n; i++)
            if (act[i] == 1 && si[toSorted[i]] != i) { std::fprintf(stderr, "OriginalToSortedD mismatch\n"); return 1; }
        // NeighborSearch
        std::vector<uint> num(numActive + 1, 0);
        for (uint k = 0; k < numActive; k++) { blockIdx.x = k; neighborSearchNum(sortedPos.data(), sortedRpm.data(), cellStart.data(), cellEnd.data(), numActive, num.data()); }
        std::exclusive_scan(num.begin(), num.end(), num.begin(), 0u);
        std::vector<uint> list(num.back() + 1, 0);  // one guard slot: the last marker may spill
        for (uint k = 0; k < numActive; k++) { blockIdx.x = k; neighborSearchID(sortedPos.data(), sortedRpm.data(), cellStart.data(), cellEnd.data(), numActive, num.data(), list.data()); }
        if (list.back() != 0) { std::fprintf(stderr, "the last marker spilled past its list\n"); return 1; }
        for (uint k = 0; k < numActive; k++) {
            csv << 74 << ',' << id << ',' << k << ',' << num[k];
            for (uint e = num[k]; e < num[k + 1]; e++) csv << ',' << list[e];
            csv << '\n';
        }
        row(74, {double(id), double(numActive), double(num[numActive])});
        ++id;
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
sph_host_run sph-grid.csv
