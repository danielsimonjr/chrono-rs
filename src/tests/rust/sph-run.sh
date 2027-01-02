#!/usr/bin/env bash
# bash sph-run.sh BUILD OUT   (shared Chrono_core build)
# Reference steps of the explicit SPH solver of Chrono::FSI (ChFsiFluidSystemSPH::OnDoStepDynamics with the RK2 and
# Euler schemes of SphFluidDynamics::DoStepDynamics (and SYMPLECTIC, whose second stage is MidpointStep_D) and SphForceWCSPH::ForceSPH), for the fluid (CFD) and granular
# (CRM) problems. CUDA cannot run here, so the generator compiles the REAL code on the host in three programs:
#   1. the marker generators ChFsiFluidSystemSPH::CreatePointsSphereInterior and CreatePointsCylinderInterior (cut out
#      of ChFsiFluidSystemSPH.cpp, see sph-bce-prelude.sh) write the body markers of the sphere and the wheel;
#   2. ChFsiProblemCartesian::Construct, ChFsiProblemSPH::ProcessBody (InsidePoint with its one-spacing envelope) and
#      Initialize (cut out of ChFsiProblemSPH.cpp, see sph-problem-prelude.sh) write the particles, the wall markers and
#      the computational domain; the hash-set order of the C++ is replaced by the grid order of the port;
#   3. the host driver runs the REAL kernels, cut out of the .cu files with sed and compiled with the 64-bit Real (see
#      sph-host.sh), unchanged but for the inner sum of Shifting (SphForceISPH.cu), which leaves out the marker itself
#      except in cases 11 and 25 (its Distance is never zero, so the compiled guard d > 0 keeps the self term): fillActiveListD, calcHashD, findCellStartEndD, OriginalToSortedD, reorderDataD,
#      neighborSearchNum, neighborSearchID (SphCollisionSystem.cu); CfdAdamiBC_D, CrmAdamiBC_D, CfdCalcRHS_D with
#      CfdCalcDvDt_D and the consistent operators, CrmCalcRHS_D with CrmCalcDvDt_D, Calc_Shifting_D (SphForceWCSPH.cu);
#      EulerStep_D with the position, velocity, density and stress steps, CopySortedToOriginalWCSPH_D
#      (SphFluidDynamics.cu); CalcRigidBceAcceleration_D, UpdateBodyMarkerState_D and UpdateBodyMarkerStateUnsorted_D
#      (SphBceManager.cu). The kernel launches of the orchestration are transcribed in order, one thread at a time
#      in index order: UpdateBodyMarkerStateInitial at the start, then per step UpdateActivity (active domains in case
#      17, 26, 27, 29, 30 and 31), ProximitySearch, ResetData, updateBCEAcc, then for RK2 CopySortedMarkers(y, y_tmp), ForceSPH(y) (BC, RHS, shifting), EulerStep(y_tmp, h / 2),
#      ForceSPH(y_tmp), EulerStep(y, h), CopySortedToOriginal(NON_SOLID), and with the next body state
#      OnExchangeSolidStates (UpdateBodyMarkerState, CopySortedToOriginal(SOLID)). The body force is the sum of
#      markerMass * derivVelRho over the body markers (CalcRigidForces_D, SphBceManager.cu:418), summed in marker order
#      (the device reduces in a tree), and the torque about the body position, which sits off the shape center (at
#      (0.03, -0.02, 0.01) from the sphere center). The sphere is held in place; the wheel follows a prescribed motion
#      with constant linear and angular accelerations.
# The particle mass is the kernel sum of ChFsiFluidSystemSPH::Initialize (cut out with sed); the initial state is the
# DepthPressurePropertiesCallback of ChFsiFluidSystemSPH.h (transcribed) handed to FsiDataManager::AddSphParticle.
# Rows (first field is the tag, c the case); the CRM rows carry the stress fields that the CFD rows leave out:
#   1 c, problem (0 CFD, 1 CRM), rheology (0 mu(I), 1 MCC), integrator (0 Euler, 1 RK2, 2 SYMPLECTIC), d0, h, layers, kernel, dt,
#     steps, n fluid, n wall, n body, marker mass, Cs, rho0, mu0, zero height, tank size(3), body position(3), radius,
#     domain min(3), max(3)
#   2 c, i, code (-1 fluid, 1 body), pos(3), vel(3), rho, p, mu [, tau diag(3), tau off(3), pcEvSv(3)]  initial state
#   10 c, step, i, rho, p, vel(3) [, tau diag(3), tau off(3)]   state after the boundary kernel of the first force
#      evaluation, for the body markers and the wall markers with a fluid neighbor
#   11 c, step, i, derivVelRho(4), xsph(3) [, dTau diag(3), dTau off(3)]   rates of the first force evaluation, every
#      non-wall marker
#   12 c, step, i, pos(3), vel(3), rho, p [, tau diag(3), tau off(3), pcEvSv(3)]   y_tmp after the RK2 half step (fluid)
#   13 c, step, i, pos(3), vel(3), rho, p [, tau diag(3), tau off(3), pcEvSv(3)]   fluid state after the step
#   14 c, step, stage, force(3), torque(3) about the body position   body load of the rates of each force evaluation
#      (stage 0 on y, stage 1 on y_tmp)
#   15 c, step, position(3), quaternion(4), velocity(3), acceleration(3), angular velocity(3), angular acceleration(3)
#      the state of the moving body during the step (angular quantities in body axes)
#   16 c, shape (0 sphere, 1 cylinder along the body Z axis), shape center in the body frame(3), radius, length
#   17 c, step, wall shift(3), source box min(3), max(3), destination grid box min(3), max(3), domain min(3), max(3)
#      a move of the patch before the step
#   29 c, step, i, acceleration(3)   every fifth marker on a solid during the second step, by the kernels of
#      GetSolidMarkerAccelerations in the original order
#   20 c, step, least Courant-viscous time step, least acceleration time step, computeTimeStep   after each step of
#      cases 0, 3, 4 and 18 (the step size of the next step with use_variable_time_step)
# Cases 24 to 27, written to sph-fea-run.csv with the same rows, hold two cables and two shells of five and seven nodes:
# the REAL CreateFeaMesh1DBce and CreateFeaMesh2DBce write their markers and GetSegmentNormal the segment normals, and the
# driver adds the REAL kernels of SphBceManager.cu (CalcNodeDir1D_D, UpdateSegmentNormals1D_D, UpdateMeshMarker1D/2DState_D
# and the Unsorted twins, CalcFeaMesh1D/2DBceAcceleration_D, CalcMeshForces_D with 256 threads per block, and
# SetMeshForceMap; CombineNodeDirections is transcribed as in sph-fea-markers.sh) in the places of UpdateMeshMarker1D/2DState,
# updateBCEAcc and OnExchangeSolidForces. The connectivity and the marker elements are global per dimension, as
# AddFeaMesh1DBce and AddFeaMesh2DBce store them. The particles at the grid points of the markers are removed as
# ProcessFeaMesh1D and ProcessFeaMesh2D do (sph-wavetank.sh compiles those). Case 24 has NodeDirections AVERAGE, a held
# sphere and a tilted plate of six points of AddBCEBoundary above the tank, which follow the walls; case 25 takes the
# implicit step with EXACT, the STAR pattern without its center and the OUTWARD shell pattern (its markers come from the
# mode NONE: CreateFeaMesh1DBce reads an empty vector of directions for EXACT) and shifting_beta_implicit 0, since its
# compiled self term throws particles out of the domain; case 26 has the active boxes of
# SetActiveDomainMesh1D(0) and SetActiveDomainMesh2D(1) only and shells without their mid-surface; case 27 a Cam-Clay block
# with SetActiveDomain(0.1, 0.1, 0.1) and the box of SetActiveDomainMesh2D(0), the boxes moved to the nodes as
# UpdateActiveDomains does.
#   21 c, dimension, mesh, nodes, elements, markers, pattern, remove center, directions (0 NONE, 1 AVERAGE, 2 EXACT), box
#     flag, box min(3), max(3)
#   22 c, dimension, mesh, element of the mesh, its 2 or 3 nodes, node ownership [, edge ownership(3)]
#   23 c, dimension, marker, element (global), coords(3), position(3) after UpdateMeshMarker1D/2DStateInitial
#   24 c, step, dimension, node (global), pos(3), vel(3), acc(3), dir(3)   node state during the step
#   25 c, step, dimension, node (global), force(3)   node force after the step
#   26 c, i, position(3), velocity(3)   mesh marker after the last exchange
#   27 c, point(3) in the frame of the plate, position(3) in the absolute frame
#   28 c, frame position(3), quaternion(4)
#   30 c, step, MaxVel, Ave_RHS, Ave_after, Ave_pressure   after the pressure solve of an implicit step (the sums of
#     SphForceISPH.cu:972, :1110 and :1185, transcribed)
#   31 c, step, least (4) and largest (4) component of sr_tau_I_mu_i_Original over the markers after an implicit step
set -euo pipefail
. "$(dirname "${BASH_SOURCE[0]}")/sph-host.sh"
sph_host_init "$@"
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}

# The cases: id problem rheology integrator d0 layers dt steps tank(x y z) sphere(z radius, 0 for none) zero_height
#   init (rows 2: 0 body markers only, 1 every non-wall marker, 2 none) detail (1: rows 10, 11, 12 of step 0 and rows 13 of
#   the first and last step; 2: rows 10 of the body markers at steps 0, 10 and 19 and rows 13 of the last step; 0: none).
#   Case 5 (detail 2) replaces the sphere by the wheel: a cylinder of the given radius, 0.04 m long, that rolls and
#   slides through the granular block. Case 6 (detail 3: rows 10 as detail 2, rows 13 of steps 1 and 19) builds the
#   block as the moving patch of CRMTerrain (ConstructMovingPatch with a buffer of 0.07 m and a shift of 0.02 m, the
#   wheel as sentinel) with Cam-Clay; the real Synchronize, called before each step with the wheel position, moves
#   the patch at the first two steps. Case 13 takes the implicit step with the moving and rotating wheel of case 5 in
#   the fluid of case 9, so that BCE_Vel_Acc sees a body velocity, acceleration, angular velocity and angular
#   acceleration. Case 14 is a fluid block without walls in a domain periodic along x, y and z (SYMPLECTIC, so the
#   final stage applies no boundary condition, SphFluidDynamics.cu:164), whose lowest layer sits 1e-9 m above the
#   lower z side and crosses it; neighbors reach across faces, edges and corners. It re-initializes the density
#   after 5 force evaluations (density_reinit_steps 5). Case 15 is a tank with a floor only, periodic along x and y
#   (RK2), with density_reinit_steps 0. The domain of cases 14 and 15 is set with SetComputationalDomain: half a
#   spacing beyond the fluid lattice on each periodic axis, and the markers' AABB grown by the BCE layers (as
#   Initialize computes it) along z of case 15. Case 16 is the tank of case 15 whose fluid starts with the
#   lateral flow v0 = (12, -11, 0) m/s (a ParticlePropertiesCallback that adds this v0 to the depth pressure of
#   DepthPressurePropertiesCallback): the particles of the outer layers cross the maximum x and the minimum y side of
#   the periodic domain within the 20 steps and re-enter at the opposite side (ApplyPeriodicBoundaryX_D and Y_D). The
#   periodic kernels wrap by cMax - cMin, the domain of SetComputationalDomain, which the driver sets as Initialize does
#   (and as ApplyComputationalDomain does after a patch move). Case 17 (detail 4: rows 10 and 15 as detail 2 for the
#   sphere, rows 13 of the last step) holds a sphere of 0.06 m, turned by 0.6 rad about (1, 2, 2), in the tank of case 1
#   with the active box of SetActiveDomain(0.2, 0.2, 0.2) and a free-flow duration of 2e-4 s: from the third step the
#   real UpdateActivityD (SphFluidDynamics.cu) puts the particles outside the box to sleep and leaves those outside the
#   extended box (TransformAABB of SphDataManager.cu) out of the proximity search (fillActiveListD over the extended
#   activity, CheckActivityArrayResize), and the kernels run over the listed markers only. Case 18 is a fluid tank
#   without a body that runs with use_variable_time_step, as a sph_solver.yaml of ChParserSphYAML sets it: the first
#   step takes dt, each later one GetCurrentStepSize (computeTimeStep of the step before) and at least the 1e-6 s of
#   ChFsiSystem::AdvanceCFD. Case 19 is the tank of case 18 with the implicit step, use_density_based_projection and
#   shifting_beta_implicit 0.5. Cases 20 to 23 run RK2 with BoundaryMethod::HOLMES (calcKernelSupport_D, then
#   CfdHolmesBC_D or CrmHolmesBC_D in place of the Adami kernel): the held sphere of case 7, the moving wheel of case 13,
#   the granular block of case 3 and the moving wheel of case 5 at twice its spacing. Case 28 is the tank of case 7 with
#   RK2 and SetConsistentDerivativeDiscretization(true, true): CfdCalcRHS_D takes the corrected operators where the
#   particle has a full neighborhood. Case 29 uses a five-step search interval with delayed activation
#   around a moving wheel, case 30 solves the complete implicit pressure system with a sleeping halo,
#   and case 31 replays case 26 with a five-step search interval. Tag 32 records case, step, active and
#   extended marker counts. A change in membership forces a search before the scheduled step.
cat > "$tmp/cases.txt" <<'TXT'
0 0 0 1 0.04 4 1e-4 20 0.4 0.4 0.5 0.25 0.12 0.5 1 1
1 0 0 1 0.02 4 1e-4 20 0.4 0.4 0.5 0.25 0.12 0.5 0 0
2 0 0 1 0.01 4 1e-4 4 0.4 0.4 0.5 0.25 0.12 0.5 2 0
3 1 0 1 0.02 3 2.5e-4 20 0.2 0.1 0.08 0 0 0.08 1 1
4 1 1 0 0.02 3 2.5e-4 20 0.2 0.1 0.08 0 0 0.08 1 1
5 1 0 1 0.01 3 1e-4 20 0.2 0.1 0.08 0 0.04 0.08 0 2
6 1 1 1 0.01 3 1e-4 20 0.2 0.1 0.08 0 0.03 0.08 0 3
7 0 0 2 0.04 4 1e-4 20 0.24 0.24 0.3 0.15 0.08 0.3 0 1
8 1 0 2 0.02 3 2.5e-4 20 0.2 0.1 0.08 0 0 0.08 1 1
9 0 0 3 0.04 4 1e-4 3 0.24 0.24 0.3 0.15 0.08 0.3 0 1
10 0 0 3 0.04 4 1e-4 3 0.24 0.24 0.3 0.15 0.08 0.3 0 1
11 0 0 3 0.04 4 1e-4 3 0.24 0.24 0.3 0.15 0.08 0.3 0 1
12 1 0 1 0.01 3 1e-4 20 0.2 0.1 0.08 0 0.04 0.08 0 2
13 0 0 3 0.04 4 1e-4 3 0.24 0.24 0.3 0.15 0.06 0.3 0 2
14 0 0 2 0.04 4 1e-4 20 0.32 0.32 0.32 0 0 0.32 1 1
15 0 0 1 0.04 4 1e-4 20 0.32 0.32 0.2 0 0 0.2 1 1
16 0 0 1 0.04 4 1e-4 20 0.32 0.32 0.2 0 0 0.2 1 1
17 0 0 1 0.02 4 1e-4 20 0.4 0.4 0.5 0.25 0.06 0.5 0 4
18 0 0 1 0.04 4 1e-4 20 0.24 0.24 0.32 0 0 0.32 0 1
19 0 0 3 0.04 4 1e-4 3 0.24 0.24 0.32 0 0 0.32 0 1
20 0 0 1 0.04 4 1e-4 20 0.24 0.24 0.3 0.15 0.08 0.3 0 1
21 0 0 1 0.04 4 1e-4 20 0.24 0.24 0.3 0.15 0.06 0.3 0 2
22 1 0 1 0.02 3 2.5e-4 20 0.2 0.1 0.08 0 0 0.08 0 1
23 1 0 1 0.02 3 1e-4 20 0.2 0.1 0.08 0 0.04 0.08 0 2
28 0 0 1 0.04 4 1e-4 20 0.24 0.24 0.3 0.15 0.08 0.3 0 1
29 0 0 1 0.04 4 1e-4 7 0.24 0.24 0.3 0.15 0.06 0.3 2 2
30 0 0 3 0.04 4 1e-4 3 0.24 0.24 0.3 0.15 0.08 0.3 2 1
24 0 0 1 0.04 3 1e-4 10 0.32 0.32 0.32 0.26 0.04 0.32 2 1
25 0 0 3 0.04 3 1e-4 3 0.32 0.32 0.32 0 0 0.32 2 1
26 0 0 0 0.04 3 1e-4 10 0.4 0.4 0.5 0 0 0.5 2 4
27 1 1 0 0.04 3 2.5e-4 10 0.4 0.4 0.3 0 0 0.3 2 4
31 0 0 0 0.04 3 1e-4 6 0.4 0.4 0.5 0 0 0.5 2 4
TXT
# The meshes of cases 24 to 27.
cat > "$tmp/meshes.h" <<'CPP'
#include <array>
#include <cmath>
#include <vector>
struct MeshDef {
    int dim;
    std::vector<std::array<double, 3>> nodes;
    std::vector<std::vector<int>> elements, owns;  // nodes; node ownership, then edge ownership of a triangle
};
static const std::vector<MeshDef>& fea_meshes() {
    static const std::vector<MeshDef> m = {
        {1, {{-0.10, -0.08, 0.08}, {-0.02, -0.06, 0.12}, {0.06, -0.07, 0.10}}, {{0, 1}, {1, 2}}, {{1, 1}, {0, 1}}},
        {1, {{0.09, 0.02, 0.22}, {0.10, 0.10, 0.26}}, {{0, 1}}, {{1, 1}}},
        {2, {{-0.10, 0.0, 0.18}, {-0.02, 0.01, 0.2}, {-0.02, 0.09, 0.19}, {-0.10, 0.08, 0.21}}, {{0, 1, 2}, {0, 2, 3}},
         {{1, 1, 1, 1, 1, 1}, {0, 0, 1, 0, 1, 1}}},
        {2, {{0.04, 0.04, 0.08}, {0.11, 0.05, 0.07}, {0.06, 0.11, 0.1}}, {{0, 1, 2}}, {{1, 1, 1, 1, 1, 1}}}};
    return m;
}
static int fea_pattern(int id, int dim) { return id == 25 ? 1 : 0; }  // STAR and OUTWARD, else FULL and CENTERED
static bool fea_remove_center(int id, int dim) { return id == 25 ? dim == 1 : (id == 26 || id == 31) && dim == 2; }
static int fea_directions(int id) { return id == 25 ? 2 : (id == 26 || id == 31) ? 0 : 1; }
CPP

# 1. The body markers of the sphere (body frame, generator order).
src="$root/src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp"
. "$(dirname "${BASH_SOURCE[0]}")/sph-bce-prelude.sh"
{
sph_bce_prelude
cat <<'CPP'
}}}
#include "meshes.h"
using namespace chrono;
using namespace chrono::fsi::sph;
// Lines "case kind dimension element values": the markers of each mesh ('m': coordinates, position), the markers with
// their center that ProcessFeaMesh1D and ProcessFeaMesh2D use ('e') and the segment normals ('n').
static void write_meshes(ChFsiFluidSystemSPH& sys, int id, std::ostream& out) {
    int index[3] = {0, 0, 0}, triangles = 0;
    sys.m_node_directions_mode = fea_directions(id) == 1 ? NodeDirectionsMode::AVERAGE : NodeDirectionsMode::NONE;
    for (const auto& def : fea_meshes()) {
        auto mesh = std::make_shared<FsiMesh>();
        mesh->index = index[def.dim]++;
        mesh->contact_surface = std::make_shared<Surface>();
        for (const auto& x : def.nodes) {
            auto node = std::make_shared<Node>();
            node->p = ChVector3d(x[0], x[1], x[2]);
            mesh->ptr2ind_map[node] = int(mesh->nodes.size());
            mesh->nodes.push_back(node);
        }
        for (size_t e = 0; e < def.elements.size(); e++) {
            const auto& el = def.elements[e];
            const auto& own = def.owns[e];
            if (def.dim == 1) {
                auto seg = std::make_shared<Segment>();
                for (int i = 0; i < 2; i++) { seg->n[i] = mesh->nodes[el[i]]; seg->own[i] = own[i]; }
                const ChVector3d normal = GetSegmentNormal(seg->n[0]->p, seg->n[1]->p);
                out << id << " n 1 " << sys.m_num_flex1D_elements + e << ' ' << normal.x() << ' ' << normal.y() << ' ' << normal.z() << " 0 0 0\n";
                mesh->contact_surface->segs.push_back(seg);
            } else {
                auto tri = std::make_shared<Triangle>();
                for (int i = 0; i < 3; i++) { tri->n[i] = mesh->nodes[el[i]]; tri->own_node[i] = own[i]; tri->own_edge[i] = own[3 + i]; }
                mesh->contact_surface->tris.push_back(tri);
            }
        }
        for (const char kind : {'m', 'e'}) {
            std::vector<ChVector3i> ids;
            std::vector<ChVector3d> coords, bce;
            const bool center = kind == 'm' && fea_remove_center(id, def.dim);
            if (def.dim == 1) sys.CreateFeaMesh1DBce(mesh, BcePatternMesh1D(fea_pattern(id, 1)), center, ids, coords, bce);
            else sys.CreateFeaMesh2DBce(mesh, BcePatternMesh2D(fea_pattern(id, 2)), center, ids, coords, bce);
            for (size_t i = 0; i < bce.size(); i++)
                out << id << ' ' << kind << ' ' << def.dim << ' ' << ids[i].z() << ' ' << coords[i].x() << ' ' << coords[i].y() << ' ' << coords[i].z() << ' ' << bce[i].x() << ' '
                    << bce[i].y() << ' ' << bce[i].z() << '\n';
        }
        (def.dim == 1 ? sys.m_num_flex1D_elements : sys.m_num_flex2D_elements) += int(def.elements.size());
    }
}
int main(int, char** argv) {
    std::ifstream in(argv[1]);
    std::ofstream out(argv[2]), fea(argv[3]);
    out << std::setprecision(17);
    fea << std::setprecision(17);
    int id, problem, rheology, integrator, layers, steps, init, detail;
    double d0, dt, tx, ty, tz, zc, radius, zero;
    while (in >> id >> problem >> rheology >> integrator >> d0 >> layers >> dt >> steps >> tx >> ty >> tz >> zc >> radius >> zero >> init >> detail) {
        ChFsiFluidSystemSPH sys;
        sys.m_paramsH->d0 = d0;
        sys.m_paramsH->num_bce_layers = layers;
        if ((id >= 24 && id < 28) || id == 31) write_meshes(sys, id, fea);
        if (radius <= 0) continue;
        // CreateRigidBodyBce: CreatePointsCylinderInterior(radius, length, true) for a cylinder shape.
        const auto points = (detail == 2 || detail == 3) ? sys.CreatePointsCylinderInterior(radius, 0.04, true) : sys.CreatePointsSphereInterior(radius, true);
        for (const auto& p : points) out << id << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << '\n';
    }
    return 0;
}
CPP
} > "$tmp/bce.cpp"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -I"$tmp" -I"$root/src" -I"$build" -I"$eigen" "$tmp/bce.cpp" -o "$tmp/bce" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/bce" "$tmp/cases.txt" "$tmp/sphere.txt" "$tmp/fea.txt"

# 2. The particles and wall markers of the tank, with the sphere processed by ProcessBody.
src="$root/src/chrono_fsi/sph/ChFsiProblemSPH.cpp"
. "$(dirname "${BASH_SOURCE[0]}")/sph-problem-prelude.sh"
sph_problem_prelude > "$tmp/prelude.h"
{
echo '#include "prelude.h"'
crm_terrain_source
cat <<'CPP'
#include <map>
#include <sstream>
using namespace chrono;
using namespace chrono::fsi::sph;
typedef std::tuple<int, int, int, double, double, double> Entry;
static void dump(std::ostream& out, int id, char kind, const ChFsiProblemSPH::GridPoints& set, const std::vector<ChVector3d>& pos) {
    std::vector<Entry> e;
    size_t i = 0;
    for (const auto& p : set) {
        e.emplace_back(p.x(), p.y(), p.z(), pos[i].x(), pos[i].y(), pos[i].z());
        ++i;
    }
    std::sort(e.begin(), e.end());
    for (const auto& t : e) out << id << ' ' << kind << ' ' << std::get<3>(t) << ' ' << std::get<4>(t) << ' ' << std::get<5>(t) << '\n';
}
int main(int, char** argv) {
    std::ifstream in(argv[1]), sph_in(argv[2]);
    std::ofstream out(argv[3]), motion(argv[4]), moves(argv[5]);
    std::ifstream fea_in(argv[6]);
    out << std::setprecision(17);
    motion << std::setprecision(17);
    moves << std::setprecision(17);
    std::map<int, std::vector<ChVector3d>> sphere;
    int sid;
    double x, y, z;
    while (sph_in >> sid >> x >> y >> z) sphere[sid].push_back(ChVector3d(x, y, z));
    std::map<int, std::vector<ChVector3d>> fea;  // the markers whose grid points lose their particles
    {
        std::string kind;
        double dim, element, a, b, c;
        while (fea_in >> sid >> kind >> dim >> element >> a >> b >> c >> x >> y >> z)
            if (kind == "e") fea[sid].push_back(ChVector3d(x, y, z));
    }
    int id, problem, rheology, integrator, layers, steps, init, detail;
    double d0, dt, tx, ty, tz, zc, radius, zero;
    while (in >> id >> problem >> rheology >> integrator >> d0 >> layers >> dt >> steps >> tx >> ty >> tz >> zc >> radius >> zero >> init >> detail) {
        const bool patch = detail == 3;
        ChFsiProblemCartesian tank(d0);
        vehicle::CRMTerrain terrain(d0);
        ChFsiProblemCartesian& p = patch ? terrain : tank;
        p.m_sysSPH->layers = layers;
        auto sentinel = std::make_shared<ChBody>();
        if (patch)
            terrain.ConstructMovingPatch(ChVector3d(tx, ty, tz), sentinel, 0.07, 0.02);
        else
            p.Construct(ChVector3d(tx, ty, tz), ChVector3d(0, 0, 0), id == 14 ? BoxSide::NONE : (id == 15 || id == 16) ? BoxSide::Z_NEG : BoxSide::ALL & ~BoxSide::Z_POS);
        std::vector<ChVector3d> path;
        if (radius > 0) {
            const bool wheel = detail == 2 || detail == 3;
            // The body reference point sits off the shape center, so that the torque about it is not zero. The wheel
            // axis (the cylinder Z axis) lies along Y.
            const ChVector3d center(0, 0, zc), sphere_ref(0.03, -0.02, zc + 0.01);
            const ChVector3d ref = patch ? ChVector3d(0.16, 0.05, 0.10) : wheel ? ChVector3d(-0.04, 0, 0.11) : sphere_ref;
            const ChVector3d offset = wheel ? ChVector3d(0.004, -0.003, 0.002) : center - ref;
            const ChQuaterniond q0 = wheel ? QuatFromAngleX(-CH_PI_2) : id == 17 ? QuatFromAngleAxis(0.6, ChVector3d(1, 2, 2).GetNormalized()) : QUNIT;
            auto g = std::make_shared<utils::ChBodyGeometry>();
            if (wheel)
                g->coll_cylinders.push_back(utils::ChBodyGeometry::CylinderShape(offset, QUNIT, radius, 0.04));
            else
                g->coll_spheres.push_back(utils::ChBodyGeometry::SphereShape(offset, radius));
            auto fb = std::make_shared<FsiBody>();
            fb->body = sentinel;
            fb->body->SetPos(ref);
            fb->body->SetRot(q0);
            fb->geometry = g;
            // The body states B_0 .. B_steps at t = s dt: position, orientation, velocity and acceleration in absolute
            // axes, angular velocity and acceleration in body axes (the FsiBodyState of ChFsiInterfaceSPH). The
            // sphere is held; the wheel moves with constant accelerations, spinning about its axis.
            for (int step = 0; step <= steps; step++) {
                const double t = step * dt;
                ChVector3d v0(0.3, 0, -0.05), a(2, 0.5, -1), w0(0.5, -0.2, 5), alpha(1, 2, 30);
                if (!wheel) v0 = a = w0 = alpha = VNULL;
                const ChVector3d pos = ref + v0 * t + a * (0.5 * t * t), vel = v0 + a * t, w = w0 + alpha * t;
                const ChQuaterniond q = q0 * QuatFromAngleZ(w0.z() * t + 0.5 * alpha.z() * t * t);
                path.push_back(pos);
                motion << id << ' ' << step << ' ' << pos.x() << ' ' << pos.y() << ' ' << pos.z() << ' ' << q.e0() << ' ' << q.e1() << ' ' << q.e2() << ' ' << q.e3();
                for (const auto& u : {vel, a, w, alpha}) motion << ' ' << u.x() << ' ' << u.y() << ' ' << u.z();
                motion << '\n';
            }
            ChFsiFluidSystemSPH::FsiSphBody b;
            b.fsi_body = fb;
            // CreateRigidBodyBce: shape position plus marker in the body frame, then the body frame.
            for (const auto& q : sphere[id]) {
                b.bce.push_back(fb->body->TransformPointLocalToParent(offset + q));
                const ChVector3d l = offset + q;
                out << id << " l " << l.x() << ' ' << l.y() << ' ' << l.z() << '\n';
            }
            p.ProcessBody(b);
            out << id << " c " << ref.x() << ' ' << ref.y() << ' ' << ref.z() << '\n';
            out << id << " o " << offset.x() << ' ' << offset.y() << ' ' << offset.z() << '\n';
        }
        if (id >= 14 && id <= 16) {
            ChAABB fluid_box, all;
            for (const auto& q : p.m_sph) { fluid_box += p.Grid2Point(q) + p.m_offset_sph; all += p.Grid2Point(q) + p.m_offset_sph; }
            for (const auto& q : p.m_bce) all += p.Grid2Point(q) + p.m_offset_bce;
            ChAABB dom(fluid_box.min - ChVector3d(d0 / 2), fluid_box.max + ChVector3d(d0 / 2));
            if (id == 14) {
                dom.min.z() = fluid_box.min.z() - 1e-9;
                dom.max.z() = dom.min.z() + (fluid_box.max.z() - fluid_box.min.z()) + d0;
            } else {
                dom.min.z() = all.min.z() - layers * d0;
                dom.max.z() = all.max.z() + layers * d0;
            }
            p.SetComputationalDomain(dom, id == 14 ? BC_ALL_PERIODIC : BoundaryConditions{BCType::PERIODIC, BCType::PERIODIC, BCType::NONE});
        }
        for (const auto& q : fea[id]) p.m_sph.erase(p.Snap2Grid(q - p.m_offset_sph));
        p.Initialize();
        auto& s = *p.m_sysSPH;
        dump(out, id, 'f', p.m_sph, s.sph);
        dump(out, id, 'w', p.m_bce, s.bce);
        if (id == 24) {
            const ChFramed frame(ChVector3d(-0.06, -0.1, 0.36), QuatFromAngleAxis(0.3, ChVector3d(1, 1, 0).GetNormalized()));
            std::vector<ChVector3d> plate;
            for (int i = -1; i <= 1; i++)
                for (int j = 0; j <= 1; j++) plate.push_back(ChVector3d(i * d0, j * d0, 0));
            const size_t first = s.bce.size();
            s.AddBCEBoundary(plate, frame);
            for (size_t i = first; i < s.bce.size(); i++) {
                out << id << " w " << s.bce[i].x() << ' ' << s.bce[i].y() << ' ' << s.bce[i].z() << '\n';
                out << id << " p " << plate[i - first].x() << ' ' << plate[i - first].y() << ' ' << plate[i - first].z() << '\n';
            }
            const auto& q = frame.GetRot();
            out << id << " x " << frame.GetPos().x() << ' ' << frame.GetPos().y() << ' ' << frame.GetPos().z() << '\n';
            out << id << " q " << q.e1() << ' ' << q.e2() << ' ' << q.e3() << '\n';
        }
        out << id << " d " << s.domain.min.x() << ' ' << s.domain.min.y() << ' ' << s.domain.min.z() << '\n';
        out << id << " D " << s.domain.max.x() << ' ' << s.domain.max.y() << ' ' << s.domain.max.z() << '\n';
        // The moves of the patch: Synchronize before each step with the wheel at its position of that step. A move
        // shifts the walls by spacing (m_Ishift + 1), moves the particles of the source box (m_rearAABB) onto the
        // grid box m_IfrontAABB, both taken before the call, and leaves the computational domain written here.
        for (int step = 0; patch && step < steps; step++) {
            const ChAABB src = terrain.m_rearAABB;
            const ChIntAABB dest = terrain.m_IfrontAABB;
            const double shift = d0 * (terrain.m_Ishift + 1);
            sentinel->SetPos(path[step]);
            terrain.Synchronize(step * dt);
            if (!terrain.m_moved)
                continue;
            const ChAABB dom = s.domain;
            moves << id << ' ' << step << ' ' << shift << " 0 0";
            for (double v : {src.min.x(), src.min.y(), src.min.z(), src.max.x(), src.max.y(), src.max.z()}) moves << ' ' << v;
            for (int v : {dest.min.x(), dest.min.y(), dest.min.z(), dest.max.x(), dest.max.y(), dest.max.z()}) moves << ' ' << v;
            for (double v : {dom.min.x(), dom.min.y(), dom.min.z(), dom.max.x(), dom.max.y(), dom.max.z()}) moves << ' ' << v;
            moves << '\n';
        }
    }
    return 0;
}
CPP
} > "$tmp/problem.cpp"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -I"$tmp" -I"$tmp/shim" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -I"$eigen" "$tmp/problem.cpp" -o "$tmp/problem" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/problem" "$tmp/cases.txt" "$tmp/sphere.txt" "$tmp/scene.txt" "$tmp/motion.txt" "$tmp/moves.txt" "$tmp/fea.txt"

# 3. The host driver of the kernels.
{
sph_host_prologue
cat <<'CPP'
#include <algorithm>
#include <climits>
#include <cstring>
#include <map>
#include <numeric>
#include <string>
#include <pthread.h>
#include <thread>
#include "meshes.h"
#include "chrono_fsi/sph/math/SphExactLinearSolvers.cuh"
namespace chrono { namespace fsi { namespace sph {
static uint sharedHash[2];  // the dynamic shared memory of findCellStartEndD, one thread per block
static void __syncthreads() {}
// SphGeneral.cuh declares countersD for device compilers only: a stand-in with the two counts the BCE kernels read.
static struct {
    size_t numRigidMarkers, startRigidMarkers, numAllMarkers, numMesh1DMarkers, startMesh1DMarkers, numMesh2DMarkers, startMesh2DMarkers, numFsiBodies, numFsiNodes1D,
        numFsiNodes2D, numFsiElements1D, numFsiElements2D;
} countersD;
// Shifting of the implicit step keeps the self entry of each list in its inner sum (compiled) or leaves it out (default).
static bool isph_compiled = false;
CPP
sed -n '/^struct ActiveDomain {/,/^};/p' "$sph/SphDataManager.cuh"
sed -n '/^__device__ int32_t inAABB(/,/^}/p' "$sph/SphFluidDynamics.cu"
sed -n '/^__device__ void checkActivityD(/,/^}/p' "$sph/SphFluidDynamics.cu"
sed -n '/^__device__ static unsigned int domainGuardPrintCountD/p' "$sph/SphFluidDynamics.cu"
echo 'static unsigned int atomicAdd(unsigned int* address, unsigned int value) { unsigned int old = *address; *address += value; return old; }'
sed -n '/^__global__ void UpdateActivityD(/,/^}/p' "$sph/SphFluidDynamics.cu"
sed -n '/^static void TransformAABB(/,/^}/p' "$sph/SphDataManager.cu"
for k in fillActiveListD calcHashD findCellStartEndD OriginalToSortedD reorderDataD neighborSearchNum neighborSearchID; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphCollisionSystem.cu" | sed 's/extern __shared__ uint sharedHash\[\];.*//'
done
for k in CfdAdamiBC_D CrmAdamiBC_D calcKernelSupport_D CfdHolmesBC_D CrmHolmesBC_D; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphForceWCSPH.cu"
done
for k in calc_G_Matrix calc_A_Matrix calc_L_Matrix; do
    sed -n "/^__device__ __inline__ void $k(/,/^}/p" "$sph/SphForceWCSPH.cu"
done
sed -n '/^__device__ inline Real3 GradientOperator(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__device__ inline Real4 LaplacianOperator(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__device__ inline Real4$/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__global__ void CfdCalcRHS_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__device__ inline Real4 CrmCalcDvDt_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
sed -n '/^__global__ void CrmCalcRHS_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
echo 'template <ShiftingMethod SHIFT>'
sed -n '/^__device__ void ShiftingAccumulateNeighborContrib(/,/^}/p' "$sph/SphForceWCSPH.cu"
echo 'template <ShiftingMethod SHIFT>'
sed -n '/^__global__ void Calc_Shifting_D(/,/^}/p' "$sph/SphForceWCSPH.cu"
for f in PositionEulerStep PositionMidpointStep VelocityEulerStep DensityEulerStep TauEulerStep; do
    sed -n "/^__device__ void $f(/,/^}/p" "$sph/SphFluidDynamics.cu"
done
for k in EulerStep_D MidpointStep_D CopySortedToOriginalWCSPH_D CopySortedToOriginalISPH_D ApplyPeriodicBoundaryX_D ApplyPeriodicBoundaryY_D ApplyPeriodicBoundaryZ_D; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphFluidDynamics.cu"
done
# The density re-initialization of SphForceWCSPH (an overload of the calcRho_kernel of SphGeneral.cu).
sed -n '/^__global__ void calcRho_kernel(/,/^}/p' "$sph/SphForceWCSPH.cu"
# The implicit step: SphGeneral.cu (operators, Jacobi iteration) and SphForceISPH.cu (the stages of ForceSPH); the
# guard of the inner sum of Shifting gains the runtime switch isph_compiled.
for k in calcRho_kernel Function_Gradient_Laplacian_Operator Jacobi_SOR_Iter Update_AND_Calc_Res; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphGeneral.cu"
done
sed -n '/^__device__ void BCE_Vel_Acc(/,/^}/p' "$sph/SphForceISPH.cu"
for k in V_star_Predictor Pressure_Equation Velocity_Correction_and_update; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphForceISPH.cu"
done
sed -n '/^__global__ void Shifting(/,/^}/p' "$sph/SphForceISPH.cu" | sed 's/^        if (d > 0)$/        if (d > 0 \&\& (isph_compiled || j != i_idx))/'
for k in CalcRigidBceAcceleration_D UpdateBodyMarkerState_D UpdateBodyMarkerStateUnsorted_D CalcFeaMesh1DBceAcceleration_D CalcFeaMesh2DBceAcceleration_D \
    CalcNodeDir1D_D UpdateSegmentNormals1D_D UpdateMeshMarker1DState_D UpdateMeshMarker1DStateUnsorted_D UpdateMeshMarker2DState_D UpdateMeshMarker2DStateUnsorted_D; do
    sed -n "/^__global__ void $k(/,/^}/p" "$sph/SphBceManager.cu"
done
# CalcMeshForces_D runs on 256 threads per block that meet at a barrier in place of __syncthreads.
cat <<'CPP'
static pthread_barrier_t mesh_barrier;
static thread_local Dim3 mesh_thread;
static Real3 mesh_shared[256];
static void mesh_sync() { pthread_barrier_wait(&mesh_barrier); }
#define threadIdx mesh_thread
#define __syncthreads mesh_sync
template <uint nodes_per_marker>
CPP
sed -n '/^__global__ void CalcMeshForces_D(/,/^}/p' "$sph/SphBceManager.cu" | sed 's/extern __shared__ Real3 shared_forces\[\];/Real3* shared_forces = mesh_shared;/'
cat <<'CPP'
#undef threadIdx
#undef __syncthreads
}}}
namespace thrust {
template <class T> using host_vector = std::vector<T>;
template <class T> using device_vector = std::vector<T>;
}
namespace chrono { namespace fsi { namespace sph {
template <class Connectivity>
CPP
sed -n '/^void SetMeshForceMap(/,/^}/p' "$sph/SphBceManager.cu"
# The functors of SphParticleRelocator.cu, on tuples of references; the class holds only its properties here.
cat <<'CPP'
namespace thrust { using std::get; }
class SphParticleRelocator {
  public:
CPP
sed -n '/^    struct DefaultProperties {/,/^    };/p' "$sph/SphParticleRelocator.cuh"
echo '};'
for f in shift_op inaabb_op togrid_op; do
    sed -n "/^struct $f {/,/^};/p" "$sph/SphParticleRelocator.cu"
done
echo '}}}'
sph_host_epilogue
cat <<'CPP'
// One thread per block, blocks in index order.
template <class F>
static void launch(uint n, F f) {
    blockDim.x = 1;
    threadIdx.x = 0;
    for (uint i = 0; i < n; i++) {
        blockIdx.x = i;
        f();
    }
}
template <uint N>
static void mesh_forces(std::vector<Real3>& forces, const std::vector<uint>& offsets, const std::vector<uint>& contributions, const std::vector<Real4>& deriv,
                        const std::vector<Real3>& coords, const std::vector<uint>& map, uint start) {
    pthread_barrier_init(&mesh_barrier, nullptr, 256);
    blockDim.x = 256;
    for (size_t node = 0; node < forces.size(); node++) {
        blockIdx.x = unsigned(node);
        std::vector<std::thread> threads;
        for (unsigned t = 0; t < 256; t++)
            threads.emplace_back([&, t] {
                mesh_thread.x = t;
                CalcMeshForces_D<N>(forces.data(), offsets.data(), contributions.data(), deriv.data(), coords.data(), map.data(), start, paramsD.markerMass);
            });
        for (auto& th : threads) th.join();
    }
    pthread_barrier_destroy(&mesh_barrier);
}
static void fail(const char* what) {
    std::fprintf(stderr, "%s\n", what);
    std::exit(1);
}
struct Markers {
    std::vector<Real4> pos, rpm;
    std::vector<Real3> vel, td, to, pc;
    void resize(size_t n) {
        pos.resize(n); rpm.resize(n); vel.resize(n); td.resize(n, mR3(0)); to.resize(n, mR3(0)); pc.resize(n, mR3(0));
    }
};
struct Case {
    int id, problem, rheology, integrator, layers, steps, init, detail;
    double d0, dt, tank[3], zc, radius, zero;
};
static bool crm_rows = false;
static void put(std::vector<double>& r, const Real3& v) { r.push_back(v.x); r.push_back(v.y); r.push_back(v.z); }
static void rowv(int tag, const std::vector<double>& v) {
    csv << tag;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
static void state_row(int tag, int c, int step, int i, const Markers& m, size_t k) {
    std::vector<double> r = {double(c), double(step), double(i)};
    put(r, mR3(m.pos[k]));
    put(r, m.vel[k]);
    r.push_back(m.rpm[k].x);
    r.push_back(m.rpm[k].y);
    if (crm_rows) { put(r, m.td[k]); put(r, m.to[k]); put(r, m.pc[k]); }
    rowv(tag, r);
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    std::ifstream in(argv[2]), scene_in(argv[3]), motion_in(argv[4]), moves_in(argv[5]);
    std::ifstream fea_in(argv[6]);
    struct FeaLine { char kind; int dim; uint element; Real3 a, b; };
    std::map<int, std::vector<FeaLine>> fea;
    {
        int id, dim;
        uint element;
        std::string kind;
        double a[6];
        while (fea_in >> id >> kind >> dim >> element >> a[0] >> a[1] >> a[2] >> a[3] >> a[4] >> a[5])
            fea[id].push_back({kind[0], dim, element, mR3(a[0], a[1], a[2]), mR3(a[3], a[4], a[5])});
    }
    std::map<int, std::vector<std::pair<char, Real3>>> scene;
    {
        int id;
        std::string kind;
        double x, y, z;
        while (scene_in >> id >> kind >> x >> y >> z) scene[id].push_back({kind[0], mR3(x, y, z)});
    }
    // Patch moves per case and step: wall shift, source box, destination grid box, computational domain after.
    std::map<int, std::map<int, std::vector<double>>> moves;
    {
        int id, step;
        std::vector<double> m(21);
        while (moves_in >> id >> step) {
            for (auto& x : m) moves_in >> x;
            moves[id][step] = m;
        }
    }
    // Body states per case and step: position, quaternion, velocity, acceleration, angular velocity and acceleration.
    std::map<int, std::vector<std::vector<double>>> motion;
    {
        int id, step;
        std::vector<double> b(19);
        while (motion_in >> id >> step) {
            for (auto& x : b) motion_in >> x;
            motion[id].push_back(b);
        }
    }
    Case k;
    while (in >> k.id >> k.problem >> k.rheology >> k.integrator >> k.d0 >> k.layers >> k.dt >> k.steps >> k.tank[0] >> k.tank[1] >> k.tank[2] >> k.zc >> k.radius >> k.zero >> k.init >>
           k.detail) {
        if (k.id == 24) {
            csv.close();
            csv.open(argv[7]);
        }
        const bool crm = k.problem == 1;
        crm_rows = crm;
        // Parameters (ChFsiParamsSPH defaults where the case does not set them).
        paramsD = ChFsiParamsSPH();
        paramsD.physics_problem = crm ? PhysicsProblem::CRM : PhysicsProblem::CFD;
        paramsD.kernel_type = KernelType::CUBIC_SPLINE;
        paramsD.d0 = k.d0;
        paramsD.h = crm ? 1.2 * k.d0 : k.d0;
        paramsD.ooh = 1 / paramsD.h;
        paramsD.h_multiplier = 2;
        paramsD.free_flow_duration = (k.id == 17 || k.id == 29) ? 2e-4 : 0;
        paramsD.volume0 = k.d0 * k.d0 * k.d0;
        paramsD.epsMinMarkersDis = 0.01;
        paramsD.gravity = mR3(0, 0, crm ? -9.81 : -9.8);
        paramsD.bodyForce3 = mR3(0);
        paramsD.free_surface_threshold = 2.4;
        paramsD.use_consistent_gradient_discretization = k.id == 28;
        paramsD.use_consistent_laplacian_discretization = k.id == 28;
        paramsD.base_pressure = 0;
        paramsD.eos_type = EosType::TAIT;
        if (!crm) {
            // sph_model.yaml and sph_solver.yaml of data/yaml/fsi/sphere_drop
            paramsD.rho0 = 1000;
            paramsD.mu0 = 1.0;
            paramsD.Cs = 10 * 4.538;
            paramsD.viscosity_method = ViscosityMethod::ARTIFICIAL_UNILATERAL;
            paramsD.artificial_viscosity = 0.03;
            paramsD.use_delta_sph = true;
            paramsD.density_delta = 0.1;
            paramsD.shifting_method = ShiftingMethod::XSPH;
            paramsD.shifting_xsph_eps = 0.5;
        } else {
            paramsD.rho0 = 1700;
            paramsD.mu0 = 0.001;
            const double E = 1e6, nu = 0.3;
            paramsD.E_young = E;
            paramsD.Nu_poisson = nu;
            paramsD.G_shear = E / (2 * (1 + nu));
            paramsD.INV_G_shear = 1 / paramsD.G_shear;
            paramsD.K_bulk = E / (3 * (1 - 2 * nu));
            paramsD.Cs = std::sqrt(paramsD.K_bulk / paramsD.rho0);
            paramsD.rheology_model_crm = k.rheology == 1 ? RheologyCRM::MCC : RheologyCRM::MU_OF_I;
            paramsD.viscosity_method = ViscosityMethod::ARTIFICIAL_BILATERAL;
            paramsD.artificial_viscosity = 0.5;
            paramsD.use_delta_sph = false;
            paramsD.density_delta = 0.1;
            paramsD.mu_fric_s = 0.7;
            paramsD.mu_fric_2 = 0.7;
            paramsD.mu_I0 = 0.03;
            paramsD.ave_diam = 0.005;
            paramsD.Coh_coeff = 0;
            paramsD.mcc_M = 1.0;
            paramsD.mcc_kappa = 0.01;
            paramsD.mcc_lambda = 0.05;
            paramsD.mcc_v_lambda = 1.8;
            paramsD.shifting_method = ShiftingMethod::NONE;
        }
        paramsD.integration_scheme = k.integrator == 3 ? IntegrationScheme::IMPLICIT_SPH : k.integrator == 2 ? IntegrationScheme::SYMPLECTIC : k.integrator == 1 ? IntegrationScheme::RK2 : IntegrationScheme::EULER;
        // The implicit cases: the defaults of ChFsiFluidSystemSPH (Conservative_Form, gradient and Laplacian type 0,
        // PPE_relaxation 1, no pressure constraint, Alpha the default h of 1.2 x 0.01 m, shifting_beta_implicit 1) with
        // the Jacobi tolerance and limit of the case: 9 the defaults (absolute tolerance 0, 1000 iterations), 10 a
        // tolerance that stops the pressure iteration early, 11 a limit of 2 iterations below the minimum of 3, with
        // the compiled self term of Shifting; 19 the density-based projection with shifting_beta_implicit 0.5.
        paramsD.d0_multiplier = paramsD.h / paramsD.d0;  // SetKernelMultiplier (h = d0 for the fluid cases)
        paramsD.Conservative_Form = true;
        paramsD.gradient_type = 0;
        paramsD.laplacian_type = 0;
        paramsD.PPE_relaxation = 1;
        paramsD.Pressure_Constraint = false;
        paramsD.ClampPressure = false;
        paramsD.non_newtonian = false;
        paramsD.use_density_based_projection = k.id == 19;
        paramsD.Alpha = Real(1.2) * Real(0.01);
        paramsD.Apply_BC_U = false;
        paramsD.shifting_beta_implicit = k.id == 19 ? 0.5 : k.id == 25 ? 0 : 1;
        paramsD.LinearSolver_Abs_Tol = (k.id == 10 || k.id == 30) ? 1e-5 : 0;
        paramsD.LinearSolver_Max_Iter = k.id == 11 ? 2 : 1000;
        isph_compiled = k.id == 11 || k.id == 25;
        // Particle mass: the kernel sum of ChFsiFluidSystemSPH::Initialize.
        {
            ChFsiParamsSPH* m_paramsH = &paramsD;
CPP
# The first copy of the block (Initialize; a second copy sits in a later member function).
awk '/^    \/\/ Initialize SPH particle mass and number of neighbors$/ { on = 1; next } on && /^    {$/ { next } on && /^    }$/ { exit } on' \
    "$root/src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp"
cat <<'CPP'
        }
        // Markers: fluid, walls, body (FsiDataManager::AddSphParticle and AddBceMarker).
        std::vector<Real3> fluid, wall, body;
        Real3 dmin = mR3(0), dmax = mR3(0), center = mR3(0), offset = mR3(0);
        for (const auto& e : scene[k.id]) {
            if (e.first == 'f') fluid.push_back(e.second);
            if (e.first == 'w') wall.push_back(e.second);
            if (e.first == 'l') body.push_back(e.second);
            if (e.first == 'd') dmin = e.second;
            if (e.first == 'D') dmax = e.second;
            if (e.first == 'c') center = e.second;
            if (e.first == 'o') offset = e.second;
        }
        // The FEA meshes: markers with their global elements, connectivity with global nodes, per dimension.
        std::vector<Real3> mcoords[2], normals1, npos[2], nvel[2], nacc[2], ndir[2], nforce[2];
        std::vector<uint3> msolids[2], tris;
        std::vector<uint2> segs;
        std::vector<uint> offsets[2], contributions[2];
        std::vector<ActiveDomain> node_box[2];
        for (const auto& l : fea[k.id]) {
            if (l.kind == 'n') normals1.push_back(l.a);
            if (l.kind == 'm') { mcoords[l.dim - 1].push_back(l.a); msolids[l.dim - 1].push_back(uint3{0u, l.element, l.element}); }
        }
        const size_t n1 = mcoords[0].size(), n2 = mcoords[1].size(), nm = n1 + n2;
        const int directions = nm > 0 ? fea_directions(k.id) : 0;
        const size_t nf = fluid.size(), nw = wall.size(), nb = body.size(), nend = nf + nw + nb, n = nend + nm;
        // The nodes of step `step`: constant accelerations; the EXACT directions lie near the segments.
        std::vector<Real3> ref[2], v0[2], a0[2];
        auto set_nodes = [&](int step) {
            const double t = step * k.dt;
            for (int d = 0; d < 2; d++)
                for (size_t j = 0; j < ref[d].size(); j++) {
                    npos[d][j] = ref[d][j] + v0[d][j] * t + a0[d][j] * (0.5 * t * t);
                    nvel[d][j] = v0[d][j] + a0[d][j] * t;
                }
        };
        if (nm > 0) {
            int mesh_index[2] = {0, 0};
            const bool boxes = k.id == 26 || k.id == 27 || k.id == 31;
            for (const auto& def : fea_meshes()) {
                const int d = def.dim - 1;
                const uint first = (uint)ref[d].size();
                size_t markers = 0;
                const uint e0 = uint(d == 0 ? segs.size() : tris.size());
                for (const auto& m : msolids[d]) markers += m.z >= e0 && m.z < e0 + def.elements.size();
                // SetActiveDomainMesh1D and SetActiveDomainMesh2D, then the default of SetActiveDomain.
                const int im = mesh_index[d]++;
                ActiveDomain box;
                box.inverted = !boxes;
                double flag = 0;
                if (k.id == 26 || k.id == 31) {
                    box.inverted = im == d ? false : true;
                    box.a_min = d == 0 ? mR3(-0.06) : mR3(-0.05, -0.06, -0.04);
                    box.a_max = d == 0 ? mR3(0.06) : mR3(0.07, 0.05, 0.08);
                    flag = im == d;
                }
                if (k.id == 27) {
                    flag = d == 1 && im == 0;
                    box.a_min = flag ? mR3(-0.03, -0.02, -0.04) : mR3(-0.05);
                    box.a_max = flag ? mR3(0.04, 0.03, 0.02) : mR3(0.05);
                }
                const Real3 env = mR3(2 * paramsD.h_multiplier * paramsD.h);
                box.e_min = box.a_min - env;
                box.e_max = box.a_max + env;
                rowv(21, {double(k.id), double(def.dim), double(im), double(def.nodes.size()), double(def.elements.size()), double(markers), double(fea_pattern(k.id, def.dim)),
                          double(fea_remove_center(k.id, def.dim)), double(directions), flag, flag * box.a_min.x, flag * box.a_min.y, flag * box.a_min.z, flag * box.a_max.x,
                          flag * box.a_max.y, flag * box.a_max.z});
                for (size_t e = 0; e < def.elements.size(); e++) {
                    const auto& el = def.elements[e];
                    std::vector<double> r = {double(k.id), double(def.dim), double(im), double(e)};
                    for (int i : el) r.push_back(i);
                    for (int i : def.owns[e]) r.push_back(i);
                    rowv(22, r);
                    if (d == 0) segs.push_back(uint2{first + el[0], first + el[1]});
                    else tris.push_back(uint3{first + el[0], first + el[1], first + el[2]});
                }
                for (size_t j = 0; j < def.nodes.size(); j++) {
                    const auto& x = def.nodes[j];
                    const double i = double(ref[d].size());
                    ref[d].push_back(mR3(x[0], x[1], x[2]));
                    v0[d].push_back(mR3(0.2 * std::sin(i + 1 + d), 0.15 * std::cos(2 * i), -0.1 * (j % 2)));
                    a0[d].push_back(mR3(5 * std::sin(i), -4, 3 * std::cos(i)));
                    node_box[d].push_back(box);
                    if (d == 0) {
                        const auto &a = def.nodes[j == 0 ? 0 : j - 1], &b = def.nodes[j == 0 ? 1 : j];
                        ndir[0].push_back(get_normalized(get_normalized(mR3(b[0] - a[0], b[1] - a[1], b[2] - a[2])) + mR3(0.05, 0.03 * i, -0.02)));
                    } else
                        ndir[1].push_back(mR3(0));
                }
            }
            for (int d = 0; d < 2; d++) {
                npos[d] = nvel[d] = ref[d];
                nacc[d] = a0[d];
                nforce[d].assign(ref[d].size(), mR3(0));
            }
            if (directions != 2) std::fill(ndir[0].begin(), ndir[0].end(), mR3(0));
            // The host connectivity of FsiDataManager is signed.
            std::vector<int2> host_segs;
            std::vector<int3> host_tris;
            for (const auto& e : segs) host_segs.push_back(int2{int(e.x), int(e.y)});
            for (const auto& e : tris) host_tris.push_back(int3{int(e.x), int(e.y), int(e.z)});
            SetMeshForceMap(ref[0].size(), host_segs, msolids[0], offsets[0], contributions[0]);
            SetMeshForceMap(ref[1].size(), host_tris, msolids[1], offsets[1], contributions[1]);
            set_nodes(0);
        }
        countersD.numMesh2DMarkers = n2;
        countersD.startMesh1DMarkers = nend;
        countersD.startMesh2DMarkers = nend + n1;
        countersD.numFsiElements1D = segs.size();
        countersD.numFsiElements2D = tris.size();
        // UpdateMeshMarker1DState and UpdateMeshMarker2DState (sorted arrays), or their Initial forms without a map.
        auto place_meshes = [&](std::vector<Real4>& pos, std::vector<Real3>& vel, const uint* map) {
            countersD.numMesh1DMarkers = n1;
            if (directions == 1) {
                std::vector<uint> nodes(2 * segs.size());
                std::vector<Real3> dirs(nodes.size());
                launch((uint)segs.size(), [&] { CalcNodeDir1D_D(nodes.data(), dirs.data(), npos[0].data(), segs.data()); });
                std::fill(ndir[0].begin(), ndir[0].end(), mR3(0));
                for (size_t i = 0; i < nodes.size(); i++) ndir[0][nodes[i]] += dirs[i];
                for (auto& d : ndir[0]) d = get_normalized(d);
            }
            launch((uint)segs.size(), [&] { UpdateSegmentNormals1D_D(normals1.data(), npos[0].data(), segs.data()); });
            const Real3 *p1 = npos[0].data(), *w1 = nvel[0].data(), *p2 = npos[1].data(), *w2 = nvel[1].data();
            const bool use = directions != 0;
            if (map) {
                launch((uint)n1, [&] { UpdateMeshMarker1DState_D(pos.data(), vel.data(), p1, w1, use, ndir[0].data(), segs.data(), normals1.data(), msolids[0].data(), mcoords[0].data(), map); });
                launch((uint)n2, [&] { UpdateMeshMarker2DState_D(pos.data(), vel.data(), p2, w2, use, ndir[1].data(), tris.data(), msolids[1].data(), mcoords[1].data(), map); });
            } else {
                launch((uint)n1, [&] { UpdateMeshMarker1DStateUnsorted_D(pos.data(), vel.data(), p1, w1, use, ndir[0].data(), segs.data(), normals1.data(), msolids[0].data(), mcoords[0].data()); });
                launch((uint)n2, [&] { UpdateMeshMarker2DStateUnsorted_D(pos.data(), vel.data(), p2, w2, use, ndir[1].data(), tris.data(), msolids[1].data(), mcoords[1].data()); });
            }
        };
        Markers orig;
        orig.resize(n);
        const double gz = std::abs(paramsD.gravity.z), c2 = paramsD.Cs * paramsD.Cs;
        const bool mcc = crm && paramsD.rheology_model_crm == RheologyCRM::MCC;
        auto mcc_pressure = [&](double pressure) {
            return std::max(pressure, double(paramsD.rho0) * gz * paramsD.d0 / 4);
        };
        auto mcc_state = [&](Real pressure) {
            Real pc = 1.01 * pressure;
            Real sv = paramsD.mcc_v_lambda - paramsD.mcc_lambda * std::log(pc / 1000.) +
                      paramsD.mcc_kappa * std::log(pc / pressure);
            return mR3(pc, 0.0, sv);
        };
        for (size_t i = 0; i < nf; i++) {
            // DepthPressurePropertiesCallback::set
            double p0 = paramsD.rho0 * gz * (k.zero - fluid[i].z);
            double rho = paramsD.rho0 + p0 / c2;
            p0 += paramsD.base_pressure;
            if (mcc)
                p0 = mcc_pressure(p0);
            orig.pos[i] = mR4(fluid[i], paramsD.h);
            // The lateral flow of case 16 (ParticlePropertiesCallback::v0), else at rest.
            orig.vel[i] = k.id == 16 ? mR3(12, -11, 0) : mR3(0);
            orig.rpm[i] = mR4(rho, p0, paramsD.mu0, -1);
            if (crm) {
                orig.td[i] = mR3(-p0);
                orig.to[i] = mR3(0);
                if (mcc)
                    orig.pc[i] = mcc_state(p0);
            }
        }
        for (size_t i = 0; i < nw + nb + nm; i++) {
            size_t j = nf + i;
            orig.pos[j] = mR4(i < nw ? wall[i] : i < nw + nb ? body[i - nw] : mR3(0), paramsD.h);
            orig.vel[j] = mR3(0);
            orig.rpm[j] = mR4(paramsD.rho0, paramsD.base_pressure, paramsD.mu0, i < nw ? 0 : i < nw + nb ? 1 : i < nw + nb + n1 ? 2 : 3);
            if (crm && paramsD.rheology_model_crm == RheologyCRM::MCC) orig.pc[j] = mR3(1e3, 0.0, 0.0);
        }
        // The body state of FsiDataManager (one body) and SphBceManager::Initialize: UpdateBodyMarkerStateInitial
        // places the body markers from their body-frame coordinates.
        countersD.numRigidMarkers = nb;
        countersD.startRigidMarkers = nf + nw;
        std::vector<uint> bodyIds(nb, 0);
        Real3 bPos[1], bVel[1], bAcc[1], bW[1], bAlpha[1];
        Real4 bRot[1];
        auto set_body = [&](int step) {
            const auto& b = motion[k.id][step];
            bPos[0] = mR3(b[0], b[1], b[2]);
            bRot[0] = mR4(b[3], b[4], b[5], b[6]);
            bVel[0] = mR3(b[7], b[8], b[9]);
            bAcc[0] = mR3(b[10], b[11], b[12]);
            bW[0] = mR3(b[13], b[14], b[15]);
            bAlpha[0] = mR3(b[16], b[17], b[18]);
        };
        if (nb > 0) {
            set_body(0);
            launch((uint)nb, [&] { UpdateBodyMarkerStateUnsorted_D(orig.pos.data(), orig.vel.data(), body.data(), bodyIds.data(), bPos, bRot, bVel, bW); });
        }
        if (nm > 0) {
            place_meshes(orig.pos, orig.vel, nullptr);
            for (int d = 0; d < 2; d++)
                for (size_t i = 0; i < mcoords[d].size(); i++) {
                    std::vector<double> r = {double(k.id), double(d + 1), double(i), double(msolids[d][i].z)};
                    put(r, mcoords[d][i]);
                    put(r, mR3(orig.pos[nend + (d == 0 ? 0 : n1) + i]));
                    rowv(23, r);
                }
            std::vector<Real3> plate;
            Real3 x = mR3(0), q = mR3(0);
            for (const auto& e : scene[k.id]) {
                if (e.first == 'p') plate.push_back(e.second);
                if (e.first == 'x') x = e.second;
                if (e.first == 'q') q = e.second;
            }
            for (size_t i = 0; i < plate.size(); i++) {
                std::vector<double> r = {double(k.id)};
                put(r, plate[i]);
                put(r, wall[nw - plate.size() + i]);
                rowv(27, r);
            }
            if (!plate.empty()) row(28, {double(k.id), x.x, x.y, x.z, std::sqrt(1 - dot(q, q)), q.x, q.y, q.z});
        }
        // SetComputationalDomain and the grid quantities of ChFsiFluidSystemSPH::Initialize.
        // DeriveDomainGridQuantities: the periodic flags of the case, unbounded cell indices on a periodic axis.
        paramsD.x_periodic = k.id >= 14 && k.id <= 16;
        paramsD.y_periodic = k.id >= 14 && k.id <= 16;
        paramsD.z_periodic = k.id == 14;
        paramsD.delta_pressure = mR3(0);
        // SetComputationalDomain (ChFsiProblemSPH::Initialize hands it the domain): the limits cMin and cMax that the
        // periodic kernels wrap to.
        paramsD.cMin = dmin;
        paramsD.cMax = dmax;
        paramsD.boxDims = dmax - dmin;
        Real support = paramsD.h_multiplier * paramsD.h;
        paramsD.gridSize.x = (int)floor(paramsD.boxDims.x / support);
        paramsD.gridSize.y = (int)floor(paramsD.boxDims.y / support);
        paramsD.gridSize.z = (int)floor(paramsD.boxDims.z / support);
        paramsD.worldOrigin = dmin;
        paramsD.cellSize = mR3(paramsD.boxDims.x / paramsD.gridSize.x, paramsD.boxDims.y / paramsD.gridSize.y, paramsD.boxDims.z / paramsD.gridSize.z);
        paramsD.minBounds.x = paramsD.x_periodic ? INT_MIN : 0;
        paramsD.minBounds.y = paramsD.y_periodic ? INT_MIN : 0;
        paramsD.minBounds.z = paramsD.z_periodic ? INT_MIN : 0;
        paramsD.maxBounds.x = paramsD.x_periodic ? INT_MAX : paramsD.gridSize.x - 1;
        paramsD.maxBounds.y = paramsD.y_periodic ? INT_MAX : paramsD.gridSize.y - 1;
        paramsD.maxBounds.z = paramsD.z_periodic ? INT_MAX : paramsD.gridSize.z - 1;
        row(1, {double(k.id), double(k.problem), double(k.rheology), double(k.integrator), k.d0, paramsD.h, double(k.layers), double(int(paramsD.kernel_type)), k.dt,
                double(k.steps), double(nf), double(nw), double(nb), paramsD.markerMass, paramsD.Cs, paramsD.rho0, paramsD.mu0, k.zero, k.tank[0], k.tank[1], k.tank[2],
                center.x, center.y, center.z, k.radius, dmin.x, dmin.y, dmin.z, dmax.x, dmax.y, dmax.z});
        if (nb > 0) row(16, {double(k.id), (k.detail == 2 || k.detail == 3) ? 1.0 : 0.0, offset.x, offset.y, offset.z, k.radius, (k.detail == 2 || k.detail == 3) ? 0.04 : 0.0});
        for (size_t i = 0; i < n; i++) {
            const bool is_wall = i >= nf && i < nf + nw;
            if (is_wall || k.init == 2 || (k.init == 0 && i < nf)) continue;
            std::vector<double> r = {double(k.id), double(i), orig.rpm[i].w};
            put(r, mR3(orig.pos[i]));
            put(r, orig.vel[i]);
            r.push_back(orig.rpm[i].x);
            r.push_back(orig.rpm[i].y);
            r.push_back(orig.rpm[i].z);
            if (crm) { put(r, orig.td[i]); put(r, orig.to[i]); put(r, orig.pc[i]); }
            rowv(2, r);
        }
        // Step data.
        std::vector<int32_t> act(n, 1), ext(n, 1);
        uint na_ext = (uint)n;
        std::vector<uint> prefix(n), activeList(n), hash(n), index(n), si(n), sh(n), toSorted(n);
        const uint numCells = uint(paramsD.gridSize.x * paramsD.gridSize.y * paramsD.gridSize.z);
        std::vector<uint> cellStart(numCells), cellEnd(numCells), num(n + 1);
        std::vector<uint> list;
        Markers y, ytmp;
        y.resize(n);
        ytmp.resize(n);
        std::vector<int32_t> sortedAct(n);
        std::vector<Real4> deriv(n);
        std::vector<Real3> xsph(n), dtd(n), dto(n), bceAcc(n);
        std::vector<uint> fs(n);
        std::vector<Real> div(n), courant(n), accdt(n);
        std::vector<Real4> derivOrig(n);
        bool err = false;
        // ApplyBoundaryConditions: the periodic kernel of each periodic axis, x, y, z in turn.
        auto apply_bc = [&](Markers& m) {
            const uint na = na_ext;
            if (paramsD.x_periodic) launch(na, [&] { ApplyPeriodicBoundaryX_D(m.pos.data(), m.rpm.data(), na); });
            if (paramsD.y_periodic) launch(na, [&] { ApplyPeriodicBoundaryY_D(m.pos.data(), m.rpm.data(), na); });
            if (paramsD.z_periodic) launch(na, [&] { ApplyPeriodicBoundaryZ_D(m.pos.data(), m.rpm.data(), na); });
        };
        // SphForceWCSPH::ForceSPH: the counter density_initialization (0 at construction) and density_reinit_steps
        // (5 for case 14, 0 for case 15, else the default INT_MAX of ChFsiParamsSPH).
        const bool holmes = k.id >= 20 && k.id < 24;  // BoundaryMethod::HOLMES
        int density_initialization = 0;
        const int density_reinit_steps = k.id == 14 ? 5 : (k.id == 15 || k.id == 16) ? 0 : INT_MAX;
        auto force_sph = [&](Markers& m, int step, int stage, bool dump) {
            const uint na = na_ext;
            if (density_initialization >= density_reinit_steps) {
                std::vector<Real4> old = m.rpm;  // rhoPresMuD_old
                launch(na, [&] { calcRho_kernel(m.pos.data(), m.rpm.data(), old.data(), num.data(), list.data(), na, density_initialization); });
                density_initialization = 0;
            }
            density_initialization++;
            std::vector<Real2> support(holmes ? n : 0);  // sortedKernelSupport of CrmApplyBC and CfdApplyBC
            if (holmes) launch(na, [&] { calcKernelSupport_D(m.pos.data(), m.rpm.data(), support.data(), num.data(), list.data(), na); });
            if (holmes && crm)
                launch(na, [&] {
                    CrmHolmesBC_D(num.data(), list.data(), m.pos.data(), support.data(), na, bceAcc.data(), m.rpm.data(), m.vel.data(), m.td.data(), m.to.data(), &err);
                });
            else if (holmes)
                launch(na, [&] { CfdHolmesBC_D(num.data(), list.data(), m.pos.data(), support.data(), na, bceAcc.data(), m.rpm.data(), m.vel.data(), &err); });
            else if (crm)
                launch(na, [&] { CrmAdamiBC_D(num.data(), list.data(), m.pos.data(), na, bceAcc.data(), m.rpm.data(), m.vel.data(), m.td.data(), m.to.data(), &err); });
            else
                launch(na, [&] { CfdAdamiBC_D(num.data(), list.data(), m.pos.data(), na, bceAcc.data(), m.rpm.data(), m.vel.data(), &err); });
            if (crm)
                launch(na, [&] {
                    CrmCalcRHS_D(m.pos.data(), m.vel.data(), m.rpm.data(), m.td.data(), m.to.data(), num.data(), list.data(), na, deriv.data(), dtd.data(), dto.data(),
                                 m.pc.data(), fs.data(), div.data(), courant.data(), accdt.data(), &err);
                });
            else
                launch(na, [&] { CfdCalcRHS_D(deriv.data(), m.pos.data(), m.vel.data(), m.rpm.data(), num.data(), list.data(), na, fs.data(), div.data(), courant.data(), accdt.data(), &err); });
            std::fill(xsph.begin(), xsph.end(), mR3(0));
            if (paramsD.shifting_method == ShiftingMethod::XSPH)
                launch(na, [&] { Calc_Shifting_D<ShiftingMethod::XSPH>(xsph.data(), m.pos.data(), m.vel.data(), m.rpm.data(), num.data(), list.data(), na, div.data(), &err); });
            if (err) fail("ForceSPH failed");
            if (dump) {
                for (size_t i = k.detail >= 2 ? nf + nw : nf; i < n; i++) {
                    uint q = toSorted[i];
                    bool fluid_neighbor = false;
                    for (uint e = num[q] + 1; e < num[q + 1]; e++) fluid_neighbor |= IsFluidParticle(m.rpm[list[e]].w);
                    if (i < nf + nw && !fluid_neighbor) continue;
                    std::vector<double> r = {double(k.id), double(step), double(i), m.rpm[q].x, m.rpm[q].y};
                    put(r, m.vel[q]);
                    if (crm) { put(r, m.td[q]); put(r, m.to[q]); }
                    rowv(10, r);
                }
                for (size_t i = 0; i < n && k.detail == 1; i++) {
                    if (i >= nf && i < nf + nw) continue;
                    uint q = toSorted[i];
                    std::vector<double> r = {double(k.id), double(step), double(i), deriv[q].x, deriv[q].y, deriv[q].z, deriv[q].w};
                    put(r, xsph[q]);
                    if (crm) { put(r, dtd[q]); put(r, dto[q]); }
                    rowv(11, r);
                }
            }
            if (nb > 0) {
                Real3 F = mR3(0), T = mR3(0);
                for (size_t i = nf + nw; i < nend; i++) {
                    uint s = toSorted[i];
                    Real3 f = mR3(deriv[s]) * paramsD.markerMass;
                    F += f;
                    T += cross(mR3(m.pos[s]) - bPos[0], f);
                }
                row(14, {double(k.id), double(step), double(stage), F.x, F.y, F.z, T.x, T.y, T.z});
            }
        };
        // SphForceISPH::ForceSPH with the Jacobi iteration (the only solver it creates), its PreProcessor without
        // calcNormalizedRho_Gi_fillInMatrixIndices (its normals and correction tensors feed no term of the conservative
        // form), then ApplyBoundaryConditions (no periodic axis here). AMatrix starts zero, as after its clear().
        const bool isph = paramsD.integration_scheme == IntegrationScheme::IMPLICIT_SPH;
        if (isph) row(18, {double(k.id), paramsD.LinearSolver_Abs_Tol, double(paramsD.LinearSolver_Max_Iter), paramsD.shifting_beta_implicit, paramsD.shifting_xsph_eps,
                           double(isph_compiled), double(paramsD.num_neighbors)});
        countersD.numAllMarkers = n;
        countersD.numMesh1DMarkers = n1;
        std::vector<Real> sumW(n), Aval, AL, Af, qOld(n), qNew(n), b1(n), res(n), Gi(9 * n, 0), Li(6 * n, 0);
        std::vector<Real3> AG, vOld(n), vNew(n), b3(n), normals(n, mR3(0)), visVel(n);
        std::vector<Real4> srTau(n, mR4(0)), srTauOrig(n, mR4(0));
        auto pre = [&](Markers& m) {
            const uint na = na_ext;
            std::fill(sumW.begin(), sumW.end(), Real(1e-3));
            launch(na, [&] { calcRho_kernel(m.pos.data(), m.rpm.data(), sumW.data(), list.data(), num.data(), &err); });
            const size_t nnz = list.size();
            if (Aval.size() != nnz) Aval.assign(nnz, 0);
            AG.assign(nnz, mR3(0));
            AL.assign(nnz, 0);
            Af.assign(nnz, 0);
            launch(na, [&] {
                Function_Gradient_Laplacian_Operator(m.pos.data(), m.vel.data(), m.rpm.data(), sumW.data(), Gi.data(), Li.data(), AL.data(), AG.data(), Af.data(), list.data(),
                                                     num.data(), &err);
            });
        };
        auto isph_force = [&](int step, bool dump) {
            const uint na = na_ext;
            int4 up;
            up.x = (int)nf; up.y = (int)(nf + nw); up.z = (int)nend; up.w = (int)n;
            Real maxVel = 0;
            for (uint q = 0; q < na; q++) maxVel = std::max(maxVel, length(y.vel[q]));
            Aval.clear();
            pre(y);
            std::fill(vOld.begin(), vOld.end(), mR3(0));
            std::fill(vNew.begin(), vNew.end(), mR3(0));
            std::fill(b3.begin(), b3.end(), mR3(0));
            std::fill(res.begin(), res.end(), Real(0));
            launch(na, [&] {
                V_star_Predictor(y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), Aval.data(), b3.data(), vOld.data(), AL.data(), AG.data(), Af.data(),
                                 sumW.data(), normals.data(), list.data(), num.data(), bRot, body.data(), bPos, bVel, bW, bAcc, bAlpha, bodyIds.data(), nvel[0].data(), nacc[0].data(), nvel[1].data(),
                                 nacc[1].data(), segs.size(), segs.data(), msolids[0].data(), mcoords[0].data(), tris.data(), msolids[1].data(), mcoords[1].data(), up, si.data(), n, Real(k.dt), &err);
            });
            int itV = 0;
            Real resV = 100;
            while ((resV > 1e-10 || itV < 3) && itV < paramsD.LinearSolver_Max_Iter) {
                launch(na, [&] { Jacobi_SOR_Iter(y.rpm.data(), Aval.data(), vOld.data(), vNew.data(), b3.data(), qOld.data(), qNew.data(), b1.data(), list.data(), num.data(), true, &err); });
                launch(na, [&] { Update_AND_Calc_Res(y.rpm.data(), vOld.data(), vNew.data(), qOld.data(), qNew.data(), res.data(), true, &err); });
                itV++;
                resV = *std::max_element(res.begin(), res.end());
            }
            std::fill(Aval.begin(), Aval.end(), Real(0));
            std::fill(b1.begin(), b1.end(), Real(0));
            std::fill(qOld.begin(), qOld.end(), Real(0));
            std::fill(qNew.begin(), qNew.end(), Real(0));
            launch(na, [&] {
                Pressure_Equation(y.pos.data(), y.vel.data(), y.rpm.data(), Aval.data(), b1.data(), vNew.data(), qNew.data(), Af.data(), AL.data(), AG.data(), sumW.data(),
                                  normals.data(), list.data(), num.data(), bRot, body.data(), bPos, bVel, bW, bAcc, bAlpha, bodyIds.data(), nvel[0].data(), nacc[0].data(), nvel[1].data(),
                                 nacc[1].data(), segs.size(), segs.data(), msolids[0].data(), mcoords[0].data(), tris.data(), msolids[1].data(), mcoords[1].data(), up, si.data(), n, nf, Real(k.dt), &err);
            });
            std::fill(res.begin(), res.end(), Real(0));
            int itP = 0;
            Real resP = 100;
            while ((resP > paramsD.LinearSolver_Abs_Tol || itP < 3) && itP < paramsD.LinearSolver_Max_Iter) {
                launch(na, [&] { Jacobi_SOR_Iter(y.rpm.data(), Aval.data(), vOld.data(), vNew.data(), b3.data(), qOld.data(), qNew.data(), b1.data(), list.data(), num.data(), false, &err); });
                launch(na, [&] { Update_AND_Calc_Res(y.rpm.data(), vOld.data(), vNew.data(), qOld.data(), qNew.data(), res.data(), false, &err); });
                itP++;
                resP = *std::max_element(res.begin(), res.end());
            }
            row(19, {double(k.id), double(step), double(itV), resV, double(itP), resP});
            {
                Real rhs = 0, after = 0, q = 0;
                for (Real x : b1) rhs += x;
                rhs /= n;
                for (Real x : b1) after += x - rhs;
                for (Real x : qNew) q += x;
                row(30, {double(k.id), double(step), maxVel, rhs, after / n, q / n / (paramsD.use_density_based_projection ? k.dt * k.dt : k.dt)});
            }
            Markers old = y;
            std::fill(visVel.begin(), visVel.end(), mR3(0));
            launch(na, [&] {
                Velocity_Correction_and_update(y.pos.data(), old.pos.data(), y.rpm.data(), old.rpm.data(), y.vel.data(), old.vel.data(), y.td.data(), y.to.data(), srTau.data(),
                                               visVel.data(), deriv.data(), vNew.data(), qNew.data(), Af.data(), AG.data(), AL.data(), list.data(), num.data(), n, maxVel,
                                               Real(k.dt), &err);
            });
            pre(y);
            old = y;
            launch(na, [&] {
                Shifting(y.pos.data(), old.pos.data(), y.rpm.data(), old.rpm.data(), y.vel.data(), old.vel.data(), visVel.data(), Af.data(), AG.data(), list.data(), num.data(), n,
                         maxVel, Real(k.dt), &err);
            });
            if (err) fail("ForceSPH (ISPH) failed");
            if (dump)
                for (size_t i = 0; i < n; i++) {
                    if (i >= nf && i < nf + nw) continue;
                    uint q = toSorted[i];
                    std::vector<double> r = {double(k.id), double(step), double(i), deriv[q].x, deriv[q].y, deriv[q].z, deriv[q].w, 0, 0, 0};
                    rowv(11, r);
                }
            if (nb > 0) {
                Real3 F = mR3(0), T = mR3(0);
                for (size_t i = nf + nw; i < nend; i++) {
                    uint s = toSorted[i];
                    Real3 f = mR3(deriv[s]);
                    F += f;
                    T += cross(mR3(y.pos[s]) - bPos[0], f);
                }
                row(14, {double(k.id), double(step), 0.0, F.x, F.y, F.z, T.x, T.y, T.z});
            }
        };
        for (int step = 0; step < k.steps; step++) {
            const bool stages = (k.detail == 1 && step == 0) || (k.detail >= 2 && (step == 0 || step == 10 || step == k.steps - 1));
            if (nb > 0) set_body(step);
            for (int d = 0; d < 2; d++)
                for (size_t j = 0; j < npos[d].size(); j++) {
                    std::vector<double> r = {double(k.id), double(step), double(d + 1), double(j)};
                    put(r, npos[d][j]);
                    put(r, nvel[d][j]);
                    put(r, nacc[d][j]);
                    put(r, directions == 2 ? ndir[d][j] : mR3(0));
                    rowv(24, r);
                }
            // CRMTerrain::Synchronize on the original arrays: BCEShift (Shift of the wall markers), SPHMoveAABB2AABB
            // (partition of the fluid particles by inaabb_op, here stable as in the port, then togrid_op on the
            // moved ones) and the domain translation of ApplyComputationalDomain (cMin, cMax, worldOrigin, boxDims;
            // the grid size and cell size of Initialize are kept).
            if (moves[k.id].count(step)) {
                const auto& mv = moves[k.id][step];
                rowv(17, [&] { std::vector<double> r = {double(k.id), double(step)}; r.insert(r.end(), mv.begin(), mv.end()); return r; }());
                const SphParticleRelocator::DefaultProperties props{paramsD.rho0, paramsD.mu0};
                auto refs = [&](size_t j) { return std::tie(orig.pos[j], orig.vel[j], orig.rpm[j], orig.td[j], orig.to[j], orig.pc[j]); };
                const shift_op shift(mR3(mv[0], mv[1], mv[2]), props);
                for (size_t j = nf; j < nf + nw; j++) shift(std::make_tuple(j - nf, refs(j)));
                const inaabb_op inside(RealAABB(mR3(mv[3], mv[4], mv[5]), mR3(mv[6], mv[7], mv[8])));
                std::vector<size_t> order;
                for (size_t j = 0; j < nf; j++) if (inside(refs(j))) order.push_back(j);
                const size_t n_move = order.size();
                for (size_t j = 0; j < nf; j++) if (!inside(refs(j))) order.push_back(j);
                const Markers before = orig;
                for (size_t q = 0; q < nf; q++) {
                    size_t j = order[q];
                    orig.pos[q] = before.pos[j]; orig.vel[q] = before.vel[j]; orig.rpm[q] = before.rpm[j];
                    orig.td[q] = before.td[j]; orig.to[q] = before.to[j]; orig.pc[q] = before.pc[j];
                }
                int3 lo, hi;
                lo.x = int(mv[9]); lo.y = int(mv[10]); lo.z = int(mv[11]);
                hi.x = int(mv[12]); hi.y = int(mv[13]); hi.z = int(mv[14]);
                const IntAABB dest(lo, hi);
                const togrid_op destination(dest, paramsD.d0, props);
                std::vector<Real3> initial;
                if (mcc) {
                    for (size_t q = 0; q < n_move; q++) {
                        const Real3 pos = destination.position(int(q));
                        const double pressure = paramsD.rho0 * gz * (k.zero - pos.z) + paramsD.base_pressure;
                        initial.push_back(mcc_state(mcc_pressure(pressure)));
                    }
                }
                const togrid_op grid(dest, paramsD.d0, props, mcc ? initial.data() : nullptr);
                for (size_t q = 0; q < n_move; q++) grid(std::make_tuple(int(q), refs(q)));
                dmin = mR3(mv[15], mv[16], mv[17]);
                dmax = mR3(mv[18], mv[19], mv[20]);
                paramsD.worldOrigin = dmin;
                paramsD.boxDims = dmax - dmin;
                paramsD.cMin = dmin;
                paramsD.cMax = dmax;
            }
            if (nb > 0 && k.detail >= 2) {
                const auto& b = motion[k.id][step];
                std::vector<double> r = {double(k.id), double(step)};
                r.insert(r.end(), b.begin(), b.end());
                rowv(15, r);
            }
            // A read-only pass through UpdateActivityD determines if the current order is usable.
            bool refresh = false;
            auto activity = [&](ActiveDomain* body_box, ActiveDomain* cable, ActiveDomain* shell, bool implicit, bool probe = false) {
                auto update = [&](uint* decision) {
                    launch((uint)n, [&] {
                        UpdateActivityD(orig.pos.data(), orig.vel.data(), nullptr, nullptr, nullptr, true, body_box, cable, shell,
                                        act.data(), ext.data(), orig.rpm.data(), step * k.dt, decision, implicit);
                    });
                };
                update(prefix.data());
                auto action = *std::max_element(prefix.begin(), prefix.end());
                if (probe) return action;
                if (action == 2) fail("incomplete pressure system");
                refresh = action == 1;
                update(nullptr);
                return action;
            };
            if (k.id == 17 || k.id == 29 || k.id == 30) {
                const Real3 half = mR3(k.id == 17 ? 0.1 : k.id == 29 ? 0.06 : 0.19), env = mR3(2 * paramsD.h_multiplier * paramsD.h);
                ActiveDomain ad;
                ad.inverted = false;
                TransformAABB(false, mR3(0) - half, half, bPos[0], bRot[0], ad.a_min, ad.a_max);
                TransformAABB(false, mR3(0) - half - env, half + env, bPos[0], bRot[0], ad.e_min, ad.e_max);
                countersD.numFsiBodies = 1;
                countersD.numFsiNodes1D = 0;
                countersD.numFsiNodes2D = 0;
                if (k.id == 30) {
                    // Neither the truncated nor the all-miss implicit probe may change marker state.
                    auto held = orig.vel;
                    auto old_act = act, old_ext = ext;
                    for (auto center : {bPos[0], mR3(10)}) {
                        ActiveDomain small{ad};
                        small.a_min = small.a_max = center;
                        small.e_min = center - env;
                        small.e_max = center + env;
                        if (activity(&small, nullptr, nullptr, true, true) != 2 || act != old_act || ext != old_ext ||
                            std::memcmp(orig.vel.data(), held.data(), n * sizeof(Real3))) fail("implicit preflight");
                    }
                }
                activity(&ad, nullptr, nullptr, k.id == 30);
            }
            if (k.id == 26 || k.id == 27 || k.id == 31) {
                std::vector<ActiveDomain> ad[2] = {node_box[0], node_box[1]};
                for (int d = 0; d < 2; d++)
                    for (size_t j = 0; j < ad[d].size(); j++)
                        for (Real3* v : {&ad[d][j].a_min, &ad[d][j].a_max, &ad[d][j].e_min, &ad[d][j].e_max}) *v = *v + npos[d][j];
                countersD.numFsiBodies = 0;
                countersD.numFsiNodes1D = ad[0].size();
                countersD.numFsiNodes2D = ad[1].size();
                paramsD.free_flow_duration = 0;
                activity(nullptr, ad[0].data(), ad[1].data(), false);
                for (size_t i = nend; i < n; i++) if (ext[i] != 1) fail("a mesh marker outside the extended boxes");
            }
            const int prox = k.id == 12 || k.id >= 29 ? 5 : 1;
            const bool search = step % prox == 0 || refresh;
            if (search) na_ext = (uint)std::count(ext.begin(), ext.end(), 1);
            const uint na = na_ext;
            if (k.id >= 29) row(32, {double(k.id), double(step), double(std::count(act.begin(), act.end(), 1)), double(na)});
            if (search) {
                // CheckActivityArrayResize: the exclusive scan of the extended activity with -1 counted as 0.
                std::transform_exclusive_scan(ext.begin(), ext.end(), prefix.begin(), 0u, std::plus<uint>(), [](int32_t e) { return e > 0 ? uint(e) : 0u; });
                launch((uint)n, [&] { fillActiveListD(prefix.data(), ext.data(), activeList.data(), (uint)n); });
                launch(na, [&] { calcHashD(hash.data(), index.data(), activeList.data(), orig.pos.data(), orig.rpm.data(), na, &err); });
                if (err) fail("calcHashD failed");
                std::vector<uint> perm(na);
                std::iota(perm.begin(), perm.end(), 0u);
                std::stable_sort(perm.begin(), perm.end(), [&](uint a, uint b) { return hash[a] < hash[b]; });
                for (uint q = 0; q < na; q++) { sh[q] = hash[perm[q]]; si[q] = index[perm[q]]; }
                std::fill(cellStart.begin(), cellStart.end(), 0);
                std::fill(cellEnd.begin(), cellEnd.end(), 0);
                sharedHash[0] = 0;
                launch(na, [&] { findCellStartEndD(cellStart.data(), cellEnd.data(), sh.data(), si.data(), na); });
                launch(na, [&] { OriginalToSortedD(toSorted.data(), si.data(), na); });
                launch(na, [&] {
                    reorderDataD(si.data(), y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), y.pc.data(), sortedAct.data(), orig.pos.data(), orig.vel.data(),
                                 orig.rpm.data(), orig.td.data(), orig.to.data(), orig.pc.data(), act.data(), na);
                });
                std::fill(num.begin(), num.end(), 0);
                launch(na, [&] { neighborSearchNum(y.pos.data(), y.rpm.data(), cellStart.data(), cellEnd.data(), na, num.data()); });
                std::exclusive_scan(num.begin(), num.end(), num.begin(), 0u);
                list.assign(num.back() + 1, 0);
                launch(na, [&] { neighborSearchID(y.pos.data(), y.rpm.data(), cellStart.data(), cellEnd.data(), na, num.data(), list.data()); });
            } else if (nb > 0) {
                launch((uint)nb, [&] { UpdateBodyMarkerState_D(y.pos.data(), y.vel.data(), body.data(), bodyIds.data(), bPos, bRot, bVel, bW, toSorted.data()); });
            }
            // ResetData, then updateBCEAcc (CalcRigidBodyBceAcceleration with the sorted map).
            std::fill(deriv.begin(), deriv.end(), mR4(0));
            std::fill(xsph.begin(), xsph.end(), mR3(0));
            std::fill(dtd.begin(), dtd.end(), mR3(0));
            std::fill(dto.begin(), dto.end(), mR3(0));
            std::fill(bceAcc.begin(), bceAcc.end(), mR3(0));
            std::fill(fs.begin(), fs.end(), 0u);
            std::fill(div.begin(), div.end(), Real(0));
            std::fill(courant.begin(), courant.end(), std::numeric_limits<Real>::max());
            std::fill(accdt.begin(), accdt.end(), std::numeric_limits<Real>::max());
            if (nb > 0)
                launch((uint)nb, [&] { CalcRigidBceAcceleration_D(bceAcc.data(), body.data(), bodyIds.data(), bRot, bW, bAcc, bAlpha, toSorted.data(), 0); });
            if (nm > 0) {
                launch((uint)n1, [&] { CalcFeaMesh1DBceAcceleration_D(bceAcc.data(), nacc[0].data(), segs.data(), msolids[0].data(), mcoords[0].data(), toSorted.data(), 0); });
                launch((uint)n2, [&] { CalcFeaMesh2DBceAcceleration_D(bceAcc.data(), nacc[1].data(), tris.data(), msolids[1].data(), mcoords[1].data(), toSorted.data(), 0); });
            }
            // GetSolidMarkerAccelerations: the same kernels in the original order, from the first marker on a solid.
            if (step == 1 && nb + nm > 0) {
                std::vector<Real3> acc(nb + nm, mR3(0));
                const uint first = uint(countersD.startRigidMarkers);
                if (nb > 0) launch((uint)nb, [&] { CalcRigidBceAcceleration_D(acc.data(), body.data(), bodyIds.data(), bRot, bW, bAcc, bAlpha, nullptr, first); });
                if (nm > 0) {
                    launch((uint)n1, [&] { CalcFeaMesh1DBceAcceleration_D(acc.data(), nacc[0].data(), segs.data(), msolids[0].data(), mcoords[0].data(), nullptr, first); });
                    launch((uint)n2, [&] { CalcFeaMesh2DBceAcceleration_D(acc.data(), nacc[1].data(), tris.data(), msolids[1].data(), mcoords[1].data(), nullptr, first); });
                }
                for (size_t i = 0; i < acc.size(); i += 5) row(29, {double(k.id), double(step), double(first + i), acc[i].x, acc[i].y, acc[i].z});
            }
            if (paramsD.integration_scheme == IntegrationScheme::IMPLICIT_SPH) {
                isph_force(step, stages);
                apply_bc(y);
            } else if (paramsD.integration_scheme == IntegrationScheme::RK2 || paramsD.integration_scheme == IntegrationScheme::SYMPLECTIC) {
                ytmp = y;  // CopySortedMarkers(y, y_tmp)
                force_sph(y, step, 0, stages);
                launch(na, [&] {
                    EulerStep_D(ytmp.pos.data(), ytmp.vel.data(), ytmp.rpm.data(), ytmp.td.data(), ytmp.to.data(), ytmp.pc.data(), xsph.data(), deriv.data(), dtd.data(),
                                dto.data(), fs.data(), sortedAct.data(), na, Real(k.dt / 2), &err);
                });
                if (err) fail("EulerStep_D failed");
                apply_bc(ytmp);
                if (stages && k.detail == 1)
                    for (size_t i = 0; i < nf; i++) state_row(12, k.id, step, int(i), ytmp, toSorted[i]);
                force_sph(ytmp, step, 1, false);
                if (paramsD.integration_scheme == IntegrationScheme::SYMPLECTIC)
                    launch(na, [&] {
                        MidpointStep_D(y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), y.pc.data(), xsph.data(), deriv.data(), dtd.data(), dto.data(),
                                       fs.data(), sortedAct.data(), na, Real(k.dt), &err);
                    });
                else {
                    launch(na, [&] {
                        EulerStep_D(y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), y.pc.data(), xsph.data(), deriv.data(), dtd.data(), dto.data(),
                                    fs.data(), sortedAct.data(), na, Real(k.dt), &err);
                    });
                    apply_bc(y);
                }
            } else {
                force_sph(y, step, 0, stages);
                launch(na, [&] {
                    EulerStep_D(y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), y.pc.data(), xsph.data(), deriv.data(), dtd.data(), dto.data(), fs.data(),
                                sortedAct.data(), na, Real(k.dt), &err);
                });
                apply_bc(y);
            }
            if (err) fail("EulerStep_D failed");
            // SphFluidDynamics::computeTimeStep after the step (GetCurrentStepSize of the next step with
            // use_variable_time_step): 0.3 times the smaller of the least Courant-viscous and acceleration time steps
            // over the listed markers, which ResetData filled with Real max and the fluid RHS kernels overwrite.
            if (k.id == 0 || k.id == 3 || k.id == 4 || k.id == 18) {
                Real mc = std::numeric_limits<Real>::max(), ma = mc;
                for (uint q = 0; q < na; q++) {
                    mc = std::min(mc, courant[q]);
                    ma = std::min(ma, accdt[q]);
                }
                row(20, {double(k.id), double(step), double(mc), double(ma), 0.3 * std::min(double(mc), double(ma))});
                // Case 18 takes it for the next step (AdvanceCFD).
                if (k.id == 18) k.dt = std::max(0.3 * std::min(double(mc), double(ma)), 1e-6);
            }
            if (isph)
                launch(na, [&] {
                    CopySortedToOriginalISPH_D(MarkerGroupImpl::NON_SOLID, y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), deriv.data(), srTau.data(), na,
                                               orig.pos.data(), orig.vel.data(), orig.rpm.data(), orig.td.data(), orig.to.data(), derivOrig.data(), srTauOrig.data(), si.data());
                });
            else
                launch(na, [&] {
                    CopySortedToOriginalWCSPH_D(MarkerGroupImpl::NON_SOLID, y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), y.pc.data(), deriv.data(), na,
                                                orig.pos.data(), orig.vel.data(), orig.rpm.data(), orig.td.data(), orig.to.data(), orig.pc.data(), derivOrig.data(), si.data());
                });
            // The solid system advances to the next body state; OnExchangeSolidStates places the body markers in the
            // sorted arrays and copies the solid markers back (CopySortedToOriginal(SOLID)).
            if (nm > 0) {
                mesh_forces<2>(nforce[0], offsets[0], contributions[0], deriv, mcoords[0], toSorted, uint(nend));
                mesh_forces<3>(nforce[1], offsets[1], contributions[1], deriv, mcoords[1], toSorted, uint(nend + n1));
                for (int d = 0; d < 2; d++)
                    for (size_t j = 0; j < nforce[d].size(); j++) {
                        const Real3 f = nforce[d][j];
                        row(25, {double(k.id), double(step), double(d + 1), double(j), f.x, f.y, f.z});
                    }
                set_nodes(step + 1);
                place_meshes(y.pos, y.vel, toSorted.data());
            }
            if (nb + nm > 0) {
                if (nb > 0) set_body(step + 1);
                launch((uint)nb, [&] { UpdateBodyMarkerState_D(y.pos.data(), y.vel.data(), body.data(), bodyIds.data(), bPos, bRot, bVel, bW, toSorted.data()); });
                if (isph)
                    launch(na, [&] {
                        CopySortedToOriginalISPH_D(MarkerGroupImpl::SOLID, y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), deriv.data(), srTau.data(), na,
                                                   orig.pos.data(), orig.vel.data(), orig.rpm.data(), orig.td.data(), orig.to.data(), derivOrig.data(), srTauOrig.data(), si.data());
                    });
                else
                    launch(na, [&] {
                        CopySortedToOriginalWCSPH_D(MarkerGroupImpl::SOLID, y.pos.data(), y.vel.data(), y.rpm.data(), y.td.data(), y.to.data(), y.pc.data(), deriv.data(), na,
                                                    orig.pos.data(), orig.vel.data(), orig.rpm.data(), orig.td.data(), orig.to.data(), orig.pc.data(), derivOrig.data(), si.data());
                    });
            }
            if (isph) {
                Real4 lo = srTauOrig[0], hi = lo;
                for (const Real4& s : srTauOrig) { lo = rminr(lo, s); hi = rmaxr(hi, s); }
                row(31, {double(k.id), double(step), lo.x, lo.y, lo.z, lo.w, hi.x, hi.y, hi.z, hi.w});
            }
            const bool state = (k.detail == 1 && step == 0) || (k.detail == 3 && step == 1) || (k.detail != 0 && step == k.steps - 1);
            if (state)
                for (size_t i = 0; i < nf; i++) state_row(13, k.id, step, int(i), orig, i);
            if (step == k.steps - 1)
                for (size_t i = nend; i < n; i++) {
                    std::vector<double> r = {double(k.id), double(i)};
                    put(r, mR3(orig.pos[i]));
                    put(r, orig.vel[i]);
                    rowv(26, r);
                }
        }
    }
    return 0;
}
CPP
} > "$tmp/host.cpp"
"${CXX:-$compiler}" -std=c++17 -O2 -g0 -DNDEBUG -pthread -I"$tmp" -I"$tmp/shim" -I"$root/src" -I"$build" "$tmp/host.cpp" -o "$tmp/host"
"$tmp/host" "$out/sph-run.csv" "$tmp/cases.txt" "$tmp/scene.txt" "$tmp/motion.txt" "$tmp/moves.txt" "$tmp/fea.txt" "$out/sph-fea-run.csv" > /dev/null
