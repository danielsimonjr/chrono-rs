#!/usr/bin/env bash
# bash sph-wavetank.sh BUILD OUT   (shared Chrono_core build)
# Reference grids, solids, texts and motors of ChFsiProblemSPH that sph-problem.sh does not reach. The generator cuts
# the REAL member functions out of src/chrono_fsi/sph/ChFsiProblemSPH.cpp and ChFsiFluidSystemSPH.cpp with sed and
# compiles them unchanged inside the stand-in classes of sph-problem-prelude.sh and sph-bce-prelude.sh:
#   ChFsiProblemWavetank (its declaration, constructor, SetProfile, ConstructWaveTank, Initialize),
#   ChFsiProblemSPH::AddRigidBody (geometry and explicit points), sphere, box and cylinder helpers, AddRigidBodyMesh's body, IsFsiSolid, GetNumBCE, Initialize with ProcessBody,
#   ProcessBodyMesh, ProcessFeaMesh1D and ProcessFeaMesh2D, SaveInitialMarkers,
#   ChFsiProblemCartesian::Construct from files, ChFsiFluidSystemSPH::CreateRigidBodyBce, CreateFeaMesh1DBce,
#   CreateFeaMesh2DBce and the point generators.
# The wave makers move with the real ChLinkMotorLinearPosition and ChLinkMotorRotationAngle in a real ChSystemNSC with
# the sparse QR solver and gravity. The grids are hash sets in C++: the rows and the lines of the files list them sorted.
# Rows (first field is the tag; c is the case number):
#   1 c, grid (0 Cartesian, 1 cylindrical), spacing, layers
#   2 c, op, ...   0 box Construct (size, pos, flags), 3 cylinder Construct (r inner, r outer, height, pos, flags),
#                  7 ConstructWaveTank (kind, pos, size, depth, periodic, end wall, then x, z of each profile point),
#                  8 Construct from files (pos, use_grid_coordinates)
#   3 c, amplitude, frequency, phase, shift, delay      the actuation: a ChFunctionSine that starts after the delay
#   4 c, size, position, motor position, motor quaternion   the wave maker
#   5 c, step, position, quaternion, velocity, angular velocity (absolute axes)   the wave maker after a step of 0.01 s
#   6 c, position, quaternion, check embedded, shape count, center of mass (position,
#        quaternion) in the reference frame   a body; its shapes and mesh follow
#   7 c, kind, center, quaternion, a, b, c      as tag 4 of sph-problem.csv
#   8 c, vertex count, face count, interior point    9 c, x, y, z     10 c, i, j, k
#   11 c, dim, pattern, remove center, average directions, check embedded, node count, element count   an FEA surface
#   12 c, x, y, z   13 c, n0, n1, owns 0, 1   14 c, n0, n1, n2, owns node 0-2, owns edge 0-2
#   15 c, which (0 SPH, 1 BCE), bytes of the file
#   16 c, 1 when Initialize throws (the mesh is not watertight)
#   17 c, body, GetNumBCE, IsFsiSolid       18 c, IsFsiSolid of another body
#   19 c, num sph, num bce, offset sph, offset bce, sph aabb, aabb, domain (min, max each), bc x, y, z
#   20 c, i, j, k, x, y, z   SPH particles    21 c, i, j, k, x, y, z   boundary markers
#   22 c, bytes of what the problem prints with SetVerbose(true)
#   24 kind (0 WaveTankRampBeach, 1 WaveTankParabolicBeach), x_start, alpha, x, height
#   23 c, which (0 sph_grid.txt, 1 bce_grid.txt, 2 body_bce.txt), bytes of the file
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
here=$(dirname "${BASH_SOURCE[0]}")
problem="$root/src/chrono_fsi/sph/ChFsiProblemSPH.cpp"
fluid="$root/src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/shim/chrono_fsi/sph"
printf '#pragma once\n#include "chrono/ChConfig.h"\n#define CHRONO_SPH_USE_DOUBLE\n' > "$tmp/shim/chrono_fsi/sph/ChFsiConfigSPH.h"
. "$here/sph-problem-prelude.sh"
. "$here/sph-bce-prelude.sh"
src="$fluid" sph_bce_prelude > "$tmp/bce.h"
src="$problem" sph_problem_prelude > "$tmp/base.h"

# The FEA stand-ins, the members and the functions of the marker generators.
{
echo 'struct Params { Real d0; int num_bce_layers; };'
sed -n '/^enum class NodeDirectionsMode /p' "$tmp/bce.h"
sed -n '/^struct Node {/,/^using FsiMesh2D/p' "$tmp/bce.h"
} > "$tmp/nodes.h"
{
sed -n '/unique_ptr<Params> m_paramsH/,/^};/p' "$tmp/bce.h" | sed '$d'
cat <<'CPP'
    struct FsiSphMesh1D {
        std::shared_ptr<FsiMesh1D> fsi_mesh;
        std::vector<ChVector3d> bce;
        bool check_embedded;
        BcePatternMesh1D pattern;
        bool remove_center;
    };
    struct FsiSphMesh2D {
        std::shared_ptr<FsiMesh2D> fsi_mesh;
        std::vector<ChVector3d> bce;
        bool check_embedded;
        bool missing_center;
    };
    std::vector<FsiSphMesh1D> m_meshes1D;
    std::vector<FsiSphMesh2D> m_meshes2D;
    BcePatternMesh1D m_pattern1D = BcePatternMesh1D::FULL;
    BcePatternMesh2D m_pattern2D = BcePatternMesh2D::CENTERED;
    bool m_remove_center1D = false, m_remove_center2D = false;
    bool m_is_initialized = false;
    unsigned int m_num_rigid_bodies = 0;
    std::vector<ChAABB> m_ad_body;
    void OnAddRigidBody(std::shared_ptr<FsiBody>, bool);
    void OnAddRigidBody(std::shared_ptr<FsiBody>, bool, bool);
    void CreateRigidBodyBce(std::shared_ptr<FsiBody>, bool, std::vector<int>&, std::vector<ChVector3d>&, std::vector<ChVector3d>&);
CPP
} > "$tmp/members.h"
{
echo 'namespace chrono { namespace fsi { namespace sph {'
sed -n '/^void GetOrthogonalAxes(/,/^void ChFsiFluidSystemSPH::AddFeaMesh1DBce(/{ /^void ChFsiFluidSystemSPH::AddFeaMesh1DBce(/!p; }' "$tmp/bce.h"
sed -n '/^void ChFsiFluidSystemSPH::OnAddRigidBody(/,/^}/p; /^void ChFsiFluidSystemSPH::CreateRigidBodyBce(/,/^}/p' "$fluid"
echo '}}}'
} > "$tmp/points.h"
# The members of ChFsiProblemSPH that this file adds.
cat > "$tmp/problem.h" <<'CPP'
    int ProcessBodyMesh(ChFsiFluidSystemSPH::FsiSphBody& b, ChTriangleMeshConnected trimesh, const ChVector3d& interior_point);
    void ProcessFeaMesh1D(ChFsiFluidSystemSPH::FsiSphMesh1D& m);
    void ProcessFeaMesh2D(ChFsiFluidSystemSPH::FsiSphMesh2D& m);

    bool IsFsiSolid(std::shared_ptr<ChBody> body);
    size_t GetNumBCE(std::shared_ptr<ChBody> body) const;
    void SaveInitialMarkers(const std::string& out_dir) const;
    std::unordered_map<std::shared_ptr<ChBody>, size_t> m_fsi_bodies;
CPP
sed -n '/^    void AddRigidBody[(]/p; /^    void AddRigidBodySphere(/p; /^    void AddRigidBodyCylinderX(/p; /^    void AddRigidBodyBox(/p' "${problem%.cpp}.h" >> "$tmp/problem.h"
# Replace only the FSI interface bookkeeping. Exercise the SPH registration and marker callbacks themselves.
cat > "$tmp/system.h" <<'CPP'
using utils::ChBodyGeometry;
struct ChFsiSystem {
    std::shared_ptr<ChFsiFluidSystemSPH> m_sysSPH;
    void Initialize() {}
    std::shared_ptr<FsiBody> RegisterRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<ChBodyGeometry> geometry, bool) {
        auto f = std::make_shared<FsiBody>();
        f->body = body;
        f->geometry = geometry;
        f->index = m_sysSPH->m_bodies.size();
        return f;
    }
    std::shared_ptr<FsiBody> AddRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<ChBodyGeometry> geometry, bool check) {
        auto f = RegisterRigidBody(body, geometry, check);
        m_sysSPH->OnAddRigidBody(f, check);
        return f;
    }
};
struct ChFsiSystemSPH : ChFsiSystem {
    using ChFsiSystem::AddRigidBody;
CPP
sed -n '/^    std::shared_ptr<FsiBody> AddRigidBody(/p' "$(dirname "$fluid")/ChFsiSystemSPH.h" >> "$tmp/system.h"
echo '};' >> "$tmp/system.h"
awk -v dir="$tmp" '
function put(f,   l) { while ((getline l < (dir "/" f)) > 0) print l }
/^#undef CHRONO_FEA/ { print "#define CHRONO_FEA"; next }
/^struct FsiBody \{/ { put("nodes.h"); print "struct FsiBody { std::shared_ptr<ChBody> body; std::shared_ptr<utils::ChBodyGeometry> geometry; size_t index = 0; };"; next }
/struct FsiSphBody \{/ { print "    struct FsiSphBody { std::shared_ptr<FsiBody> fsi_body; std::vector<int> bce_ids; std::vector<ChVector3d> bce_coords; std::vector<ChVector3d> bce; bool check_embedded = true; };"; put("members.h"); next }
/^struct ChFsiSystemSPH \{/ { put("system.h"); next }
/int ProcessBodyMesh\(.*return 0/ { put("problem.h"); next }
/^    void Initialize\(\);/ { print "    virtual void Initialize();"; next }
/^    explicit ChFsiProblemCartesian\(double spacing\)/ { print; print "    void Construct(const std::string& sph_file, const std::string& bce_file, const ChVector3d& pos, bool use_grid_coordinates);"; next }
{ print }' "$tmp/base.h" > "$tmp/prelude.h"
{
cat <<'CPP'
#include <map>
#include <queue>
#include <sstream>
#include <unordered_map>
#include "chrono/geometry/ChTriangle.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/utils/ChUtils.h"
#include "prelude.h"
#include "points.h"
namespace chrono { namespace fsi { namespace sph {
CPP
sed -n '/^class CH_FSI_API ChFsiProblemWavetank /,/^};/p; /^class CH_FSI_API WaveTank/,/^};/p' "$root/src/chrono_fsi/sph/ChFsiProblemSPH.h" | sed 's/CH_FSI_API //; s/^  private:/  public:/'
sed -n '/^static const std::vector<ChVector3i> nbr3D{/,/^\/\/ -----/p' "$problem" | grep -v '^#ifdef CHRONO_FEA\|^#endif'
sed -n '/^std::shared_ptr<FsiBody> ChFsiSystemSPH::AddRigidBody(/,/^}/p' "$(dirname "$fluid")/ChFsiSystemSPH.cpp"
sed -n '/^void ChFsiProblemSPH::AddRigidBody(/,/^}/p
/^void ChFsiProblemSPH::AddRigidBodySphere(/,/^}/p
/^void ChFsiProblemSPH::AddRigidBodyCylinderX(/,/^}/p
/^void ChFsiProblemSPH::AddRigidBodyBox(/,/^}/p
/^bool ChFsiProblemSPH::IsFsiSolid(std::shared_ptr<ChBody> body)/,/^}/p
/^size_t ChFsiProblemSPH::GetNumBCE(/,/^}/p
/^void ChFsiProblemSPH::SaveInitialMarkers(/,/^}/p
/^void ChFsiProblemCartesian::Construct(const std::string& sph_file/,/^}/p' "$problem"
sed -n '/^ChFsiProblemWavetank::ChFsiProblemWavetank(/,/^\/\/ ======/p' "$problem" | sed 's/ChFsiProblemCartesian(spacing, sys)/ChFsiProblemCartesian(spacing)/'
cat <<'CPP'
}}}
using namespace chrono;
using namespace chrono::fsi::sph;
static std::ofstream csv;
static std::string folder;
static void rowv(int tag, int c, const std::vector<double>& v) {
    csv << tag << ',' << c;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
static void add(std::vector<double>& r, const ChVector3d& v) { r.push_back(v.x()); r.push_back(v.y()); r.push_back(v.z()); }
static void add(std::vector<double>& r, const ChQuaterniond& q) { r.push_back(q.e0()); r.push_back(q.e1()); r.push_back(q.e2()); r.push_back(q.e3()); }
static void text(int tag, int c, int which, const std::string& s) {
    std::vector<double> r;
    if (which >= 0) r.push_back(which);
    for (unsigned char ch : s) r.push_back(ch);
    rowv(tag, c, r);
}
static std::string slurp(const std::string& name) {
    std::ifstream f(folder + "/" + name);
    return std::string(std::istreambuf_iterator<char>(f), {});
}
struct Actuation : ChFunction {
    ChFunctionSine sine;
    double delay = 0;
    Actuation* Clone() const override { return new Actuation(*this); }
    // WavemakerFunction of ChParserSphYAML.cpp: no derivative of its own.
    double GetVal(double t) const override { return t >= delay ? sine.GetVal(t - delay) : 0; }
};
struct Bottom : ChFsiProblemWavetank::Profile {
    ChFunctionInterp f;
    double operator()(double x) override { return f.GetVal(x); }
};
static void dump(int tag, int c, const ChFsiProblemSPH::GridPoints& set, const std::vector<ChVector3d>& pos) {
    std::vector<std::vector<double>> e;
    size_t i = 0;
    for (const auto& p : set) {
        e.push_back({double(p.x()), double(p.y()), double(p.z()), pos[i].x(), pos[i].y(), pos[i].z()});
        ++i;
    }
    std::sort(e.begin(), e.end());
    for (const auto& r : e) rowv(tag, c, r);
}
// The lines of a file of the hash set, sorted by grid point.
static std::string sorted_lines(const std::string& s) {
    std::istringstream in(s);
    std::vector<std::pair<std::vector<int>, std::string>> lines;
    std::string l;
    while (std::getline(in, l)) {
        std::istringstream n(l);
        std::vector<int> k(3);
        n >> k[0] >> k[1] >> k[2];
        lines.push_back({k, l + "\n"});
    }
    std::sort(lines.begin(), lines.end());
    std::string r;
    for (auto& p : lines) r += p.second;
    return r;
}
struct Run {
    int c;
    ChFsiProblemSPH& p;
    std::ostringstream printed;
    std::streambuf* old;
    std::vector<std::shared_ptr<ChBody>> bodies;
    Run(int c, ChFsiProblemSPH& p, int layers) : c(c), p(p) {
        p.m_verbose = true;
        p.m_sysSPH->layers = layers;
        p.m_sysSPH->m_paramsH->d0 = p.m_spacing;
        p.m_sysSPH->m_paramsH->num_bce_layers = layers;
        p.m_sysFSI->m_sysSPH = p.m_sysSPH;
        rowv(1, c, {double(dynamic_cast<ChFsiProblemCylindrical*>(&p) != nullptr), p.m_spacing, double(layers)});
        old = std::cout.rdbuf(printed.rdbuf());
    }
    void body(ChVector3d pos, ChQuaterniond q, bool check, std::shared_ptr<utils::ChBodyGeometry> g, ChFramed com = ChFramed()) {
        auto b = std::make_shared<ChBodyAuxRef>();
        b->SetFrameCOMToRef(com);
        b->SetFrameRefToAbs(ChFramed(pos, q));
        b->SetName("body" + std::to_string(bodies.size()));
        std::vector<double> r;
        add(r, pos); add(r, q);
        r.push_back(check);
        r.push_back(double(g->coll_spheres.size() + g->coll_boxes.size() + g->coll_cylinders.size() + g->coll_meshes.size()));
        add(r, com.GetPos()); add(r, com.GetRot());
        rowv(6, c, r);
        for (const auto& s : g->coll_spheres) rowv(7, c, {0, s.pos.x(), s.pos.y(), s.pos.z(), 1, 0, 0, 0, s.radius, 0, 0});
        for (const auto& s : g->coll_boxes) { r = {1}; add(r, s.pos); add(r, s.rot); add(r, s.dims); rowv(7, c, r); }
        for (const auto& s : g->coll_meshes) {
            const auto& v = s.trimesh->GetCoordsVertices();
            const auto& f = s.trimesh->GetIndicesVertices();
            rowv(8, c, {double(v.size()), double(f.size()), s.int_point.x(), s.int_point.y(), s.int_point.z()});
            for (const auto& x : v) rowv(9, c, {x.x(), x.y(), x.z()});
            for (const auto& x : f) rowv(10, c, {double(x.x()), double(x.y()), double(x.z())});
        }
        bodies.push_back(b);
        p.AddRigidBody(b, g, check);
    }
    void finish(bool files) {
        bool thrown = false;
        auto err = std::cerr.rdbuf(nullptr);
        try { p.Initialize(); } catch (const std::invalid_argument&) { thrown = true; }
        std::cerr.rdbuf(err);
        std::cout.rdbuf(old);
        rowv(16, c, {double(thrown)});
        if (thrown) return;
        for (size_t i = 0; i < bodies.size(); i++) rowv(17, c, {double(i), double(p.GetNumBCE(bodies[i])), double(p.IsFsiSolid(bodies[i]))});
        rowv(18, c, {double(p.IsFsiSolid(std::make_shared<ChBody>()))});
        auto& s = *p.m_sysSPH;
        std::vector<double> r = {double(s.sph.size()), double(s.bce.size())};
        ChAABB all = p.m_sph_aabb;
        for (const auto& v : s.bce) all += v;
        for (const auto& v : {p.m_offset_sph, p.m_offset_bce, p.m_sph_aabb.min, p.m_sph_aabb.max, all.min, all.max, s.domain.min, s.domain.max}) add(r, v);
        r.push_back(double(s.bc.x)); r.push_back(double(s.bc.y)); r.push_back(double(s.bc.z));
        rowv(19, c, r);
        dump(20, c, p.m_sph, s.sph);
        dump(21, c, p.m_bce, s.bce);
        text(22, c, -1, printed.str());
        if (files) {
            p.SaveInitialMarkers(folder);
            text(23, c, 0, sorted_lines(slurp("sph_grid.txt")));
            text(23, c, 1, sorted_lines(slurp("bce_grid.txt")));
            text(23, c, 2, slurp("body_bce.txt"));
        }
    }
};
struct Tank { int kind; ChVector3d pos, size; double depth; bool periodic, end_wall; std::vector<std::pair<double, double>> profile; };
static void tank(int c, double d0, int layers, const Tank& t, std::array<double, 5> law, bool files) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
    sys.SetSolver(solver);
    ChFsiProblemWavetank p(d0, &sys);
    p.m_sysMBS = &sys;
    Run run(c, p, layers);
    std::vector<double> r = {7, double(t.kind)};
    add(r, t.pos); add(r, t.size);
    r.push_back(t.depth); r.push_back(t.periodic); r.push_back(t.end_wall);
    for (auto& q : t.profile) { r.push_back(q.first); r.push_back(q.second); }
    rowv(2, c, r);
    rowv(3, c, {law[0], law[1], law[2], law[3], law[4]});
    auto bottom = std::make_shared<Bottom>();
    for (auto& q : t.profile) bottom->f.AddPoint(q.first, q.second);
    if (!t.profile.empty()) p.SetProfile(bottom, t.end_wall);
    p.SetLateralPeriodicBC(t.periodic);
    auto f = std::make_shared<Actuation>();
    f->sine.SetAmplitude(law[0]); f->sine.SetFrequency(law[1]); f->sine.SetPhase(law[2]); f->sine.SetShift(law[3]);
    f->delay = law[4];
    auto body = p.ConstructWaveTank(ChFsiProblemWavetank::WavemakerType(t.kind), t.pos, t.size, t.depth, f);
    run.bodies.push_back(body);
    r.clear();
    add(r, p.m_wavemaker_size); add(r, body->GetPos());
    auto X = p.m_wavemaker_motor->GetFrame2Abs();
    add(r, X.GetPos()); add(r, X.GetRot());
    run.finish(files);
    rowv(4, c, r);
    for (int i = 1; i <= 60; i++) {
        sys.DoStepDynamics(0.01);
        r = {double(i)};
        add(r, body->GetPos()); add(r, body->GetRot()); add(r, body->GetPosDt()); add(r, body->GetAngVelParent());
        rowv(5, c, r);
    }
}
CPP
cat "$here/sph-grid-bce.hpp"
cat <<'CPP'
int main(int, char** argv) {
    check_body_sampling();
    csv.open(argv[1]);
    csv << std::setprecision(17);
    folder = argv[2];
    int c = 0;
    // 0: a piston in a flat tank; the end wall is built although SetProfile was not called.
    tank(c++, 0.1, 2, {0, {0, 0, 0}, {1.0, 0.3, 0.5}, 0.3, false, true, {}}, {0.05, 1.0, -CH_PI_2, 0.05, 0.12}, true);
    // 1: a flap in a tank with a beach that rises above the water and no end wall, off the origin.
    tank(c++, 0.1, 3, {1, {0.3, -0.2, 0.15}, {1.2, 0.4, 0.6}, 0.35, false, false, {{0, 0}, {0.5, 0.04}, {1.2, 0.55}}}, {0.2, 0.8, 0.3, 0.02, 0.0}, false);
    // 2: periodic sides, a beach and an end wall.
    tank(c++, 0.1, 2, {0, {-0.1, 0.2, 0.0}, {0.8, 1.0, 0.4}, 0.4, true, true, {{0, 0.1}, {0.8, 0.3}}}, {0.03, 2.0, 0.0, 0.0, 0.05}, false);
    using utils::ChBodyGeometry;
    auto mesh = [](ChVector3d pos, ChQuaterniond q, ChVector3d in, double scale) {
        auto m = std::make_shared<ChTriangleMeshConnected>();
        m->GetCoordsVertices() = {{0.4, 0, 0}, {-0.4, 0, 0}, {0, 0.3, 0}, {0, -0.3, 0}, {0, 0, 0.35}, {0, 0, -0.35}};
        m->GetIndicesVertices() = {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}};
        auto g = std::make_shared<ChBodyGeometry>();
        g->coll_meshes.push_back(ChBodyGeometry::TrimeshShape(pos, q, m, in, scale));
        return g;
    };
    auto box = [](Run& run, ChFsiProblemCartesian& p, ChVector3d s, ChVector3d pos, int flags) {
        rowv(2, run.c, {0, s.x(), s.y(), s.z(), pos.x(), pos.y(), pos.z(), double(flags)});
        p.Construct(s, pos, flags);
    };
    // 3: a mesh and a sphere on a rotated body, then a body whose particles stay.
    {
        ChFsiProblemCartesian p(0.05);
        Run run(c++, p, 2);
        box(run, p, {0.9, 0.7, 0.6}, {0.05, 0, 0}, BoxSide::Z_NEG);
        auto g = mesh({0.02, -0.01, 0.03}, QuatFromAngleX(0.2), {0.01, 0.02, 0}, 0.8);
        g->coll_spheres.push_back(ChBodyGeometry::SphereShape({0.31, 0.1, 0}, 0.063));
        run.body({0.03, 0.02, 0.31}, QuatFromAngleAxis(0.4, ChVector3d(0.2, -1, 0.5).GetNormalized()), true, g);
        g = std::make_shared<ChBodyGeometry>();
        g->coll_boxes.push_back(ChBodyGeometry::BoxShape(VNULL, QUNIT, ChVector3d(0.12, 0.13, 0.14)));
        run.body({-0.3, 0.2, 0.2}, QUNIT, false, g);
        run.finish(true);
    }
    // 4-5: interior points outside the mesh: the fill leaves the box of the markers. 5 lies on that box.
    for (double x : {0.7, 0.4}) {
        ChFsiProblemCartesian p(0.05);
        Run run(c++, p, 2);
        box(run, p, {0.9, 0.7, 0.6}, {0, 0, 0}, 0);
        run.body({0, 0, 0.3}, QUNIT, true, mesh(VNULL, QUNIT, {x, 0, 0}, 1.0));
        run.finish(false);
    }
    // 6: a mesh on the cylindrical grid.
    {
        ChFsiProblemCylindrical p(0.05, nullptr);
        Run run(c++, p, 2);
        rowv(2, run.c, {3, 0.2, 0.9, 0.5, 0, 0, 0, double(CylSide::Z_NEG)});
        p.Construct(0.2, 0.9, 0.5, ChVector3d(0, 0, 0), CylSide::Z_NEG);
        run.body({0.37, 0.41, 0.24}, QuatFromAngleZ(0.3), true, mesh(VNULL, QUNIT, {0, 0, 0}, 0.5));
        run.finish(false);
    }
    // 7-8: points from files, as grid coordinates and as positions.
    for (bool grid : {true, false}) {
        std::string a = grid ? "0 0 0\n1,0,0\n 1, 2 ,-3 7\nx y z\n\n1.5 2 3\n1 0 0\n4 5\n+2 0 1abc\n99999999999 0 0\n2,1,1"
                             : "0.1,0.2,0.31\r\n0.1 0.2 0.29\n-0.04 .06 1e-1\nnan 0 0\n0.1 0.2\n1e 2 3\n0.26 -0.14 0.05x\n";
        std::string b = grid ? "0 0 -1\n1 0 -1\n" : "0,0,-0.1\n0.1,0,-0.1\n";
        std::ofstream(folder + "/a.csv") << a;
        std::ofstream(folder + "/b.csv") << b;
        ChFsiProblemCartesian p(0.1);
        Run run(c++, p, 3);
        ChVector3d pos(0.5, -0.25, 1.0);
        rowv(2, run.c, {8, pos.x(), pos.y(), pos.z(), double(grid)});
        text(15, run.c, 0, a);
        text(15, run.c, 1, b);
        std::streambuf* sink = std::cout.rdbuf();
        p.Construct(folder + "/a.csv", folder + "/b.csv", pos, grid);
        std::cout.rdbuf(sink);
        // The folder of the files is not part of the reference.
        std::string s = run.printed.str();
        for (size_t at; (at = s.find(folder + "/")) != std::string::npos;) s.erase(at, folder.size() + 1);
        run.printed.str("");
        run.printed << s;
        run.finish(true);
    }
    // 9-13: FEA surfaces through a block of fluid.
    const std::vector<ChVector3d> cable = {{-0.3, -0.05, 0.12}, {0.0, 0.02, 0.2}, {0.22, 0.1, 0.33}};
    const std::vector<ChVector3d> shell = {{-0.2, -0.2, 0.2}, {0.2, -0.18, 0.22}, {0.21, 0.2, 0.3}, {-0.2, 0.19, 0.25}};
    struct Fea { int dim, pattern; bool rc, avg, check; int layers; };
    for (const Fea& k : std::vector<Fea>{{1, 0, false, false, true, 2}, {1, 1, true, true, true, 3}, {2, 0, true, false, true, 3}, {2, 1, false, false, true, 2}, {2, 2, true, false, true, 2},
                                         {1, 0, false, false, false, 2}}) {
        ChFsiProblemCartesian p(0.05);
        Run run(c++, p, k.layers);
        box(run, p, {0.6, 0.5, 0.4}, {0, 0, 0.01}, 0);
        auto& s = *p.m_sysSPH;
        auto m = std::make_shared<FsiMesh>();
        m->contact_surface = std::make_shared<Surface>();
        const auto& nodes = k.dim == 1 ? cable : shell;
        rowv(11, run.c, {double(k.dim), double(k.pattern), double(k.rc), double(k.avg), double(k.check), double(nodes.size()), 2});
        for (size_t i = 0; i < nodes.size(); i++) {
            auto n = std::make_shared<Node>();
            n->p = nodes[i];
            m->ptr2ind_map[n] = int(i);
            m->nodes.push_back(n);
            rowv(12, run.c, {nodes[i].x(), nodes[i].y(), nodes[i].z()});
        }
        s.m_node_directions_mode = k.avg ? NodeDirectionsMode::AVERAGE : NodeDirectionsMode::NONE;
        std::vector<ChVector3i> ids;
        std::vector<ChVector3d> coords;
        if (k.dim == 1) {
            for (int i = 0; i < 2; i++) {
                auto seg = std::make_shared<Segment>();
                seg->n[0] = m->nodes[i]; seg->n[1] = m->nodes[i + 1];
                seg->own[0] = i == 0; seg->own[1] = true;
                m->contact_surface->segs.push_back(seg);
                rowv(13, run.c, {double(i), double(i + 1), double(i == 0), 1});
            }
            s.m_pattern1D = BcePatternMesh1D(k.pattern);
            s.m_remove_center1D = k.rc;
            ChFsiFluidSystemSPH::FsiSphMesh1D b{m, {}, k.check, s.m_pattern1D, s.m_remove_center1D};
            s.CreateFeaMesh1DBce(m, s.m_pattern1D, k.rc, ids, coords, b.bce);
            s.m_meshes1D.push_back(b);
        } else {
            const int tri[2][3] = {{0, 1, 2}, {0, 2, 3}};
            const bool own[2][6] = {{true, true, true, true, true, true}, {false, false, true, false, true, true}};
            for (int i = 0; i < 2; i++) {
                auto t = std::make_shared<Triangle>();
                std::vector<double> r;
                for (int j = 0; j < 3; j++) { t->n[j] = m->nodes[tri[i][j]]; r.push_back(tri[i][j]); }
                for (int j = 0; j < 3; j++) { t->own_node[j] = own[i][j]; r.push_back(own[i][j]); }
                for (int j = 0; j < 3; j++) { t->own_edge[j] = own[i][3 + j]; r.push_back(own[i][3 + j]); }
                m->contact_surface->tris.push_back(t);
                rowv(14, run.c, r);
            }
            s.m_pattern2D = BcePatternMesh2D(k.pattern);
            s.m_remove_center2D = k.rc;
            bool missing_center = s.m_pattern2D == BcePatternMesh2D::CENTERED && s.m_remove_center2D;
            ChFsiFluidSystemSPH::FsiSphMesh2D b{m, {}, k.check, missing_center};
            s.CreateFeaMesh2DBce(m, s.m_pattern2D, k.rc, ids, coords, b.bce);
            s.m_meshes2D.push_back(b);
        }
        run.finish(false);
    }
    // 15: a mesh whose cylindrical cells the markers cover.
    {
        ChFsiProblemCylindrical p(0.05, nullptr);
        Run run(c++, p, 2);
        rowv(2, run.c, {3, 1.2, 1.3, 0.1, 0, 0, 0, double(CylSide::Z_NEG)});
        p.Construct(1.2, 1.3, 0.1, ChVector3d(0, 0, 0), CylSide::Z_NEG);
        run.body({1.2, 0.32, 0.24}, QUNIT, true, mesh(VNULL, QUNIT, {0, 0, 0}, 0.6));
        run.finish(false);
    }
    // 16: a body whose center of mass lies off its reference point.
    {
        ChFsiProblemCartesian p(0.05);
        Run run(c++, p, 2);
        box(run, p, {0.9, 0.7, 0.6}, {0, 0, 0}, 0);
        auto g = mesh({0.1, 0, 0}, QUNIT, {0, 0, 0}, 0.5);
        g->coll_spheres.push_back(ChBodyGeometry::SphereShape({-0.15, 0.05, 0}, 0.09));
        run.body({0.02, 0.01, 0.3}, QuatFromAngleY(0.5), true, g, ChFramed(ChVector3d(0.06, -0.03, 0.05), QuatFromAngleX(0.4)));
        run.finish(true);
    }
    // 17-19: a body with a cavity, which holds no marker: the fill from the interior point empties it. The thin wall
    // of 18 leaks and Initialize throws. 19 is a box.
    auto hollow = [&](double inner, bool cube) {
        auto g = mesh(VNULL, QUNIT, VNULL, 1.0);
        auto& m = *g->coll_meshes[0].trimesh;
        auto &v = m.GetCoordsVertices();
        auto &f = m.GetIndicesVertices();
        if (cube) {
            v.clear();
            for (int i = 0; i < 8; i++) v.push_back(ChVector3d(i & 1 ? 0.263 : -0.263, i & 2 ? 0.263 : -0.263, i & 4 ? 0.263 : -0.263));
            f = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4}, {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        }
        int nv = int(v.size()), nf = int(f.size());
        for (int i = 0; i < nv; i++) v.push_back(v[i] * inner);
        for (int i = 0; i < nf; i++) f.push_back(f[i] + ChVector3i(nv, nv, nv));
        return g;
    };
    for (int k = 0; k < 3; k++) {
        ChFsiProblemCartesian p(0.05);
        Run run(c++, p, 2);
        box(run, p, {0.9, 0.7, 0.8}, {0, 0, 0}, 0);
        run.body({0.01, 0.02, 0.4}, k == 2 ? QUNIT : QuatFromAngleZ(0.1), true, hollow(k == 0 ? 0.4 : k == 1 ? 0.85 : 0.5, k == 2));
        run.finish(false);
    }
    // The predefined profiles, at, before and after the start of the beach.
    for (double start : {0.0, 0.5, -0.25})
        for (double alpha : {0.3, -0.2, 0.0})
            for (double x : {-0.4, 0.0, 0.5, 0.500000001, 0.7, 3.1}) {
                rowv(24, 0, {start, alpha, x, WaveTankRampBeach(start, alpha)(x)});
                rowv(24, 1, {start, alpha, x, WaveTankParabolicBeach(start, alpha)(x)});
            }
    return 0;
}
CPP
} > "$tmp/tank.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$tmp" -I"$tmp/shim" -I"$root/src" -I"$build" -I"$eigen" "$tmp/tank.cpp" -o "$tmp/tank" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/tank" "$out/sph-wavetank.csv" "$tmp"
