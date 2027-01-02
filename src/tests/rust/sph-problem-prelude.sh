# Sourced by sph-problem.sh and sph-run.sh. sph_problem_prelude prints the header that holds the REAL member
# functions of src/chrono_fsi/sph/ChFsiProblemSPH.cpp (Initialize, InsidePoint, ProcessBody, the Cartesian and
# cylindrical Construct, AddBoxContainer, Snap2Grid, Grid2Point, the relocator calls), cut out with sed and compiled
# inside stand-in classes; see sph-problem.sh. It reads $root and $src.
sph_problem_prelude() {
cat <<'CPP'
#include <algorithm>
#include <cmath>
#include <cassert>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_set>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChVector2.h"
#include "chrono/geometry/ChGeometry.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "chrono/utils/ChUtils.h"
#undef CHRONO_FEA  // the FEA pruning of Initialize is not exercised
using std::abs;
using std::isfinite;
#include "chrono_fsi/sph/ChFsiDefinitionsSPH.h"
#include "chrono_fsi/sph/ChFsiDataTypesSPH.h"
#include "chrono_fsi/sph/math/SphCustomMath.cuh"
#include "chrono_fsi/sph/physics/SphMarkerType.cuh"
using std::cout;
using std::cerr;
using std::endl;
namespace chrono { namespace fsi { namespace sph {
CPP
# The conversions of SphUtilsTypeConvert.cuh (the header itself includes thrust).
sed -n '/^inline Real3 ToReal3(const ChVector3d/,/^}/p; /^inline int3 ToInt3(/,/^}/p; /^inline RealAABB ToRealAABB(/,/^}/p; /^inline IntAABB ToIntAABB(/,/^}/p' \
    "$root/src/chrono_fsi/sph/utils/SphUtilsTypeConvert.cuh"
cat <<'CPP'
// Marker arrays of the data manager: SPH particles first, then the boundary markers, as Initialize adds them.
struct FsiDataManager {
    std::vector<Real4> pos, rpm;
    std::vector<Real3> vel, tau_d, tau_o, pc;
    size_t numFluidMarkers = 0, startBoundaryMarkers = 0, numBoundaryMarkers = 0;
    void add(const ChVector3d& p, Real rho0, Real mu0, Real code) {
        pos.push_back(mR4(p.x(), p.y(), p.z(), 0)); rpm.push_back(mR4(rho0, 0, mu0, code));
        vel.push_back(mR3(0)); tau_d.push_back(mR3(0)); tau_o.push_back(mR3(0)); pc.push_back(mR3(0));
    }
};
// The relocator with the real functors of SphParticleRelocator.cu (cut below); the thrust algorithms run on the host:
// for_each as a loop, partition as std::stable_partition.
class SphParticleRelocator {
  public:
    struct DefaultProperties { Real rho0; Real mu0; };
    SphParticleRelocator(FsiDataManager& d, const DefaultProperties& p, std::function<std::pair<Real, Real>(Real3)>)
        : m_d(d), m_props(p) {}
    void Shift(MarkerType type, const Real3& shift);
    void MoveAABB2AABB(MarkerType type, const RealAABB& aabb_src, const IntAABB& aabb_dest, Real spacing);
    FsiDataManager& m_d;
    DefaultProperties m_props;
};
}}}
namespace thrust { using std::get; }
namespace chrono { namespace fsi { namespace sph {
CPP
sed -n '/^struct shift_op {/,/^};/p; /^struct inaabb_op {/,/^};/p; /^struct togrid_op {/,/^};/p' "$root/src/chrono_fsi/sph/physics/SphParticleRelocator.cu"
cat <<'CPP'
static void range(FsiDataManager& d, MarkerType type, size_t& a, size_t& b) {
    a = type == MarkerType::BCE_WALL ? d.startBoundaryMarkers : 0;
    b = a + (type == MarkerType::BCE_WALL ? d.numBoundaryMarkers : d.numFluidMarkers);
}
void SphParticleRelocator::Shift(MarkerType type, const Real3& shift) {
    size_t a, b;
    range(m_d, type, a, b);
    shift_op op(shift, m_props);
    for (size_t i = a; i < b; i++)
        op(std::make_tuple(i - a, std::tie(m_d.pos[i], m_d.vel[i], m_d.rpm[i], m_d.tau_d[i], m_d.tau_o[i], m_d.pc[i])));
}
void SphParticleRelocator::MoveAABB2AABB(MarkerType type, const RealAABB& aabb_src, const IntAABB& aabb_dest, Real spacing) {
    size_t a, b;
    range(m_d, type, a, b);
    inaabb_op in(aabb_src);
    std::vector<size_t> order;
    for (size_t i = a; i < b; i++) order.push_back(i);
    auto middle = std::stable_partition(order.begin(), order.end(), [&](size_t i) {
        return in(std::tie(m_d.pos[i], m_d.vel[i], m_d.rpm[i], m_d.tau_d[i], m_d.tau_o[i], m_d.pc[i]));
    });
    auto permute = [&](auto& v) { auto c = v; for (size_t k = 0; k < order.size(); k++) v[a + k] = c[order[k]]; };
    permute(m_d.pos); permute(m_d.vel); permute(m_d.rpm); permute(m_d.tau_d); permute(m_d.tau_o); permute(m_d.pc);
    int n_move = int(middle - order.begin());
    togrid_op op(aabb_dest, spacing, m_props);
    for (int k = 0; k < n_move; k++) {
        size_t i = a + k;
        op(std::make_tuple(k, std::tie(m_d.pos[i], m_d.vel[i], m_d.rpm[i], m_d.tau_d[i], m_d.tau_o[i], m_d.pc[i])));
    }
}
// Gray levels of the current case in place of an image file.
struct STB {
    static std::vector<unsigned short> levels;
    static int columns, rows;
    bool ReadFromFile(const std::string&, int) { return true; }
    int GetWidth() const { return columns; }
    int GetHeight() const { return rows; }
    int GetRange() const { return 65535; }
    unsigned short Gray(int i, int j) const { return levels.at(size_t(j) * columns + i); }
};
std::vector<unsigned short> STB::levels;
int STB::columns = 0, STB::rows = 0;
struct FsiBody { std::shared_ptr<ChBody> body; std::shared_ptr<utils::ChBodyGeometry> geometry; };
class ChFsiFluidSystemSPH {
  public:
    struct FsiSphBody { std::shared_ptr<FsiBody> fsi_body; std::vector<ChVector3d> bce; bool check_embedded = true; };
    struct ParticlePropertiesCallback {
        virtual ~ParticlePropertiesCallback() {}
        virtual void set(const ChFsiFluidSystemSPH&, const ChVector3d&) {}
        Real p0 = 0;
        Real consolidation_pressure = 0;
    };
    std::vector<FsiSphBody> m_bodies;
    std::unique_ptr<FsiDataManager> m_data_mgr = std::make_unique<FsiDataManager>();
    double rho0 = 1000, mu0 = 0.001;
    double GetDensity() const { return rho0; }
    double GetViscosity() const { return mu0; }
    int layers = 3;
    std::vector<ChVector3d> sph, bce;
    ChAABB domain;
    BoundaryConditions bc = BC_NONE;
    int GetNumBCELayers() const { return layers; }
    void AddSPHParticle(const ChVector3d& p, std::shared_ptr<ParticlePropertiesCallback>) {
        sph.push_back(p);
        m_data_mgr->add(p, rho0, mu0, -1);
        m_data_mgr->numFluidMarkers++;
        m_data_mgr->startBoundaryMarkers++;
    }
    void AddBCEBoundary(const std::vector<ChVector3d>& p, const ChFramed& frame) {
        for (const auto& v : p) {
            bce.push_back(frame.TransformPointLocalToParent(v));
            m_data_mgr->add(bce.back(), rho0, mu0, 0);
            m_data_mgr->numBoundaryMarkers++;
        }
    }
    void SetComputationalDomain(const ChAABB& aabb, BoundaryConditions b) { domain = aabb; bc = b; }
    void SetComputationalDomain(const ChAABB& aabb) { domain = aabb; }
    ChAABB GetComputationalDomain() const { return domain; }
};
struct ChFsiSystemSPH { void Initialize() {} };
struct ChFsiSplashsurfSPH { void SetParticleRadius(double) {} };
class ChFsiProblemSPH {
  public:
    struct CoordHash {
        std::size_t operator()(const ChVector3i& p) const noexcept { return std::hash<int>()(p.x() * 73856093 ^ p.y() * 19349663 ^ p.z() * 83492791); }
    };
    typedef std::unordered_set<ChVector3i, CoordHash> GridPoints;
    explicit ChFsiProblemSPH(double spacing) : m_spacing(spacing) {
        m_ground->SetFixed(true);
    }
    virtual ~ChFsiProblemSPH() {}
    virtual ChVector3i Snap2Grid(const ChVector3d& point) = 0;
    virtual ChVector3d Grid2Point(const ChVector3i& p) = 0;
    void Initialize();
    void ProcessBody(ChFsiFluidSystemSPH::FsiSphBody& b);
    int ProcessBodyMesh(ChFsiFluidSystemSPH::FsiSphBody&, ChTriangleMeshConnected, const ChVector3d&) { return 0; }
    void SetComputationalDomain(const ChAABB& aabb, BoundaryConditions bc_type) { m_domain_aabb = aabb; m_bc_type = bc_type; }
    void CreateParticleRelocator();
    void BCEShift(const ChVector3d& shift_dist);
    void SPHShift(const ChVector3d& shift_dist);
    void SPHMoveAABB2AABB(const ChAABB& aabb_src, const ChIntAABB& aabb_dest);
    void ForceProximitySearch() {}
    std::unique_ptr<SphParticleRelocator> m_relocator;
    std::shared_ptr<ChFsiFluidSystemSPH> m_sysSPH = std::make_shared<ChFsiFluidSystemSPH>();
    std::shared_ptr<ChFsiSystemSPH> m_sysFSI = std::make_shared<ChFsiSystemSPH>();
    ChSystem* m_sysMBS = nullptr;
    std::shared_ptr<ChFsiSplashsurfSPH> m_splashsurf = std::make_shared<ChFsiSplashsurfSPH>();
    std::shared_ptr<ChFsiFluidSystemSPH::ParticlePropertiesCallback> m_props_cb;
    double m_spacing;
    std::shared_ptr<ChBody> m_ground = std::make_shared<ChBody>();
    GridPoints m_sph, m_bce;
    ChVector3d m_offset_sph = VNULL, m_offset_bce = VNULL;
    ChAABB m_domain_aabb;
    BoundaryConditions m_bc_type = BC_NONE;
    ChAABB m_sph_aabb;
    bool m_verbose = false;
    bool m_initialized = false;
};
class ChFsiProblemCartesian : public ChFsiProblemSPH {
  public:
    explicit ChFsiProblemCartesian(double spacing) : ChFsiProblemSPH(spacing) {}
    void Construct(const ChVector3d& box_size, const ChVector3d& pos, int side_flags);
    void Construct(const std::string& heightmap_file, double length, double width, const ChVector2d& height_range, double depth, bool uniform_depth,
                   const ChVector3d& pos, int side_flags);
    size_t AddBoxContainer(const ChVector3d& box_size, const ChVector3d& pos, int side_flags);
    ChVector3i Snap2Grid(const ChVector3d& point) override;
    ChVector3d Grid2Point(const ChVector3i& p) override;
};
class ChFsiProblemCylindrical : public ChFsiProblemSPH {
  public:
    ChFsiProblemCylindrical(double spacing, ChSystem* sys);
    void Construct(double radius_inner, double radius_outer, double height, const ChVector3d& pos, int side_flags);
    size_t AddCylindricalContainer(double radius_inner, double radius_outer, double height, const ChVector3d& pos, int side_flags);
    ChVector3i Snap2Grid(const ChVector3d& point) override;
    ChVector3d Grid2Point(const ChVector3i& p) override;
};
CPP
sed -n '/^void ChFsiProblemSPH::Initialize() {/,/^void ChFsiProblemSPH::PrintStats() const {/p' "$src" | sed '$d'
sed -n '/^bool InsidePoint(/,/^\/\/ Offsets for the 6 neighbors/p' "$src" | sed '$d'
sed -n '/^void ChFsiProblemSPH::CreateParticleRelocator() {/,/^void ChFsiProblemSPH::ForceProximitySearch() {/p' "$src" | sed '$d'
sed -n '/^void ChFsiProblemCartesian::Construct(const ChVector3d& box_size/,/^ChFsiProblemWavetank::ChFsiProblemWavetank(/p' "$src" | sed '$d'
sed -n '/^ChFsiProblemCylindrical::ChFsiProblemCylindrical(/,/^}  \/\/ end namespace sph/p' "$src" | sed 's/ : ChFsiProblemSPH(spacing, sys) {}/ : ChFsiProblemSPH(spacing) {}/'
echo '}}'
}

# The class CRMTerrain on the stand-in problem of sph_problem_prelude, with the real ConstructMovingPatch, Synchronize
# and UpdateAABBs of CRMTerrain.cpp ($root must be set).
crm_terrain_source() {
cat <<'CPP'
namespace chrono { namespace vehicle {
using namespace chrono::fsi::sph;
class CRMTerrain : public ChFsiProblemCartesian {
  public:
    explicit CRMTerrain(double spacing) : ChFsiProblemCartesian(spacing) {}
    void ConstructMovingPatch(const ChVector3d& box_size, std::shared_ptr<ChBody> body, double buffer_distance, double shift_distance);
    void Synchronize(double time);
    void UpdateAABBs();
    std::shared_ptr<ChBody> m_sentinel;
    bool m_moving_patch = false, m_moved = false;
    double m_buffer = 0;
    int m_Ishift = 0, m_Irear = 0, m_Ifront = 0;
    ChAABB m_rearAABB, m_frontAABB;
    ChIntAABB m_IfrontAABB;
};
CPP
crm="$root/src/chrono_vehicle/terrain/CRMTerrain.cpp"
sed -n '/^void CRMTerrain::ConstructMovingPatch(/,/^}/p; /^void CRMTerrain::Synchronize(/,/^}/p; /^void CRMTerrain::UpdateAABBs(/,/^}/p' "$crm"
echo '}}'
}
