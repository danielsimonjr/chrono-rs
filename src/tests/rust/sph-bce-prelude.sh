# Sourced by sph-bce.sh and sph-run.sh. sph_bce_prelude prints the stand-in ChFsiFluidSystemSPH with the REAL
# marker generators of src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp cut out with sed (see sph-bce.sh), inside an open
# namespace chrono::fsi::sph that the caller closes. AddFeaMesh1DBce, min, max and make_int2 are REAL too; its data
# manager is a stand-in that keeps what it gets. It reads $src.
sph_bce_prelude() {
local math="$(dirname "$src")/math/SphCustomMath.cuh"
cat <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/core/ChVector2.h"
#include "chrono/geometry/ChTriangle.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
namespace chrono { namespace fsi { namespace sph {
using Real = double;
enum class NodeDirectionsMode { NONE, AVERAGE, EXACT };
enum class BcePatternMesh1D { FULL, STAR };
enum class BcePatternMesh2D { CENTERED, OUTWARD, INWARD };
using std::cout;
using std::endl;
struct int2 { int x, y; };  // the CUDA vector type of the plate
#define __host__
#define __device__
#define __VECTOR_FUNCTIONS_DECL__ static inline
CPP
sed -n '/^inline __host__ __device__ int max(int a, int b)/,/^}/p; /^inline __host__ __device__ int min(int a, int b)/,/^}/p' "$math"
sed -n '/^__VECTOR_FUNCTIONS_DECL__ int2 make_int2(int x, int y)/,/^}/p; /#define mI2 make_int2/p' "$math"
cat <<'CPP'
enum class MarkerType { BCE_FLEX1D };
static ChVector3d ToReal3(const ChVector3d& v) { return v; }
static ChVector3i ToUint3(const ChVector3i& v) { return v; }
struct FsiDataManager {
    std::vector<int2> flex1D_Nodes_H;
    std::vector<ChVector3d> flex1D_Normals_H, flex1D_BCEcoords_H, markers;
    std::vector<ChVector3i> flex1D_BCEsolids_H;
    void AddBceMarker(MarkerType, const ChVector3d& p, const ChVector3d&) { markers.push_back(p); }
};
struct Params { Real d0; int num_bce_layers; };
struct Node {
    ChVector3d p, v;
    const ChVector3d& GetPos() const { return p; }
    const ChVector3d& GetPosDt() const { return v; }
};
using NodePtr = std::shared_ptr<Node>;
struct Segment {
    NodePtr n[2]; bool own[2];
    NodePtr GetNode(int i) const { return n[i]; }
    bool OwnsNode(int i) const { return own[i]; }
};
struct Triangle {
    NodePtr n[3]; bool own_node[3], own_edge[3];
    NodePtr GetNode(int i) const { return n[i]; }
    bool OwnsNode(int i) const { return own_node[i]; }
    bool OwnsEdge(int i) const { return own_edge[i]; }
};
struct Surface {
    std::vector<std::shared_ptr<Segment>> segs;
    std::vector<std::shared_ptr<Triangle>> tris;
    const std::vector<std::shared_ptr<Segment>>& GetSegmentsXYZ() const { return segs; }
    const std::vector<std::shared_ptr<Triangle>>& GetTrianglesXYZ() const { return tris; }
};
struct FsiMesh {
    int index = 0;
    std::shared_ptr<Surface> contact_surface;
    std::map<NodePtr, int> ptr2ind_map;
    std::vector<NodePtr> nodes;
    size_t GetNumNodes() const { return nodes.size(); }
    size_t GetNumElements() const { return contact_surface->segs.size(); }
};
using FsiMesh1D = FsiMesh;
using FsiMesh2D = FsiMesh;
struct FsiSphMesh1D {
    std::shared_ptr<FsiMesh1D> fsi_mesh;
    std::vector<ChVector3d> bce, bce_coords;
    std::vector<ChVector3i> bce_ids;
};
class ChFsiFluidSystemSPH {
  public:
    std::unique_ptr<FsiDataManager> m_data_mgr = std::make_unique<FsiDataManager>();
    int m_num_flex1D_nodes = 0;
    bool m_verbose = false;
    void AddFeaMesh1DBce(const FsiSphMesh1D& fsisph_mesh);
    std::unique_ptr<Params> m_paramsH = std::make_unique<Params>();
    NodeDirectionsMode m_node_directions_mode = NodeDirectionsMode::NONE;
    int m_num_flex1D_elements = 0, m_num_flex2D_elements = 0;
    std::vector<ChVector3d> CreatePointsPlate(const ChVector2d& size) const;
    std::vector<ChVector3d> CreatePointsBoxContainer(const ChVector3d& size, const ChVector3i& faces) const;
    std::vector<ChVector3d> CreatePointsBoxInterior(const ChVector3d& size) const;
    std::vector<ChVector3d> CreatePointsBoxExterior(const ChVector3d& size) const;
    std::vector<ChVector3d> CreatePointsSphereInterior(double radius, bool polar) const;
    std::vector<ChVector3d> CreatePointsSphereExterior(double radius, bool polar) const;
    std::vector<ChVector3d> CreatePointsCylinderInterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsCylinderExterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsConeInterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsTruncatedConeInterior(double rad, double rad_tip, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsConeExterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsTruncatedConeExterior(double rad, double rad_tip, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsCylinderAnnulus(double rad_inner, double rad_outer, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsMesh(ChTriangleMeshConnected& mesh) const;
    void CreateFeaMesh1DBce(std::shared_ptr<FsiMesh1D> fsi_mesh, BcePatternMesh1D pattern, bool remove_center,
                            std::vector<ChVector3i>& bce_ids, std::vector<ChVector3d>& bce_coords, std::vector<ChVector3d>& bce);
    void CreateFeaMesh2DBce(std::shared_ptr<FsiMesh2D> fsi_mesh, BcePatternMesh2D pattern, bool remove_center,
                            std::vector<ChVector3i>& bce_ids, std::vector<ChVector3d>& bce_coords, std::vector<ChVector3d>& bce);
};
CPP
sed -n '/^void GetOrthogonalAxes(/,/^void ChFsiFluidSystemSPH::AddRigidBodyBce(/p' "$src" | sed '$d' | grep -v '^#endif'
sed -n '/^const Real pi = /,/^double ChFsiFluidSystemSPH::GetKernelLength(/p' "$src" | sed '$d'
sed -n '/^void ChFsiFluidSystemSPH::AddFeaMesh1DBce(/,/^}/p' "$src"
}
