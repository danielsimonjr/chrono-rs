#!/usr/bin/env bash
# Usage: bash vehicle-cosim-granular-dem.sh BUILD OUT
# Host reference for ChVehicleCosimTerrainNodeGranularDEM. The node needs a CUDA
# device (Chrono::DEM), so this generator does not build the class. It cuts the
# method definitions out of the C++ sources with awk and compiles them, unchanged,
# against Chrono_core of BUILD (any shared Chrono build), so that a change of the
# C++ changes the table:
#   ChVehicleCosimTerrainNodeChrono::ReadSpecfile, the specfile constructor,
#   SetFromSpecfile, Construct, CalculatePackingDensity, SetMatPropertiesInternal,
#   SetMatPropertiesExternal and OutputVisualizationData of ChVehicleCosimTerrainNodeGranularDEM.cpp.
# The enumerations come from chrono_dem/ChDemDefines.h. A stand-in class with the
# members of the node replaces the base class, and a stand-in ChSystemDemMesh
# records the calls of the node: the coefficient setters, SetFrictionMode and
# SetParticles. GetMaxParticleZ returns the highest sampled Z (the device would
# return it in its integer units, which dem-units.sh covers). The object material
# of SetMatPropertiesExternal is the contact material of
# data/vehicle/cosim/tire/RigidTire_mesh_coarse.json. The specfile constructor
# leaves the sampling type unset; the stand-in member starts at POISSON_DISK.
# Output vehicle-cosim-granular-dem.csv, CSV without header, 17 significant digits:
#   J,case,hex   the bytes of the specification file of the case, in hex
#   S,case,friction_mode,num_particles,dimZ,r,delta,init_height,depth,packing_density,
#     Kn,Gn,Kt,Gt,mu,Kn_mesh,Gn_mesh,Kt_mesh,Gt_mesh,mu_mesh
#     friction_mode: 0 FRICTIONLESS, 1 SINGLE_STEP, 2 MULTI_STEP (CHDEM_FRICTION_MODE)
#   P,case,index,x,y,z   the particle positions passed to SetParticles
#   V,identifier of the first obstacle,hex   the file vis_N.dat of OutputVisualizationData for the bed of case 0 with two
#     tetrahedra as obstacles: "rock" at (-0.1, 0.02, 0.3), turned by the quaternion (0.6, 0, 0, 0.8), and "peak"
#     unturned at (0.05, -0.03, 0.4)
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_core}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-granular-dem.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

src_dir="$root/src/chrono_vehicle/cosim/terrain"
# extract FILE REGEX: the definition that starts on the first line matching REGEX,
# up to the first closing brace in column 0.
extract() {
    local text
    text=$(awk -v re="$2" '$0 ~ re {p = 1} p {print} p && /^}/ {exit}' "$1")
    [ -n "$text" ] || { echo "definition not found: $2 in $1" >&2; exit 1; }
    printf '%s\n' "$text"
}
dem_cpp="$src_dir/ChVehicleCosimTerrainNodeGranularDEM.cpp"
cls=ChVehicleCosimTerrainNodeGranularDEM
{
cat <<'CPP'
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChConstants.h"
#include "chrono/utils/ChUtilsSamplers.h"
#include "chrono/input_output/ChUtilsInputOutput.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"
using std::cout;
using std::cerr;
using std::endl;
using namespace rapidjson;
// The checkpoint branch of Construct aborts through MPI.
static const int MPI_COMM_WORLD = 0;
[[noreturn]] static void MPI_Abort(int, int) { std::abort(); }
namespace chrono {
namespace dem {
CPP
grep -E '^enum class CHDEM_(VERBOSITY|MESH_VERBOSITY|OUTPUT_MODE|TIME_INTEGRATOR|FRICTION_MODE) ' "$root/src/chrono_dem/ChDemDefines.h"
cat <<'CPP'
// Records the calls of the node.
struct ChSystemDemMesh {
    ChSystemDemMesh(float, float, ChVector3f box) : dimZ(box.z()) {}
    void SetGravitationalAcceleration(ChVector3f) {}
    void SetTimeIntegrator(CHDEM_TIME_INTEGRATOR) {}
    void SetFrictionMode(CHDEM_FRICTION_MODE m) { friction = m; }
    void SetParticleOutputMode(CHDEM_OUTPUT_MODE) {}
    void WriteParticleFile(const std::string&) {}
    void SetVerbosity(CHDEM_VERBOSITY) {}
    void SetMeshVerbosity(CHDEM_MESH_VERBOSITY) {}
    void SetFixedStepSize(float) {}
    void SetBDFixed(bool) {}
    void Initialize() {}
    void SetParticles(const std::vector<ChVector3f>& p) { pos = p; }
    void SetParticles(const std::vector<ChVector3f>& p, const std::vector<ChVector3f>&, const std::vector<ChVector3f>&) { pos = p; }
    unsigned int AddMesh(std::shared_ptr<ChTriangleMeshConnected>, float) { return 0; }
    double GetMaxParticleZ() const {
        float z = -std::numeric_limits<float>::max();
        for (const auto& p : pos)
            z = std::max(z, p.z());
        return z;
    }
    void SetKn_SPH2SPH(double v) { c[0] = v; }
    void SetGn_SPH2SPH(double v) { c[1] = v; }
    void SetKt_SPH2SPH(double v) { c[2] = v; }
    void SetGt_SPH2SPH(double v) { c[3] = v; }
    void SetStaticFrictionCoeff_SPH2SPH(float v) { c[4] = v; }
    void SetKn_SPH2WALL(double) {}
    void SetGn_SPH2WALL(double) {}
    void SetKt_SPH2WALL(double) {}
    void SetGt_SPH2WALL(double) {}
    void SetStaticFrictionCoeff_SPH2WALL(float) {}
    void SetKn_SPH2MESH(double v) { c[5] = v; }
    void SetGn_SPH2MESH(double v) { c[6] = v; }
    void SetKt_SPH2MESH(double v) { c[7] = v; }
    void SetGt_SPH2MESH(double v) { c[8] = v; }
    void SetStaticFrictionCoeff_SPH2MESH(float v) { c[9] = v; }
    void SetCohesionRatio(float) {}
    void SetAdhesionRatio_SPH2WALL(float) {}
    void SetAdhesionRatio_SPH2MESH(float) {}
    CHDEM_FRICTION_MODE friction = CHDEM_FRICTION_MODE::MULTI_STEP;
    std::vector<ChVector3f> pos;
    double c[10] = {0};
    float dimZ;
};
}  // namespace dem
namespace vehicle {
// The members of ChVehicleCosimTerrainNodeChrono and ChVehicleCosimBaseNode that the methods read.
struct Geometry {
    std::vector<ChContactMaterialData> materials;
};
struct ChVehicleCosimBaseNode {
    static std::string OutputFilename(const std::string& dir, const std::string& root, const std::string& ext, int frame, int num_digits);
};
class ChVehicleCosimTerrainNodeChrono : public ChVehicleCosimBaseNode {
  public:
    enum class Type { RIGID, SCM, GRANULAR_OMP, GRANULAR_DEM, GRANULAR_MPI, GRANULAR_SPH, UNKNOWN };
    struct RigidObstacle {
        std::string m_mesh_filename;
        double m_density;
        ChVector3d m_init_pos;
        ChQuaternion<> m_init_rot;
        ChContactMaterialData m_contact_mat;
    };
    ChVehicleCosimTerrainNodeChrono(Type, double length, double width, ChContactMethod method)
        : m_method(method), m_dimX(length), m_dimY(width) {}
    static bool ReadSpecfile(const std::string& specfile, Document& d);
    static const double m_gacc;
    ChContactMethod m_method;
    double m_dimX, m_dimY;
    double m_init_height = 0;
    double m_step_size = 1e-4;
    bool m_verbose = false;
    bool m_renderRT = false;
    bool m_fixed_proxies = false;
    std::string m_node_out_dir;
    std::shared_ptr<ChContactMaterial> m_material_terrain;
    std::vector<RigidObstacle> m_obstacles;
    std::vector<std::shared_ptr<Geometry>> m_geometry;
};
const double ChVehicleCosimTerrainNodeChrono::m_gacc = -9.81;
const double EXTRA_HEIGHT = 1.0;
static constexpr int tag_obstacles = 100;
class ChVehicleCosimTerrainNodeGranularDEM : public ChVehicleCosimTerrainNodeChrono {
  public:
    ChVehicleCosimTerrainNodeGranularDEM(const std::string& specfile);
    void SetFromSpecfile(const std::string& specfile);
    void Construct();
    double CalculatePackingDensity(double& depth);
    void SetMatPropertiesInternal();
    void SetMatPropertiesExternal(unsigned int i_shape);
    void OutputVisualizationData(int frame);
    ChSystemSMC* m_system;
    dem::ChSystemDemMesh* m_systemDEM;
    bool m_constructed;
    dem::CHDEM_TIME_INTEGRATOR m_integrator_type;
    dem::CHDEM_FRICTION_MODE m_tangential_model;
    utils::SamplingType m_sampling_type = utils::SamplingType::POISSON_DISK;
    double m_init_depth;
    double m_separation_factor;
    bool m_in_layers;
    bool m_use_checkpoint;
    std::string m_checkpoint_filename;
    bool m_settling_output;
    double m_settling_fps;
    unsigned int m_num_particles;
    double m_radius_g;
    double m_rho_g;
};
CPP
extract "$src_dir/ChVehicleCosimTerrainNodeChrono.cpp" '^bool ChVehicleCosimTerrainNodeChrono::ReadSpecfile[(]'
extract "$root/src/chrono_vehicle/cosim/ChVehicleCosimBaseNode.cpp" '^std::string ChVehicleCosimBaseNode::OutputFilename[(]'
extract "$dem_cpp" "^$cls::$cls[(]const std::string& specfile[)]"
for m in SetFromSpecfile Construct CalculatePackingDensity SetMatPropertiesInternal SetMatPropertiesExternal OutputVisualizationData; do
    extract "$dem_cpp" "^[a-z].* $cls::$m[(]"
done
cat <<'CPP'
}  // namespace vehicle
}  // namespace chrono
using namespace chrono;
using namespace chrono::vehicle;

int main(int argc, char** argv) {
    // Arguments: output directory, tire specification, then the terrain specifications.
    std::ifstream tfs(argv[2]);
    IStreamWrapper tsw(tfs);
    Document t;
    t.ParseStream<ParseFlag::kParseCommentsFlag>(tsw);
    const auto& m = t["Contact Material"];
    ChContactMaterialData tire((float)m["Coefficient of Friction"].GetDouble(), (float)m["Coefficient of Restitution"].GetDouble(),
                               (float)m["Properties"]["Young Modulus"].GetDouble(), (float)m["Properties"]["Poisson Ratio"].GetDouble(),
                               (float)m["Coefficients"]["Normal Stiffness"].GetDouble(), (float)m["Coefficients"]["Normal Damping"].GetDouble(),
                               (float)m["Coefficients"]["Tangential Stiffness"].GetDouble(),
                               (float)m["Coefficients"]["Tangential Damping"].GetDouble());
    for (int c = 3; c < argc; c++) {
        int k = c - 3;
        ChVehicleCosimTerrainNodeGranularDEM node(argv[c]);
        node.m_node_out_dir = argv[1];
        node.Construct();
        node.m_geometry.push_back(std::make_shared<Geometry>());
        node.m_geometry[0]->materials.push_back(tire);
        node.SetMatPropertiesExternal(0);
        double depth;
        double eta = node.CalculatePackingDensity(depth);
        auto* s = node.m_systemDEM;
        float r = node.m_separation_factor * (float)node.m_radius_g;
        float delta = 2.0f * r;
        std::printf("S,%d,%d,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", k, (int)s->friction, node.m_num_particles, (double)s->dimZ,
                    (double)r, (double)delta, node.m_init_height, depth, eta);
        for (int i = 0; i < 10; i++)
            std::printf(",%.17g", s->c[i]);
        std::printf("\n");
        for (unsigned int i = 0; i < s->pos.size(); i++)
            std::printf("P,%d,%u,%.17g,%.17g,%.17g\n", k, i, (double)s->pos[i].x(), (double)s->pos[i].y(), (double)s->pos[i].z());
    }
    std::string out = argv[1];
    SetChronoDataPath(out + "/");
    ChVehicleCosimTerrainNodeGranularDEM node(argv[3]);
    node.m_node_out_dir = out;
    node.m_obstacles.push_back({"rock.obj", 1500, ChVector3d(-0.1, 0.02, 0.3), ChQuaterniond(0.6, 0, 0, 0.8), tire});
    node.m_obstacles.push_back({"peak.obj", 1500, ChVector3d(0.05, -0.03, 0.4), QUNIT, tire});
    node.Construct();
    node.OutputVisualizationData(3);
    std::printf("V,%d,", node.m_system->GetBodies()[0]->GetIdentifier());
    std::ifstream file(out + "/visualization/vis_00003.dat", std::ios::binary);
    for (std::istreambuf_iterator<char> i(file), end; i != end; ++i)
        std::printf("%02x", (unsigned char)*i);
    std::printf("\n");
    return 0;
}
CPP
} >"$tmp/construct.cpp"

spec() {  # sampling, layers, tangential model, length, width, height, radius, separation, Kn, Gn, Kt, Gt
    cat <<JSON
{
    "Type": "GRANULAR_DEM",
    "Patch dimensions": { "Length": $4, "Width": $5 },
    "Granular material": { "Radius": $7, "Density": 2500 },
    "Material properties": {
        "Coefficient of friction": 0.8, "Coefficient of restitution": 0, "Young modulus": 8e5, "Poisson ratio": 0.3,
        "Cohesion pressure": 0, "Kn": $9, "Gn": ${10}, "Kt": ${11}, "Gt": ${12}
    },
    "Particle generation": { "Sampling method": "$1", "Separation factor": $8, "Initial height": $6, "Initialize in layers": $2 },
    "Simulation settings": { "Tangential displacement model": "$3", "Fix proxies": true }
}
JSON
}
spec HCP_PACK false MULTI_STEP 0.4 0.2 0.12 0.02 1.001 1e7 1e3 1e7 1e3 >"$tmp/c0.json"
spec REGULAR_GRID true SINGLE_STEP 0.36 0.16 0.1 0.02 1.001 1e6 2e2 5e5 1e2 >"$tmp/c1.json"
spec HCP_PACK true FRICTIONLESS 0.3 0.2 0.13 0.015 1.05 2e5 40 2e5 20 >"$tmp/c2.json"
spec REGULAR_GRID false FRCTIONLESS 0.3 0.14 0.12 0.02 1.2 2e5 40 2e5 20 >"$tmp/c3.json"
spec HCP_PACK false MULTI_STEP 2.0 0.6 0.12 0.04 1.001 2e5 40 2e5 20 >"$tmp/c4.json"

g++ -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    "$tmp/construct.cpp" -lChrono_core -o "$tmp/construct"
{
    for c in 0 1 2 3 4; do echo "J,$c,$(od -An -v -tx1 "$tmp/c$c.json" | tr -d ' \n')"; done
    mkdir -p "$tmp/out/visualization"
    printf 'v 0 0 0\nv 0.06 0 0\nv 0 0.06 0\nv 0 0 0.06\nf 1 3 2\nf 1 2 4\nf 2 3 4\nf 1 4 3\n' | tee "$tmp/out/rock.obj" >"$tmp/out/peak.obj"
    "$tmp/construct" "$tmp/out" "$root/data/vehicle/cosim/tire/RigidTire_mesh_coarse.json" \
        "$tmp/c0.json" "$tmp/c1.json" "$tmp/c2.json" "$tmp/c3.json" "$tmp/c4.json"
} >"$out/vehicle-cosim-granular-dem.csv"
