#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-scm-report.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-scm-report.csv from the real SCMTerrain (SCMTerrain.cpp) in
# a build without a GPU: the back-ends and GPU settings, the step timers, the
# text of PrintStepStatistics and the soil forces on the nodes of a deformable
# surface. Node records use double storage, as in terrain-scm.sh.
# Rows start with a kind:
#   backend, ray cast, contact force (0 AUTO, 1 CPU, 2 GPU): the defaults, after
#      SetBackend(GPU), then after a different value for each stage
#   gpu, min_hits, reserve_hits, async, profile, raycast_fp64: the defaults, then
#      a changed set
#   available, IsGpuAvailable, GetNumRaycastGpuSteps, GetNumContactForceGpuSteps
#      after the steps of the box with the GPU back-end requested
#   force, forces and torque of the box after its last step
#   timers, the seven getters in ms (active domains, ray testing, ray casting,
#      contact patches, contact forces, bulldozing, visualization)
#   text, one line of PrintStepStatistics, in order: before the first step, then
#      after the last one
#   nodes, step, node, GetContactForceNode result, force xyz
# The box is that of scene 4 of terrain-scm.sh (bulldozing without erosion
# iterations). The surface is a plate of 3 x 3 nodes and 8 faces, 5 mm thick,
# bent and moving, whose edge x = 0.3 stays above the soil.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/terrain-scm-report.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The configuration header of the vehicle module, with double node storage
# and without the optional OpenCRG, CRM and GPU back-ends.
mkdir -p "$tmp/chrono_vehicle"
sed -e 's/@CHRONO_SCM_USE_DOUBLE@/#define CHRONO_SCM_USE_DOUBLE/' -e 's/^@\(CHRONO_[A-Z_]*\)@$/#undef \1/' \
    "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChMesh.h"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
#include "chrono_vehicle/terrain/SCMTerrain.cpp"
#include "chrono_vehicle/terrain/SCMTerrainGpu.cpp"
#include "chrono_vehicle/terrain/SCMTerrainRaycastGpu.cpp"

using namespace chrono;
using namespace chrono::vehicle;

std::ofstream out;
const double kDelta = 0.0625;
const double kDt = 0.01;

std::shared_ptr<ChTriangleMeshConnected> Box(ChVector3d h) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    auto& v = m->GetCoordsVertices();
    for (int k = 0; k < 8; k++)
        v.push_back(ChVector3d((k & 1 ? 1 : -1) * h.x(), (k & 2 ? 1 : -1) * h.y(), (k & 4 ? 1 : -1) * h.z()));
    int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4},
                        {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
    for (auto& t : faces)
        m->GetIndicesVertices().push_back(ChVector3i(t[0], t[1], t[2]));
    return m;
}

std::shared_ptr<ChBody> Add(ChSystem& sys, std::shared_ptr<ChTriangleMeshConnected> mesh) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(1000);
    body->SetInertiaXX(ChVector3d(100, 100, 100));
    auto model = chrono_types::make_shared<ChCollisionModel>();
    model->SetEnvelope(0.0078125f);
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    model->AddShape(chrono_types::make_shared<ChCollisionShapeTriangleMesh>(mat, mesh, false, false, 0.0), ChFrame<>());
    body->AddCollisionModel(model);
    body->EnableCollision(true);
    sys.AddBody(body);
    return body;
}


void Backends(const SCMTerrain& t) {
    out << "backend," << int(t.GetRayCastBackend()) << ',' << int(t.GetContactForceBackend()) << '\n';
}

void Settings(const SCMTerrain& t) {
    const auto& g = t.GetGpuSettings();
    out << "gpu," << g.min_hits << ',' << g.reserve_hits << ',' << g.async << ',' << g.profile << ',' << g.raycast_fp64 << '\n';
}

void Text(const SCMTerrain& t) {
    std::ostringstream os;
    t.PrintStepStatistics(os);
    std::istringstream in(os.str());
    for (std::string line; std::getline(in, line);)
        out << "text," << line << '\n';
}

void Statistics() {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    SCMTerrain terrain(&sys, false);
    terrain.SetSoilParameters(2e5, 0, 1.1, 0, 30, 0.01, 4e7, 3e4);
    terrain.EnableRaycastGpuReference(true);
    Backends(terrain);
    terrain.SetRayCastBackend(SCMTerrain::Backend::CPU);
    terrain.SetContactForceBackend(SCMTerrain::Backend::AUTO);
    Backends(terrain);
    terrain.SetBackend(SCMTerrain::Backend::GPU);
    Backends(terrain);
    Settings(terrain);
    SCMTerrain::GpuSettings g;
    g.min_hits = 12;
    g.reserve_hits = 4096;
    g.async = false;
    g.profile = true;
    g.raycast_fp64 = true;
    terrain.SetGpuSettings(g);
    Settings(terrain);
    terrain.EnableBulldozing(true);
    terrain.SetBulldozingParameters(40, 1.2, 0, 2);
    auto box = Add(sys, Box(ChVector3d(0.15, 0.1, 0.05)));
    terrain.AddActiveDomain(box, VNULL, ChVector3d(0.5, 0.4, 0.3));
    terrain.Initialize(2.5, 1.5, kDelta);
    Text(terrain);
    for (int k = 0; k < 20; k++) {
        double t = k * kDt;
        box->SetRot(QuatFromAngleZ(0.3 + 0.2 * t));
        box->SetPos(ChVector3d(-0.3 + 0.4 * t, 0.1 - 0.1 * t, 0.05 - 0.0008 * k));
        box->SetPosDt(ChVector3d(0.4, -0.1, -0.08));
        box->SetAngVelParent(ChVector3d(0, 0, 0.2));
        box->SetPosDt2(VNULL);
        box->SetAngAccParent(VNULL);
        box->SyncCollisionModels();
        sys.DoStepDynamics(kDt);
    }
    out << "available," << SCMTerrain::IsGpuAvailable() << ',' << terrain.GetNumRaycastGpuSteps() << ','
        << terrain.GetNumContactForceGpuSteps() << '\n';
    ChVector3d f, t;
    terrain.GetContactForceBody(box, f, t);
    out << "force," << f.x() << ',' << f.y() << ',' << f.z() << ',' << t.x() << ',' << t.y() << ',' << t.z() << '\n';
    out << "timers," << terrain.GetTimerActiveDomains() << ',' << terrain.GetTimerRayTesting() << ',' << terrain.GetTimerRayCasting() << ','
        << terrain.GetTimerContactPatches() << ',' << terrain.GetTimerContactForces() << ',' << terrain.GetTimerBulldozing() << ','
        << terrain.GetTimerVisUpdate() << '\n';
    Text(terrain);
}

void Surface() {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    SCMTerrain terrain(&sys, false);
    terrain.SetSoilParameters(2e5, 0, 1.1, 0, 30, 0.01, 4e7, 3e4);
    terrain.SetCosimulationMode(true);
    auto plate = chrono_types::make_shared<ChTriangleMeshConnected>();
    for (int i = 0; i < 9; i++)
        plate->GetCoordsVertices().push_back(ChVector3d(-0.3 + 0.3 * (i % 3), -0.2 + 0.2 * (i / 3), 0.2));
    for (int c : {0, 1, 3, 4}) {
        plate->GetIndicesVertices().push_back(ChVector3i(c, c + 1, c + 4));
        plate->GetIndicesVertices().push_back(ChVector3i(c, c + 4, c + 3));
    }
    auto surface = chrono_types::make_shared<fea::ChContactSurfaceMesh>(chrono_types::make_shared<ChContactMaterialSMC>());
    surface->ConstructFromTrimesh(plate, 0.005);
    // The nodes of the surface in the order of the vertices.
    std::vector<std::shared_ptr<fea::ChNodeFEAxyz>> nodes(9);
    for (auto& tri : surface->GetTrianglesXYZ())
        for (int c = 0; c < 3; c++)
            for (int i = 0; i < 9; i++)
                if ((tri->GetNode(c)->GetPos() - plate->GetCoordsVertices()[i]).Length() < 1e-9)
                    nodes[i] = tri->GetNode(c);
    auto mesh = chrono_types::make_shared<fea::ChMesh>();
    mesh->AddContactSurface(surface);
    sys.AddMesh(mesh);
    sys.GetCollisionSystem()->BindItem(mesh);
    terrain.Initialize(2.5, 1.5, kDelta);
    for (int k = 0; k < 6; k++) {
        for (int i = 0; i < 9; i++) {
            double x = -0.3 + 0.3 * (i % 3) + 0.004 * k, y = -0.2 + 0.2 * (i / 3) + 0.001 * k;
            double z = i % 3 == 2 ? 0.05 : -0.003 * k - 0.002 * (i / 3);
            nodes[i]->SetPos(ChVector3d(x, y, z));
            nodes[i]->SetPosDt(ChVector3d(0.4, 0.1 + 0.05 * i, i % 3 == 2 ? 0 : -0.3));
        }
        mesh->SyncCollisionModels();
        sys.DoStepDynamics(kDt);
        for (int i = 0; i < 9; i++) {
            ChVector3d f;
            bool loaded = terrain.GetContactForceNode(nodes[i], f);
            out << "nodes," << k << ',' << i << ',' << loaded << ',' << f.x() << ',' << f.y() << ',' << f.z() << '\n';
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 2)
        throw std::runtime_error("usage: reference OUT");
    out.open(argv[1]);
    out << std::setprecision(17);
    SetChronoDataPath(std::string(std::getenv("SCM_DATA")) + "/");
    Statistics();
    Surface();
    if (!out)
        throw std::runtime_error("cannot write the table");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$tmp" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
SCM_DATA="$root/data" "$tmp/reference" "$out/terrain-scm-report.csv"
