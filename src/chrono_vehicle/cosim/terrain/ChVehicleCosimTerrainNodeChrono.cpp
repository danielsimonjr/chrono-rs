// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2020 projectchrono.org
// All right reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================
//
// Base class for a TERRAIN NODE using a Chrono deformable soil formulation.
//
// The global reference frame has Z up, X towards the front of the vehicle, and
// Y pointing to the left.
//
// =============================================================================

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>

#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeChrono.h"

#include "chrono_thirdparty/rapidjson/filereadstream.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"

using std::cout;
using std::endl;

using namespace rapidjson;

namespace chrono {
namespace vehicle {

std::string ChVehicleCosimTerrainNodeChrono::GetTypeAsString(ChVehicleCosimTerrainNodeChrono::Type type) {
    switch (type) {
        case Type::RIGID:
            return "RIGID";
        case Type::SCM:
            return "SCM";
        case Type::GRANULAR_OMP:
            return "GRANULAR_OMP";
        case Type::GRANULAR_DEM:
            return "GRANULAR_DEM";
        case Type::GRANULAR_SPH:
            return "GRANULAR_SPH";
        default:
            return "UNKNOWN";
    }
}

ChVehicleCosimTerrainNodeChrono::Type ChVehicleCosimTerrainNodeChrono::GetTypeFromString(const std::string& type) {
    if (type == "RIGID")
        return Type::RIGID;
    if (type == "SCM")
        return Type::SCM;
    if (type == "GRANULAR_OMP")
        return Type::GRANULAR_OMP;
    if (type == "GRANULAR_DEM")
        return Type::GRANULAR_DEM;
    if (type == "GRANULAR_SPH")
        return Type::GRANULAR_SPH;

    return Type::UNKNOWN;
}

bool ChVehicleCosimTerrainNodeChrono::ReadSpecfile(const std::string& specfile, Document& d) {
    std::ifstream ifs(specfile);
    if (!ifs.good()) {
        cout << "ERROR: Could not open JSON file: " << specfile << "\n" << endl;
        return false;
    }

    IStreamWrapper isw(ifs);
    d.ParseStream<ParseFlag::kParseCommentsFlag>(isw);
    if (d.IsNull()) {
        cout << "ERROR: Invalid JSON file: " << specfile << "\n" << endl;
        return false;
    }

    return true;
}

ChVehicleCosimTerrainNodeChrono::Type ChVehicleCosimTerrainNodeChrono::GetTypeFromSpecfile(const std::string& specfile) {
    Document d;
    if (!ReadSpecfile(specfile, d)) {
        return Type::UNKNOWN;
    }

    if (!d.HasMember("Type")) {
        cout << "ERROR: JSON file " << specfile << " does not specify terrain type!\n" << endl;
        return Type::UNKNOWN;
    }

    return GetTypeFromString(d["Type"].GetString());
}

ChVector2d ChVehicleCosimTerrainNodeChrono::GetSizeFromSpecfile(const std::string& specfile) {
    ChVector2d size;

    Document d;
    if (!ReadSpecfile(specfile, d)) {
        return size;
    }

    if (!d.HasMember("Patch dimensions")) {
        cout << "ERROR: JSON file " << specfile << " does not specify terrain patch size!\n" << endl;
        return size;
    }

    size.x() = d["Patch dimensions"]["Length"].GetDouble();
    size.y() = d["Patch dimensions"]["Width"].GetDouble();

    return size;
}

// -----------------------------------------------------------------------------
// Construction of the base Chrono terrain node.
// -----------------------------------------------------------------------------
ChVehicleCosimTerrainNodeChrono::ChVehicleCosimTerrainNodeChrono(Type type, double length, double width, ChContactMethod method)
    : ChVehicleCosimTerrainNode(length, width), m_type(type), m_method(method), m_fixed_proxies(false), m_init_height(0) {
    // Default terrain contact material
    switch (m_method) {
        case ChContactMethod::SMC:
            m_material_terrain = chrono_types::make_shared<ChContactMaterialSMC>();
            break;
        case ChContactMethod::NSC:
            m_material_terrain = chrono_types::make_shared<ChContactMaterialNSC>();
            break;
    }
}

void ChVehicleCosimTerrainNodeChrono::AddRigidObstacle(const RigidObstacle& obstacle) {
    m_obstacles.push_back(obstacle);
}

std::pair<std::shared_ptr<ChBody>, ChFramed> ChVehicleCosimTerrainNodeChrono::CreateObstacleBody(
    const RigidObstacle& obstacle,
    std::shared_ptr<ChTriangleMeshConnected> mesh,
    ChContactMethod method,
    double radius,
    utils::ChBodyGeometry* fsi_geometry) {
    if (!mesh)
        throw std::runtime_error("Cannot load obstacle mesh " + obstacle.m_mesh_filename);

    double volume;
    ChVector3d centroid;
    ChMatrix33d inertia;
    mesh->ComputeMassProperties(true, volume, centroid, inertia);

    // Keep the OBJ axes and move only the body origin to the center of mass.
    const ChFramed mesh_to_body(-centroid, QUNIT);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos(obstacle.m_init_pos + obstacle.m_init_rot.Rotate(centroid));
    body->SetRot(obstacle.m_init_rot);
    body->SetMass(volume * obstacle.m_density);
    body->SetInertia(inertia * obstacle.m_density);
    body->EnableCollision(true);

    // Bullet injects connected triangles with an identity shape frame. Use COM-local vertices
    // for collision and BCE sampling, preserving the original OBJ coordinates for rendering.
    auto collision_mesh = mesh;
    if (centroid != VNULL) {
        collision_mesh = chrono_types::make_shared<ChTriangleMeshConnected>(*mesh);
        for (auto& vertex : collision_mesh->GetCoordsVertices())
            vertex -= centroid;
    }
    auto material = obstacle.m_contact_mat.CreateMaterial(method);
    auto shape = chrono_types::make_shared<ChCollisionShapeTriangleMesh>(material, collision_mesh, false, false, radius);
    body->AddCollisionShape(shape);
    body->GetCollisionModel()->SetFamily(2);

    auto visual = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    visual->SetMesh(mesh);
    visual->SetName(std::filesystem::path(obstacle.m_mesh_filename).stem().string());
    body->AddVisualShape(visual, mesh_to_body);

    if (fsi_geometry) {
        // Embedded-particle pruning starts at the centroid in this same local frame.
        fsi_geometry->materials.push_back(obstacle.m_contact_mat);
        fsi_geometry->coll_meshes.emplace_back(VNULL, QUNIT, collision_mesh, VNULL, 1.0, radius, 0);
    }
    return {body, mesh_to_body};
}

// -----------------------------------------------------------------------------
// Initialization of the base Chrono terrain node:
// - complete system construction
// - create the appropriate proxy bodies (state not set yet)
// -----------------------------------------------------------------------------
void ChVehicleCosimTerrainNodeChrono::OnInitialize(unsigned int num_objects) {
    m_proxies.resize(num_objects);

    // Construct the terrain
    Construct();

    // Reset system time
    GetSystem()->SetChTime(0);

    // Create proxy bodies
    for (unsigned int i = 0; i < num_objects; i++) {
        switch (m_interface_type) {
            case InterfaceType::BODY:
                CreateRigidProxy(i);
                break;
            case InterfaceType::MESH:
#ifdef CHRONO_FEA
                CreateMeshProxy(i);
#endif
                break;
        }
    }
}

// -----------------------------------------------------------------------------
// Advance simulation of the Chrono terrain node by the specified duration
// -----------------------------------------------------------------------------
void ChVehicleCosimTerrainNodeChrono::OnAdvance(double step_size) {
    double t = 0;
    while (t < step_size) {
        double h = std::min<>(m_step_size, step_size - t);
        GetSystem()->DoStepDynamics(h);
        t += h;
    }
}

}  // end namespace vehicle
}  // end namespace chrono
