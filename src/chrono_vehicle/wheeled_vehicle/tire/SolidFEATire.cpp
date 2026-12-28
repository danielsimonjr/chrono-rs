// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================
//
// FEA co-rotational tire constructed with data from file (JSON format).
// The mesh data is assumed to be provided through an Abaqus INP file.
//
// =============================================================================

#include <algorithm>
#include <iostream>
#include <unordered_set>

#include "chrono/fea/ChMeshFileLoader.h"

#include "chrono_vehicle/wheeled_vehicle/tire/SolidFEATire.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono::fea;
using namespace rapidjson;

namespace chrono {
namespace vehicle {

// -----------------------------------------------------------------------------
// Constructors for SolidFEATire
// -----------------------------------------------------------------------------
SolidFEATire::SolidFEATire(const std::string& filename) : ChSolidFEATire("") {
    Document d;
    ReadFileJSON(filename, d);
    if (d.IsNull())
        return;

    ProcessJSON(d);

    std::cout << "Loaded JSON " << filename << std::endl;
}

SolidFEATire::SolidFEATire(const rapidjson::Document& d) : ChSolidFEATire("") {
    ProcessJSON(d);
}

// -----------------------------------------------------------------------------
// Process the specified JSON document and load tire specification
// -----------------------------------------------------------------------------
void SolidFEATire::ProcessJSON(const rapidjson::Document& d) {
    // Read top-level data
    assert(d.HasMember("Type"));
    assert(d.HasMember("Template"));
    assert(d.HasMember("Name"));

    SetName(d["Name"].GetString());

    // Read geometric dimensions
    m_tire_radius = d["Tire Radius"].GetDouble();
    m_rim_radius = d["Rim Radius"].GetDouble();
    m_rim_width = d["Rim Width"].GetDouble();

    // Read contact material data
    assert(d.HasMember("Contact Material"));
    m_mat_info = ReadMaterialInfoJSON(d["Contact Material"]);

    // Read continuum material data
    double E = d["Continuum Material"]["Elasticity Modulus"].GetDouble();
    double nu = d["Continuum Material"]["Poisson Ratio"].GetDouble();
    double rd = d["Continuum Material"]["Rayleigh Damping"].GetDouble();
    double density = d["Continuum Material"]["Density"].GetDouble();

    m_material = chrono_types::make_shared<ChContinuumElastic>();
    m_material->SetYoungModulus(E);
    m_material->SetPoissonRatio(nu);
    m_material->SetRayleighDampingBeta(rd);
    m_material->SetDensity(density);

    // Default tire pressure
    m_default_pressure = d["Default Pressure"].GetDouble();

    // Name of Abaqus input file
    m_input_file = d["Abaqus Mesh Filename"].GetString();
}

// -----------------------------------------------------------------------------
// Create the FEA mesh
// -----------------------------------------------------------------------------
void SolidFEATire::CreateMesh(const ChFrameMoving<>& wheel_frame, VehicleSide side) {
    //// TODO:
    ////    Currently, we assume that the INP file contains a tire with rotation axis along X
    // The generic loader preserves nodes used by named sets, including midsides of
    // C3D10 cells reduced to four corners. Only nodes supported by a retained element
    // may enter the tire system. Keep the loader's behavior for other importers.
    auto input = chrono_types::make_shared<ChMesh>();
    ChMeshFileLoader::FromAbaqusFile(input, GetVehicleDataFile(m_input_file).c_str(), m_material, m_node_sets,
                                     wheel_frame.GetPos(),
                                     wheel_frame.GetRotMat() * ChMatrix33<>(CH_PI_2, ChVector3d(0, 0, 1)));

    std::unordered_set<ChNodeFEAbase*> supported;
    for (const auto& element : input->GetElements()) {
        for (unsigned int i = 0; i < element->GetNumNodes(); ++i)
            supported.insert(element->GetNode(i).get());
    }

    auto unsupported = [&](const auto& node) { return !supported.count(node.get()); };
    for (const auto* name : {"BC_INT", "BC_CONN"}) {
        auto set = m_node_sets.find(name);
        if (set == m_node_sets.end())
            continue;  // A disabled pressure or rim connection need not have a boundary set.
        auto& nodes = set->second;
        const auto count = nodes.size();
        nodes.erase(std::remove_if(nodes.begin(), nodes.end(), unsupported), nodes.end());
        if (nodes.size() != count)
            std::clog << "SolidFEATire: removed " << count - nodes.size() << " unsupported nodes from " << name << "\n";
    }

    // Preserve file order within the retained nodes, elements and boundary sets.
    for (const auto& source : input->GetNodes()) {
        if (unsupported(source))
            continue;
        auto node = std::static_pointer_cast<ChNodeFEAxyz>(source);
        m_mesh->AddNode(node);
        // Node position (expressed in wheel frame)
        ChVector3d loc = wheel_frame.TransformPointParentToLocal(node->GetPos());
        // Node velocity (expressed in absolute frame)
        ChVector3d vel = wheel_frame.PointSpeedLocalToParent(loc);
        node->SetPosDt(vel);
    }
    for (const auto& element : input->GetElements())
        m_mesh->AddElement(element);
}

std::vector<std::shared_ptr<ChNodeFEAbase>> SolidFEATire::GetInternalNodes() const {
    return m_node_sets.at("BC_INT");
}

std::vector<std::shared_ptr<fea::ChNodeFEAbase>> SolidFEATire::GetConnectedNodes() const {
    return m_node_sets.at("BC_CONN");
}

void SolidFEATire::CreateContactMaterial() {
    m_contact_mat = chrono_types::make_shared<ChContactMaterialSMC>();
    m_contact_mat->SetFriction(m_mat_info.mu);
    m_contact_mat->SetRestitution(m_mat_info.cr);
    m_contact_mat->SetYoungModulus(m_mat_info.Y);
    m_contact_mat->SetPoissonRatio(m_mat_info.nu);
    m_contact_mat->SetKn(m_mat_info.kn);
    m_contact_mat->SetGn(m_mat_info.gn);
    m_contact_mat->SetKt(m_mat_info.kt);
    m_contact_mat->SetGt(m_mat_info.gt);
}

}  // end namespace vehicle
}  // end namespace chrono
