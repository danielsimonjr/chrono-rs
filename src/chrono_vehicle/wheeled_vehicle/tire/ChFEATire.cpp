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
// Base class for a deformable tire modeled with an FEA mesh
//
// =============================================================================

#include <stdexcept>

#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/physics/ChMassProperties.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChFEATire.h"

namespace chrono {
namespace vehicle {

using namespace chrono::fea;

// -----------------------------------------------------------------------------
ChFEATire::ChFEATire(const std::string& name) : ChDeformableTire(name), m_connection_enabled(true) {}

ChFEATire::~ChFEATire() {
    if (!IsInitialized() || !m_mesh)
        return;

    auto sys = m_mesh->GetSystem();
    if (!sys)
        return;

    sys->Remove(m_mesh);
    sys->Remove(m_load_container);
    for (size_t i = 0; i < m_connections.size(); i++) {
        sys->Remove(m_connections[i]);
    }
    for (size_t i = 0; i < m_connectionsD.size(); i++) {
        sys->Remove(m_connectionsD[i]);
    }
    for (size_t i = 0; i < m_connectionsF.size(); i++) {
        sys->Remove(m_connectionsF[i]);
    }
}

// -----------------------------------------------------------------------------
void ChFEATire::Initialize(std::shared_ptr<ChWheel> wheel) {
    if (m_contact_enabled && (m_collision_family < 0 || m_collision_family >= 15))
        throw std::invalid_argument("FEA tire collision family must be between 0 and 14");

    ChDeformableTire::Initialize(wheel);

    ChSystemSMC* system = dynamic_cast<ChSystemSMC*>(wheel->GetSpindle()->GetSystem());
    assert(system);

    // Create the tire mesh
    m_mesh = chrono_types::make_shared<ChMesh>();
    m_mesh->SetTag(m_obj_tag);
    system->Add(m_mesh);
    m_components.meshes.push_back(m_mesh);

    // ChWheel already signs the offset for the mounted side. Transport the wheel center
    // with the spindle, including the linear velocity from its angular motion. Rim links
    // still attach to the actual spindle and infer their local anchors from the nodes.
    const ChFrameMoving<> local(ChVector3d(0, GetOffset(), 0), QUNIT);
    const auto wheel_frame = wheel->GetSpindle()->TransformLocalToParent(local);
    CreateMesh(wheel_frame, wheel->GetSide());

    // Create a load container
    m_load_container = chrono_types::make_shared<ChLoadContainer>();
    system->Add(m_load_container);

    // Enable tire pressure
    if (m_pressure_enabled) {
        // Let the derived class create the pressure load and add it to the load container.
        CreatePressureLoad();
    }

    // Enable tire contact
    if (m_contact_enabled) {
        // Let the derived class create the contact surface and add it to the mesh.
        CreateContactMaterial();
        assert(m_contact_mat && m_contact_mat->GetContactMethod() == ChContactMethod::SMC);
        CreateContactSurface();

        // Set only the group. Disabling self-collisions would also change the primitive masks.
        auto set_family = [this](const auto& primitives) {
            for (const auto& primitive : primitives)
                primitive->GetCollisionModel()->SetFamily(m_collision_family);
        };
        for (const auto& surface : m_mesh->GetContactSurfaces()) {
            if (auto cloud = std::dynamic_pointer_cast<ChContactSurfaceNodeCloud>(surface)) {
                set_family(cloud->GetNodes());
                set_family(cloud->GetNodesRot());
            } else if (auto mesh = std::dynamic_pointer_cast<ChContactSurfaceMesh>(surface)) {
                set_family(mesh->GetTrianglesXYZ());
                set_family(mesh->GetTrianglesXYZRot());
            }
        }
    }

    // Enable tire connection to rim
    if (m_connection_enabled) {
        // Let the derived class create the constraints and add them to the system.
        CreateRimConnections(wheel->GetSpindle());
    }

    InitializeInertiaProperties();
}

void ChFEATire::AddVisualShapeFEA(std::shared_ptr<ChVisualShapeFEA> shape) {
    m_visFEA.push_back(shape);
}

void ChFEATire::AddVisualizationAssets(VisualizationType vis) {
    if (vis == VisualizationType::NONE)
        return;

    // If no FEA visualization shape was provided, create a single one with speed coloring
    if (m_visFEA.empty()) {
        auto visFEA = chrono_types::make_shared<ChVisualShapeFEA>();
        visFEA->SetFEMdataType(ChVisualShapeFEA::DataType::NODE_SPEED_NORM);
        visFEA->SetShellResolution(3);
        visFEA->SetWireframe(false);
        visFEA->SetColormapRange(0.0, 5.0);
        visFEA->SetSmoothFaces(true);
        m_mesh->AddVisualShapeFEA(visFEA);

        return;
    }

    // Attach the requested FEA visual shapes
    for (const auto& v : m_visFEA) {
        m_mesh->AddVisualShapeFEA(v);
    }
}

void ChFEATire::RemoveVisualizationAssets() {
    ChPart::RemoveVisualizationAssets(m_mesh);
}

// -----------------------------------------------------------------------------
std::shared_ptr<ChContactSurface> ChFEATire::GetContactSurface() const {
    if (m_contact_enabled && m_mesh) {
        return m_mesh->GetContactSurface(0);
    }

    std::shared_ptr<ChContactSurface> empty;
    return empty;
}

std::shared_ptr<ChContactSurfaceMesh> ChFEATire::GetSurfaceMesh() const {
    if (!m_mesh)
        return nullptr;

    // Use the contact surface, if it is a triangle mesh
    if (auto contact_surf = std::dynamic_pointer_cast<ChContactSurfaceMesh>(GetContactSurface()))
        return contact_surf;

    // Otherwise, create a surface mesh from the boundary faces of the FEA mesh (not added to the mesh, so that it does
    // not participate in collision). Use the same vertex ordering as the triangle mesh contact surfaces of the shell
    // tires, so that the face normals point outward.
    if (!m_surface_mesh) {
        auto mat = m_contact_mat ? m_contact_mat : chrono_types::make_shared<ChContactMaterialSMC>();
        m_surface_mesh = chrono_types::make_shared<ChContactSurfaceMesh>(mat);
        m_surface_mesh->AddFacesFromBoundary(*m_mesh, 0, false, false, false);
    }

    return m_surface_mesh;
}

// -----------------------------------------------------------------------------
void ChFEATire::InitializeInertiaProperties() {
    UpdateInertiaProperties();
}

void ChFEATire::UpdateInertiaProperties() {
    m_xform = ChFrame<>(m_wheel->GetPos(), m_wheel->GetSpindle()->GetRot());

    // ChMesh reports the center and the inertia about the origin in world coordinates.
    // ChPart aggregates a local center and a centroidal inertia in the tire axes.
    ChVector3d center;
    ChMatrix33<> inertia;
    m_mesh->ComputeMassProperties(m_mass, center, inertia);
    m_com = ChFrame<>(m_mass ? m_xform.TransformPointParentToLocal(center) : VNULL, QUNIT);
    const auto& R = m_xform.GetRotMat();
    m_inertia = R.transpose() * (inertia - m_mass * CompositeInertia::InertiaShiftMatrix(center)) * R;
}

// -----------------------------------------------------------------------------
TerrainForce ChFEATire::ReportTireForce(ChTerrain* terrain) const {
    TerrainForce tire_force;
    tire_force.point = m_wheel->GetPos();
    tire_force.force = ChVector3d(0, 0, 0);
    tire_force.moment = ChVector3d(0, 0, 0);

    // Calculate and return the resultant of all reaction forces and torques in the
    // tire-wheel connections, reduced to the reported wheel center.
    // These encapsulate the tire-terrain interaction forces and the inertia of the tire itself.
    for (size_t ic = 0; ic < m_connections.size(); ic++) {
        ChCoordsysd csys = m_connections[ic]->GetFrameNodeAbs().GetCoordsys();
        ChVector3d react = csys.TransformDirectionLocalToParent(m_connections[ic]->GetReactionOnBody());
        tire_force.force += react;
        tire_force.moment += Vcross(csys.pos - tire_force.point, react);
    }

    for (size_t ic = 0; ic < m_connectionsD.size(); ic++) {
        ChCoordsysd csys = m_connectionsD[ic]->GetFrameNodeAbs().GetCoordsys();
        ChVector3d torque = csys.TransformDirectionLocalToParent(m_connectionsD[ic]->GetReactionOnBody());
        tire_force.moment += torque;
    }

    for (size_t ic = 0; ic < m_connectionsF.size(); ic++) {
        ChCoordsysd csys = m_connectionsF[ic]->GetFrame2Abs().GetCoordsys();
        ChWrenchd reaction = m_connectionsF[ic]->GetReaction2();
        ChVector3d react = csys.TransformDirectionLocalToParent(reaction.force);
        tire_force.force += react;
        tire_force.moment += Vcross(csys.pos - tire_force.point, react);
        ChVector3d reactMoment = csys.TransformDirectionLocalToParent(reaction.torque);
        tire_force.moment += reactMoment;
    }

    return tire_force;
}

}  // end namespace vehicle
}  // end namespace chrono
