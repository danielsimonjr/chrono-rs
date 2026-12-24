// A stand-in for Chrono::FSI-SPH, whose solver needs CUDA, for the real
// ChPreciceAdapterSph.cpp (generator precice-sph.sh): the classes and calls
// that the adapter uses, with a scripted fluid. The interface that registers
// the solids is the real ChFsiInterface. Every call is recorded with
// mock::row; bodies count from 0, mesh nodes in the order of their ChMesh.
#pragma once
#include <memory>
#include <vector>
#include "chrono/fea/ChContactSurfaceSegmentSet.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/input_output/ChOutput.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "chrono_fsi/ChFsiInterface.h"
#include "precice/precice.hpp"

namespace chrono {
namespace fsi {
namespace sph {
enum class BcePatternMesh1D { FULL, STAR };

inline void push(std::vector<double>& v, const ChVector3d& a) {
    v.insert(v.end(), {a.x(), a.y(), a.z()});
}

/// The solids as the real interface registers them.
class Interface : public ChFsiInterface {
  public:
    Interface() : ChFsiInterface(nullptr, nullptr) {}
    void ExchangeSolidStates() override {}
    void ExchangeSolidForces() override {}
};

/// Loads after a step at the last loaded states, for body i and node j of mesh m:
///   F_i = 100 (i + 1) (1, 2, 3) + 10 x + 2 v + a,  T_i = 5 w + 3 alpha + 7 (e1, e2, e3) + i (1, 1, 1)
///   f_mj = 3 x + 2 v + a + (m, j, time after the step)
class ChFsiFluidSystemSPH {
  public:
    double GetSimTime() const { return m_time; }
    ChVector3d GetGravitationalAcceleration() const { return m_gravity; }
    void SetGravitationalAcceleration(const ChVector3d& g) { m_gravity = g; }
    // Row 62: for each body position, rotation, velocities and accelerations in the
    // order of FsiBodyState, then for each node position, velocity, acceleration.
    void LoadSolidStates(const std::vector<FsiBodyState>& b, const std::vector<FsiMeshState>& m1, const std::vector<FsiMeshState>&) {
        m_bodies = b;
        m_nodes = m1;
        std::vector<double> v;
        for (const auto& s : b) {
            push(v, s.pos);
            v.insert(v.end(), {s.rot.e0(), s.rot.e1(), s.rot.e2(), s.rot.e3()});
            push(v, s.lin_vel);
            push(v, s.ang_vel);
            push(v, s.lin_acc);
            push(v, s.ang_acc);
        }
        for (size_t m = 0; m < m1.size(); m++)
            for (int k : m_order[m]) {
                push(v, m1[m].pos[k]);
                push(v, m1[m].vel[k]);
                push(v, m1[m].acc[k]);
            }
        mock::row(62, v);
    }
    void OnExchangeSolidStates() {}
    void OnExchangeSolidForces() {}
    void StoreSolidForces(std::vector<FsiBodyForce>& b, std::vector<FsiMeshForce>& m1, std::vector<FsiMeshForce>&) {
        if (!m_stepped)
            return;
        b = m_body_forces;
        for (size_t m = 0; m < m1.size(); m++)
            m1[m].force = m_node_forces[m];
    }
    // Row 63: start time, step and gravity.
    void DoStepDynamics(double step) {
        std::vector<double> v = {m_time, step};
        push(v, m_gravity);
        mock::row(63, v);
        m_time += step;
        m_stepped = true;
        m_body_forces.resize(m_bodies.size());
        for (size_t i = 0; i < m_bodies.size(); i++) {
            const auto& s = m_bodies[i];
            m_body_forces[i].force = 100.0 * (i + 1) * ChVector3d(1, 2, 3) + 10.0 * s.pos + 2.0 * s.lin_vel + s.lin_acc;
            m_body_forces[i].torque = 5.0 * s.ang_vel + 3.0 * s.ang_acc + 7.0 * s.rot.GetVector() + double(i) * ChVector3d(1, 1, 1);
        }
        m_node_forces.assign(m_nodes.size(), {});
        for (size_t m = 0; m < m_nodes.size(); m++) {
            m_node_forces[m].resize(m_nodes[m].pos.size());
            for (size_t j = 0; j < m_order[m].size(); j++) {
                int k = m_order[m][j];
                m_node_forces[m][k] = 3.0 * m_nodes[m].pos[k] + 2.0 * m_nodes[m].vel[k] + m_nodes[m].acc[k] + ChVector3d(double(m), double(j), m_time);
            }
        }
    }
    /// FSI index of each node of each mesh, in the order of the ChMesh.
    std::vector<std::vector<int>> m_order;

  private:
    double m_time = 0;
    ChVector3d m_gravity = {0, 0, -9.81};
    bool m_stepped = false;
    std::vector<FsiBodyState> m_bodies;
    std::vector<FsiMeshState> m_nodes;
    std::vector<FsiBodyForce> m_body_forces;
    std::vector<std::vector<ChVector3d>> m_node_forces;
};

class ChFsiSystemSPH {
  public:
    Interface& GetFsiInterface() { return m_interface; }

  private:
    Interface m_interface;
};

class ChFsiProblemSPH {
  public:
    ChFsiProblemSPH() : m_fsi(chrono_types::make_shared<ChFsiSystemSPH>()), m_fluid(chrono_types::make_shared<ChFsiFluidSystemSPH>()) {}
    std::shared_ptr<ChFsiFluidSystemSPH> GetFluidSystemSPH() const { return m_fluid; }
    std::shared_ptr<ChFsiSystemSPH> GetFsiSystemSPH() const { return m_fsi; }
    // Row 60: body frame, check_embedded, the kind 0 and the numbers of spheres, boxes and cylinders.
    void AddRigidBody(std::shared_ptr<ChBody> body, std::shared_ptr<utils::ChBodyGeometry> g, bool check_embedded) {
        AddBody(body, check_embedded, {0, double(g->coll_spheres.size()), double(g->coll_boxes.size()), double(g->coll_cylinders.size())});
    }
    // Row 60 with the kind 1 and the markers.
    void AddRigidBody(std::shared_ptr<ChBody> body, const std::vector<ChVector3d>& bce, const ChFrame<>&, bool check_embedded) {
        std::vector<double> v = {1};
        for (const auto& p : bce)
            push(v, p);
        AddBody(body, check_embedded, v);
    }
    void SetBcePattern1D(BcePatternMesh1D pattern, bool remove_center) {
        m_pattern = pattern;
        m_remove_center = remove_center;
    }
    // Row 61: pattern (0 full, 1 star), remove_center, check_embedded, number of nodes, the nodes, and the two node
    // indices of each segment. The segments come from ChContactSurfaceSegmentSet, as in ChFsiSystem::AddFeaMesh1D.
    void AddFeaMesh(std::shared_ptr<fea::ChMesh> mesh, bool check_embedded) {
        ChContactMaterialData data;
        auto surface = chrono_types::make_shared<fea::ChContactSurfaceSegmentSet>(data.CreateMaterial(ChContactMethod::SMC));
        surface->AddAllSegments(*mesh, 0);
        auto fsi_mesh = m_fsi->GetFsiInterface().AddFeaMesh1D(surface, check_embedded);
        std::vector<double> v = {double(m_pattern == BcePatternMesh1D::STAR), double(m_remove_center), double(check_embedded), double(mesh->GetNumNodes())};
        std::vector<int> order;
        for (const auto& n : mesh->GetNodes()) {
            auto node = std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(n);
            push(v, node->GetPos());
            auto it = fsi_mesh->ptr2ind_map.find(node);
            order.push_back(it == fsi_mesh->ptr2ind_map.end() ? -1 : it->second);
        }
        for (const auto& e : mesh->GetElements())
            for (unsigned int k = 0; k < 2; k++)
                for (size_t i = 0; i < mesh->GetNodes().size(); i++)
                    if (mesh->GetNodes()[i] == e->GetNode(k))
                        v.push_back(double(i));
        mock::row(61, v);
        m_fluid->m_order.push_back(order);
    }
    // Row 64: the node directions mode.
    void UseNodeDirections(NodeDirectionsMode mode) { mock::row(64, {double(int(mode))}); }
    // Row 65: Initialize.
    void Initialize() { mock::row(65, {}); }

  private:
    void AddBody(std::shared_ptr<ChBody> body, bool check_embedded, const std::vector<double>& markers) {
        const auto& f = body->GetFrameRefToAbs();
        std::vector<double> v;
        push(v, f.GetPos());
        v.insert(v.end(), {f.GetRot().e0(), f.GetRot().e1(), f.GetRot().e2(), f.GetRot().e3(), double(check_embedded)});
        v.insert(v.end(), markers.begin(), markers.end());
        mock::row(60, v);
    }
    std::shared_ptr<ChFsiSystemSPH> m_fsi;
    std::shared_ptr<ChFsiFluidSystemSPH> m_fluid;
    BcePatternMesh1D m_pattern = BcePatternMesh1D::FULL;
    bool m_remove_center = false;
};
}  // namespace sph
}  // namespace fsi

namespace parsers {
/// ChParserSphYAML without a model: a fluid named "scripted" with a step of 0.04 s.
class ChParserSphYAML {
  public:
    ChParserSphYAML(const std::string&, bool) {}
    std::string GetName() const { return "scripted"; }
    std::shared_ptr<fsi::sph::ChFsiProblemSPH> CreateFsiProblemSPH(bool) { return chrono_types::make_shared<fsi::sph::ChFsiProblemSPH>(); }
    double GetTimestep() const { return 0.04; }
    ChOutput::Settings GetOutputSettings() const { return {}; }
    ChVector3d GetFrameAccelerationDirection() const { return {1, 0, 1}; }
    std::shared_ptr<ChFunction> GetFrameAcceleration() const { return accelerate ? chrono_types::make_shared<ChFunctionRamp>(0.5, 4.0) : nullptr; }
    static inline bool accelerate = false;
};
}  // namespace parsers
}  // namespace chrono
