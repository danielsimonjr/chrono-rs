// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Regression test for issue #1003: ChPreciceAdapter::RunSimulation() must
// restore the simulation time to the checkpoint timestamp on rollback across
// multi-substep implicit coupling windows, so ChPreciceAdapterMbs::OnReadCheckpoint
// receives the saved checkpoint timestamp and restores system state cleanly.
//
// Compiled with the in-memory mock header src/tests/rust/precice-mock.hpp
// exposed as <precice/precice.hpp>.
// =============================================================================

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_precice/ChPreciceAdapterMbs.h"

using namespace chrono;
using namespace chrono::ch_precice;

namespace {

struct TempConfigDir {
    std::filesystem::path dir;
    std::string xml_path;
    std::string yaml_path;

    TempConfigDir() {
        dir = std::filesystem::temp_directory_path() / "utest_precice_rollback";
        std::filesystem::create_directories(dir);
        xml_path = (dir / "precice-config.xml").string();
        yaml_path = (dir / "participant.yaml").string();

        {
            std::ofstream xml(xml_path);
            xml << R"(<?xml version="1.0" encoding="UTF-8" ?>
<precice-configuration>
  <mesh name="BodyRefs" dimensions="3" />
  <mesh name="FluidMesh" dimensions="3" />
  <participant name="Fluid">
    <provide-mesh name="FluidMesh" />
  </participant>
  <participant name="Solid3">
    <provide-mesh name="BodyRefs" />
    <read-data name="Force" mesh="BodyRefs" />
    <write-data name="Position" mesh="BodyRefs" />
  </participant>
  <coupling-scheme:serial-implicit>
    <participants first="Fluid" second="Solid3" />
    <time-window-size value="0.05" />
  </coupling-scheme:serial-implicit>
</precice-configuration>
)";
        }

        {
            std::ofstream yaml(yaml_path);
            yaml << R"(precice_adapter_config:
  participant_name: Solid3
  interfaces:
    - mesh_name: BodyRefs
      mesh_type: RIGID_BODY_REFS
      read_data:
        - name: Force
          type: FORCES
      write_data:
        - name: Position
          type: POSITIONS
)";
        }
    }

    ~TempConfigDir() {
        std::error_code ec;
        std::filesystem::remove_all(dir, ec);
    }
};

class MockAdapter : public ChPreciceAdapter {
  public:
    MockAdapter(const std::string& xml, const std::string& yaml, double step)
        : ChPreciceAdapter(xml), m_step(step) {
        ReadParticipantConfigurationYAML(yaml);
    }

    std::vector<double> write_cp_times;
    std::vector<double> read_cp_times;
    std::vector<double> advance_times;
    double saved_state = 0.0;
    double state = 0.0;

  protected:
    void InitializeParticipant() override {
        RegisterMesh("BodyRefs", std::vector<ChVector3d>{{0, 0, 0}});
    }
    void OnReadData() override {}
    void OnWriteData() override {
        SetDataBlock("BodyRefs", "Position", std::vector<double>{state, 0.0, 0.0});
    }
    void OnWriteCheckpoint(double time) override {
        write_cp_times.push_back(time);
        saved_state = state;
    }
    void OnReadCheckpoint(double time) override {
        read_cp_times.push_back(time);
        state = saved_state;
    }
    double GetSolverTimeStep(double max_time_step) const override {
        return std::min(m_step, max_time_step);
    }
    void AdvanceParticipant(double time, double dt) override {
        advance_times.push_back(time);
        state += dt;
    }
    void FinalizeParticipant() override {}
    void OnWriteOutput(int, double) override {}

  private:
    double m_step;
};

class TestMbsAdapter : public ChPreciceAdapterMbs {
  public:
    TestMbsAdapter(const std::string& xml,
                   std::shared_ptr<ChSystem> sys,
                   double step,
                   const std::string& yaml)
        : ChPreciceAdapterMbs(xml, sys, step) {
        ReadParticipantConfigurationYAML(yaml);
    }
};

struct RecordCallback : public ChPreciceAdapterMbs::BeforeStepDynamicsCallback {
    std::shared_ptr<ChBodyAuxRef> body;
    std::vector<double> times;
    std::vector<ChVector3d> positions;
    std::vector<ChVector3d> velocities;

    void OnStepDynamics(double time, double) override {
        times.push_back(time);
        positions.push_back(body->GetFrameRefToAbs().GetPos());
        velocities.push_back(body->GetPosDt());
    }
};

}  // namespace

TEST(ChPreciceAdapterRollback, RestoresCheckpointTimeAcrossSubsteps) {
    TempConfigDir cfg;
    std::ostringstream csv;
    mock::script = mock::Script{};
    mock::script.window = 0.05;
    mock::script.end = 0.10;
    mock::script.iterations = 2;
    mock::script.csv = &csv;

    MockAdapter adapter(cfg.xml_path, cfg.yaml_path, 0.025);
    adapter.InitializeSimulation();
    adapter.RunSimulation();
    adapter.FinalizeSimulation();

    const std::vector<double> expected_write_cp = {0.0, 0.05};
    const std::vector<double> expected_read_cp = {0.0, 0.05};
    const std::vector<double> expected_advance = {0.0, 0.025, 0.0, 0.025, 0.05, 0.075, 0.05, 0.075};

    ASSERT_EQ(adapter.write_cp_times.size(), expected_write_cp.size());
    for (size_t i = 0; i < expected_write_cp.size(); ++i)
        EXPECT_NEAR(adapter.write_cp_times[i], expected_write_cp[i], 1e-12);

    ASSERT_EQ(adapter.read_cp_times.size(), expected_read_cp.size());
    for (size_t i = 0; i < expected_read_cp.size(); ++i)
        EXPECT_NEAR(adapter.read_cp_times[i], expected_read_cp[i], 1e-12);

    ASSERT_EQ(adapter.advance_times.size(), expected_advance.size());
    for (size_t i = 0; i < expected_advance.size(); ++i)
        EXPECT_NEAR(adapter.advance_times[i], expected_advance[i], 1e-12);
}

TEST(ChPreciceAdapterRollback, MbsImplicitMultiSubstepRollbackRestoresState) {
    TempConfigDir cfg;
    std::ostringstream csv;
    mock::script = mock::Script{};
    mock::script.window = 0.05;
    mock::script.end = 0.10;
    mock::script.iterations = 2;
    mock::script.csv = &csv;

    auto sys = chrono_types::make_shared<ChSystemNSC>();
    sys->SetGravitationalAcceleration(ChVector3d(0, -9.81, 0));

    auto body = chrono_types::make_shared<ChBodyAuxRef>();
    body->SetMass(10.0);
    body->SetInertiaXX(ChVector3d(1.0, 1.0, 1.0));
    body->SetFrameRefToAbs(ChFramed(ChVector3d(0.5, 1.0, -0.25), QUNIT));
    body->SetLinVel(ChVector3d(0.2, -0.1, 0.05));
    sys->AddBody(body);

    TestMbsAdapter mbs(cfg.xml_path, sys, 0.025, cfg.yaml_path);
    mbs.AddCouplingBody(body, {});

    auto cb = chrono_types::make_shared<RecordCallback>();
    cb->body = body;
    mbs.RegisterBeforeStepDynamicsCallback(cb);

    mbs.InitializeSimulation();
    ASSERT_NO_THROW(mbs.RunSimulation());
    mbs.FinalizeSimulation();

    const std::vector<double> expected_times = {0.0, 0.025, 0.0, 0.025, 0.05, 0.075, 0.05, 0.075};
    ASSERT_EQ(cb->times.size(), expected_times.size());
    for (size_t i = 0; i < expected_times.size(); ++i)
        EXPECT_NEAR(cb->times[i], expected_times[i], 1e-12);

    // Second pass of each window must start from the exact checkpointed state of pass 1.
    EXPECT_NEAR((cb->positions[2] - cb->positions[0]).Length(), 0.0, 1e-12);
    EXPECT_NEAR((cb->velocities[2] - cb->velocities[0]).Length(), 0.0, 1e-12);
    EXPECT_NEAR((cb->positions[6] - cb->positions[4]).Length(), 0.0, 1e-12);
    EXPECT_NEAR((cb->velocities[6] - cb->velocities[4]).Length(), 0.0, 1e-12);
    // And each substep must have actually moved the body.
    EXPECT_GT((cb->positions[1] - cb->positions[0]).Length(), 1e-4);
}
