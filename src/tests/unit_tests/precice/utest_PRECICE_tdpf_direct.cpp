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
// Regression test for issue #1004: the direct ChPreciceAdapterTdpf constructor
// (taking a ChFsiFluidSystemTDPF) must construct m_sysFSI so AddCouplingBody
// does not dereference a null pointer, and InitializeParticipant must
// initialize m_sysFSI before data exchange and stepping.
//
// Compiled with the in-memory mock header src/tests/rust/precice-mock.hpp
// exposed as <precice/precice.hpp>.
// =============================================================================

#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "chrono_precice/ChPreciceAdapterTdpf.h"

using namespace chrono;
using namespace chrono::fsi::tdpf;
using namespace chrono::ch_precice;

namespace {

class DirectTdpfAdapter : public ChPreciceAdapterTdpf {
  public:
    DirectTdpfAdapter(const std::string& xml,
                      std::shared_ptr<ChFsiFluidSystemTDPF> fluid,
                      double time_step,
                      const std::string& yaml)
        : ChPreciceAdapterTdpf(xml, fluid, time_step, false) {
        ReadParticipantConfigurationYAML(yaml);
    }
};

}  // namespace

TEST(PreciceTdpfDirect, DirectConstructorRegistersBodiesAndRuns) {
    const std::string data_dir = CHRONO_PRECICE_TEST_DATA;
    const std::string cfg_dir = CHRONO_PRECICE_TEST_CFG;

    std::ostringstream csv;
    mock::script = mock::Script{0.1, 0.2, 1, true, 0, &csv};

    auto fluid = chrono_types::make_shared<ChFsiFluidSystemTDPF>();
    fluid->SetHydroFilename(data_dir + "/fsi-tdpf/oswec/oswec.h5");
    ChTdpfSeaState sea;
    sea.type = "regular";
    sea.amplitude = 0.8;
    sea.omega = 0.9;
    sea.direction_deg = 30.0;
    sea.phase_rad = -0.4;
    fluid->SetSeaState(sea);

    DirectTdpfAdapter adapter(cfg_dir + "/tdpf.xml", fluid, 0.1, cfg_dir + "/tdpf.yaml");

    // Pre-fix: AddCouplingBody dereferenced null m_sysFSI and crashed with SIGSEGV.
    adapter.AddCouplingBody("flap", ChFramed(ChVector3d(0, 0, -3.9), QuatFromAngleY(0.2)));
    adapter.AddCouplingBody("base", ChFramed(ChVector3d(0, 0, -10.9), QUNIT));
    EXPECT_EQ(adapter.GetNumFsiBodies(), 2u);

    adapter.InitializeSimulation();
    adapter.RunSimulation();
    adapter.FinalizeSimulation();

    EXPECT_NEAR(fluid->GetSimTime(), 0.2, 1e-12);
    // Verify hydrodynamic forces/torques (event code 14) were written to preCICE.
    const std::string out = csv.str();
    EXPECT_NE(out.find(",14,"), std::string::npos);
}
