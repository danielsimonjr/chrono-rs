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
//
// Unit test for FmuChronoComponentBase::AddFmuVisualShapes (#1007):
//   1. Serializing a real ChVisualShapeBox succeeds once without throwing on
//      class versions or non-Real continuous variability and without archiving
//      the shape twice.
//   2. Visual frame getters reflect updated body poses when the body moves.
//
// =============================================================================

#include <cstdlib>
#include <string>
#include <unordered_map>

#include "gtest/gtest.h"

#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/physics/ChBody.h"
#include "chrono_fmi/fmi2/ChFmuForgeExport.h"

using namespace chrono;
using namespace chrono::fmi2;

namespace {

void DummyLogger(fmi2ComponentEnvironment, fmi2String, fmi2Status, fmi2String, fmi2String, ...) {}

class TestFmuComponent : public FmuChronoComponentBase {
  public:
    TestFmuComponent(const fmi2CallbackFunctions* cb)
        : FmuChronoComponentBase("test_vis", fmi2CoSimulation, "{guid}", "", cb, fmi2False, fmi2False) {}

    bool is_cosimulation_available() const override { return true; }
    bool is_modelexchange_available() const override { return false; }

    fmi2Real ReadRealByName(const std::string& name) const {
        for (const auto& var : GetScalarVariables()) {
            if (var.GetName() == name) {
                fmi2Real val = 0.0;
                var.GetValue(&val);
                return val;
            }
        }
        ADD_FAILURE() << "Missing FMU variable: " << name;
        return 0.0;
    }
};

}  // namespace

namespace fmu_forge {
namespace fmi2 {
FmuComponentBase* fmi2InstantiateIMPL(fmi2String,
                                      fmi2Type,
                                      fmi2String,
                                      fmi2String,
                                      const fmi2CallbackFunctions*,
                                      fmi2Boolean,
                                      fmi2Boolean) {
    return nullptr;
}
}  // namespace fmi2
}  // namespace fmu_forge

TEST(FmuVisualShapes, SerializesOnceAndUpdatesMovingFrame) {
    fmi2CallbackFunctions cb{};
    cb.logger = DummyLogger;
    cb.allocateMemory = std::calloc;
    cb.freeMemory = std::free;

    TestFmuComponent comp(&cb);

    auto body = chrono_types::make_shared<ChBody>();
    body->SetName("moving_box");
    body->SetPos(ChVector3d(1.0, 2.0, 3.0));
    auto box = chrono_types::make_shared<ChVisualShapeBox>(1.0, 2.0, 3.0);
    body->AddVisualShape(box);

    ASSERT_NO_THROW(comp.AddFmuVisualShapes(*body));

    // Confirm each serialized variable name appears once and shape type is registered.
    std::unordered_map<std::string, int> name_counts;
    for (const auto& var : comp.GetScalarVariables()) {
        name_counts[var.GetName()]++;
    }
    EXPECT_EQ(name_counts["VISUALIZER[0].shape.type"], 1);
    EXPECT_EQ(name_counts["VISUALIZER[0].frame.pos.x"], 1);

    // Initial visual frame position matches body initial pose.
    EXPECT_DOUBLE_EQ(comp.ReadRealByName("VISUALIZER[0].frame.pos.x"), 1.0);
    EXPECT_DOUBLE_EQ(comp.ReadRealByName("VISUALIZER[0].frame.pos.y"), 2.0);
    EXPECT_DOUBLE_EQ(comp.ReadRealByName("VISUALIZER[0].frame.pos.z"), 3.0);

    // Move the body and verify the exported visual frame getters update accordingly.
    body->SetPos(ChVector3d(4.0, 5.0, 6.0));
    EXPECT_DOUBLE_EQ(comp.ReadRealByName("VISUALIZER[0].frame.pos.x"), 4.0);
    EXPECT_DOUBLE_EQ(comp.ReadRealByName("VISUALIZER[0].frame.pos.y"), 5.0);
    EXPECT_DOUBLE_EQ(comp.ReadRealByName("VISUALIZER[0].frame.pos.z"), 6.0);
}
