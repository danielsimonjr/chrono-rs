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
// Regression test for issue #1023: verify MaterialParameters exposes the
// volumetric absorption/scattering fields expected by CameraVolumetricShader
// while preserving 16-byte alignment, and ChSensorManager constructs cleanly.
// =============================================================================

#include <type_traits>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_sensor/ChSensorManager.h"
#include "chrono_sensor/optix/ChOptixDefinitions.h"

using namespace chrono;
using namespace chrono::sensor;

TEST(SensorVolumetricShader, MaterialParametersHasVolumetricFieldsAndAlignment) {
    static_assert(sizeof(MaterialParameters) % 16 == 0, "MaterialParameters must remain 16-byte aligned");

    MaterialParameters mat{};
    EXPECT_FLOAT_EQ(mat.absorption_coefficient, 0.0f);
    EXPECT_FLOAT_EQ(mat.scattering_coefficient, 0.0f);

    mat.absorption_coefficient = 0.25f;
    mat.scattering_coefficient = 0.75f;
    EXPECT_FLOAT_EQ(mat.absorption_coefficient + mat.scattering_coefficient, 1.0f);
}

TEST(SensorVolumetricShader, SensorManagerDefaultsCleanly) {
    ChSystemNSC sys;
    ChSensorManager manager(&sys);
    EXPECT_EQ(manager.GetRayRecursions(), 9);
    EXPECT_EQ(manager.GetMaxEngines(), 1);
    EXPECT_FALSE(manager.GetVerbose());
}
