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
// Authors: Asher Elmquist
// =============================================================================
//
// Unit test for MatrMultiplyAVX and MatrMultiplyTAVX.
//
// =============================================================================

#include <vector>

#include "gtest/gtest.h"

#include "chrono_sensor/utils/ChGPSUtils.h"

using namespace chrono;
using namespace sensor;

#define GPS_TEST_EPSILLON 1e-9

TEST(ChGPSSensor, gps_conversion) {
    std::cout << "Start GPS unit test" << std::endl;

    // create some test coordinates are reference locations for representative coverage of the globe
    std::vector<ChVector3d> test_coords = {{0, 0, 0}, {-100, -100, -100}, {100, 100, 100}};
    std::vector<ChVector3d> test_refs = {{0, 0, 0}, {-75, 70, 500}, {20, -60, -200}};

    std::cout << "Testing " << test_coords.size() << " coord sets" << std::endl;

    // make sure every pair of coordinate-reference locations is handled by the conversion in an invertible way
    for (int i = 0; i < test_coords.size(); i++) {
        ChVector3d coord_copy(test_coords[i]);
        const ChVector3d coord_const(test_coords[i]);
        for (int j = 0; j < test_refs.size(); j++) {
            ChVector3d ref = test_refs[j];

            Cartesian2GPS(coord_copy, ref);
            GPS2Cartesian(coord_copy, ref);

            // make sure our conversions are inverses
            ASSERT_LT(std::abs(coord_copy.x() - coord_const.x()), GPS_TEST_EPSILLON);
            ASSERT_LT(std::abs(coord_copy.y() - coord_const.y()), GPS_TEST_EPSILLON);
            ASSERT_LT(std::abs(coord_copy.z() - coord_const.z()), GPS_TEST_EPSILLON);
        }
    }

    std::cout << "Done GPS unit test" << std::endl;
}

TEST(ChGPSSensor, gps_conversion_antimeridian) {
    // Round-trip across both sides of the +/-180 degree antimeridian.
    std::vector<ChVector3d> refs = {{179.999, 0.0, 0.0}, {-179.999, 10.0, 50.0}};
    std::vector<ChVector3d> displacements = {{500.0, 25.0, 10.0}, {-500.0, -25.0, -10.0}};

    for (const auto& r : refs) {
        for (const auto& d : displacements) {
            ChVector3d ref = r;
            ChVector3d coord = d;
            Cartesian2GPS(coord, ref);
            GPS2Cartesian(coord, ref);
            EXPECT_NEAR(coord.x(), d.x(), 1e-7);
            EXPECT_NEAR(coord.y(), d.y(), 1e-7);
            EXPECT_NEAR(coord.z(), d.z(), 1e-7);
        }
    }
}
