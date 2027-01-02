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
// Regression test ensuring M113 and Marder track assembly constructors respect
// the BrakeType parameter (SIMPLE vs SHAFTS).
//
// =============================================================================

#include "gtest/gtest.h"

#include "chrono/ChConfig.h"
#include "chrono_models/vehicle/m113/M113_BrakeShafts.h"
#include "chrono_models/vehicle/m113/M113_BrakeSimple.h"
#include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyBandBushing.h"
#include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyDoublePin.h"
#include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblySinglePin.h"
#include "chrono_models/vehicle/marder/Marder_BrakeShafts.h"
#include "chrono_models/vehicle/marder/Marder_BrakeSimple.h"
#include "chrono_models/vehicle/marder/Marder_TrackAssemblySinglePin.h"

#ifdef CHRONO_FEA
    #include "chrono_models/vehicle/m113/track_assembly/M113_TrackAssemblyBandANCF.h"
#endif

using namespace chrono;
using namespace chrono::vehicle;

TEST(TrackAssemblyBrakeType, M113SinglePinRespectsBrakeType) {
    for (auto side : {LEFT, RIGHT}) {
        m113::M113_TrackAssemblySinglePin simple(side, BrakeType::SIMPLE, false, false, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeSimple>(simple.GetBrake()), nullptr);

        m113::M113_TrackAssemblySinglePin shafts(side, BrakeType::SHAFTS, false, false, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeShafts>(shafts.GetBrake()), nullptr);
    }
}

TEST(TrackAssemblyBrakeType, M113DoublePinRespectsBrakeType) {
    for (auto side : {LEFT, RIGHT}) {
        m113::M113_TrackAssemblyDoublePin simple(side, DoublePinTrackShoeType::TWO_CONNECTORS, BrakeType::SIMPLE, false,
                                                 false, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeSimple>(simple.GetBrake()), nullptr);

        m113::M113_TrackAssemblyDoublePin shafts(side, DoublePinTrackShoeType::TWO_CONNECTORS, BrakeType::SHAFTS, false,
                                                 false, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeShafts>(shafts.GetBrake()), nullptr);
    }
}

TEST(TrackAssemblyBrakeType, M113BandBushingRespectsBrakeType) {
    for (auto side : {LEFT, RIGHT}) {
        m113::M113_TrackAssemblyBandBushing simple(side, BrakeType::SIMPLE, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeSimple>(simple.GetBrake()), nullptr);

        m113::M113_TrackAssemblyBandBushing shafts(side, BrakeType::SHAFTS, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeShafts>(shafts.GetBrake()), nullptr);
    }
}

#ifdef CHRONO_FEA
TEST(TrackAssemblyBrakeType, M113BandANCFRespectsBrakeType) {
    for (auto side : {LEFT, RIGHT}) {
        m113::M113_TrackAssemblyBandANCF simple(side, BrakeType::SIMPLE, ChTrackShoeBandANCF::ElementType::ANCF_4,
                                                false, 1, 1, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeSimple>(simple.GetBrake()), nullptr);

        m113::M113_TrackAssemblyBandANCF shafts(side, BrakeType::SHAFTS, ChTrackShoeBandANCF::ElementType::ANCF_4,
                                                false, 1, 1, false);
        EXPECT_NE(std::dynamic_pointer_cast<m113::M113_BrakeShafts>(shafts.GetBrake()), nullptr);
    }
}
#endif

TEST(TrackAssemblyBrakeType, MarderSinglePinRespectsBrakeType) {
    for (auto side : {LEFT, RIGHT}) {
        marder::Marder_TrackAssemblySinglePin simple(side, BrakeType::SIMPLE);
        EXPECT_NE(std::dynamic_pointer_cast<marder::Marder_BrakeSimple>(simple.GetBrake()), nullptr);

        marder::Marder_TrackAssemblySinglePin shafts(side, BrakeType::SHAFTS);
        EXPECT_NE(std::dynamic_pointer_cast<marder::Marder_BrakeShafts>(shafts.GetBrake()), nullptr);
    }
}
