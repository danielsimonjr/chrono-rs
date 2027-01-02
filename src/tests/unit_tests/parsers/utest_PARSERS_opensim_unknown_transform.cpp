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

#include <chrono>
#include <filesystem>
#include <fstream>
#include <string>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_parsers/ChParserOpenSim.h"

using namespace chrono;
using namespace chrono::parsers;

TEST(ParserOpenSimTest, UnknownTransformFunctionSkipsAndTerminates) {
    const std::string xml = R"XML(<?xml version="1.0" encoding="UTF-8" ?>
<OpenSimDocument Version="30000">
  <Model name="unknown_transform_test">
    <gravity>0 -9.80665 0</gravity>
    <BodySet>
      <objects>
        <Body name="ground">
          <mass>0</mass>
          <mass_center>0 0 0</mass_center>
          <inertia_xx>0</inertia_xx>
          <inertia_yy>0</inertia_yy>
          <inertia_zz>0</inertia_zz>
          <inertia_xy>0</inertia_xy>
          <inertia_xz>0</inertia_xz>
          <inertia_yz>0</inertia_yz>
          <Joint />
        </Body>
        <Body name="child">
          <mass>1</mass>
          <mass_center>0 0 0</mass_center>
          <inertia_xx>1</inertia_xx>
          <inertia_yy>1</inertia_yy>
          <inertia_zz>1</inertia_zz>
          <inertia_xy>0</inertia_xy>
          <inertia_xz>0</inertia_xz>
          <inertia_yz>0</inertia_yz>
          <Joint>
            <CustomJoint name="custom1">
              <parent_body>ground</parent_body>
              <location_in_parent>0 0 0</location_in_parent>
              <orientation_in_parent>0 0 0</orientation_in_parent>
              <location>0 0 0</location>
              <orientation>0 0 0</orientation>
              <CoordinateSet>
                <objects>
                  <Coordinate name="q1">
                    <motion_type>rotational</motion_type>
                    <default_value>0.2</default_value>
                  </Coordinate>
                </objects>
              </CoordinateSet>
              <SpatialTransform>
                <TransformAxis name="rotation1">
                  <coordinates>q1</coordinates>
                  <axis>0 0 1</axis>
                  <function>
                    <MultiplierFunction>
                      <scale>1</scale>
                    </MultiplierFunction>
                  </function>
                </TransformAxis>
                <TransformAxis name="rotation2">
                  <coordinates></coordinates>
                  <axis>1 0 0</axis>
                  <function><Constant><value>0</value></Constant></function>
                </TransformAxis>
                <TransformAxis name="rotation3">
                  <coordinates></coordinates>
                  <axis>0 1 0</axis>
                  <function><Constant><value>0</value></Constant></function>
                </TransformAxis>
                <TransformAxis name="translation1">
                  <coordinates></coordinates>
                  <axis>1 0 0</axis>
                  <function><Constant><value>0.5</value></Constant></function>
                </TransformAxis>
              </SpatialTransform>
            </CustomJoint>
          </Joint>
        </Body>
      </objects>
    </BodySet>
    <ForceSet><objects /></ForceSet>
  </Model>
</OpenSimDocument>
)XML";

    const auto tmp_file = std::filesystem::temp_directory_path() / "utest_opensim_unknown_transform.osim";
    {
        std::ofstream out(tmp_file);
        ASSERT_TRUE(out.good());
        out << xml;
    }

    ChSystemNSC sys;
    ChParserOpenSim parser;
    parser.SetVisualizationType(ChParserOpenSim::VisType::NONE);
    parser.Parse(sys, tmp_file.string());

    std::filesystem::remove(tmp_file);

    auto child = parser.GetReport().GetBody("child");
    ASSERT_NE(child, nullptr);
    EXPECT_NEAR(child->GetPos().x(), 0.5, 1e-12);
}
