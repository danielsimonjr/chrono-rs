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

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "gtest/gtest.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_postprocess/ChBlender.h"

using namespace chrono;
using namespace chrono::postprocess;

namespace {

TEST(BlenderPostprocess, ExportScriptEmitsConfiguredBackgroundColor) {
    namespace fs = std::filesystem;
    const fs::path tmp_dir = fs::temp_directory_path() / "utest_post_blender_bg";
    fs::remove_all(tmp_dir);
    fs::create_directories(tmp_dir);

    ChSystemNSC sys;
    ChBlender exporter(&sys);
    exporter.SetBasePath(tmp_dir.string() + "/");
    exporter.SetOutputScriptFile("scene");
    exporter.SetBackground(ChColor(0.25f, 0.5f, 0.75f));
    exporter.ExportScript();

    const fs::path assets_path = tmp_dir / "scene.assets.py";
    ASSERT_TRUE(fs::exists(assets_path));

    std::string script;
    {
        std::ifstream in(assets_path);
        std::stringstream buffer;
        buffer << in.rdbuf();
        script = buffer.str();
    }

    EXPECT_NE(script.find("chrono_background = (0.25,0.5,0.75)"), std::string::npos);
    EXPECT_NE(script.find("bpy.context.scene.world.color = chrono_background"), std::string::npos);
    EXPECT_NE(script.find("node_tree.nodes['Background'].inputs[0].default_value = (*chrono_background, 1)"),
              std::string::npos);

    fs::remove_all(tmp_dir);
}

}  // namespace
