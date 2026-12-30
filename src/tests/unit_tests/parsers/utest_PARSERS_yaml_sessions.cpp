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
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "chrono_parsers/yaml/ChParserYAML.h"

#if defined(CHRONO_FSI_SPH) || defined(CHRONO_FSI_TDPF)
    #include "chrono_parsers/yaml/ChParserFsiYAML.h"
    #ifndef CH_WAVE_TANK_DIR
        #define CH_WAVE_TANK_DIR "data/yaml/fsi/wave_tank"
    #endif
#endif

#ifdef CHRONO_FSI_SPH
    #include "chrono_parsers/yaml/ChParserSphYAML.h"
#endif

namespace chrono {
namespace parsers {

using Frames = std::vector<std::pair<int, double>>;

template <class Base>
class OutputProbe : public Base {
  public:
    using Base::Base;
    void WriteOutput(int frame, double time) override { frames.emplace_back(frame, time); }
    void SetRate(double fps) {
        this->m_output_settings.format = fps ? ChOutput::Format::ASCII : ChOutput::Format::NONE;
        this->m_output_settings.fps = fps;
    }
    const std::string& Directory() const { return this->m_output_dir; }
    Frames frames;
};

class TestScreen : public ChVisualSystem {
  public:
    bool Run() override { return running; }
    void Render() override { ++draws; }
    void WriteImageToFile(const std::string& name) override { images.push_back(name); }
    bool running = true;
    int draws = 0;
    std::vector<std::string> images;
};

TEST(YamlSessions, InterleavedAndSequentialOutput) {
    OutputProbe<ChParserYAML> first;
    first.SetRate(10);
    first.Output(0);
    first.Output(0.01);
    first.Output(0.1);
    {
        OutputProbe<ChParserYAML> second;
        second.SetRate(20);
        second.Output(0);
        second.Output(0);
        first.Output(0.15);
        second.Output(0.05);
        first.Output(0.2);
        EXPECT_EQ(second.frames, (Frames{{0, 0}, {1, 0.05}}));
    }
    EXPECT_EQ(first.frames, (Frames{{0, 0}, {1, 0.1}, {2, 0.2}}));

    OutputProbe<ChParserYAML> third;
    third.Output(0);
    third.Output(1);
    EXPECT_TRUE(third.frames.empty());
    third.SetRate(4);
    third.Output(0);
    third.Output(0.25);
    EXPECT_EQ(third.frames, (Frames{{0, 0}, {1, 0.25}}));
}

TEST(YamlSessions, IndependentImagesAndReload) {
    OutputProbe<ChParserYAML> first;
    first.LoadSimData(YAML::Load("output: {format: ASCII, fps: 10}\nvisualization: {render_fps: 10, output: {save_images: true, image_type: png}}"));
    OutputProbe<ChParserYAML> second;
    second.LoadSimData(YAML::Load("visualization: {render_fps: 20, output: {save_images: true, image_type: bmp}}"));
    const auto root = std::filesystem::temp_directory_path() / ("chrono_sessions_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ASSERT_TRUE(std::filesystem::create_directory(root));
    const auto a = (root / "a").string();
    const auto b = (root / "b").string();
    ASSERT_TRUE(std::filesystem::create_directory(a));
    ASSERT_TRUE(std::filesystem::create_directory(b));
    first.SetOutputDir(a);
    second.SetOutputDir(b);
    TestScreen left;
    TestScreen right;
    first.Output(0);
    EXPECT_TRUE(first.Render(left, 0));
    right.running = false;
    EXPECT_FALSE(second.Render(right, 0));
    EXPECT_EQ(right.draws, 0);
    EXPECT_TRUE(right.images.empty());
    right.running = true;
    EXPECT_TRUE(second.Render(right, 0));
    EXPECT_TRUE(first.Render(left, 0.05));
    EXPECT_TRUE(second.Render(right, 0.05));
    EXPECT_TRUE(first.Render(left, 0.1));
    EXPECT_EQ(left.draws, 2);
    EXPECT_EQ(right.draws, 2);
    EXPECT_EQ(left.images, (std::vector<std::string>{a + "/images/img_00001.png", a + "/images/img_00002.png"}));
    EXPECT_EQ(right.images, (std::vector<std::string>{b + "/images/img_00001.bmp", b + "/images/img_00002.bmp"}));

    first.LoadSimData(YAML::Load("visualization: {render_fps: 20}"));
    EXPECT_TRUE(first.Render(left, 0));
    first.Output(0.1);
    first.LoadSimData(YAML::Load("output: {format: ASCII, fps: 10}"));
    first.Output(0);
    EXPECT_TRUE(first.Render(left, 0));
    EXPECT_EQ(left.draws, 3);
    EXPECT_EQ(first.frames, (Frames{{0, 0}, {1, 0.1}, {0, 0}}));
    std::filesystem::remove_all(root);
}

#if defined(CHRONO_FSI_SPH) || defined(CHRONO_FSI_TDPF)
static void CheckNewFsiSystem(const std::string& file, const std::string& name) {
    ChParserFsiYAML parser(file);
    parser.CreateFsiSystem();
    auto& mbs = parser.GetMbsParser();
    auto first_system = parser.GetMultibodySystem();
    auto first_fluid = parser.GetFluidSystem();
    auto first_fsi = parser.GetFsiSystem();
    auto first_body = mbs.FindBodyByName(name);
    const auto& output = mbs.GetOutputComponents();
    const auto bodies = output.bodies.size();
    const auto joints = output.joints.size();
    const auto springs = output.tsdas.size();
    ASSERT_EQ(first_fsi->GetBodies().size(), 1u);
    ASSERT_GT(bodies, 0u);

    parser.CreateFsiSystem();
    EXPECT_EQ(&mbs, &parser.GetMbsParser());
    EXPECT_NE(first_system, parser.GetMultibodySystem());
    EXPECT_NE(first_fluid, parser.GetFluidSystem());
    EXPECT_NE(first_fsi, parser.GetFsiSystem());
    EXPECT_EQ(first_body->GetSystem(), first_system.get());
    EXPECT_EQ(first_fsi->GetBodies().size(), 1u);
    EXPECT_EQ(parser.GetFsiSystem()->GetBodies().size(), 1u);
    EXPECT_EQ(mbs.GetNumInstances(), 1);
    EXPECT_EQ(mbs.FindBodiesByName(name).size(), 1u);
    EXPECT_NE(first_body, mbs.FindBodyByName(name));
    EXPECT_EQ(mbs.FindBodyByName(name)->GetSystem(), parser.GetMultibodySystem().get());
    EXPECT_EQ(output.bodies.size(), bodies);
    EXPECT_EQ(output.joints.size(), joints);
    EXPECT_EQ(output.tsdas.size(), springs);
    for (const auto& body : output.bodies)
        EXPECT_EQ(body->GetSystem(), parser.GetMultibodySystem().get());
}
#endif

#ifdef CHRONO_FSI_TDPF
TEST(YamlSessions, RecreatePotentialFlowSystem) {
    CheckNewFsiSystem(CH_WAVE_TANK_DIR "/../sphere_regular_waves/fsi_sphere_regular_waves.yaml", "body1");
}
#endif

#ifdef CHRONO_FSI_SPH

class FsiOutputFixture {
  public:
    FsiOutputFixture(const std::string& root, bool mbs, bool fluid)
        : parser(CH_WAVE_TANK_DIR "/fsi_wave_tank.yaml"),
          bodies(std::make_shared<OutputProbe<ChParserMbsYAML>>()),
          water(std::make_shared<OutputProbe<ChParserSphYAML>>(CH_WAVE_TANK_DIR "/sph.yaml")) {
        bodies->SetRate(mbs ? 10 : 0);
        water->SetRate(fluid ? 20 : 0);
        parser.m_parserMBS = bodies;
        parser.m_parserCFD = water;
        std::filesystem::create_directory(root);
        parser.SetOutputDir(root);
        EXPECT_EQ(bodies->Directory(), mbs ? root + "/mbs" : ".");
        EXPECT_EQ(water->Directory(), fluid ? root + "/fluid" : ".");
    }

    ChParserFsiYAML parser;
    std::shared_ptr<OutputProbe<ChParserMbsYAML>> bodies;
    std::shared_ptr<OutputProbe<ChParserSphYAML>> water;
};

TEST(YamlSessions, RecreateWaveTankSystem) {
    CheckNewFsiSystem(CH_WAVE_TANK_DIR "/fsi_wave_tank.yaml", "ball");
}

TEST(YamlSessions, CoupledOutput) {
    const auto root = std::filesystem::temp_directory_path() / ("chrono_fsi_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    ASSERT_TRUE(std::filesystem::create_directory(root));
    for (int mask = 0; mask < 4; ++mask) {
        FsiOutputFixture a((root / ("a" + std::to_string(mask))).string(), true, true);
        FsiOutputFixture b((root / ("b" + std::to_string(mask))).string(), mask & 1, mask & 2);
        for (double time : {0., 0.05, 0.1}) {
            a.parser.Output(time);
            if (time == 0)
                b.parser.Output(0);
        }
        b.parser.Output(0.05);
        b.parser.Output(0.1);
        EXPECT_EQ(a.bodies->frames, (Frames{{0, 0}, {1, 0.1}}));
        EXPECT_EQ(a.water->frames, (Frames{{0, 0}, {1, 0.05}, {2, 0.1}}));
        EXPECT_EQ(b.bodies->frames, (mask & 1) ? a.bodies->frames : Frames{});
        EXPECT_EQ(b.water->frames, (mask & 2) ? a.water->frames : Frames{});
    }
    std::filesystem::remove_all(root);
}

TEST(YamlSessions, ShiftingMethod) {
    using Method = fsi::sph::ShiftingMethod;
    fsi::sph::ChFsiFluidSystemSPH::SPHParameters params;
    double step = 0;
    auto read = [&](const std::string& key) { ChParserSphYAML::ReadSPHParameters(YAML::Load("particle_shifting: {" + key + "}"), params, step); };
    read("");
    EXPECT_EQ(params.shifting_method, Method::XSPH);
    for (auto entry : std::vector<std::pair<std::string, Method>>{{"none", Method::NONE}, {"PPST", Method::PPST}, {"Xsph", Method::XSPH},
                                                                 {"PPST_XSPH", Method::PPST_XSPH}, {"Diffusion", Method::DIFFUSION},
                                                                 {"diffusion_xsph", Method::DIFFUSION_XSPH}}) {
        read("shifting_method: " + entry.first);
        EXPECT_EQ(params.shifting_method, entry.second);
    }
    read("");
    EXPECT_EQ(params.shifting_method, Method::DIFFUSION_XSPH);
    for (auto invalid : {std::string("DIFUSSION"), std::string("typo")}) {
        try {
            read("shifting_method: " + invalid);
            FAIL() << "Accepted " << invalid;
        } catch (const std::runtime_error& e) {
            EXPECT_EQ(std::string(e.what()), "particle_shifting.shifting_method: unknown value '" + invalid +
                                                 "'; valid values: NONE, PPST, XSPH, PPST_XSPH, DIFFUSION, DIFFUSION_XSPH");
        }
        EXPECT_EQ(params.shifting_method, Method::DIFFUSION_XSPH);
    }
    ChParserSphYAML::ReadSPHParameters(YAML::LoadFile(CH_WAVE_TANK_DIR "/sph_solver.yaml"), params, step);
    EXPECT_EQ(params.shifting_method, Method::DIFFUSION);
    EXPECT_DOUBLE_EQ(params.shifting_diffusion_A, 1);
    EXPECT_DOUBLE_EQ(params.shifting_diffusion_AFSM, 3);
    EXPECT_DOUBLE_EQ(params.shifting_diffusion_AFST, 2);
}

#endif

}  // namespace parsers
}  // namespace chrono
