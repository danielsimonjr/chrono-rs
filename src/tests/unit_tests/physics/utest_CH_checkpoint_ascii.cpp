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
#include <iterator>

#include "chrono/core/ChDataPath.h"
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemSMC.h"

#include "gtest/gtest.h"

using namespace chrono;
using Type = ChCheckpoint::Type;

namespace {

class CheckpointASCII : public ::testing::Test {
  protected:
    std::string dir = GetChronoTestOutputPath() + "/checkpoint_ascii/";

    void SetUp() override { ASSERT_TRUE(CreateOutputDirectory(dir)); }

    static std::string Read(const std::string& path) {
        std::ifstream file(path);
        return std::string(std::istreambuf_iterator<char>(file), {});
    }

    void Write(const std::string& text) {
        std::ofstream file(dir + "input.txt");
        file.exceptions(std::ios::failbit | std::ios::badbit);
        file << text;
        file.close();
    }
};

// Observe when a joint's internal state is actually applied, independently of its kinematics.
class ProbeJoint : public ChLinkLockRevolute {
  public:
    void SaveInternalState(ChCheckpointWriter& writer) const override {
        writer.Write(value);
        writer.WriteBytes(bytes);
    }

    void LoadInternalState(ChCheckpointReader& reader) override {
        ++loads;
        reader.Read(value);
        reader.ReadBytes(bytes);
    }

    int loads = 0;
    double value = 0;
    std::vector<std::uint8_t> bytes;
};

TEST_F(CheckpointASCII, write_errors) {
    ChCheckpointASCII writer(Type::COMPONENT);
    writer.Save(0.1, ChAssembly::Components());
    writer.WriteFile(dir + "control.txt");
    EXPECT_EQ(Read(dir + "control.txt"), "COMPONENT\n0.10000000000000001\n0 0\n1 0\n");

    auto expect_failure = [&](const std::string& path) {
        try {
            writer.WriteFile(path);
            FAIL() << path;
        } catch (const std::runtime_error& error) {
            EXPECT_NE(std::string(error.what()).find(path), std::string::npos);
        }
    };
    expect_failure(dir + "missing/checkpoint.txt");
    EXPECT_FALSE(std::filesystem::exists(dir + "missing/checkpoint.txt"));
    expect_failure(dir);
#ifdef __linux__
    if (std::filesystem::is_character_file("/dev/full"))
        expect_failure("/dev/full");
#endif
}

TEST_F(CheckpointASCII, block_fields) {
    ChAssembly::Components components;
    auto joint = chrono_types::make_shared<ProbeJoint>();
    components.joints.push_back(joint);
    const std::string header = "COMPONENT\n0\n0 0\n";

    for (const std::string line : {"1 0junk", "1 0 999", "bad", "1x 0", "-1", "", "18446744073709551615", "5 1 0 2 1", "5 1 0 2 1 x123",
                                   "5 1 0 2 1 x1g", "5 1 0 2 1 x+f", "5 1 0 2 1 x12 extra", "5 1 0 2 1e-2junk x12"}) {
        SCOPED_TRACE(line);
        ChCheckpointASCII reader(Type::COMPONENT);
        Write(header + line + "\n");
        reader.ReadFile(dir + "input.txt");
        EXPECT_THROW(reader.Load(components), std::runtime_error);
        EXPECT_EQ(joint->loads, 0);
    }

    ChCheckpointASCII reader(Type::COMPONENT);
    Write(header + "  5 1 0 2 +1.25e-12 x12Af  \t\n");
    reader.ReadFile(dir + "input.txt");
    reader.Load(components);
    EXPECT_EQ(joint->value, 1.25e-12);
    EXPECT_EQ(joint->bytes, (std::vector<std::uint8_t>{0x12, 0xaf}));
    Write(header + "5 1 0 2 -2 x\n");
    reader.ReadFile(dir + "input.txt");
    reader.Load(components);
    EXPECT_TRUE(joint->bytes.empty());
    EXPECT_EQ(joint->loads, 2);
}

TEST_F(CheckpointASCII, replace_file) {
    for (auto type : {Type::SYSTEM, Type::COMPONENT}) {
        SCOPED_TRACE(ChCheckpoint::GetTypeAsString(type));
        ChSystemSMC sys;
        ChAssembly::Components components;
        auto body = chrono_types::make_shared<ChBody>();
        auto shaft = chrono_types::make_shared<ChShaft>();
        auto joint = chrono_types::make_shared<ProbeJoint>();
        sys.AddBody(body);
        sys.AddShaft(shaft);
        components.bodies.push_back(body);
        components.shafts.push_back(shaft);
        components.joints.push_back(joint);

        auto save = [&](const std::string& name, double t) {
            sys.SetChTime(t);
            body->SetPos(ChVector3d(t, 0, 0));
            body->SetPosDt2(ChVector3d(-t, 0, 0));
            shaft->SetPosDt(2 * t);
            joint->value = 3 * t;
            ChCheckpointASCII writer(type);
            if (type == Type::SYSTEM)
                writer.Save(&sys);
            else
                writer.Save(t, components);
            writer.WriteFile(dir + name);
        };
        save("a.txt", 0.125);
        save("b.txt", 2.25);

        ChCheckpointASCII reader(type);
        auto restore = [&](const std::string& name, double t) {
            reader.ReadFile(dir + name);
            if (type == Type::SYSTEM) {
                reader.Load(&sys);
                EXPECT_EQ(sys.GetChTime(), t);
                EXPECT_EQ(body->GetPosDt2().x(), -t);
            } else {
                reader.Load(components);
                EXPECT_EQ(joint->value, 3 * t);
            }
            EXPECT_EQ(reader.GetTime(), t);
            EXPECT_EQ(body->GetPos().x(), t);
            EXPECT_EQ(shaft->GetPosDt(), 2 * t);
            reader.WriteFile(dir + "copy.txt");
            EXPECT_EQ(Read(dir + "copy.txt"), Read(dir + name));
        };
        restore("a.txt", 0.125);
        restore("b.txt", 2.25);
        restore("a.txt", 0.125);

        // Bad headers and an incomplete file must not even move the cursor of the pending B checkpoint.
        reader.ReadFile(dir + "b.txt");
        for (const std::string tail : {"99\n", "99\n1\n", "99\n-1 0\n", "99\n1 0 0\n", "99junk\n1 0\n", "99\n1 0\n3.14"}) {
            Write(ChCheckpoint::GetTypeAsString(type) + "\n" + tail);
            EXPECT_THROW(reader.ReadFile(dir + "input.txt"), std::runtime_error);
            EXPECT_EQ(reader.GetTime(), 2.25);
        }
        if (type == Type::SYSTEM)
            reader.Load(&sys);
        else
            reader.Load(components);
        EXPECT_EQ(body->GetPos().x(), 2.25);
        EXPECT_EQ(shaft->GetPosDt(), 4.5);
        restore("a.txt", 0.125);
    }
}

}  // namespace
