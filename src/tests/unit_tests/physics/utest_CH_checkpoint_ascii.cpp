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
#include <limits>
#include <locale>

#include "chrono/core/ChDataPath.h"
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorLinearDriveline.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationDriveline.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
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

// Exercise the protected scalar and vector hooks through the base-class interface.
class LegacyCheckpointReader : public ChCheckpointASCII {
  public:
    LegacyCheckpointReader() : ChCheckpointASCII(Type::COMPONENT) {}
    using ChCheckpoint::LoadChQuaternion;
    using ChCheckpoint::LoadChVector3;
    using ChCheckpoint::LoadDouble;
    using ChCheckpoint::LoadInteger;
    using ChCheckpoint::LoadVector;
};

TEST_F(CheckpointASCII, legacy_numeric_rows) {
    LegacyCheckpointReader cp;
    auto read = [&](const std::string& row) {
        Write("COMPONENT\n0\n0 0\n" + row + "\n");
        cp.ReadFile(dir + "input.txt");
    };

    double d = 7;
    for (const auto& row : {"1junk", "1e400", "NaN", "1 2", "1e-400", ""}) {
        SCOPED_TRACE(row);
        read(row);
        EXPECT_THROW(cp.LoadDouble(d), std::runtime_error);
        EXPECT_EQ(d, 7);
    }
    int i = 7;
    for (const auto& row : {"1junk", "1.5", "2147483648", "+-2", "1 2"}) {
        SCOPED_TRACE(row);
        read(row);
        EXPECT_THROW(cp.LoadInteger(i), std::runtime_error);
        EXPECT_EQ(i, 7);
    }
    std::vector<double> v{7, 8};
    auto* storage = v.data();
    for (const auto& row : {"-1 1 2", "3 1 2 3", "2 1 2x", "2 1", "2 1 2 3"}) {
        SCOPED_TRACE(row);
        read(row);
        EXPECT_THROW(cp.LoadVector(v), std::runtime_error);
        EXPECT_EQ(v, (std::vector<double>{7, 8}));
    }
    ChVector3d pos(7, 8, 9);
    ChQuaterniond rot(7, 8, 9, 10);
    read("1 2 3x\n1 2 3 4x");
    EXPECT_THROW(cp.LoadChVector3(pos), std::runtime_error);
    EXPECT_THROW(cp.LoadChQuaternion(rot), std::runtime_error);
    EXPECT_EQ(pos, ChVector3d(7, 8, 9));
    EXPECT_EQ(rot, ChQuaterniond(7, 8, 9, 10));

    read("+1e-2\n-42\n+5\n2 1 2\n0\n1 2 3\n1 2 3 4 ");
    cp.LoadDouble(d);
    EXPECT_EQ(d, 0.01);
    cp.LoadInteger(i);
    EXPECT_EQ(i, -42);
    cp.LoadInteger(i);
    EXPECT_EQ(i, 5);
    cp.LoadVector(v);
    EXPECT_EQ(v, (std::vector<double>{1, 2}));
    EXPECT_EQ(v.data(), storage);
    v.clear();
    cp.LoadVector(v);
    EXPECT_TRUE(v.empty());
    cp.LoadChVector3(pos);
    cp.LoadChQuaternion(rot);
    EXPECT_EQ(pos, ChVector3d(1, 2, 3));
    EXPECT_EQ(rot, ChQuaterniond(1, 2, 3, 4));
    EXPECT_THROW(cp.LoadDouble(d), std::runtime_error);
}

TEST_F(CheckpointASCII, motor_and_spring_rows) {
    ChAssembly::Components components;
    ChCheckpointASCII cp(Type::COMPONENT);
    auto load = [&](const std::string& row) {
        Write("COMPONENT\n0\n0 0\n1 0\n" + row + "\n");
        cp.ReadFile(dir + "input.txt");
        cp.Load(components);
    };

    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    ChVectorDynamic<> states(2);
    states << 7, 8;
    spring->SetStates(states);
    components.tsdas.push_back(spring);
    for (const auto& row : {"1", "1 2x", "1 1e400", "1 2 3"}) {
        SCOPED_TRACE(row);
        EXPECT_THROW(load(row), std::runtime_error);
        EXPECT_EQ(spring->GetStates(), states);
    }
    load("1 2");
    EXPECT_EQ(spring->GetStates()[0], 1);
    EXPECT_EQ(spring->GetStates()[1], 2);
    components.tsdas.clear();

    components.couples.push_back(chrono_types::make_shared<ChShaftsMotorSpeed>());
    EXPECT_THROW(load("1junk"), std::runtime_error);
    components.couples.clear();
    components.lin_motors.push_back(chrono_types::make_shared<ChLinkMotorLinearSpeed>());
    EXPECT_THROW(load("1 2"), std::runtime_error);
    components.lin_motors.clear();
    components.rot_motors.push_back(chrono_types::make_shared<ChLinkMotorRotationSpeed>());
    EXPECT_THROW(load("1e400"), std::runtime_error);
    components.rot_motors.clear();

    auto linear = chrono_types::make_shared<ChLinkMotorLinearDriveline>();
    linear->GetInnerShaft1Lin()->SetPos(7);
    components.lin_motors.push_back(linear);
    EXPECT_THROW(load("1 2 3 4 5 6junk"), std::runtime_error);
    EXPECT_EQ(linear->GetInnerShaft1Lin()->GetPos(), 7);
    load("1 2 3 4 5 6");
    EXPECT_EQ(linear->GetInnerShaft2Rot()->GetPosDt(), 6);
    components.lin_motors.clear();

    auto rotating = chrono_types::make_shared<ChLinkMotorRotationDriveline>();
    rotating->GetInnerShaft1()->SetPos(7);
    components.rot_motors.push_back(rotating);
    EXPECT_THROW(load("1 2 3"), std::runtime_error);
    EXPECT_EQ(rotating->GetInnerShaft1()->GetPos(), 7);
    load("1 2 3 4\n1 0");  // Multi-turn rotation angle.
    EXPECT_EQ(rotating->GetInnerShaft2()->GetPosDt(), 4);
}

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

TEST_F(CheckpointASCII, decimal_locale) {
    struct Comma : std::numpunct<char> {
        char do_decimal_point() const override { return ','; }
    };
    struct Restore {
        std::locale saved = std::locale();
        ~Restore() { std::locale::global(saved); }
    } restore;
    std::locale::global(std::locale(std::locale::classic(), new Comma));
    ChAssembly::Components components;
    auto shaft = chrono_types::make_shared<ChShaft>();
    shaft->SetPos(1.5);
    shaft->SetPosDt(-2.75);
    components.shafts.push_back(shaft);
    ChCheckpointASCII writer(Type::COMPONENT);
    writer.Save(1.25, components);
    writer.WriteFile(dir + "portable.txt");
    const auto saved = Read(dir + "portable.txt");
    EXPECT_EQ(saved.find(','), std::string::npos);
    EXPECT_NE(saved.find("1.25"), std::string::npos);
    EXPECT_NE(saved.find("1.5"), std::string::npos);
    ChCheckpointASCII reader(Type::COMPONENT);
    for (const auto& text : {saved, std::string("COMPONENT\n1,25\n1 1\n1,5 -2,75\n1 0\n")}) {
        shaft->SetPos(0);
        shaft->SetPosDt(0);
        Write(text);
        reader.ReadFile(dir + "input.txt");
        reader.Load(components);
        EXPECT_EQ(reader.GetTime(), 1.25);
        EXPECT_EQ(shaft->GetPos(), 1.5);
        EXPECT_EQ(shaft->GetPosDt(), -2.75);
        reader.WriteFile(dir + "copy.txt");
        EXPECT_EQ(Read(dir + "copy.txt").find(','), std::string::npos);
    }
}

TEST_F(CheckpointASCII, numeric_fields) {
    const auto tiny = std::numeric_limits<double>::denorm_min();
    ChAssembly::Components components;
    auto shaft = chrono_types::make_shared<ChShaft>();
    components.shafts.push_back(shaft);
    shaft->SetPos(7);
    shaft->SetPosDt(-4);
    ChCheckpointASCII reader(Type::COMPONENT);
    for (const std::string row : {"1-2", "1+2", "1.5.2", "1 1e-400", "1 1e400", "+-1 2", "1e-400 2", "0x1 2"}) {
        SCOPED_TRACE(row);
        Write("COMPONENT\n0\n1 1\n" + row + "\n1 0\n");
        reader.ReadFile(dir + "input.txt");
        EXPECT_THROW(reader.Load(components), std::runtime_error);
        EXPECT_EQ(shaft->GetPos(), 7);
        EXPECT_EQ(shaft->GetPosDt(), -4);
    }
    Write("COMPONENT\n+5e-324\n1 1\n-5e-324 0e-400\n1 0\n");
    reader.ReadFile(dir + "input.txt");
    reader.Load(components);
    EXPECT_EQ(reader.GetTime(), tiny);
    EXPECT_EQ(shaft->GetPos(), -tiny);
    EXPECT_EQ(shaft->GetPosDt(), 0);

    ChSystemSMC sys;
    sys.AddShaft(shaft);
    ChCheckpointASCII system(Type::SYSTEM);
    Write("SYSTEM\n0\n1 1\n1e-400\n1\n");
    system.ReadFile(dir + "input.txt");
    EXPECT_THROW(system.Load(&sys), std::runtime_error);
    EXPECT_EQ(shaft->GetPos(), -tiny);

    components.shafts.clear();
    auto joint = chrono_types::make_shared<ProbeJoint>();
    components.joints.push_back(joint);
    for (const std::string field : {"1e400", "1e-400"}) {
        Write("COMPONENT\n0\n0 0\n5 1 0 2 " + field + " x\n");
        reader.ReadFile(dir + "input.txt");
        try {
            reader.Load(components);
            FAIL() << field;
        } catch (const std::runtime_error& error) {
            EXPECT_STREQ(error.what(), "Malformed checkpoint data block at field 3");
        }
        EXPECT_EQ(joint->loads, 0);
    }
    Write("COMPONENT\n0\n0 0\n5 1 0 2 5e-324 x\n");
    reader.ReadFile(dir + "input.txt");
    reader.Load(components);
    EXPECT_EQ(joint->value, tiny);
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
        for (const std::string tail : {"99\n", "99\n1\n", "99\n-1 0\n", "99\n1 0 0\n", "99junk\n1 0\n", "1e-400\n0 0\n1 0\n", "99\n1 0\n3.14"}) {
            Write(ChCheckpoint::GetTypeAsString(type) + "\n" + tail);
            EXPECT_THROW(reader.ReadFile(dir + "input.txt"), std::runtime_error);
            EXPECT_EQ(reader.GetTime(), 2.25);
        }
        if (type == Type::COMPONENT) {
            Write("COMPONENT\n99\n0 0\n");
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
