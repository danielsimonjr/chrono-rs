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
// Ordinary archive round trips of a ratchet between two shafts.
// =============================================================================

#include <sstream>

#include "chrono/physics/ChShaftsFreewheel.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/serialization/ChArchiveXML.h"

#include "gtest/gtest.h"

using namespace chrono;

namespace {

struct Pair {
    ChSystemNSC system;
    std::shared_ptr<ChShaft> a;
    std::shared_ptr<ChShaft> b;
    std::shared_ptr<ChShaftsFreewheel> wheel;

    void Create() {
        a = chrono_types::make_shared<ChShaft>();
        b = chrono_types::make_shared<ChShaft>();
        wheel = chrono_types::make_shared<ChShaftsFreewheel>();
        Attach();
        ASSERT_TRUE(wheel->Initialize(a, b));
        wheel->SetRatchetingModeStep(1);
    }

    void Attach() {
        system.AddShaft(a);
        system.AddShaft(b);
        system.Add(wheel);
    }
};

template <class Out, class In>
void RoundTrip(int sign, double peak, double position, bool started) {
    SCOPED_TRACE(::testing::Message() << sign << " peak " << peak << " pos " << position << " set " << started);
    Pair source;
    source.Create();
    if (sign < 0)
        source.wheel->SetFreeBackward();
    source.a->SetPos(sign * peak);
    if (started)
        source.system.Setup();
    source.a->SetPos(sign * position);
    std::stringstream stream;
    {
        Out out(stream);
        out << CHNVP(source.a, "a") << CHNVP(source.b, "b") << CHNVP(source.wheel, "wheel");
    }
    Pair restored;
    {
        In in(stream);
        in >> CHNVP(restored.a, "a") >> CHNVP(restored.b, "b") >> CHNVP(restored.wheel, "wheel");
    }
    ASSERT_TRUE(restored.wheel);
    ASSERT_EQ(restored.wheel->GetShaft1(), restored.a.get());
    ASSERT_EQ(restored.wheel->GetShaft2(), restored.b.get());
    auto check = [&]() {
        EXPECT_EQ(restored.wheel->IsFreeForward(), sign > 0);
        EXPECT_EQ(restored.wheel->GetRelativePos(), sign * position);
        EXPECT_EQ(restored.wheel->GetMaxReachedRelativeRotation(), sign * (started ? peak : position));
        EXPECT_EQ(restored.wheel->GetCurrentTeethVane(), source.wheel->GetCurrentTeethVane());
        EXPECT_EQ(restored.wheel->GetConstraintViolation(), source.wheel->GetConstraintViolation());
    };
    check();
    restored.Attach();
    source.system.Setup();
    restored.system.Setup();
    check();
    source.system.DoStepDynamics(1e-3);
    restored.system.DoStepDynamics(1e-3);
    EXPECT_NEAR(restored.wheel->GetRelativePos(), source.wheel->GetRelativePos(), 1e-10);
    EXPECT_NEAR(restored.wheel->GetRelativePosDt(), source.wheel->GetRelativePosDt(), 1e-10);
}

template <class Out, class In>
void CheckHistory() {
    for (int sign : {1, -1}) {
        RoundTrip<Out, In>(sign, 2.375, 2.375, true);
        RoundTrip<Out, In>(sign, 2.375, 2.125, true);  // Within backlash
        RoundTrip<Out, In>(sign, 2.375, 1.875, true);  // Past the last tooth
        RoundTrip<Out, In>(sign, 0, -0.125, true);     // Zero is a real record
        RoundTrip<Out, In>(sign, 0, -0.125, false);    // No record before Setup
    }
}

TEST(FreewheelArchive, Binary) {
    CheckHistory<ChArchiveOutBinary, ChArchiveInBinary>();
}

TEST(FreewheelArchive, JSON) {
    CheckHistory<ChArchiveOutJSON, ChArchiveInJSON>();
}

TEST(FreewheelArchive, XML) {
    CheckHistory<ChArchiveOutXML, ChArchiveInXML>();
}

TEST(FreewheelArchive, BeforeInitialize) {
    ChShaftsFreewheel wheel;
    std::stringstream stream;
    {
        ChArchiveOutBinary out(stream);
        out << CHNVP(wheel);
    }
    Pair used;
    used.Create();
    used.system.Setup();
    ChArchiveInBinary in(stream);
    in >> CHNVP(*used.wheel, "wheel");
    EXPECT_EQ(used.wheel->GetShaft1(), nullptr);
    EXPECT_EQ(used.wheel->GetShaft2(), nullptr);
    ASSERT_TRUE(used.wheel->Initialize(used.a, used.b));
    used.a->SetPos(-1);
    EXPECT_EQ(used.wheel->GetMaxReachedRelativeRotation(), -1);
}

TEST(FreewheelArchive, ReplaceRecordBeforeSetup) {
    Pair source;
    source.Create();
    source.a->SetPos(-0.125);
    std::stringstream stream;
    {
        ChArchiveOutBinary out(stream);
        out << CHNVP(source.a, "a") << CHNVP(source.b, "b") << CHNVP(*source.wheel, "wheel");
    }
    std::shared_ptr<ChShaft> a;
    std::shared_ptr<ChShaft> b;
    Pair used;
    used.Create();
    used.system.Setup();  // Has a valid record at zero
    ChArchiveInBinary in(stream);
    in >> CHNVP(a) >> CHNVP(b) >> CHNVP(*used.wheel, "wheel");
    EXPECT_EQ(used.wheel->GetMaxReachedRelativeRotation(), -0.125);
    EXPECT_EQ(used.wheel->GetConstraintViolation(), 0);
}

TEST(FreewheelArchive, LegacyBinary) {
    // Write the original five fields after the base payload. The sentinel is the next object.
    for (double record : {0., 2.375}) {
        Pair source;
        source.Create();
        source.a->SetPos(record == 0 ? -0.125 : 1.875);
        std::stringstream stream;
        {
            ChArchiveOutBinary out(stream);
            out << CHNVP(source.a, "a") << CHNVP(source.b, "b");
            out.VersionWrite(0);
            source.wheel->ChShaftsCouple::ArchiveOut(out);
            double step = 1;
            bool jamming = false;
            double phase = 0;
            bool forward = true;
            int sentinel = 12345;
            out << CHNVP(step) << CHNVP(jamming) << CHNVP(phase) << CHNVP(record) << CHNVP(forward) << CHNVP(sentinel);
        }
        Pair restored;
        restored.wheel = chrono_types::make_shared<ChShaftsFreewheel>();
        ChArchiveInBinary in(stream);
        in >> CHNVP(restored.a, "a") >> CHNVP(restored.b, "b");
        restored.wheel->ArchiveIn(in);
        int sentinel = 0;
        in >> CHNVP(sentinel);
        EXPECT_EQ(sentinel, 12345);
        EXPECT_EQ(restored.wheel->GetMaxReachedRelativeRotation(), record == 0 ? -0.125 : 2.375);
    }
}

}  // namespace
