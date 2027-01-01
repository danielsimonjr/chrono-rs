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

#include <cmath>
#include <memory>
#include <sstream>

#include "gtest/gtest.h"
#include "chrono/core/ChRotation.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLockClearance.h"
#include "chrono/physics/ChLinkLockGear.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/physics/ChLinkLockPulley.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"

using namespace chrono;

namespace {

struct Pair {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> pin = chrono_types::make_shared<ChBody>();
    std::shared_ptr<ChBody> base = chrono_types::make_shared<ChBody>();

    Pair() {
        sys.SetGravitationalAcceleration(VNULL);
        sys.GetSolver()->AsIterative()->SetMaxIterations(200);
        sys.GetSolver()->AsIterative()->SetTolerance(1e-12);
        base->SetFixed(true);
        sys.AddBody(pin);
        sys.AddBody(base);
    }

    void Attach(std::shared_ptr<ChLinkLock> link) {
        link->Initialize(pin, base, ChFramed());
        sys.AddLink(link);
        sys.Setup();
        sys.Update();
    }
};

TEST(DistanceLink, ChangesBetweenSteps) {
    using Mode = ChLinkDistance::Mode;
    enum class Edit { None, Max, Min, Length, FirstRel, FirstAbs, SecondRel, SecondAbs };
    for (auto edit : {Edit::None, Edit::Max, Edit::Min, Edit::Length, Edit::FirstRel, Edit::FirstAbs, Edit::SecondRel,
                      Edit::SecondAbs}) {
        SCOPED_TRACE(static_cast<int>(edit));
        for (bool force_update : {false, true}) {
            SCOPED_TRACE(force_update);
            Pair pair;
            pair.sys.SetGravitationalAcceleration(ChVector3d(2, 0, 0));
            pair.sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
            pair.sys.SetSolverType(ChSolver::Type::PSOR);
            pair.sys.GetSolver()->AsIterative()->SetMaxIterations(30);
            pair.sys.GetSolver()->AsIterative()->SetTolerance(0);
            pair.pin->SetMass(1);
            pair.pin->SetPos(VECT_X);
            auto link = chrono_types::make_shared<ChLinkDistance>();
            link->Initialize(pair.base, pair.pin, true, VNULL, VNULL, false, 1, Mode::BILATERAL);
            pair.sys.AddLink(link);
            pair.sys.DoStepDynamics(0.125);
            ASSERT_NEAR(pair.pin->GetPos().x(), 1, 1e-10);
            ASSERT_NEAR(link->GetReaction2().force.x(), 2, 1e-10);

            switch (edit) {
                case Edit::None:
                    break;
                case Edit::Max:
                    link->SetMode(Mode::UNILATERAL_MAXDISTANCE);
                    break;
                case Edit::Min:
                    link->SetMode(Mode::UNILATERAL_MINDISTANCE);
                    break;
                case Edit::Length:
                    link->SetImposedDistance(1.03125);
                    break;
                case Edit::FirstRel:
                    link->SetEndPoint1Rel(0.03125 * VECT_X);
                    break;
                case Edit::FirstAbs:
                    link->SetEndPoint1Abs(0.03125 * VECT_X);
                    break;
                case Edit::SecondRel:
                    link->SetEndPoint2Rel(-0.03125 * VECT_X);
                    break;
                case Edit::SecondAbs:
                    link->SetEndPoint2Abs(0.96875 * VECT_X);
                    break;
            }

            // The previous solve is still the last accepted sample until the next update.
            EXPECT_NEAR(link->GetConstraintViolation()(0), 0, 1e-10);
            EXPECT_NEAR(link->GetReaction2().force.x(), 2, 1e-10);
            if (force_update)
                pair.sys.ForceUpdate();
            pair.sys.DoStepDynamics(0.125);
            bool held = edit == Edit::None || edit == Edit::Max;
            EXPECT_NEAR(pair.pin->GetPos().x(), held ? 1 : 1.03125, 1e-10);
            EXPECT_NEAR(pair.pin->GetPosDt().x(), held ? 0 : 0.25, 1e-10);
            EXPECT_NEAR(link->GetConstraintViolation()(0), edit == Edit::Min ? 0.03125 : 0, 1e-10);
            EXPECT_NEAR(link->GetReaction1().force.x(), held ? 2 : 0, 1e-10);
            EXPECT_NEAR(link->GetReaction2().force.x(), held ? 2 : 0, 1e-10);
        }
    }
}

TEST(LinearActuator, InitialDirectionAndStroke) {
    const auto tilt = QuatFromAngleZ(0.6) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05);
    for (const auto& rot : {QUNIT, tilt, QuatFromAngleZ(-CH_PI_2)}) {
        const auto y = rot.GetAxisY();
        const auto x = rot.GetAxisX();
        for (const auto& axis : {y, -y, (y + 1e-14 * x).GetNormalized(), x}) {
            Pair pair;
            const ChVector3d p(0.7, -0.4, 0.3);
            const ChVector3d q = p - 2 * axis;
            auto link = chrono_types::make_shared<ChLinkLockLinActuator>();
            link->Initialize(pair.pin, pair.base, false, ChFramed(p, rot), ChFramed(q, rot));
            link->SetDistanceOffset(2);
            pair.sys.AddLink(link);
            for (double stroke : {0., 0.125}) {
                link->SetActuatorFunction(chrono_types::make_shared<ChFunctionConst>(stroke));
                pair.sys.Update();
                const auto& marker = link->GetMarker2()->GetAbsCoordsys();
                EXPECT_NEAR((marker.pos - q).Length(), 0, 1e-12);
                const ChMatrix33<> m(marker.rot);
                EXPECT_NEAR((m.GetAxisX() - axis).Length(), 0, 1e-12);
                EXPECT_NEAR((m.transpose() * m - ChMatrix33<>::Identity()).norm(), 0, 1e-12);
                EXPECT_NEAR(m.determinant(), 1, 1e-12);
                EXPECT_NEAR(link->GetConstraintViolation()(0), -stroke, 1e-12);
            }
        }
    }
}

TEST(LinkLimits, DistanceCopiesPreserveTheSignedGapBeforeUpdate) {
    using Mode = ChLinkDistance::Mode;
    EXPECT_EQ(ChLinkDistance().GetConstraintViolation()[0], 0);

    for (auto mode : {Mode::BILATERAL, Mode::UNILATERAL_MAXDISTANCE, Mode::UNILATERAL_MINDISTANCE}) {
        for (double length : {1.25, 0.75, 1.0}) {
            SCOPED_TRACE(::testing::Message() << "mode=" << int(mode) << " length=" << length);
            ChSystemNSC sys;
            auto a = chrono_types::make_shared<ChBody>();
            auto b = chrono_types::make_shared<ChBody>();
            sys.AddBody(a);
            sys.AddBody(b);
            b->SetPos(length * VECT_X);
            auto source = chrono_types::make_shared<ChLinkDistance>();
            ASSERT_TRUE(source->Initialize(a, b, true, VNULL, VNULL, false, 1.0, mode));
            const double gap = mode == Mode::UNILATERAL_MAXDISTANCE ? 1 - length : length - 1;
            EXPECT_EQ(source->GetConstraintViolation()[0], gap);

            ChLinkDistance copy(*source);
            std::shared_ptr<ChLinkDistance> clone(source->Clone());
            for (auto link : {&copy, clone.get()}) {
                EXPECT_EQ(link->GetMode(), mode);
                EXPECT_EQ(link->GetImposedDistance(), 1);
                EXPECT_EQ(link->GetCurrentDistance(), length);
                EXPECT_EQ(link->GetConstraintViolation()[0], gap);
            }
            sys.AddLink(source);
            sys.AddLink(clone);
            std::stringstream text;
            ChOutputASCII db(text, ChOutput::Mode::FRAMES);
            sys.WriteOutput(0, db);
            std::string token;
            int count = 0;
            while (text >> token) {
                if (token == "VIOLATIONS:") {
                    double value;
                    ASSERT_TRUE(text >> value);
                    EXPECT_EQ(value, gap);
                    ++count;
                }
            }
            EXPECT_EQ(count, 2);
            clone->SetImposedDistance(2);
            EXPECT_EQ(source->GetImposedDistance(), 1);
            EXPECT_EQ(source->GetConstraintViolation()[0], gap);
        }
    }
}

TEST(LinkLimits, PulleySpanAndPhaseSurviveUpdates) {
    for (double radius : {0.25, 0.4}) {
        Pair pair;
        pair.base->SetPos(2 * VECT_X);
        auto link = chrono_types::make_shared<ChLinkLockPulley>();
        link->SetRadius1(0.25);
        link->SetRadius2(radius);
        if (radius != 0.25)
            link->SetFrameShaft2(ChFramed(0.3 * VECT_Z));
        pair.Attach(link);
        auto verify = [&](double target) {
            double span = (link->GetBeltUpPos2() - link->GetBeltUpPos1()).Length();
            EXPECT_NEAR(span, std::sqrt(4 - std::pow(radius - 0.25, 2)), 1e-12);
            EXPECT_NEAR(link->GetConstraintViolation()(0), target, 1e-12);
        };
        verify(0);
        for (int step = 0; step < 5; ++step) {
            ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
            verify(0);
            EXPECT_NEAR(pair.pin->GetPosDt().Length(), 0, 1e-10);
            EXPECT_NEAR(pair.pin->GetAngVelLocal().Length(), 0, 1e-10);
            EXPECT_NEAR(link->GetReact()(0), 0, 1e-8);
        }
        link->SetEnforcePhase(true);
        link->SetPhase(0.1);
        for (bool limit : {false, true}) {
            link->LimitY().SetActive(limit);
            for (auto flags : {UpdateFlags::UPDATE_ALL, UpdateFlags::UPDATE_ALL_NO_VISUAL, UpdateFlags::UPDATE_ALL}) {
                link->Update(pair.sys.GetChTime(), flags);
                verify(-0.025);
            }
        }
    }

    Pair pair;
    auto lock = chrono_types::make_shared<ChLinkLockLock>();
    lock->SetMotionX(chrono_types::make_shared<ChFunctionConst>(0.4));
    pair.Attach(lock);
    EXPECT_NEAR(lock->GetConstraintViolation()(0), -0.4, 1e-12);
}

struct Clearance : Pair {
    std::shared_ptr<ChLinkLockClearance> joint = chrono_types::make_shared<ChLinkLockClearance>();

    explicit Clearance(double radius = 0.1) {
        joint->SetClearance(0.1);
        joint->SetDiameter(0.8);
        Attach(joint);
        pin->SetPos(radius * VECT_X);
        sys.Update();
    }

    ChPhysicsItem& Item() { return *joint; }
};

TEST(LinkLimits, SlidingFrictionAtTheWall) {
    Clearance pair;
    pair.base->SetFixed(false);
    pair.sys.Setup();
    ChSystemDescriptor descriptor;
    descriptor.BeginInsertion();
    pair.sys.InjectVariables(descriptor);
    descriptor.EndInsertion();
    auto& link = *pair.joint;
    ASSERT_EQ(link.GetNumConstraintsBilateral(), 2u);
    ASSERT_EQ(link.GetNumConstraintsUnilateral(), 2u);
    ChVectorDynamic<> loads = ChVectorDynamic<>::Zero(4);
    loads(3) = 10;
    pair.Item().IntStateScatterReactions(0, loads);
    auto residual = [&]() {
        pair.sys.Update();
        ChVectorDynamic<> f = ChVectorDynamic<>::Zero(12);
        pair.Item().IntLoadResidual_F(0, f, 1.);
        return f;
    };
    pair.pin->SetPosDt(2 * VECT_Y);
    link.SetFriction(0);
    EXPECT_TRUE(residual().isZero());
    EXPECT_NEAR(link.GetContactSpeedTangential(), 2, 1e-12);
    link.SetFriction(0.8);
    auto f = residual();
    EXPECT_NEAR(link.GetContactSpeedTangential(), 2, 1e-12);
    EXPECT_NEAR(link.GetContactForceNormal(), 10, 1e-12);
    EXPECT_NEAR(link.GetContactForceTangential(), 8, 1e-12);  // reaction on the hole
    EXPECT_NEAR(f(1), -8, 1e-12);
    EXPECT_NEAR(f(7), 8, 1e-12);
    EXPECT_NEAR(f(5), -3.2, 1e-12);
    EXPECT_NEAR(f(11), 4, 1e-12);
    EXPECT_LT(f(1) * link.GetContactSpeedTangential(), 0);

    pair.pin->SetPosDt(VNULL);
    EXPECT_TRUE(residual().isZero());
    EXPECT_DOUBLE_EQ(link.GetContactForceTangential(), 0);
    pair.pin->SetPosDt(-VECT_Y);
    EXPECT_NEAR(residual()(1), 8, 1e-12);
    pair.pin->SetPos(0.05 * VECT_X);
    EXPECT_TRUE(residual().isZero());
    EXPECT_EQ(link.GetContactForceAbs(), VNULL);
    EXPECT_DOUBLE_EQ(link.GetContactSpeedTangential(), 0);
    pair.pin->SetPosDt(0.1 * VECT_X);
    ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
    EXPECT_NEAR(pair.pin->GetPosDt().x(), 0.1, 1e-10);
}

TEST(LinkLimits, ClearanceImpactAndSettling) {
    for (double restitution : {0., 0.9}) {
        for (double approach : {1., -1., 0.01}) {
            Clearance pair;
            auto& link = *pair.joint;
            link.LimitX().SetSpringCoefficientMax(123);
            link.SetRestitution(0.25);
            link.SetRestitution(restitution);
            EXPECT_DOUBLE_EQ(link.GetRestitution(), restitution);
            EXPECT_DOUBLE_EQ(link.LimitX().GetSpringCoefficientMax(), 123);
            pair.pin->SetPosDt(approach * VECT_X);
            pair.sys.Update();

            ChVectorDynamic<> qc = ChVectorDynamic<>::Zero(6);
            pair.Item().IntLoadConstraint_C(1, qc, 1000., 1., true, 0.6);
            pair.Item().ConstraintsBiReset();
            pair.Item().ConstraintsBiLoad_C(1000., 0.6, true);
            double expected = approach == 1. ? -restitution : 0.;
            EXPECT_NEAR(qc(4), expected, 1e-12);
            EXPECT_NEAR(link.LimitX().constr_upper.GetRightHandSide(), expected, 1e-12);
            ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
            // One free unit mass, no gravity or friction. Allow 1e-9 m/s for iterative solver error.
            EXPECT_NEAR(pair.pin->GetPosDt().x(), approach < 0 ? approach : expected, 1e-9);
            if (approach == 0.01) {
                for (int i = 0; i < 8; ++i)
                    ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
                EXPECT_NEAR(pair.pin->GetPosDt().x(), 0, 1e-9);
            }
        }
    }
}

TEST(LinkLimits, GatherLimitRowsInDescriptorOrder) {
    Pair pair;
    auto link = chrono_types::make_shared<ChLinkLockPrismatic>();
    pair.Attach(link);
    ChPhysicsItem& item = *link;
    ASSERT_EQ(link->GetNumConstraintsBilateral(), 5u);
    auto& z = link->LimitZ();
    auto& rotation = link->LimitRz();
    for (auto* limit : {&z, &rotation}) {
        limit->SetActive(true);
        limit->SetMin(-1);
        limit->SetMax(1);
    }
    ChSystemDescriptor descriptor;
    item.InjectConstraints(descriptor);
    auto round_trip = [&](int n) {
        ASSERT_EQ(item.GetNumConstraints(), n);
        ChVectorDynamic<> l = ChVectorDynamic<>::LinSpaced(n + 4, 1., n + 4.);
        item.IntStateScatterReactions(2, l);
        ChVectorDynamic<> got = ChVectorDynamic<>::Constant(n + 4, -77.);
        item.IntStateGatherReactions(2, got);
        EXPECT_TRUE(got.head(2).isConstant(-77.));
        EXPECT_TRUE(got.tail(2).isConstant(-77.));
        EXPECT_TRUE(got.segment(2, n).isApprox(l.segment(2, n)));
    };
    round_trip(9);
    auto& rows = descriptor.GetConstraints();
    ASSERT_EQ(rows.size(), 9u);
    EXPECT_EQ(rows[5], &z.constr_lower);
    EXPECT_EQ(rows[6], &z.constr_upper);
    EXPECT_EQ(rows[7], &rotation.constr_lower);
    EXPECT_EQ(rows[8], &rotation.constr_upper);
    for (int i = 0; i < 9; ++i)
        rows[i]->SetLagrangeMultiplier(i + 1.);
    item.ConstraintsFetch_react(2.5);
    ChVectorDynamic<> loads = ChVectorDynamic<>::Zero(9);
    item.IntStateGatherReactions(0, loads);
    for (int i = 0; i < 9; ++i)
        EXPECT_DOUBLE_EQ(loads(i), 2.5 * (i + 1));
    z.constr_upper.SetDisabled(true);
    rotation.constr_lower.SetRedundant(true);
    round_trip(7);
    z.SetActive(false);
    round_trip(6);
    rotation.SetActive(false);
    round_trip(5);
}

TEST(LinkLimits, TranslationalStopsApplyAtTheFirstMarker) {
    for (int axis = 0; axis < 3; ++axis) {
        for (int upper = 0; upper < 2; ++upper) {
            SCOPED_TRACE(::testing::Message() << axis << ", upper " << upper);
            Pair pair;
            pair.base->SetFixed(false);
            auto link = chrono_types::make_shared<ChLinkLockAlign>();
            auto& stop = axis == 0 ? link->LimitX() : (axis == 1 ? link->LimitY() : link->LimitZ());
            stop.SetActive(true);
            stop.SetMin(-0.125);
            stop.SetMax(0.125);
            pair.Attach(link);
            ChVector3d offset(0.25, 0.375, 0.5);
            offset[axis] = upper ? 0.125 : -0.125;
            pair.pin->SetPos(offset);
            pair.sys.Update();
            ChPhysicsItem& item = *link;
            ChSystemDescriptor descriptor;
            item.InjectConstraints(descriptor);
            item.LoadConstraintJacobians();
            ASSERT_EQ(item.GetNumConstraints(), 5u);
            auto& row = upper ? stop.constr_upper : stop.constr_lower;
            ChVector3d force = VNULL;
            force[axis] = upper ? 8 : -8;
            const auto torque = Vcross(offset, force);
            auto check = [&]() {
                const auto w1 = link->GetReaction1();
                const auto w2 = link->GetReaction2();
                EXPECT_LT((w1.force + force).Length(), 1e-12);
                EXPECT_LT(w1.torque.Length(), 1e-12);
                EXPECT_LT((w2.force - force).Length(), 1e-12);
                EXPECT_LT((w2.torque - torque).Length(), 1e-12);
                for (int k = 0; k < 3; ++k)
                    EXPECT_NEAR(w2.torque[k], 8 * row.Get_Cq_b()(3 + k), 1e-12);
            };
            ChVectorDynamic<> values = ChVectorDynamic<>::Zero(7);
            values(0) = -77;
            values(4 + upper) = 8;
            item.IntStateScatterReactions(1, values);
            check();
            row.SetLagrangeMultiplier(2);
            item.ConstraintsFetch_react(4);
            check();
            row.SetLagrangeMultiplier(0);
            item.ConstraintsFetch_react(4);
            EXPECT_LT(link->GetReaction2().torque.Length(), 1e-12);
        }
    }
}

TEST(LinkLimits, MaskAndLimitMomentsAddOnce) {
    Pair pair;
    auto link = chrono_types::make_shared<ChLinkLockPrismatic>();
    link->LimitZ().SetActive(true);
    link->LimitZ().SetMin(-0.5);
    link->LimitZ().SetMax(0.5);
    pair.Attach(link);
    const ChVector3d offset(0.25, 0.375, 0.5);
    pair.pin->SetPos(offset);
    pair.sys.Update();
    ChPhysicsItem& item = *link;
    ASSERT_EQ(item.GetNumConstraints(), 7u);
    ChVectorDynamic<> values(7);
    values << 2, -3, 0, 0, 0, 0, 8;
    item.IntStateScatterReactions(0, values);
    const ChVector3d force(-2, 3, 8);
    EXPECT_LT((link->GetReaction2().force - force).Length(), 1e-12);
    EXPECT_LT((link->GetReaction2().torque - Vcross(offset, force)).Length(), 1e-12);
    EXPECT_LT(link->GetReaction1().torque.Length(), 1e-12);
}

TEST(LinkLimits, FreeJointStopsWorkWithoutMaskRows) {
    for (int axis = 0; axis < 3; ++axis) {
        for (double sign : {-1., 1.}) {
            SCOPED_TRACE(::testing::Message() << axis << ", sign " << sign);
            Pair pair;
            pair.sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
            pair.sys.SetSolverType(ChSolver::Type::PSOR);
            pair.pin->SetMass(2);
            auto link = chrono_types::make_shared<ChLinkLockFree>();
            auto& stop = axis == 0 ? link->LimitX() : (axis == 1 ? link->LimitY() : link->LimitZ());
            stop.SetActive(true);
            stop.SetMin(-0.125);
            stop.SetMax(0.125);
            pair.Attach(link);
            ASSERT_EQ(link->GetNumConstraintsBilateral(), 0u);
            ASSERT_EQ(link->GetNumConstraintsUnilateral(), 2u);
            ChVector3d direction = VNULL;
            direction[axis] = sign;
            pair.pin->SetPos(0.125 * direction);
            pair.pin->SetPosDt(direction);
            ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
            EXPECT_LT((pair.pin->GetPos() - 0.125 * direction).Length(), 1e-12);
            EXPECT_LT(pair.pin->GetPosDt().Length(), 1e-10);
            EXPECT_LT((link->GetReaction2().force - 2000 * direction).Length(), 1e-7);
        }
    }
}

TEST(LinkLimits, FreeJointLoadsOnlyActiveStopRows) {
    Pair pair;
    pair.base->SetFixed(false);
    auto link = chrono_types::make_shared<ChLinkLockFree>();
    pair.Attach(link);
    ChPhysicsItem& item = *link;
    ASSERT_EQ(item.GetNumConstraints(), 0u);
    item.LoadConstraintJacobians();
    auto& stop = link->LimitRz();
    stop.SetActive(true);
    stop.SetMin(-1);
    stop.SetMax(1);
    stop.constr_lower.SetDisabled(true);
    ChSystemDescriptor descriptor;
    item.InjectConstraints(descriptor);
    ASSERT_EQ(descriptor.GetConstraints().size(), 1u);
    ASSERT_EQ(descriptor.GetConstraints()[0], &stop.constr_upper);
    item.LoadConstraintJacobians();
    EXPECT_NEAR(stop.constr_upper.Get_Cq_a()(5), -0.5, 1e-12);
    EXPECT_NEAR(stop.constr_upper.Get_Cq_b()(5), 0.5, 1e-12);
}

TEST(LinkLimits, SolvedStopsPreserveForceLevelMultipliers) {
    for (bool angular : {false, true}) {
        for (double sign : {1., -1.}) {
            Pair pair;
            std::shared_ptr<ChLinkLock> link;
            if (angular)
                link = chrono_types::make_shared<ChLinkLockRevolute>();
            else
                link = chrono_types::make_shared<ChLinkLockPrismatic>();
            auto& limit = angular ? link->LimitRz() : link->LimitZ();
            limit.SetActive(true);
            limit.SetMin(sign < 0 ? 0 : -1);
            limit.SetMax(sign > 0 ? 0 : 1);
            pair.Attach(link);
            if (angular)
                pair.pin->SetAngVelLocal(sign * VECT_Z);
            else
                pair.pin->SetPosDt(sign * VECT_Z);
            ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
            ChVectorDynamic<> l = ChVectorDynamic<>::Constant(10, -1.);
            ChPhysicsItem& item = *link;
            item.IntStateGatherReactions(1, l);
            unsigned int lower = 1 + item.GetNumConstraintsBilateral();
            auto reaction = link->GetReaction2();
            double magnitude = sign * (angular ? 2 * reaction.torque.z() : reaction.force.z());
            EXPECT_GT(magnitude, 0);
            EXPECT_NEAR(l(lower + (sign > 0)), magnitude, 1e-8);
            EXPECT_NEAR(l(lower + (sign < 0)), 0, 1e-8);
            EXPECT_DOUBLE_EQ(l(0), -1.);
            EXPECT_DOUBLE_EQ(l(lower + 2), -1.);
        }
    }
}

TEST(LinkLimits, ClearanceLegacyArchive) {
    ChLinkLockClearance original;
    original.SetClearance(0.2);
    original.SetRestitution(0.75);
    original.SetFriction(0.4);
    std::stringstream stream;
    {
        ChArchiveOutJSON archive(stream);
        archive << CHNVP(original, "link");
    }
    ChLinkLockClearance restored;
    restored.LimitX().SetSpringCoefficientMax(123);
    ChArchiveInJSON archive(stream);
    archive >> CHNVP(restored, "link");
    EXPECT_DOUBLE_EQ(restored.GetRestitution(), 0.75);
    EXPECT_DOUBLE_EQ(restored.GetFriction(), 0.4);
    EXPECT_DOUBLE_EQ(restored.GetClearance(), 0.2);
    EXPECT_DOUBLE_EQ(restored.LimitX().GetMax(), 0.2);
    EXPECT_DOUBLE_EQ(restored.LimitX().GetSpringCoefficientMax(), 123);
}

// Expose only the protected acceleration for inspection. All updates use the production implementation.
struct ClearanceProbe : ChLinkLockClearance {
    double RadialAcceleration() const { return deltaC_dtdt.pos.x(); }
};

TEST(LinkLimits, CenteredAndAxiallyOffsetPinsKeepTheHoleAxis) {
    for (auto q : {QUNIT, QuatFromAngleY(CH_PI_2), QuatFromAngleX(-CH_PI_2), QuatFromAngleY(0.7)}) {
        const ChVector3d axis = q.GetAxisZ();
        const ChVector3d tangent = q.GetAxisX();
        Pair pair;
        auto link = chrono_types::make_shared<ClearanceProbe>();
        link->SetClearance(0.05);
        link->SetRestitution(0);
        link->SetFriction(0);
        link->Initialize(pair.pin, pair.base, ChFramed(VNULL, q));
        pair.sys.AddLink(link);
        pair.sys.Setup();
        for (double axial : {0., 0.25}) {
            const ChVector3d center = axial * axis;
            pair.pin->SetPos(center);
            pair.sys.Update();
            for (int i = 0; i < 3; ++i) {
                const auto orientation = link->GetMarker2()->GetAbsCoordsys().rot;
                EXPECT_NEAR(orientation.Length(), 1., 1e-12);
                EXPECT_NEAR((orientation.GetAxisZ() - axis).Length(), 0., 1e-12);
                EXPECT_NEAR((Vcross(orientation.GetAxisX(), orientation.GetAxisY()) - axis).Length(), 0., 1e-12);
                EXPECT_DOUBLE_EQ(link->RadialAcceleration(), 0.);
                ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
                EXPECT_NEAR((pair.pin->GetPos() - center).Length(), 0, 1e-12);
                EXPECT_NEAR(pair.pin->GetPosDt().Length(), 0., 1e-12);
                ChVectorDynamic<> loads = ChVectorDynamic<>::Zero(4);
                static_cast<ChPhysicsItem&>(*link).IntStateGatherReactions(0, loads);
                EXPECT_TRUE(loads.isZero(1e-9));
            }
            for (double sign : {1., -1.}) {
                pair.pin->SetPos(center + sign * 0.05 * tangent);
                pair.sys.Update();
                EXPECT_NEAR((link->GetContactNormalAbs() + sign * tangent).Length(), 0., 1e-12);
                pair.pin->SetPos(center);
                pair.sys.Update();
                EXPECT_DOUBLE_EQ(link->RadialAcceleration(), 0.);
            }
        }
    }
}

TEST(LinkLimits, RotationMaskUsesEveryActiveJacobianRow) {
    struct RotationMask : ChLinkLock {
        RotationMask(bool vector_rows) { BuildLink(false, false, false, true, vector_rows, vector_rows, vector_rows); }
    };
    for (bool vector_rows : {false, true}) {
        Pair pair;
        pair.base->SetFixed(false);
        auto link = chrono_types::make_shared<RotationMask>(vector_rows);
        pair.Attach(link);
        pair.pin->SetRot(QuatFromAngleZ(CH_PI / 3));
        pair.sys.Update();
        ChPhysicsItem& item = *link;
        ChSystemDescriptor descriptor;
        item.InjectConstraints(descriptor);
        item.LoadConstraintJacobians();
        auto& rows = descriptor.GetConstraints();
        const int count = vector_rows ? 4 : 1;
        ASSERT_EQ(rows.size(), count);
        // Both body origins coincide with the markers. Only the relative rotation is nonzero.
        for (int i = 0; i < count; ++i) {
            SCOPED_TRACE(::testing::Message() << count << " rows, row " << i);
            auto& row = link->GetMask().GetConstraint(3 + i);
            ASSERT_EQ(rows[i], &row);
            const auto jac = row.Get_Cq_b();
            const ChVector3d torque(8 * jac(3), 8 * jac(4), 8 * jac(5));
            EXPECT_GT(torque.Length(), 1.);
            ChVectorDynamic<> values = ChVectorDynamic<>::Zero(count);
            values(i) = 8;
            item.IntStateScatterReactions(0, values);
            EXPECT_LT((link->GetReaction2().torque - torque).Length(), 1e-12);
            row.SetLagrangeMultiplier(2);
            item.ConstraintsFetch_react(4);
            EXPECT_LT((link->GetReaction2().torque - torque).Length(), 1e-12);
            row.SetLagrangeMultiplier(0);
        }
    }
}

TEST(LinkLimits, StopsFollowTheWholeMask) {
    struct ScalarMask : ChLinkLock {
        ScalarMask() { BuildLink(false, false, false, true, false, false, false); }
    };
    Pair pair;
    auto link = chrono_types::make_shared<ScalarMask>();
    link->LimitX().SetActive(true);
    link->LimitX().SetMin(-1);
    link->LimitX().SetMax(1);
    pair.Attach(link);
    ChPhysicsItem& item = *link;
    ASSERT_EQ(item.GetNumConstraints(), 3u);
    ChVectorDynamic<> values(3);
    values << 27., 2., 5.;
    item.IntStateScatterReactions(0, values);
    ChVectorDynamic<> gathered = ChVectorDynamic<>::Zero(3);
    item.IntStateGatherReactions(0, gathered);
    EXPECT_TRUE(gathered.isApprox(values));
    EXPECT_DOUBLE_EQ(link->GetReaction2().force.x(), 3.);
}


TEST(LinkLimits, UnilateralMaskAndLimitsShareDescriptorOrder) {
    struct CustomMask : ChLinkLock {
        CustomMask() {
            BuildLink(false, true, false, false, false, false, false);
            mask.GetConstraint(1).SetMode(ChConstraint::Mode::UNILATERAL);
            BuildLink();
        }
    };
    Pair pair;
    auto link = chrono_types::make_shared<CustomMask>();
    auto& stop = link->LimitX();
    stop.SetActive(true);
    stop.SetMin(-2);
    stop.SetMax(3);
    pair.Attach(link);
    pair.pin->SetPos(ChVector3d(0.5, 0.75, 0.));
    pair.sys.Update();
    ChPhysicsItem& item = *link;
    ASSERT_EQ(item.GetNumConstraintsBilateral(), 0u);
    ASSERT_EQ(item.GetNumConstraintsUnilateral(), 3u);
    ChSystemDescriptor descriptor;
    descriptor.BeginInsertion();
    pair.sys.InjectVariables(descriptor);
    item.InjectConstraints(descriptor);
    descriptor.EndInsertion();
    item.LoadConstraintJacobians();
    const auto& rows = descriptor.GetConstraints();
    ASSERT_EQ(rows.size(), 3u);
    ChVectorDynamic<> qc = ChVectorDynamic<>::Zero(5);
    item.IntLoadConstraint_C(1, qc, 2., 1., false, 0.);
    EXPECT_NEAR(qc(1), 1.5, 1e-12);
    EXPECT_NEAR(qc(2), 5, 1e-12);
    EXPECT_NEAR(qc(3), 5, 1e-12);
    ChVectorDynamic<> loads(5);
    loads << -11, 7, 3, 5, -12;
    ChStateDelta v(6, nullptr);
    v.setConstant(0);
    ChVectorDynamic<> r = ChVectorDynamic<>::Zero(6);
    item.IntToDescriptor(0, v, r, 1, loads, qc);
    for (int i = 0; i < 3; i++) {
        EXPECT_DOUBLE_EQ(rows[i]->GetLagrangeMultiplier(), loads(1 + i));
        EXPECT_DOUBLE_EQ(rows[i]->GetRightHandSide(), qc(1 + i));
    }
    ChVectorDynamic<> restored = ChVectorDynamic<>::Constant(5, -99.);
    item.IntFromDescriptor(0, v, 1, restored);
    EXPECT_TRUE(restored.segment(1, 3).isApprox(loads.segment(1, 3)));
    EXPECT_EQ(restored(0), -99);
    EXPECT_EQ(restored(4), -99);
    item.IntLoadResidual_CqL(1, r, loads, 1.);
    EXPECT_NEAR(r(0), -2, 1e-12);
    EXPECT_NEAR(r(1), 7, 1e-12);
}

template <class Out, class In>
void CheckGearArchive() {
    std::stringstream stream;
    {
        auto a = chrono_types::make_shared<ChBody>();
        auto b = chrono_types::make_shared<ChBody>();
        b->SetFixed(true);
        b->SetPos(0.6 * VECT_X);
        auto soft = chrono_types::make_shared<ChLinkLockGear>();
        auto rigid = chrono_types::make_shared<ChLinkLockGear>();
        for (auto& gear : {soft, rigid}) {
            gear->Initialize(a, b, ChFramed());
            gear->SetPhase(-0.3);
        }
        soft->SetTeethCompliant(true, 43210., 12.5);
        rigid->SetTeethCompliant(true, 5700., 8.);
        rigid->SetTeethRigid();
        rigid->SetEnforcePhase(false);
        int tail = 2026;
        Out out(stream);
        out << CHNVP(a) << CHNVP(b) << CHNVP(soft) << CHNVP(rigid) << CHNVP(tail);
    }

    std::shared_ptr<ChBody> a, b;
    std::shared_ptr<ChLinkLockGear> soft, rigid;
    int tail = 0;
    In in(stream);
    in >> CHNVP(a) >> CHNVP(b) >> CHNVP(soft) >> CHNVP(rigid) >> CHNVP(tail);
    ASSERT_TRUE(soft && rigid);
    EXPECT_EQ(tail, 2026);
    EXPECT_TRUE(soft->IsTeethCompliant());
    EXPECT_DOUBLE_EQ(soft->GetTeethStiffness(), 43210.);
    EXPECT_DOUBLE_EQ(soft->GetTeethDamping(), 12.5);
    EXPECT_TRUE(soft->GetEnforcePhase());
    soft->Update(0., UpdateFlags::UPDATE_ALL);
    const double gap = 0.3 * std::sin(0.3);
    EXPECT_NEAR(soft->GetConstraintViolation()(0), gap, 1e-12);
    EXPECT_NEAR(soft->GetContactForce(), 43210. * gap, 1e-8);
    EXPECT_FALSE(rigid->IsTeethCompliant());
    EXPECT_DOUBLE_EQ(rigid->GetTeethStiffness(), 5700.);
    EXPECT_DOUBLE_EQ(rigid->GetTeethDamping(), 8.);
    EXPECT_FALSE(rigid->GetEnforcePhase());
}

TEST(LinkLimits, GearArchivePreservesToothLaw) {
    CheckGearArchive<ChArchiveOutBinary, ChArchiveInBinary>();
    CheckGearArchive<ChArchiveOutJSON, ChArchiveInJSON>();
}

// Write the old positional layout without relying on the current gear writer.
struct VersionZeroGear : ChLinkLockGear {
    void Write(ChArchiveOutBinary& out) {
        out.VersionWrite(0);
        ChLinkLock::ArchiveOut(out);
        out << CHNVP(tau) << CHNVP(alpha) << CHNVP(beta) << CHNVP(phase) << CHNVP(checkphase) << CHNVP(epicyclic)
            << CHNVP(phase_setup_needed) << CHNVP(a1) << CHNVP(a2) << CHNVP(r1) << CHNVP(r2) << CHNVP(local_shaft1)
            << CHNVP(local_shaft2);
    }
};

TEST(LinkLimits, GearVersionZeroRestoresRigidDefaults) {
    std::stringstream stream;
    {
        auto a = chrono_types::make_shared<ChBody>();
        auto b = chrono_types::make_shared<ChBody>();
        b->SetPos(0.6 * VECT_X);
        VersionZeroGear old;
        old.Initialize(a, b, ChFramed());
        old.SetPhase(0.125);
        ChArchiveOutBinary out(stream);
        out << CHNVP(a) << CHNVP(b);
        old.Write(out);
        int tail = 2026;
        out << CHNVP(tail);
    }
    std::shared_ptr<ChBody> a, b;
    ChLinkLockGear gear;
    gear.SetTeethCompliant(true, 99., 7.);
    ChArchiveInBinary in(stream);
    in >> CHNVP(a) >> CHNVP(b);
    gear.ArchiveIn(in);
    int tail = 0;
    in >> CHNVP(tail);
    EXPECT_EQ(tail, 2026);
    EXPECT_DOUBLE_EQ(gear.GetPhase(), 0.125);
    EXPECT_FALSE(gear.GetEnforcePhase());
    EXPECT_FALSE(gear.IsTeethCompliant());
    EXPECT_DOUBLE_EQ(gear.GetTeethStiffness(), 1e4);
    EXPECT_DOUBLE_EQ(gear.GetTeethDamping(), 1.);
}

TEST(LinkLimits, GearTransmitsTheFirstTorqueWithoutAVisualUpdate) {
    constexpr double dt = 1e-3;
    for (double ratio : {1.0, 0.5}) {
        for (double initial : {0.0, 1.0}) {
            for (auto flags : {UpdateFlags::NONE, UpdateFlags::UPDATE_ALL_NO_VISUAL, UpdateFlags::UPDATE_ALL}) {
                SCOPED_TRACE(::testing::Message() << ratio << ", " << initial << ", " << static_cast<int>(flags));
                ChSystemNSC sys;
                sys.SetGravitationalAcceleration(VNULL);
                sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
                sys.SetSolverType(ChSolver::Type::PSOR);
                sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
                sys.GetSolver()->AsIterative()->SetTolerance(0);
                auto truss = chrono_types::make_shared<ChBody>();
                truss->SetFixed(true);
                sys.AddBody(truss);
                auto drive = chrono_types::make_shared<ChBody>();
                auto driven = chrono_types::make_shared<ChBody>();
                drive->SetMass(2);
                drive->SetInertiaXX({0.2, 0.2, 0.3});
                drive->SetAngVelParent({0, 0, initial});
                driven->SetMass(1);
                driven->SetInertiaXX({0.1, 0.1, 0.15});
                driven->SetPos({0.6, 0, 0});
                for (auto body : {drive, driven}) {
                    sys.AddBody(body);
                    auto hinge = chrono_types::make_shared<ChLinkLockRevolute>();
                    hinge->Initialize(body, truss, ChFramed(body->GetPos()));
                    sys.AddLink(hinge);
                }
                auto gear = chrono_types::make_shared<ChLinkLockGear>();
                gear->Initialize(drive, driven, ChFramed());
                gear->SetTransmissionRatio(ratio);
                gear->SetPressureAngle(0);
                gear->SetEnforcePhase(true);
                gear->SetPhase(0.125);
                gear->SetPhaseAutomatically();
                sys.AddLink(gear);

                const double r2 = 0.6 / (1 + ratio);
                if (flags != UpdateFlags::NONE) {
                    sys.Update(flags);
                    EXPECT_NEAR(gear->GetRadius1(), ratio * r2, 1e-12);
                    EXPECT_NEAR(gear->GetRadius2(), r2, 1e-12);
                    EXPECT_NEAR(gear->GetPhase(), 0, 1e-12);
                }
                const auto acc = drive->AddAccumulator();
                double previous = 0;
                for (int step = 1; step <= 2; ++step) {
                    SCOPED_TRACE(step);
                    drive->EmptyAccumulator(acc);
                    drive->AccumulateTorque(acc, {0, 0, 2}, false);
                    ASSERT_TRUE(sys.DoStepDynamics(dt));
                    // Reflect the second inertia onto the drive shaft and balance its angular impulse.
                    const double w1 = (0.3 * initial + step * 2 * dt) / (0.3 + 0.15 * ratio * ratio);
                    const double w2 = -ratio * w1;
                    EXPECT_NEAR(drive->GetAngVelParent().z(), w1, 1e-11);
                    EXPECT_NEAR(driven->GetAngVelParent().z(), w2, 1e-11);
                    EXPECT_NEAR(driven->GetAngVelParent().z() + ratio * drive->GetAngVelParent().z(), 0, 1e-11);
                    EXPECT_NEAR(gear->GetContactForce(), -0.15 * (w2 - previous) / (dt * r2), 1e-8);
                    EXPECT_NEAR(gear->GetPhase(), 0, 1e-12);
                    previous = w2;
                }
            }
        }
    }
}

TEST(LinkLimits, GearHoldsTheLocalMarkerDuringSolverUpdates) {
    Pair pair;
    pair.base->SetPos({0.6, 0, 0});
    auto gear = chrono_types::make_shared<ChLinkLockGear>();
    gear->Initialize(pair.pin, pair.base, ChFramed());
    pair.sys.AddLink(gear);
    pair.sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    const auto local = gear->GetMarker1()->GetPos();
    EXPECT_NEAR(local.x(), 0.3, 1e-12);
    pair.pin->SetRot(QuatFromAngleZ(0.2));
    pair.sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    EXPECT_LT((gear->GetMarker1()->GetPos() - local).Length(), 1e-12);
    EXPECT_NEAR(gear->GetRotation1(), 0, 1e-12);
    pair.sys.Update();
    EXPECT_GT((gear->GetMarker1()->GetPos() - local).Length(), 0.05);
    EXPECT_NEAR(gear->GetRotation1(), -0.2, 1e-12);
}

TEST(LinkLimits, GearPhaseUsesTheShortestCorrectionBeforeClamping) {
    // External gears with parallel shafts and a 1:1 ratio meet at (0.3, 0, 0).
    // With no pressure or pitch angle the residual is the first marker's Y coordinate.
    auto check = [](double phase, double correction, bool enforce, bool automatic) {
        SCOPED_TRACE(phase);
        Pair pair;
        pair.base->SetPos({0.6, 0, 0});
        auto gear = chrono_types::make_shared<ChLinkLockGear>();
        gear->SetTransmissionRatio(1);
        gear->SetPressureAngle(0);
        gear->SetPitchAngle(0);
        gear->SetEnforcePhase(enforce);
        gear->SetPhase(phase);
        if (automatic)
            gear->SetPhaseAutomatically();
        pair.Attach(gear);
        const ChVector3d first(0.3 * std::cos(correction), 0.3 * std::sin(correction), 0);
        const ChVector3d second(0.3, 0, 0);
        EXPECT_LT((gear->GetMarker1()->GetAbsCoordsys().pos - first).Length(), 1e-12);
        EXPECT_LT((gear->GetMarker2()->GetAbsCoordsys().pos - second).Length(), 1e-12);
        ASSERT_EQ(gear->GetConstraintViolation().size(), 1);
        EXPECT_NEAR(gear->GetConstraintViolation()(0), first.y(), 1e-12);
        EXPECT_NEAR(gear->GetPhase(), automatic ? 0.0 : phase, 1e-12);
    };
    for (int turns = -2; turns <= 2; ++turns) {
        const double shift = turns * CH_2PI;
        check(shift, 0, true, false);
        check(shift - 0.5, 0.5, true, false);
        check(shift + 0.5, -0.5, true, false);
        check(shift - 1.2, CH_PI / 4, true, false);
        check(shift + 1.2, -CH_PI / 4, true, false);
        check(shift + CH_PI, CH_PI / 4, true, false);
    }
    check(CH_2PI - 0.5, 0, false, false);
    check(CH_2PI - 0.5, 0, true, true);
}

TEST(LinkLimits, PulleyUpdatesBeforeAnyVisualPass) {
    Pair pair;
    pair.base->SetPos(2 * VECT_X);
    auto link = chrono_types::make_shared<ChLinkLockPulley>();
    link->SetRadius1(0.25);
    link->SetRadius2(0.25);
    link->Initialize(pair.pin, pair.base, ChFramed());
    pair.sys.AddLink(link);
    pair.sys.Setup();
    for (double d : {2., 3., 1.5}) {
        pair.base->SetPos(d * VECT_X);
        link->SetPhase(0.1);
        link->SetEnforcePhase(true);
        link->Update(0., UpdateFlags::UPDATE_ALL_NO_VISUAL);
        const auto span = (link->GetBeltUpPos2() - link->GetBeltUpPos1()).Length();
        EXPECT_NEAR(span, d, 1e-12);
        EXPECT_NEAR(link->GetConstraintViolation()(0), -0.025, 1e-12);
        link->SetPhase(4 + CH_2PI);
        link->Update(0., UpdateFlags::UPDATE_ALL_NO_VISUAL);
        EXPECT_NEAR(link->GetConstraintViolation()(0), CH_PI / 16, 1e-12);
    }
}

TEST(LinkLimits, FrictionUsesPinPlaneAndDoesNotReverseSlip) {
    Clearance pair;
    pair.joint->SetFriction(0.8);
    pair.pin->SetPos(ChVector3d(0.1, 0., 0.75));
    pair.pin->SetPosDt(0.001 * VECT_Y);
    pair.sys.Update();
    ChVectorDynamic<> loads = ChVectorDynamic<>::Zero(4);
    loads(3) = 10;
    pair.Item().IntStateScatterReactions(0, loads);
    EXPECT_NEAR(pair.joint->GetContactPosAbs().z(), 0.75, 1e-12);
    EXPECT_NEAR(pair.joint->GetContactForceNormal(), 10, 1e-12);
    EXPECT_GT(pair.joint->GetContactForceTangential(), 0);
    ChVectorDynamic<> f = ChVectorDynamic<>::Zero(6);
    pair.Item().IntLoadResidual_F(0, f, 1.);
    EXPECT_NEAR(f(3), 0, 1e-12);
    ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
    // Slip includes angular speed at the 0.4 m pin radius.
    const double slip = pair.pin->GetPosDt().y() + 0.4 * pair.pin->GetAngVelLocal().z();
    EXPECT_GE(slip, -1e-10);
    EXPECT_LT(slip, 0.001);
}

TEST(LinkLimits, FirstSolvedLoadImmediatelyRefreshesFriction) {
    Clearance pair;
    pair.joint->SetRestitution(0);
    pair.joint->SetFriction(0.3);
    pair.pin->SetPosDt(ChVector3d(0.01, 1, 0));
    pair.sys.Update();
    ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
    EXPECT_GT(pair.joint->GetContactForceNormal(), 0.);
    EXPECT_GT(pair.joint->GetContactForceTangential(), 0.);
    const double before = pair.pin->GetPosDt().y();
    ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
    EXPECT_LT(pair.pin->GetPosDt().y(), before);
}

TEST(LinkLimits, VelocityBiasScalesAndSkipsPositionProjection) {
    Clearance pair;
    pair.joint->SetRestitution(0.9);
    pair.pin->SetPosDt(VECT_X);
    pair.sys.Update();
    for (double coefficient : {0., 0.25, 1., 2.}) {
        ChVectorDynamic<> qc = ChVectorDynamic<>::Zero(4);
        pair.Item().IntLoadConstraint_C(0, qc, 1000., coefficient, false, 0.);
        EXPECT_NEAR(qc(3), -0.9 * coefficient, 1e-12);
    }
}

TEST(LinkLimits, ReboundUsesIncomingSpeedThroughCrossingAndIterations) {
    for (auto type : {ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, ChTimestepper::Type::EULER_IMPLICIT}) {
        for (double gap : {0., 0.0001, 0.002}) {
            SCOPED_TRACE(::testing::Message() << "type=" << int(type) << " gap=" << gap);
            Clearance pair(0.1 - gap);
            pair.sys.SetTimestepperType(type);
            pair.pin->SetPosDt(VECT_X);
            pair.sys.Update();
            ASSERT_TRUE(pair.sys.DoStepDynamics(0.001));
            EXPECT_NEAR(pair.pin->GetPosDt().x(), gap < 0.001 ? -0.9 : 1., 1e-9);
        }
    }
}

}  // namespace
