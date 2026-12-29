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

#include "gtest/gtest.h"

#include "chrono/ChConfig.h"
#ifdef CHRONO_FEA
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChLoadsNodeXYZRot.h"
#endif
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoaderU.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChShaft.h"

using namespace chrono;

namespace {

class PointLoad : public ChLoaderUatomic {
  public:
    using ChLoaderUatomic::ChLoaderUatomic;
    void ComputeF(double, ChVectorDynamic<>& F, ChVectorDynamic<>*, ChVectorDynamic<>*) override { F(0) = 7; }
};

class SpringDamper : public ChLoader {
  public:
    explicit SpringDamper(std::shared_ptr<ChLoadable> item) : item(item) {}
    std::shared_ptr<ChLoadable> GetLoadable() override { return item; }
    bool IsStiff() override { return true; }
    void ComputeQ(ChVectorDynamic<>* x, ChVectorDynamic<>* w) override { Q = -3 * *x - 1e6 * *w; }

  private:
    std::shared_ptr<ChLoadable> item;
};

template <class Base>
class Custom : public Base {
  public:
    using Base::Base;
    Custom* Clone() const override { return new Custom(*this); }
    bool IsStiff() override { return true; }
    void ComputeQ(ChState* x, ChStateDelta* w) override { this->load_Q = -3 * *x - 1e6 * *w; }
};

using Single = Custom<ChLoadCustom>;
using Multiple = Custom<ChLoadCustomMultiple>;

std::shared_ptr<ChShaft> Shaft(unsigned int offset) {
    auto shaft = chrono_types::make_shared<ChShaft>();
    shaft->SetOffset_w(offset);
    shaft->Variables().SetOffset(offset);
    return shaft;
}

TEST(LoadAssembly, TrialVelocitiesArePrivate) {
    auto a = Shaft(1);
    auto b = Shaft(2);
    auto loader = std::make_shared<SpringDamper>(b);
    ChLoad regular(loader);
    Single single(b);
    Multiple multiple(a, b);
    auto check = [&](ChLoadBase& load, const ChVectorDynamic<>& q) {
        int n = load.LoadGetNumCoordsVelLevel();
        for (double speed : {0., 0.125, 1e-12, 0.}) {
            b->SetPosDt(speed);
            load.Update(0, UpdateFlags::UPDATE_ALL);
            EXPECT_DOUBLE_EQ(q(n - 1), -1e6 * speed);
            EXPECT_NEAR(load.GetJacobians()->R(n - 1, n - 1), 1e6, 0.01);
            EXPECT_NEAR(load.GetJacobians()->K(n - 1, n - 1), 3., 0.002);
            for (double scale : {-2., 0.5}) {
                ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(4);
                load.LoadIntLoadResidual_F(residual, scale);
                EXPECT_DOUBLE_EQ(residual(2), -1e6 * speed * scale);
            }
            ChState x(n, nullptr);
            ChStateDelta w(n, nullptr);
            load.LoadGetStateBlock_x(x);
            load.LoadGetStateBlock_w(w);
            load.ComputeJacobian(&x, &w);
            EXPECT_EQ(w(n - 1), speed);
        }
    };
    check(regular, loader->Q);
    check(single, single.load_Q);
    check(multiple, multiple.load_Q);
}

TEST(LoadAssembly, CenteredDamperIsIndependentOfWorldOrigin) {
    ChMatrix66d damping = ChMatrix66d::Zero();
    damping.diagonal().head<3>().setConstant(3.5e6);
    for (double scale : {0., 1., 10., 1000.}) {
        SCOPED_TRACE(scale);
        auto a = chrono_types::make_shared<ChBody>();
        auto b = chrono_types::make_shared<ChBody>();
        auto p = scale * ChVector3d(5, 1.0795, 0.64);
        a->SetPos(p);
        b->SetPos(p);
        b->SetRot(QuatFromAngleY(0.7));
        b->SetAngVelLocal(ChVector3d(30, -60, 50));
        ChLoadBodyBodyBushingGeneric damper(a, b, ChFrame<>(p, b->GetRot()), ChMatrix66d::Zero(), damping);

        // Both attachments lie at their body origins. Pure spin cannot move either point.
        damper.Update(0, UpdateFlags::UPDATE_ALL);
        EXPECT_NEAR(damper.GetQ().norm(), 0., 1e-10);
        const auto& R = damper.GetJacobians()->R;
        EXPECT_NEAR((R.block<3, 3>(0, 9).cwiseAbs().maxCoeff()), 0., 1e-8);
        EXPECT_NEAR((R.block<3, 3>(6, 9).cwiseAbs().maxCoeff()), 0., 1e-8);

        // A real relative velocity must still produce equal and opposite forces.
        b->SetPosDt(VECT_X);
        damper.Update(0, UpdateFlags::UPDATE_ALL);
        EXPECT_NEAR(damper.GetQ()(0), 3.5e6, 1e-8);
        EXPECT_NEAR(damper.GetQ()(6), -3.5e6, 1e-8);
    }
}

TEST(LoadAssembly, TrialYieldDoesNotChangeHistory) {
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    ChLoadBodyBodyBushingPlastic spring(a, b, ChFrame<>(), ChVector3d(1), VNULL, ChVector3d(1));
    a->SetPos(VECT_X);
    spring.Update(0, UpdateFlags::UPDATE_ALL);
    EXPECT_DOUBLE_EQ(spring.GetPlasticDeformation().x(), 0.);
    EXPECT_DOUBLE_EQ(spring.GetForce().x(), 1.);
    a->SetPos(2 * VECT_X);
    spring.Update(0, UpdateFlags::UPDATE_ALL);
    EXPECT_DOUBLE_EQ(spring.GetPlasticDeformation().x(), 1.);
}

template <class Spring, class Node>
void CheckDampedYield(Spring& spring, Node& a) {
    a.SetPos(2 * VECT_X);
    a.SetPosDt(-0.5 * VECT_X);
    spring.Update(0, UpdateFlags::UPDATE_ALL);
    EXPECT_DOUBLE_EQ(spring.GetForce().x(), 1.);
    EXPECT_DOUBLE_EQ(spring.GetPlasticDeformation().x(), 1.);
    EXPECT_DOUBLE_EQ(spring.load_Q(0), -1.);
    EXPECT_DOUBLE_EQ(spring.load_Q(6), 1.);
    EXPECT_DOUBLE_EQ(spring.GetJacobians()->K(0, 0), 0.);
    EXPECT_DOUBLE_EQ(spring.GetJacobians()->R(0, 0), 0.);
    // Only the next physical update sees the committed plastic strain.
    spring.Update(1, UpdateFlags::UPDATE_ALL);
    EXPECT_DOUBLE_EQ(spring.GetForce().x(), 0.5);
    EXPECT_DOUBLE_EQ(spring.load_Q(0), -0.5);
    EXPECT_NEAR(spring.GetJacobians()->K(0, 0), 1., 1e-7);
    EXPECT_NEAR(spring.GetJacobians()->R(0, 0), 1., 1e-7);
}

TEST(LoadAssembly, DampedBodyYield) {
    auto a = chrono_types::make_shared<ChBody>();
    auto b = chrono_types::make_shared<ChBody>();
    ChLoadBodyBodyBushingPlastic spring(a, b, ChFrame<>(), ChVector3d(1), ChVector3d(1), ChVector3d(1));
    CheckDampedYield(spring, *a);
}

#ifdef CHRONO_FEA
TEST(LoadAssembly, NodePairUsesLiveStateForEachOmittedBlock) {
    auto a = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    auto b = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    fea::ChLoadNodeXYZRotNodeXYZRotBushingSpherical spring(a, b, ChFrame<>(), 10 * VECT_X, 4 * VECT_X);
    a->SetPos(3 * VECT_X);
    b->SetPos(VECT_X);
    a->SetPosDt(2 * VECT_X);
    b->SetPosDt(-VECT_X);

    // Relative displacement and speed are (2, 3) on the nodes and (5, 2) in the trial state.
    ChState x(14, nullptr);
    ChStateDelta w(12, nullptr);
    spring.LoadGetStateBlock_x(x);
    spring.LoadGetStateBlock_w(w);
    x(0) = 4;
    x(7) = -1;
    w(0) = 3;
    w(6) = 1;
    auto check = [&](ChState* pos, ChStateDelta* vel, double force) {
        spring.ComputeQ(pos, vel);
        EXPECT_DOUBLE_EQ(spring.GetForce().x(), force);
        EXPECT_DOUBLE_EQ(spring.GetQ()(0), -force);
        EXPECT_DOUBLE_EQ(spring.GetQ()(6), force);
    };
    check(&x, &w, 58);
    check(nullptr, &w, 28);
    check(&x, nullptr, 62);
    check(nullptr, nullptr, 32);
}

TEST(LoadAssembly, NodeMateTorqueUsesUnperturbedState) {
    auto a = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    auto b = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    auto body = chrono_types::make_shared<ChBody>();
    fea::ChLoadNodeXYZRotNodeXYZRotBushingMate pair(a, b, ChFrame<>(), VNULL, VNULL, VNULL, 40 * VECT_Z);
    fea::ChLoadNodeXYZRotBodyBushingMate mixed(a, body, ChFrame<>(), VNULL, VNULL, VNULL, 40 * VECT_Z);
    auto check = [](auto& load) {
        load.Update(0, UpdateFlags::UPDATE_ALL);
        EXPECT_DOUBLE_EQ(load.GetTorque().z(), 0.);
        EXPECT_DOUBLE_EQ(load.GetQ()(5), 0.);
        EXPECT_DOUBLE_EQ(load.GetQ()(11), 0.);
        EXPECT_NEAR(load.GetJacobians()->R(11, 11), 40., 1e-10);
    };
    check(pair);
    check(mixed);

    // A live angular velocity is expressed in the node's local axes, including at a trial orientation.
    a->SetAngVelLocal(2 * VECT_Z);
    b->SetAngVelLocal(-VECT_Z);
    ChState x(14, nullptr);
    ChStateDelta w(12, nullptr);
    pair.LoadGetStateBlock_x(x);
    pair.LoadGetStateBlock_w(w);
    x.segment(3, 4) = QuatFromAngleZ(0.8).eigen();
    x.segment(10, 4) = QuatFromAngleZ(-0.2).eigen();
    pair.ComputeQ(&x, &w);
    EXPECT_NEAR(pair.GetTorque().z(), 120., 1e-12);
    pair.ComputeQ(&x, nullptr);
    EXPECT_NEAR(pair.GetTorque().z(), 120., 1e-12);
}

TEST(LoadAssembly, DampedNodeYield) {
    auto a = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    auto b = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    fea::ChLoadNodeXYZRotNodeXYZRotBushingPlastic spring(a, b, ChFrame<>(), ChVector3d(1), ChVector3d(1), ChVector3d(1));
    CheckDampedYield(spring, *a);
}

TEST(LoadAssembly, DampedNodeBodyYield) {
    auto a = chrono_types::make_shared<fea::ChNodeFEAxyzrot>();
    auto b = chrono_types::make_shared<ChBody>();
    fea::ChLoadNodeXYZRotBodyBushingPlastic spring(a, b, ChFrame<>(), ChVector3d(1), ChVector3d(1), ChVector3d(1));
    CheckDampedYield(spring, *a);
}

TEST(LoadAssembly, CableEndpoints) {
    auto a = chrono_types::make_shared<fea::ChNodeFEAxyzD>(VNULL, VECT_X);
    auto b = chrono_types::make_shared<fea::ChNodeFEAxyzD>(VECT_X, VECT_X);
    auto cable = chrono_types::make_shared<fea::ChElementCableANCF>();
    cable->SetNodes(a, b);
    auto point = std::make_shared<PointLoad>(cable);
    ChLoad regular(point);
    Single single(cable);
    for (int fixed : {0, 1, -1}) {
        a->SetFixed(fixed == 0);
        b->SetFixed(fixed == 1);
        a->NodeSetOffsetVelLevel(fixed == 0 ? 1000 : 1);
        b->NodeSetOffsetVelLevel(fixed == 1 ? 1000 : 7);
        for (int end : {0, 1}) {
            point->SetApplication(end ? 1 : -1);
            regular.ComputeQ(nullptr, nullptr);
            ASSERT_EQ(point->Q(6 * end), 7.);
            ChVectorDynamic<> r = ChVectorDynamic<>::Zero(14);
            regular.LoadIntLoadResidual_F(r, 1);
            for (int i = 0; i < 14; ++i)
                EXPECT_EQ(r(i), i == 6 * end + 1 && end != fixed ? 7. : 0.);
        }
        single.load_Q.setLinSpaced(12, 1, 12);
        ChVectorDynamic<> r = ChVectorDynamic<>::Ones(14);
        single.LoadIntLoadResidual_F(r, -2);
        for (int i = 1; i <= 12; ++i)
            EXPECT_EQ(r(i), (i - 1) / 6 == fixed ? 1 : 1 - 2 * i);
        for (ChLoadBase* load : std::vector<ChLoadBase*>{&regular, &single}) {
            load->CreateJacobianMatrices();
            auto& m = load->GetJacobians()->M;
            m.diagonal().setLinSpaced(1, 12);
            m(0, 6) = m(6, 0) = 2;
            ChVectorDynamic<> mv = ChVectorDynamic<>::Ones(14);
            ChVectorDynamic<> md = mv;
            ChVectorDynamic<> w = ChVectorDynamic<>::Constant(14, 3.);
            double error = 0.5;
            load->LoadIntLoadResidual_Mv(mv, w, -2);
            load->LoadIntLoadLumpedMass_Md(md, error, -2);
            for (int i = 1; i <= 12; ++i) {
                double mass = (i - 1) / 6 == fixed ? 0 : i;
                double extra = fixed == -1 && (i == 1 || i == 7) ? 2 : 0;
                EXPECT_EQ(mv(i), 1 - 6 * (mass + extra));
                EXPECT_EQ(md(i), 1 - 2 * mass);
            }
            EXPECT_EQ(error, 4.5);
            EXPECT_EQ(mv(0), 1);
            EXPECT_EQ(md(13), 1);
        }
    }
}

#endif

TEST(LoadAssembly, MassUsesFullLocalOffsets) {
    auto a = Shaft(1);
    auto b = Shaft(2);
    auto d = Shaft(3);
    Multiple pair(a, b);
    pair.CreateJacobianMatrices();
    pair.GetJacobians()->M.diagonal() << 2, 7;
    for (int active : {1, 2}) {
        a->SetFixed(active != 1);
        b->SetFixed(active != 2);
        ChVectorDynamic<> mv = ChVectorDynamic<>::Zero(4);
        ChVectorDynamic<> md = mv;
        double err = 0.5;
        pair.LoadIntLoadResidual_Mv(mv, ChVectorDynamic<>::Constant(4, 3), 1);
        pair.LoadIntLoadLumpedMass_Md(md, err, 1);
        EXPECT_EQ(mv(active), active == 2 ? 21 : 6);
        EXPECT_EQ(md(active), active == 2 ? 7 : 2);
        EXPECT_EQ(err, 0.5);
    }
    a->SetFixed(false);
    b->SetFixed(true);
    Multiple coupled(a, b, d);
    coupled.CreateJacobianMatrices();
    coupled.GetJacobians()->M << 2, 1, 3, 1, 7, 4, 3, 4, 9;
    coupled.LoadKRMMatrices(0, 0, -2);
    ChVectorDynamic<> w(5);
    w << 0, 2, 100, 3, 0;
    ChVectorDynamic<> mv = ChVectorDynamic<>::Ones(5);
    ChVectorDynamic<> expected = mv;
    coupled.LoadIntLoadResidual_Mv(mv, w, -2);
    coupled.GetJacobians()->KRM.AddMatrixTimesVectorInto(expected, w);
    EXPECT_EQ(mv, expected);
    EXPECT_EQ(mv(1), -25.);
    EXPECT_EQ(mv(3), -65.);
}

TEST(LoadAssembly, LumpingAccumulates) {
    auto a = Shaft(0);
    auto b = Shaft(1);
    auto coupled = std::make_shared<Multiple>(a, b);
    auto diagonal = std::make_shared<Multiple>(a, b);
    coupled->CreateJacobianMatrices();
    coupled->GetJacobians()->M << 2, 1, 1, 3;
    diagonal->CreateJacobianMatrices();
    diagonal->GetJacobians()->M.diagonal() << 4, 5;
    for (bool reverse : {false, true}) {
        ChLoadContainer loads;
        loads.Add(reverse ? diagonal : coupled);
        loads.Add(reverse ? coupled : diagonal);
        ChVectorDynamic<> md = ChVectorDynamic<>::Zero(2);
        double err = 0.5;
        loads.IntLoadLumpedMass_Md(0, md, err, 1);
        EXPECT_EQ(md(0), 6);
        EXPECT_EQ(md(1), 8);
        EXPECT_EQ(err, 2.5);
    }
    ChLoad regular(std::make_shared<SpringDamper>(a));
    Single single(a);
    Multiple pair(a, b);
    for (ChLoadBase* load : std::vector<ChLoadBase*>{&regular, &single, &pair}) {
        ChVectorDynamic<> md = ChVectorDynamic<>::Ones(2);
        double err = 0.5;
        load->LoadIntLoadLumpedMass_Md(md, err, 2);
        EXPECT_EQ(err, 0.5);
        load->CreateJacobianMatrices();
        load->LoadIntLoadLumpedMass_Md(md, err, 2);
        EXPECT_EQ(err, 0.5);
        load->GetJacobians()->M.setIdentity();
        load->LoadIntLoadLumpedMass_Md(md, err, 2);
        EXPECT_EQ(err, 0.5);
        EXPECT_EQ(md(0), 3);
    }
}

}  // namespace
