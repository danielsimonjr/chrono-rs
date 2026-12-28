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

#include <sstream>

#include "gtest/gtest.h"

#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChParticleCloud.h"
#ifdef CHRONO_FEA
    #include "chrono/fea/ChContactSurfaceMesh.h"
    #include "chrono/fea/ChContactSurfaceNodeCloud.h"
    #include "chrono/fea/ChContactSurfaceSegmentSet.h"
    #include "chrono/fea/ChNodeFEAxyzD.h"
#endif
#ifdef CH_TEST_PERI
    #include "chrono_peridynamics/ChNodePeri.h"
#endif
#include "chrono/physics/ChContactContainerNSC.h"
#include "chrono/physics/ChContactSMC.h"
#include "chrono/serialization/ChArchiveBinary.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/solver/ChSolverPSOR.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;

namespace {

void CheckSleepCounters(ChSystem& sys) {
    sys.SetSleepingAllowed(true);
    auto body = chrono_types::make_shared<ChBody>();
    auto shaft = chrono_types::make_shared<ChShaft>();
    auto check = [&](unsigned int active, unsigned int sleeping, unsigned int fixed, unsigned int sleeping_bodies) {
        sys.Setup();
        EXPECT_EQ(sys.GetNumShafts(), active);
        EXPECT_EQ(sys.GetNumShaftsSleeping(), sleeping);
        EXPECT_EQ(sys.GetNumShaftsFixed(), fixed);
        EXPECT_EQ(sys.GetNumShaftsTotal(), active + sleeping + fixed);
        EXPECT_EQ(sys.GetNumBodiesSleeping(), sleeping_bodies);
    };

    sys.AddShaft(shaft);
    shaft->SetSleeping(true);
    check(0, 1, 0, 0);
    sys.RemoveShaft(shaft);
    sys.AddBody(body);
    body->SetSleeping(true);
    check(0, 0, 0, 1);

    auto second = chrono_types::make_shared<ChShaft>();
    auto fixed = chrono_types::make_shared<ChShaft>();
    sys.AddShaft(shaft);
    sys.AddShaft(second);
    sys.AddShaft(fixed);
    second->SetSleeping(true);
    fixed->SetFixed(true);
    fixed->SetSleeping(true);
    check(0, 2, 1, 1);
    shaft->SetSleeping(false);
    check(1, 1, 1, 1);
    second->SetSleeping(false);
    check(2, 0, 1, 1);
}

TEST(ContactState, IndependentSleepCounters) {
    ChSystemNSC nsc;
    ChSystemSMC smc;
    CheckSleepCounters(nsc);
    CheckSleepCounters(smc);
}

ChContactContainerNSC& Container(ChSystemNSC& sys) {
    return static_cast<ChContactContainerNSC&>(*sys.GetContactContainer());
}

template <class Out, class In, class T>
void RoundTrip(T& source, T& dest) {
    std::stringstream buffer;
    {
        Out archive(buffer);
        archive << CHNVP(source, "value");
    }
    In archive(buffer);
    archive >> CHNVP(dest, "value");
}

TEST(ContactState, MinimumBounceSpeed) {
    ChSystemNSC sys;
    EXPECT_DOUBLE_EQ(Container(sys).GetMinBounceSpeed(), 0.15);
    sys.SetMinBounceSpeed(0.375);
    Container(sys).RemoveAllContacts();
    ChContactContainerNSC container(Container(sys));
    EXPECT_DOUBLE_EQ(container.GetMinBounceSpeed(), 0.375);
    EXPECT_EQ(container.GetSystem(), nullptr);
    ChSystemNSC copy(sys);
    EXPECT_DOUBLE_EQ(Container(copy).GetMinBounceSpeed(), 0.375);
    EXPECT_EQ(Container(copy).GetSystem(), &copy);
    EXPECT_EQ(Container(copy).GetNumContacts(), 0u);
    sys.SetContactContainer(chrono_types::make_shared<ChContactContainerNSC>());
    EXPECT_DOUBLE_EQ(Container(sys).GetMinBounceSpeed(), 0.15);
    EXPECT_DOUBLE_EQ(Container(copy).GetMinBounceSpeed(), 0.375);
    sys.SetContactContainer(chrono_types::make_shared<ChContactContainerNSC>(container));
    EXPECT_DOUBLE_EQ(Container(sys).GetMinBounceSpeed(), 0.375);

    ChContactContainerNSC restored;
    RoundTrip<ChArchiveOutBinary, ChArchiveInBinary>(container, restored);
    EXPECT_DOUBLE_EQ(restored.GetMinBounceSpeed(), 0.375);
    ChSystemNSC binary;
    RoundTrip<ChArchiveOutBinary, ChArchiveInBinary>(sys, binary);
    EXPECT_DOUBLE_EQ(Container(binary).GetMinBounceSpeed(), 0.375);
    ChSystemNSC json;
    RoundTrip<ChArchiveOutJSON, ChArchiveInJSON>(sys, json);
    EXPECT_DOUBLE_EQ(Container(json).GetMinBounceSpeed(), 0.375);
}

// Generate the legacy wire format with the normal object graph and version clustering.
// The old NSC serializer wrote only the ChSystem fields, without a bounce speed.
class LegacyNSC : public ChSystemNSC {
  public:
    void ArchiveOut(ChArchiveOut& out) override {
        out.VersionWrite<ChSystemNSC>();
        ChSystem::ArchiveOut(out);
    }
};

template <class Out>
class LegacyWriter : public Out {
  public:
    using Out::Out;

  protected:
    void out_version(int version, const std::type_index type) override {
        Out::out_version(type == typeid(ChSystemNSC) ? 0 : version, type);
    }
};

template <class Out, class In, class Source>
void CheckClusteredSystems(double expected_first, double expected_second) {
    std::stringstream stream;
    {
        Source first, second;
        first.SetMinBounceSpeed(0.375);
        second.SetMinBounceSpeed(0.625);
        int marker = 187;
        Out out(stream);
        out << CHNVP(first) << CHNVP(second) << CHNVP(marker);
    }
    ChSystemNSC first, second;
    first.SetMinBounceSpeed(1);
    second.SetMinBounceSpeed(2);
    int marker = 0;
    In in(stream);
    in >> CHNVP(first) >> CHNVP(second) >> CHNVP(marker);
    EXPECT_DOUBLE_EQ(Container(first).GetMinBounceSpeed(), expected_first);
    EXPECT_DOUBLE_EQ(Container(second).GetMinBounceSpeed(), expected_second);
    EXPECT_EQ(marker, 187);
}

TEST(ContactState, ClusteredArchiveVersions) {
    CheckClusteredSystems<ChArchiveOutBinary, ChArchiveInBinary, ChSystemNSC>(0.375, 0.625);
    CheckClusteredSystems<ChArchiveOutJSON, ChArchiveInJSON, ChSystemNSC>(0.375, 0.625);
    CheckClusteredSystems<LegacyWriter<ChArchiveOutBinary>, ChArchiveInBinary, LegacyNSC>(0.15, 0.15);
    CheckClusteredSystems<LegacyWriter<ChArchiveOutJSON>, ChArchiveInJSON, LegacyNSC>(0.15, 0.15);
}

ChCollisionInfo Contact(ChBody& a, ChBody& b, double depth = 1e-4) {
    if (!a.GetCollisionModel())
        a.AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
    if (!b.GetCollisionModel())
        b.AddCollisionModel(chrono_types::make_shared<ChCollisionModel>());
    ChCollisionInfo info;
    info.modelA = a.GetCollisionModel().get();
    info.modelB = b.GetCollisionModel().get();
    info.vN = VECT_X;
    info.vpA = VECT_X;
    info.vpB = (1 - depth) * VECT_X;
    info.distance = -depth;
    info.eff_radius = 0.5;
    return info;
}

// Solve one normal impact on a fixed wall with unit moving mass. The wall is A.
// With friction zero this also exercises rolling-contact slot reuse without tangential slip.
double Impact(ChSystemNSC& sys, ChBody& wall, ChBody& ball, double speed, bool rolling, double compliance = 0.) {
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRollingFriction(rolling ? 0.01f : 0);
    material->SetRestitution(1);
    material->SetCompliance(float(compliance / 2));
    ball.SetPosDt(-speed * VECT_X);
    auto& container = Container(sys);
    container.BeginAddContact();
    container.AddContact(Contact(wall, ball), material, material);
    container.EndAddContact();
    EXPECT_EQ(container.GetNumConstraintsUnilateral(), rolling ? 6u : 3u);

    ChSystemDescriptor descriptor;
    descriptor.BeginInsertion();
    static_cast<ChPhysicsItem&>(wall).InjectVariables(descriptor);
    static_cast<ChPhysicsItem&>(ball).InjectVariables(descriptor);
    container.InjectConstraints(descriptor);
    descriptor.EndInsertion();
    container.ConstraintsBiReset();
    container.ConstraintsBiLoad_C(100.);
    ball.Variables().Force().setZero();
    ball.Variables().Force()(0) = -speed;
    ChSolverPSOR solver;
    solver.SetMaxIterations(100);
    solver.SetTolerance(1e-12);
    solver.Solve(descriptor);
    return ball.Variables().State()(0);
}

TEST(ContactState, BounceDecisionsOnCreationAndReuse) {
    ChSystemNSC defaults;
    ChSystemNSC control;
    control.SetMinBounceSpeed(0.15);
    ChBody wall, ball;
    wall.SetFixed(true);
    ball.SetMass(1);
    for (bool rolling : {false, true}) {
        for (double speed : {0.05, 1., 0.05}) {
            double expected = speed > 0.15 ? speed : 0.01;
            EXPECT_NEAR(Impact(defaults, wall, ball, speed, rolling), expected, 1e-9);
            EXPECT_NEAR(Impact(control, wall, ball, speed, rolling), expected, 1e-9);
        }
    }
    control.SetMinBounceSpeed(0.02);
    ChSystemNSC copy(control);
    EXPECT_EQ(Container(copy).GetNumContacts(), 0u);
    EXPECT_NEAR(Impact(copy, wall, ball, 0.05, true), 0.05, 1e-9);
}

TEST(ContactState, ComplianceIsLocalToEachAssembly) {
    ChSystemNSC sys;
    sys.SetMinBounceSpeed(0.15);
    ChBody a, b;
    auto hit = Contact(a, b);
    ChContactMaterialCompositeNSC soft, rigid;
    soft.compliance = 1e-4f;
    soft.complianceT = 2e-4f;
    soft.restitution = 1;
    float cache[] = {1.f, 2.f, 3.f};
    hit.reaction_cache = cache;

    for (bool rolling : {false, true}) {
        for (bool descriptor : {false, true}) {
            SCOPED_TRACE(::testing::Message() << "rolling=" << rolling << " descriptor=" << descriptor);
            b.SetPosDt(VNULL);
            ChContactNSC regular(&Container(sys), &a, &b, hit, soft, 0.15);
            ChContactNSCrolling roll(&Container(sys), &a, &b, hit, soft, 0.15);
            ChContactNSC& contact = rolling ? static_cast<ChContactNSC&>(roll) : regular;

            auto load = [&](ChContactNSC& current, double factor) {
                if (descriptor) {
                    current.ConstraintsBiReset();
                    current.ConstraintsBiLoad_C(factor, 0., false);
                    return current.GetConstraintNx()->GetRightHandSide();
                }
                ChVectorDynamic<> qc = ChVectorDynamic<>::Zero(6);
                current.ContIntLoadConstraint_C(0, qc, factor, false, 0.);
                return qc(0);
            };
            auto terms = [&](double normal, double tangent) {
                EXPECT_NEAR(contact.GetConstraintNx()->GetComplianceTerm(), normal, 1e-6);
                EXPECT_NEAR(contact.GetConstraintTu()->GetComplianceTerm(), tangent, 1e-6);
                EXPECT_NEAR(contact.GetConstraintTv()->GetComplianceTerm(), tangent, 1e-6);
            };

            EXPECT_NEAR(load(contact, 100), -0.01, 1e-12);
            terms(1, 2);
            // Even without a reset, a new closing speed can turn a settling row into a bounce.
            b.SetPosDt(-VECT_X);
            ChContactNSC fresh(&Container(sys), &a, &b, hit, soft, 0.15);
            EXPECT_DOUBLE_EQ(load(contact, 100), load(fresh, 100));
            EXPECT_DOUBLE_EQ(load(contact, 100), -1);
            terms(0, 0);

            b.SetPosDt(VNULL);
            load(contact, 100);
            terms(1, 2);
            contact.Reset(&a, &b, hit, rigid, 0.15);
            terms(0, 0);
            EXPECT_EQ(contact.GetContactForce(), ChVector3d(1, 2, 3));
            load(contact, 100);
            terms(0, 0);
            ChContactNSC control(&Container(sys), &a, &b, hit, rigid, 0.15);
            load(control, 100);
            contact.GetConstraintNx()->UpdateAuxiliary();
            control.GetConstraintNx()->UpdateAuxiliary();
            EXPECT_DOUBLE_EQ(contact.GetConstraintNx()->GetSchurComplement(), control.GetConstraintNx()->GetSchurComplement());

            contact.Reset(&a, &b, hit, soft, 0.15);
            load(contact, 100);
            terms(1, 2);
            auto other = soft;
            other.compliance = 3e-4f;
            other.complianceT = 4e-4f;
            contact.Reset(&a, &b, hit, other, 0.15);
            load(contact, 50);
            terms(0.75, 1);
        }
    }
}

TEST(ContactState, ContactSlotDoesNotTransferComplianceBetweenPairs) {
    ChBody wall, first, second;
    wall.SetFixed(true);
    for (bool rolling : {false, true}) {
        ChSystemNSC sys, fresh;
        sys.SetMinBounceSpeed(0.15);
        fresh.SetMinBounceSpeed(0.15);
        // Reuse the same slot for a different body and material on each pass.
        double soft = Impact(sys, wall, first, 0, rolling, 1e-4);
        double rigid = Impact(sys, wall, second, 0, rolling);
        EXPECT_NEAR(soft, 0.005, 1e-9);
        EXPECT_NEAR(rigid, Impact(fresh, wall, second, 0, rolling), 1e-9);
        EXPECT_NEAR(Impact(sys, wall, first, 0, rolling, 1e-4), soft, 1e-9);
        EXPECT_NEAR(Impact(sys, wall, second, 1, rolling, 1e-4), 1, 1e-9);
    }
}

struct RigidState {
    explicit RigidState(ChContactable& item) {
        item.ContactableGetStateBlockPosLevel(x);
        item.ContactableGetStateBlockVelLevel(w);
    }

    ChState x{7, nullptr};
    ChStateDelta w{6, nullptr};
};

TEST(ContactState, PointVelocityUsesTrialOrientation) {
    ChBody body;
    body.SetRot(QuatFromAngleZ(CH_PI / 2));
    body.SetAngVelLocal(2 * VECT_Z);
    ChContactable& item = body;
    RigidState trial(item);
    auto speed = [&]() { return item.GetContactPointSpeed(VECT_X, trial.x, trial.w); };
    EXPECT_NEAR((speed() + 2 * VECT_X).Length(), 0, 1e-12);
    EXPECT_NEAR((speed() - item.GetContactPointSpeed(body.TransformPointLocalToParent(VECT_X))).Length(), 0, 1e-12);

    trial.x(0) = 5;
    EXPECT_NEAR((speed() + 2 * VECT_X).Length(), 0, 1e-12);
    trial.x.segment(3, 4) = QUNIT.eigen();
    EXPECT_NEAR((speed() - 2 * VECT_Y).Length(), 0, 1e-12);
    trial.x.segment(3, 4) = QuatFromAngleAxis(0.7, ChVector3d(1, 2, -1).GetNormalized()).eigen();
    const ChVector3d linear(0.5, 0, -2);
    trial.w.segment(0, 3) = linear.eigen();
    ChFrameMoving<> moving(ChCoordsysd(trial.x.segment(0, 7)));
    moving.SetPosDt(linear);
    moving.SetAngVelLocal(2 * VECT_Z);
    EXPECT_NEAR((speed() - moving.PointSpeedLocalToParent(VECT_X)).Length(), 0, 1e-12);
    trial.w.segment(3, 3).setZero();
    EXPECT_EQ(speed(), linear);
    EXPECT_EQ(body.GetPos(), VNULL);
    EXPECT_EQ(body.GetRot(), QuatFromAngleZ(CH_PI / 2));
    EXPECT_NEAR((body.GetAngVelLocal() - 2 * VECT_Z).Length(), 0, 1e-12);
}

// Independent Hooke model for two unit masses. Attach both world points to the live COM frames,
// transport them with the trial frames, and assemble world forces and local moments directly.
ChVectorDynamic<> HookeQ(ChBody& a,
                         ChBody& b,
                         const ChCollisionInfo& hit,
                         const RigidState& sa,
                         const RigidState& sb,
                         const ChContactMaterialCompositeSMC& mat) {
    ChFrameMoving<> fa(ChCoordsysd(sa.x.segment(0, 7)));
    ChFrameMoving<> fb(ChCoordsysd(sb.x.segment(0, 7)));
    fa.SetPosDt(ChVector3d(sa.w.segment(0, 3)));
    fb.SetPosDt(ChVector3d(sb.w.segment(0, 3)));
    fa.SetAngVelLocal(ChVector3d(sa.w.segment(3, 3)));
    fb.SetAngVelLocal(ChVector3d(sb.w.segment(3, 3)));
    const auto ra = a.GetFrameCOMToAbs().TransformPointParentToLocal(hit.vpA);
    const auto rb = b.GetFrameCOMToAbs().TransformPointParentToLocal(hit.vpB);
    const auto gap = fa.TransformPointLocalToParent(ra) - fb.TransformPointLocalToParent(rb);
    const auto normal = hit.vN;
    const auto speed = Vdot(fb.PointSpeedLocalToParent(rb) - fa.PointSpeedLocalToParent(ra), normal);
    const auto force = (mat.kn * Vdot(gap, normal) - 0.5 * mat.gn * speed) * normal;
    ChVectorDynamic<> q(12);
    q.segment(0, 3) = -force.eigen();
    q.segment(3, 3) = -Vcross(ra, fa.TransformDirectionParentToLocal(force)).eigen();
    q.segment(6, 3) = force.eigen();
    q.segment(9, 3) = Vcross(rb, fb.TransformDirectionParentToLocal(force)).eigen();
    return q;
}

TEST(ContactState, PenaltyForcesUseCenterOfMassCoordinates) {
    for (int aux : {0, 1, 2}) {
        for (const auto& rotation : {QUNIT, QuatFromAngleZ(0.7)}) {
            ChSystemSMC sys;
            sys.SetContactForceModel(ChSystemSMC::Hooke);
            sys.UseMaterialProperties(false);
            auto ref = chrono_types::make_shared<ChBodyAuxRef>();
            ref->SetFrameRefToCOM(ChFramed(0.2 * VECT_X, rotation));
            ref->SetFrameCOMToAbs(ChFramed());
            auto a = aux == 1 ? ref : chrono_types::make_shared<ChBody>();
            auto b = aux == 2 ? ref : chrono_types::make_shared<ChBody>();
            sys.AddBody(a);
            sys.AddBody(b);
            sys.Setup();
            auto hit = Contact(*a, *b, 0.01);
            ChContactMaterialCompositeSMC mat;
            mat.kn = 1000;
            ChContactSMC contact(sys.GetContactContainer().get(), a.get(), b.get(), hit, mat);
            RigidState sa(*a), sb(*b);
            ChVectorDynamic<> q(12);
            contact.CalculateQ(sa.x, sa.w, sb.x, sb.w, mat, q);
            ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(12);
            contact.ContIntLoadResidual_F(residual, 1.);
            ChVectorDynamic<> expected = ChVectorDynamic<>::Zero(12);
            expected(0) = -10;
            expected(6) = 10;
            EXPECT_NEAR((q - expected).norm(), 0, 1e-11);
            EXPECT_NEAR((residual - expected).norm(), 0, 1e-11);
            EXPECT_NEAR((contact.GetContactForceAbs() - 10 * VECT_X).Length(), 0, 1e-11);

            // Trial pose and angular velocity exercise both moment arms and normal damping.
            sa.x(1) = 0.001;
            sa.x.segment(3, 4) = QuatFromAngleZ(0.003).eigen();
            sa.w(5) = 0.5;
            mat.gn = 5;
            contact.CalculateQ(sa.x, sa.w, sb.x, sb.w, mat, q);
            EXPECT_NEAR((q - HookeQ(*a, *b, hit, sa, sb, mat)).norm(), 0, 1e-10);
            EXPECT_EQ(ref->GetPos(), VNULL);
            EXPECT_EQ(ref->GetRot(), QUNIT);
            EXPECT_EQ(ref->GetFrameRefToAbs().GetPos(), 0.2 * VECT_X);
            EXPECT_EQ(ref->GetFrameRefToAbs().GetRot(), rotation);
        }
    }
}

struct ContactDescriptor : ChSystemDescriptor {
    size_t Count() const { return m_KRMblocks.size(); }
    ChKRMBlock* First() { return m_KRMblocks.front(); }
};

TEST(ContactState, StiffContactJacobians) {
    ChSystemSMC sys;
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.UseMaterialProperties(false);
    sys.SetContactStiff(true);
    ChBody a;
    ChBodyAuxRef b;
    b.SetFrameRefToCOM(ChFramed(0.2 * VECT_X, QuatFromAngleY(0.3)));
    b.SetFrameCOMToAbs(ChFramed(ChVector3d(1.5, 0.2, -0.1), QuatFromAngleZ(0.4)));
    a.SetRot(QuatFromAngleX(-0.3));
    a.SetPosDt(ChVector3d(0, 0.01, 0.02));
    b.SetAngVelLocal(ChVector3d(0.1, -0.05, 0.2));

    ChContactMaterialCompositeSMC mat;
    mat.kn = 1000;
    mat.gn = 10;
    auto hit = Contact(a, b, 0.01);
    ChContactSMC contact(sys.GetContactContainer().get(), &a, &b, hit, mat);
    const auto force = contact.GetContactForceAbs();
    ASSERT_NE(contact.GetJacobianK(), nullptr);
    ASSERT_NE(contact.GetJacobianR(), nullptr);
    ASSERT_NE(contact.GetJacobianKRM(), nullptr);
    ContactDescriptor descriptor;
    contact.ContInjectKRMmatrices(descriptor);
    ASSERT_EQ(descriptor.Count(), 1u);
    auto block = descriptor.First();
    EXPECT_EQ(block, contact.GetJacobianKRM());
    ASSERT_EQ(block->GetNumVariables(), 2u);
    EXPECT_EQ(block->GetVariable(0), &a.Variables());
    EXPECT_EQ(block->GetVariable(1), &b.Variables());

    const auto& k = *contact.GetJacobianK();
    const auto& r = *contact.GetJacobianR();
    const auto& krm = block->GetMatrix();
    for (auto matrix : {&k, &r, &krm}) {
        ASSERT_EQ(matrix->rows(), 12);
        ASSERT_EQ(matrix->cols(), 12);
        ASSERT_TRUE(matrix->allFinite());
    }
    EXPECT_TRUE(krm.isZero());
    EXPECT_NEAR(k(0, 0), mat.kn, 1e-7);
    EXPECT_NEAR(r(0, 0), 0.5 * mat.gn, 1e-7);

    const RigidState sa(a), sb(b);
    const auto current = HookeQ(a, b, hit, sa, sb, mat);
    // Use the same one-sided step as the library. The 1e-7 absolute tolerance includes
    // roundoff in the independent rigid-frame transforms divided by the 1e-5 perturbation.
    constexpr double h = 1e-5;
    for (int j = 0; j < 12; ++j) {
        SCOPED_TRACE(j);
        RigidState ta(sa), tb(sb);
        ChStateDelta dx(6, nullptr);
        dx.setConstant(0);
        dx(j % 6) = h;
        if (j < 6)
            static_cast<ChContactable&>(a).ContactableIncrementState(sa.x, dx, ta.x);
        else
            static_cast<ChContactable&>(b).ContactableIncrementState(sb.x, dx, tb.x);
        const auto moved = HookeQ(a, b, hit, ta, tb, mat);
        EXPECT_NEAR((k.col(j) + (moved - current) / h).norm(), 0, 1e-7);
        ta.x = sa.x;
        tb.x = sb.x;
        (j < 6 ? ta : tb).w(j % 6) += h;
        const auto faster = HookeQ(a, b, hit, ta, tb, mat);
        EXPECT_NEAR((r.col(j) + (faster - current) / h).norm(), 0, 1e-7);
    }

    contact.ContKRMmatricesLoad(1., 0.);
    EXPECT_TRUE(krm.isApprox(k));
    contact.ContKRMmatricesLoad(0., 1.);
    EXPECT_TRUE(krm.isApprox(r));
    contact.ContKRMmatricesLoad(0.3, 0.7);
    EXPECT_TRUE(krm.isApprox(0.3 * k + 0.7 * r));

    ChContactSMC copy(contact);
    ChContactSMC assigned;
    assigned = copy;
    EXPECT_NE(copy.GetJacobianKRM(), block);
    EXPECT_NE(assigned.GetJacobianKRM(), copy.GetJacobianKRM());
    sys.SetContactStiff(false);
    descriptor.BeginInsertion();
    contact.Reset(&a, &b, hit, mat);
    EXPECT_EQ(contact.GetContactForceAbs(), force);
    EXPECT_EQ(contact.GetJacobianK(), nullptr);
    EXPECT_EQ(contact.GetJacobianR(), nullptr);
    EXPECT_EQ(contact.GetJacobianKRM(), nullptr);
    contact.ContKRMmatricesLoad(1., 1.);
    contact.ContInjectKRMmatrices(descriptor);
    EXPECT_EQ(descriptor.Count(), 0u);
    EXPECT_TRUE(copy.GetJacobianK()->isApprox(*assigned.GetJacobianK()));

    sys.SetContactStiff(true);
    ChBody other;
    contact.Reset(&a, &other, Contact(a, other, 0.01), mat);
    ASSERT_NE(contact.GetJacobianKRM(), nullptr);
    EXPECT_EQ(contact.GetJacobianKRM()->GetVariable(1), &other.Variables());
}

struct SingleHit : ChSystem::CustomCollisionCallback {
    ChCollisionInfo hit;
    std::shared_ptr<ChContactMaterialSMC> material = chrono_types::make_shared<ChContactMaterialSMC>();

    void OnCustomCollision(ChSystem* sys) override {
        sys->GetContactContainer()->AddContact(hit, material, material);
    }
};

TEST(ContactState, ImplicitStepIncludesStiffContact) {
    for (bool stiff : {false, true}) {
        ChSystemSMC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration(VNULL);
        sys.SetSolverType(ChSolver::Type::SPARSE_QR);
        sys.SetContactForceModel(ChSystemSMC::Hooke);
        sys.UseMaterialProperties(false);
        sys.SetContactStiff(stiff);
        auto a = chrono_types::make_shared<ChBody>();
        auto b = chrono_types::make_shared<ChBody>();
        sys.AddBody(a);
        sys.AddBody(b);
        auto collision = chrono_types::make_shared<SingleHit>();
        collision->hit = Contact(*a, *b, 0.01);
        collision->material->SetKn(1000);
        collision->material->SetGn(10);
        collision->material->SetKt(0);
        collision->material->SetGt(0);
        collision->material->SetFriction(0);
        sys.RegisterCustomCollisionCallback(collision);
        const double h = 0.001;
        ASSERT_TRUE(sys.DoStepDynamics(h));
        // Two unit masses. Relative speed in the implicit resistance and stiffness terms is 2v.
        double expected = 10 * h;
        if (stiff)
            expected /= 1 + 2 * (5 * h + 1000 * h * h);
        EXPECT_NEAR(a->GetPosDt().x(), -expected, 1e-10);
        EXPECT_NEAR(b->GetPosDt().x(), expected, 1e-10);
    }
}

TEST(ContactState, ShallowFrictionlessWallHasOnlyNormalStiffness) {
    ChSystemSMC sys;
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.UseMaterialProperties(false);
    sys.SetContactStiff(true);
    ChBody a, b;
    ChContactMaterialCompositeSMC mat;
    mat.kn = 1000;
    mat.mu_eff = 0;
    for (double depth : {0.01, 1e-6}) {
        ChContactSMC contact(sys.GetContactContainer().get(), &a, &b, Contact(a, b, depth), mat);
        const auto& k = *contact.GetJacobianK();
        for (int i : {0, 6}) {
            EXPECT_NEAR(k(i, i), mat.kn, 1e-5);
            EXPECT_NEAR(k(i, 6 - i), -mat.kn, 1e-5);
            EXPECT_NEAR(k(i + 1, i + 1), 0, 1e-9);
            EXPECT_NEAR(k(i + 2, i + 2), 0, 1e-9);
        }
    }
}

TEST(ContactState, ParticleSpeedUsesWorldArm) {
    ChParticle particle;
    particle.SetRot(QuatFromAngleZ(CH_PI / 2));
    particle.SetAngVelLocal(2 * VECT_Z);
    ChContactable& item = particle;
    RigidState trial(item);
    EXPECT_NEAR((item.GetContactPointSpeed(VECT_X, trial.x, trial.w) + 2 * VECT_X).Length(), 0, 1e-12);
    trial.x.segment(3, 4) = QUNIT.eigen();
    EXPECT_NEAR((item.GetContactPointSpeed(VECT_X, trial.x, trial.w) - 2 * VECT_Y).Length(), 0, 1e-12);
}

#ifdef CHRONO_FEA
// The interpolated support is at x=0.09. Its swept surface is at x=-0.01,
// giving a penetration of 0.01 against a wall through x=0.
ChCollisionInfo SweptContact() {
    ChCollisionInfo hit;
    hit.vpA = VNULL;
    hit.vpB = -0.01 * VECT_X;
    hit.vN = VECT_X;
    hit.distance = -0.01;
    hit.eff_radius = 0.1;
    return hit;
}

void CheckSweptContact(ChContactable& proxy, std::vector<ChVariables*> nodes) {
    ChSystemSMC sys;
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.UseMaterialProperties(false);
    sys.SetContactStiff(true);
    ChBody wall;
    ChContactMaterialCompositeSMC mat;
    mat.kn = 1000;
    ChContactSMC contact(sys.GetContactContainer().get(), &wall, &proxy, SweptContact(), mat);
    const auto& k = *contact.GetJacobianK();
    EXPECT_TRUE(k.allFinite());
    EXPECT_TRUE(contact.GetJacobianR()->allFinite());
    ASSERT_EQ(k.rows(), 6 + proxy.GetContactableNumCoordsVelLevel());
    EXPECT_NEAR(k(0, 0), mat.kn, 1e-7);
    auto block = contact.GetJacobianKRM();
    ASSERT_EQ(block->GetNumVariables(), 1 + nodes.size());
    RigidState a(wall);
    ChState x(proxy.GetContactableNumCoordsPosLevel(), nullptr);
    ChStateDelta w(proxy.GetContactableNumCoordsVelLevel(), nullptr);
    proxy.ContactableGetStateBlockPosLevel(x);
    proxy.ContactableGetStateBlockVelLevel(w);
    ChVectorDynamic<> q(k.rows());
    q.setConstant(99);
    contact.CalculateQ(a.x, a.w, x, w, mat, q);
    EXPECT_NEAR(q(0), -10, 1e-11);
    double total = 0, derivative = 0;
    int offset = 6;
    for (unsigned int i = 0; i < nodes.size(); i++) {
        EXPECT_EQ(block->GetVariable(i + 1), nodes[i]);
        total += q(offset);
        derivative += k(offset, 0);
        offset += nodes[i]->GetDOF();
    }
    EXPECT_NEAR(total, 10, 1e-11);
    EXPECT_NEAR(derivative, -mat.kn, 1e-7);
}

TEST(ContactState, SweptAncfSurfacesUseOnlyRegisteredTranslations) {
    using namespace fea;
    auto a = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(0.09, -1, 0));
    auto b = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(0.09, 1, 0));
    auto c = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(0.09, 0, 1));
    ChNodeFEAxyzD center(0.09 * VECT_X);
    ChContactNodeXYZ sphere(&center);
    ChContactSegmentXYZ edge(a, b);
    ChContactTriangleXYZ face(a, b, c);
    for (ChContactable* item : std::vector<ChContactable*>{&sphere, &edge, &face}) {
        int n = item->GetContactableNumCoordsPosLevel();
        ChState x(n + 3, nullptr), moved(n + 3, nullptr);
        ChStateDelta dw(n + 3, nullptr);
        x.setConstant(2);
        moved.setConstant(99);
        dw.setConstant(1);
        item->ContactableIncrementState(x, dw, moved);
        EXPECT_TRUE(moved.head(n).isConstant(3));
        EXPECT_TRUE(moved.tail(3).isConstant(99));
    }
    CheckSweptContact(sphere, {&center.Variables()});
    CheckSweptContact(edge, {&a->Variables(), &b->Variables()});
    CheckSweptContact(face, {&a->Variables(), &b->Variables(), &c->Variables()});
}

TEST(ContactState, RotationalNodeAndSegmentStates) {
    using namespace fea;
    auto a = chrono_types::make_shared<ChNodeFEAxyzrot>();
    auto b = chrono_types::make_shared<ChNodeFEAxyzrot>();
    a->SetPos(ChVector3d(0.09, -1, 0));
    b->SetPos(ChVector3d(0.09, 1, 0));
    a->SetRot(QuatFromAngleX(0.5));
    a->SetAngVelLocal(3 * VECT_X);
    b->SetPosDt(2 * VECT_Y);
    ChContactNodeXYZRot sphere(a.get());
    RigidState trial(sphere);
    EXPECT_TRUE(trial.x.segment(3, 4).isApprox(a->GetRot().eigen()));
    EXPECT_TRUE(trial.w.segment(3, 3).isApprox(a->GetAngVelLocal().eigen()));
    ChContactSegmentXYZRot segment(a, b);
    ChState x(14, nullptr);
    ChStateDelta w(12, nullptr);
    segment.ContactableGetStateBlockPosLevel(x);
    segment.ContactableGetStateBlockVelLevel(w);
    EXPECT_NEAR((segment.GetContactPoint(VNULL, x) - 0.09 * VECT_X).Length(), 0, 1e-12);
    EXPECT_NEAR((segment.GetContactPointSpeed(VNULL, x, w) - VECT_Y).Length(), 0, 1e-12);
    CheckSweptContact(segment, {&a->Variables(), &b->Variables()});
    a->SetPos(0.09 * VECT_X);
    CheckSweptContact(sphere, {&a->Variables()});
}

class WitnessLaw : public ChSystemSMC::ChContactForceTorqueSMC {
  public:
    ChWrenchd CalculateForceTorque(const ChSystemSMC&,
                                   const ChVector3d&,
                                   const ChVector3d& p1,
                                   const ChVector3d& p2,
                                   const ChVector3d&,
                                   const ChVector3d&,
                                   const ChContactMaterialCompositeSMC&,
                                   double, double, double, double, ChContactable*, ChContactable*) const override {
        return {p1.x() * VECT_X, p2.y() > 0 ? VECT_Z : VNULL};
    }
};

TEST(ContactState, CustomLawReceivesTrialPointsAndDoesNotCarryTorque) {
    using namespace fea;
    ChSystemSMC sys;
    sys.SetContactForceTorqueAlgorithm(chrono_types::make_unique<WitnessLaw>());
    sys.SetContactStiff(true);
    ChBody wall;
    auto a = chrono_types::make_shared<ChNodeFEAxyzrot>();
    auto b = chrono_types::make_shared<ChNodeFEAxyzrot>();
    auto c = chrono_types::make_shared<ChNodeFEAxyzrot>();
    a->SetPos(ChVector3d(0.09, -1, -1));
    b->SetPos(ChVector3d(0.09, 1, -1));
    c->SetPos(ChVector3d(0.09, 0, 1));
    ChContactTriangleXYZRot face(a, b, c);
    ChContactMaterialCompositeSMC mat;
    ChContactSMC contact(sys.GetContactContainer().get(), &wall, &face, SweptContact(), mat);
    const auto& k = *contact.GetJacobianK();
    EXPECT_NEAR(k(0, 0), 1, 1e-9);
    RigidState sa(wall);
    ChState x(21, nullptr);
    ChStateDelta w(18, nullptr);
    face.ContactableGetStateBlockPosLevel(x);
    face.ContactableGetStateBlockVelLevel(w);
    ChVectorDynamic<> q(24);
    x(1) += 1e-3;
    contact.CalculateQ(sa.x, sa.w, x, w, mat, q);
    EXPECT_NEAR(q(11) + q(17) + q(23), 1, 1e-12);
    face.ContactableGetStateBlockPosLevel(x);
    contact.CalculateQ(sa.x, sa.w, x, w, mat, q);
    EXPECT_TRUE(q.isZero());
}

    #ifdef CH_TEST_PERI
TEST(ContactState, PeridynamicsPacksOneTranslationForEachCopy) {
    peridynamics::ChNodePeri node;
    node.SetPos(0.09 * VECT_X);
    peridynamics::ChNodePeri copy(node);
    for (auto current : {&node, &copy}) {
        ChVectorDynamic<> q = ChVectorDynamic<>::Constant(6, 99);
        ChState x(3, nullptr);
        current->ContactableGetStateBlockPosLevel(x);
        current->ContactComputeQ(VECT_X, VECT_Z, VNULL, x, q, 0);
        EXPECT_TRUE(q.tail(3).isConstant(99));
        CheckSweptContact(*current, {&current->Variables()});
    }
}
    #endif
#endif

}  // namespace
