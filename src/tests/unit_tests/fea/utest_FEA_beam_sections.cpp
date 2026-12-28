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
#include "chrono/assets/ChVisualShapeFEA.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementBeamIGA.h"
#include "chrono/fea/ChElementBeamTaperedTimoshenkoFPM.h"
#include "chrono/fea/ChMesh.h"

using namespace chrono;
using namespace chrono::fea;

namespace {

using Node = std::shared_ptr<ChNodeFEAxyzrot>;

ChQuaterniond Turn(ChVector3d v) {
    ChQuaterniond rotation;
    rotation.SetFromRotVec(v);
    return rotation;
}

void Near(const ChVector3d& actual, const ChVector3d& expected, double tol = 1e-11) {
    EXPECT_NEAR((actual - expected).Length(), 0., tol) << actual << " vs " << expected;
}

template <class Beam>
void CheckStrain(Beam& beam, double eta, ChVector3d expected) {
    ChVector3d first(1, 2, 3);
    ChVector3d second(-7, 8, -9);
    beam.EvaluateSectionStrain(eta, first);
    static_cast<ChElementBeam&>(beam).EvaluateSectionStrain(eta, second);
    Near(first, expected);
    Near(second, expected);
}

struct EndNodes {
    ChMesh mesh;
    Node a = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFramed(VNULL));
    Node b = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFramed(VECT_X));

    template <class Beam>
    void Attach(std::shared_ptr<Beam> beam) {
        mesh.AddNode(a);
        mesh.AddNode(b);
        beam->SetNodes(a, b);
        mesh.AddElement(beam);
        mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        beam->Update();
    }
};

struct Euler : EndNodes {
    std::shared_ptr<ChElementBeamEuler> beam = chrono_types::make_shared<ChElementBeamEuler>();
    std::shared_ptr<ChBeamSectionEulerAdvanced> section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();

    explicit Euler(bool offset = false) {
        section->SetAsRectangularSection(0.04, 0.025);
        section->SetDensity(1000);
        section->SetYoungModulus(2e7);
        section->SetShearModulus(8e6);
        if (offset) {
            section->SetSectionRotation(0.37);
            section->SetCentroid(0.004, -0.007);
            section->SetShearCenter(-0.01, 0.003);
        }
        beam->SetSection(section);
        Attach(beam);
    }
};

TEST(BeamSections, EulerExtensionAndBending) {
    Euler e;
    for (double eta : {-1., 0.25, 1.})
        CheckStrain(*e.beam, eta, VNULL);
    e.b->SetPos(1.001 * VECT_X);
    e.beam->Update();
    for (double eta : {-1., 0.25, 1.})
        CheckStrain(*e.beam, eta, 0.001 * VECT_X);
    e.b->SetPos(VECT_X);
    for (auto axis : {VECT_Y, VECT_Z}) {
        e.a->SetRot(Turn(-0.01 * axis));
        e.b->SetRot(Turn(0.01 * axis));
        e.beam->Update();
        for (double eta : {-1., 0.25, 1.})
            CheckStrain(*e.beam, eta, 0.02 * axis);
    }
}

TEST(BeamSections, EulerPrincipalAxesAndOffsets) {
    Euler e(true);
    e.b->SetPos({1.001, -.004, .002});
    e.b->SetRot(Turn({.03, .04, -.06}));
    for (bool fixed_axes : {false, true}) {
        e.beam->SetDisableCorotate(fixed_axes);
        e.beam->Update();
        for (double eta : {-1., 0.25, 1.}) {
            ChVector3d f, m;
            e.beam->EvaluateSectionForceTorque(eta, f, m);
            ChVector3d center(0., 0.004, -0.007);
            auto principal = QuatFromAngleX(0.37).RotateBack(m - Vcross(center, f));
            CheckStrain(*e.beam, eta, {f.x() / e.section->GetAxialRigidity(), principal.y() / e.section->GetBendingRigidityY(),
                                       principal.z() / e.section->GetBendingRigidityZ()});
            ChVector3d f2, m2;
            e.beam->EvaluateSectionForceTorque(eta, f2, m2);
            Near(f2, f);
            Near(m2, m);
        }
    }
}

TEST(BeamSections, EulerRestLengthAffectsForcesAndStiffnessOnly) {
    Euler e;
    const double ea = e.section->GetAxialRigidity();
    const double mass = e.beam->GetMass();
    ChElementBeam& base = *e.beam;
    for (double length : {1.02, 1.02, .98, 1.}) {
        base.SetRestLength(length);
        EXPECT_NEAR(e.beam->GetMass(), length * mass, 1e-12);
        auto force = [&](double x) {
            e.b->SetPos(x * VECT_X);
            e.beam->Update();
            ChVectorDynamic<> loads(12);
            e.beam->ComputeInternalForces(loads);
            EXPECT_NEAR(loads(0), -loads(6), 1e-10);
            return loads(0);
        };
        const double step = 1e-6;
        const double tangent = (force(1. + step) - force(1. - step)) / (2 * step);
        const double expected = ea * (1. / length - 1.);
        EXPECT_NEAR(force(1.), expected, 1e-9);
        ChMatrixDynamic<> stiffness(12, 12);
        e.beam->ComputeKRMmatricesGlobal(stiffness, 1., 0., 0.);
        EXPECT_NEAR(stiffness(6, 6), tangent, 1e-8 * ea);
        for (double eta : {-1., 0.25, 1.}) {
            ChVector3d f, m, translation, rotation;
            e.beam->EvaluateSectionForceTorque(eta, f, m);
            Near(f, expected * VECT_X, 1e-9);
            CheckStrain(*e.beam, eta, expected / ea * VECT_X);
            e.beam->EvaluateSectionDisplacement(eta, translation, rotation);
            Near(translation, VNULL);
        }
        Near(e.a->GetX0().GetPos(), VNULL);
        Near(e.b->GetX0().GetPos(), VECT_X);
    }
}

template <class Beam>
void CheckTapered(const std::shared_ptr<Beam>& beam) {
    EndNodes e;
    e.Attach(beam);
    for (double eta : {-1., 0.25, 1.}) {
        for (auto pair : {std::make_pair(ChVector3d(0., 0.01, 0.), VNULL), std::make_pair(VNULL, 0.04 * VECT_X),
                          std::make_pair(ChVector3d(0.02, 0.01, -0.02), ChVector3d(0.01, 0.03, -0.05))}) {
            e.b->SetPos(VECT_X + pair.first);
            e.b->SetRot(Turn(pair.second));
            beam->Update();
            ChVector3d translation, rotation;
            beam->EvaluateSectionStrain(eta, translation, rotation);
            CheckStrain(*beam, eta, {translation.x(), rotation.y(), rotation.z()});
        }
    }
}

TEST(BeamSections, TaperedAxialBendingAdapter) {
    auto section = chrono_types::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGeneric>();
    auto end = [](double scale) {
        return chrono_types::make_shared<ChBeamSectionTimoshenkoAdvancedGeneric>(4000. * scale, 10., 15., 20., 1200., 1050., DampingCoefficients(),
                                                                                0., 0., 0., 0., 0., 2., .025, .04);
    };
    section->SetSectionA(end(1.));
    section->SetSectionB(end(0.75));
    section->SetLength(1.);
    auto beam = chrono_types::make_shared<ChElementBeamTaperedTimoshenko>();
    beam->SetTaperedSection(section);
    CheckTapered(beam);
}

TEST(BeamSections, CoupledTaperedAxialBendingAdapter) {
    auto section = chrono_types::make_shared<ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM>();
    auto end = [](double scale) {
        auto e = chrono_types::make_shared<ChBeamSectionTimoshenkoAdvancedGenericFPM>();
        ChMatrix66d k = ChMatrix66d::Zero();
        k.diagonal() << 4000. * scale, 1200., 1050., 10., 15., 20.;
        k(0, 4) = k(4, 0) = 0.5;
        e->SetStiffnessMatrixFPM(k);
        e->SetMassMatrixFPM(2., .025, .04, .003, .02, -.03);
        return e;
    };
    section->SetSectionA(end(1.));
    section->SetSectionB(end(0.75));
    section->SetLength(1.);
    auto beam = chrono_types::make_shared<ChElementBeamTaperedTimoshenkoFPM>();
    beam->SetTaperedSection(section);
    CheckTapered(beam);
}

struct Span {
    ChMesh mesh;
    std::vector<Node> nodes;
    std::shared_ptr<ChElementBeamIGA> beam = chrono_types::make_shared<ChElementBeamIGA>();
    std::shared_ptr<ChBeamSectionCosserat> section;

    explicit Span(bool curved = false, bool plastic = false) {
        for (int i = 0; i < 4; ++i) {
            double s = i / 3.;
            ChVector3d p(s, curved ? 0.08 * s * s : 0., curved ? -0.05 * s : 0.);
            auto q = curved ? Turn({0.07 * s, -0.15 * s * s, 0.12 * s}) : QUNIT;
            nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFramed(p, q)));
            mesh.AddNode(nodes.back());
        }
        beam->SetNodesGenericOrder(nodes, {0, 1, 2, 2, 4, 5, 6, 7}, 3);
        beam->SetIntegrationPoints(4, 4);
        auto stiffness = chrono_types::make_shared<ChElasticityCosseratGeneric>();
        stiffness->Ematrix().setZero();
        for (int i = 0; i < 6; ++i)
            stiffness->Ematrix()(i, i) = 64 + 32 * i;
        auto mass = chrono_types::make_shared<ChInertiaCosseratMassref>(7, -.04, .1, -.56, .35, .09);
        section = chrono_types::make_shared<ChBeamSectionCosserat>(mass, stiffness);
        if (plastic)
            section->SetPlasticity(chrono_types::make_shared<ChPlasticityCosseratLumped>());
        beam->SetSection(section);
        mesh.AddElement(beam);
        mesh.InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);
        beam->Update();
    }

    void Move() {
        for (int i = 0; i < 4; ++i) {
            const double s = i / 3.;
            nodes[i]->SetPos(nodes[i]->GetX0().GetPos() + ChVector3d(0.05 * s, 0.06, -0.08 * s * s));
            nodes[i]->SetRot(nodes[i]->GetX0().GetRot() * Turn({0.1, -0.05 * s, 0.07 * s}));
        }
        beam->Update();
    }
};

TEST(BeamSections, IgaFrameChangeInWorldAxes) {
    for (double eta : {-1., -0.35, 0.5, 1.}) {
        Span e(true);
        ChElementBeam& base = *e.beam;
        ChVector3d origin;
        ChQuaterniond initial;
        base.EvaluateSectionFrame(eta, origin, initial);
        ChVector3d displacement(1, 2, 3), rotation(4, 5, 6);
        base.EvaluateSectionDisplacement(eta, displacement, rotation);
        Near(displacement, VNULL);
        Near(rotation, VNULL);
        const ChVector3d shift(.12, -.45, .08);
        for (auto& node : e.nodes)
            node->SetPos(node->GetX0().GetPos() + shift);
        base.EvaluateSectionDisplacement(eta, displacement, rotation);
        Near(displacement, shift);
        Near(rotation, VNULL);
        auto turn = Turn({.23, .31, -.12});
        for (auto& node : e.nodes) {
            node->SetPos(turn.Rotate(node->GetX0().GetPos()) + shift);
            node->SetRot(turn * node->GetX0().GetRot());
        }
        CheckStrain(*e.beam, eta, VNULL);
        e.Move();
        ChVector3d point;
        ChQuaterniond current;
        base.EvaluateSectionFrame(eta, point, current);
        base.EvaluateSectionDisplacement(eta, displacement, rotation);
        Near(origin + displacement, point);
        EXPECT_NEAR(std::abs((Turn(rotation) * initial).Dot(current)), 1., 1e-12);
        ChVector3d d(-1, -2, -3), r(-4, -5, -6);
        e.beam->EvaluateSectionDisplacement(eta, d, r);
        Near(d, displacement);
        Near(r, rotation);
    }
}

TEST(BeamSections, IgaGaussPointsMatchIndependentStiffness) {
    Span e(true);
    e.Move();
    ChVectorDynamic<> before(24);
    e.beam->ComputeInternalForces(before);
    auto old_n = e.beam->GetStressN();
    auto old_m = e.beam->GetStressM();
    for (int i = 0; i < 4; ++i) {
        double eta = ChQuadrature::GetStaticTables()->Lroots[3][i];
        auto extension = e.beam->GetStrainE()[i];
        auto curvature = e.beam->GetStrainK()[i];
        CheckStrain(*e.beam, eta, {extension.x(), curvature.y(), curvature.z()});
        for (double sign : {-1., 1.}) {
            ChVector3d force(sign, 2 * sign, 3 * sign);
            ChVector3d moment(4 * sign, 5 * sign, 6 * sign);
            e.beam->EvaluateSectionForceTorque(eta, force, moment);
            Near(force, old_n[i]);
            Near(moment, old_m[i]);
            Near(force, {64 * extension.x(), 96 * extension.y(), 128 * extension.z()});
            Near(moment, {160 * curvature.x(), 192 * curvature.y(), 224 * curvature.z()});
        }
    }
    EXPECT_EQ(old_n, e.beam->GetStressN());
    EXPECT_EQ(old_m, e.beam->GetStressM());
    ChVectorDynamic<> after(24);
    e.beam->ComputeInternalForces(after);
    EXPECT_TRUE(before.isApprox(after, 1e-13));
}

TEST(BeamSections, IgaOffGridStrainAndAllSixResultants) {
    Span e;
    ChVector3d force(1, 2, 3), moment(4, 5, 6);
    e.beam->EvaluateSectionForceTorque(0.5, force, moment);
    Near(force, VNULL);
    Near(moment, VNULL);
    auto damping = chrono_types::make_shared<ChDampingCosseratLinear>();
    damping->SetDampingCoefficientsRe({1., 2., 3.});
    damping->SetDampingCoefficientsRk({3., 2., 1.});
    e.section->SetDamping(damping);
    constexpr double delta = 0.01;
    for (int j = 0; j < 6; ++j) {
        ChVector3d axis = j % 3 == 0 ? VECT_X : (j % 3 == 1 ? VECT_Y : VECT_Z);
        for (auto& node : e.nodes) {
            const auto p = node->GetX0().GetPos();
            node->SetPos(j < 3 ? p + p.x() * delta * axis : p);
            node->SetRot(j >= 3 ? Turn(p.x() * delta * axis) : QUNIT);
            node->SetPosDt(p.x() * VECT_X);
        }
        // No prior assembly. Use the section orientation to predict the shear of a rotating section.
        ChVector3d point;
        e.beam->EvaluateSectionPoint(0.5, point);
        auto extension = j < 3 ? delta * axis : Turn(point.x() * delta * axis).RotateBack(VECT_X) - VECT_X;
        auto curvature = j < 3 ? VNULL : delta * axis;
        e.beam->EvaluateSectionForceTorque(0.5, force, moment);
        Near(force, {64 * extension.x(), 96 * extension.y(), 128 * extension.z()});
        Near(moment, {160 * curvature.x(), 192 * curvature.y(), 224 * curvature.z()});
        CheckStrain(*e.beam, 0.5, {extension.x(), curvature.y(), curvature.z()});
    }
}

TEST(BeamSections, IgaDoesNotAdvancePlasticHistory) {
    Span e(false, true);
    ChVectorDynamic<> before(24), after(24);
    e.beam->ComputeInternalForces(before);
    ChVector3d f(1, 2, 3), m(4, 5, 6);
    EXPECT_THROW(e.beam->EvaluateSectionForceTorque(0.25, f, m), std::logic_error);
    Near(f, {1, 2, 3});
    Near(m, {4, 5, 6});
    e.beam->ComputeInternalForces(after);
    EXPECT_TRUE(before.isApprox(after, 1e-13));
}

TEST(BeamSections, RelaxedChordDoesNotCreatePreload) {
    Euler e;
    e.b->SetPos(1.1 * VECT_X);
    e.mesh.Relax();
    e.beam->Update();
    ChVectorDynamic<> f(12);
    e.beam->ComputeInternalForces(f);
    EXPECT_NEAR(f.norm(), 0, 1e-10);
    CheckStrain(*e.beam, 0, VNULL);
    e.beam->SetRestLength(1.);
    e.beam->ComputeInternalForces(f);
    EXPECT_NEAR(f(0), e.section->GetAxialRigidity() * 0.1, 1e-10);
    e.beam->SetRestLength(1.1);
    e.beam->ComputeInternalForces(f);
    EXPECT_NEAR(f.norm(), 0, 1e-10);
}

TEST(BeamSections, RestLengthDoesNotChangeGeometricInterpolation) {
    Euler e;
    e.beam->SetDisableCorotate(true);
    e.b->SetRot(QuatFromAngleZ(0.1));
    e.beam->Update();
    for (double span : {1., 1.02, 0.98}) {
        e.beam->SetRestLength(span);
        ChVector3d displacement, rotation, point;
        ChQuaterniond frame;
        e.beam->EvaluateSectionDisplacement(0, displacement, rotation);
        e.beam->EvaluateSectionFrame(0, point, frame);
        Near(displacement, -0.0125 * VECT_Y);
        Near(point, 0.5 * VECT_X - 0.0125 * VECT_Y);
        Near(rotation, -0.025 * VECT_Z);
        EXPECT_NEAR(std::abs(frame.Dot(QuatFromAngleZ(-0.025))), 1., 1e-12);
    }
}

TEST(BeamSections, PreloadedTangentFollowsEndForces) {
    for (bool moving : {true, false}) {
        for (bool offset : {false, true}) {
            Euler e(offset);
            e.beam->SetDisableCorotate(!moving);
            e.beam->SetRestLength(1.02);
            if (offset) {
                e.b->SetPos({1., 0.02, -0.015});
                e.b->SetRot(Turn({0.03, 0.04, 0.025}));
            }
            e.beam->Update();
            ChMatrixDynamic<> k(12, 12);
            e.beam->ComputeKRMmatricesGlobal(k, 1., 0., 0.);
            for (int j = 0; j < 12; ++j) {
                SCOPED_TRACE(::testing::Message() << "moving=" << moving << " offset=" << offset << " column=" << j);
                const auto node = j < 6 ? e.a : e.b;
                const auto p = node->GetPos();
                const auto q = node->GetRot();
                auto force = [&](double h) {
                    ChVector3d shift = VNULL;
                    shift[j % 3] = h;
                    if (j % 6 < 3)
                        node->SetPos(p + shift);
                    else
                        node->SetRot(q * Turn(shift));
                    e.beam->Update();
                    ChVectorDynamic<> f(12);
                    e.beam->ComputeInternalForces(f);
                    return f;
                };
                const double h = 1e-6;
                const auto plus = force(h);
                const auto minus = force(-h);
                force(0);
                // Force roundoff of order EA times machine epsilon divided by h.
                EXPECT_LT((k.col(j) + (plus - minus) / (2 * h)).norm(), 2e-5);
            }
        }
    }
}

TEST(BeamSections, IgaEquivalentQuaternionSignsGiveIdenticalRotations) {
    Span e;
    const auto start = QuatFromAngleX(0.4);
    const auto end = QuatFromAngleX(0.5);
    for (int i = 0; i < 4; ++i) {
        e.nodes[i]->GetX0ref().SetRot(i % 2 ? -start : start);
        e.nodes[i]->SetRot(i % 2 ? end : -end);
    }
    for (double eta : {-1., 0., 1.}) {
        ChVector3d translation, rotation, point;
        ChQuaterniond q;
        e.beam->EvaluateSectionFrame(eta, point, q);
        EXPECT_NEAR(std::abs(q.Dot(end)), 1., 1e-12);
        e.beam->EvaluateSectionDisplacement(eta, translation, rotation);
        Near(rotation, 0.1 * VECT_X);
    }
}

TEST(BeamSections, PlasticIgaRetainsGeometryDuringStressColoring) {
    Span e(false, true);
    auto visual = chrono_types::make_shared<ChVisualShapeFEA>();
    e.mesh.AddVisualShapeFEA(visual);
    auto shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(e.mesh.GetVisualShape(0));
    ASSERT_NE(shape, nullptr);
    const auto before = e.beam->GetStressN();
    using Type = ChVisualShapeFEA::DataType;
    for (auto type : {Type::ELEM_BEAM_MX, Type::ELEM_BEAM_MY, Type::ELEM_BEAM_MZ,
                      Type::ELEM_BEAM_TX, Type::ELEM_BEAM_TY, Type::ELEM_BEAM_TZ}) {
        visual->SetFEMdataType(type);
        EXPECT_NO_THROW(visual->Update(&e.mesh, ChFramed()));
        EXPECT_FALSE(shape->GetMesh()->GetCoordsVertices().empty());
        EXPECT_EQ(before, e.beam->GetStressN());
    }
}

}  // namespace
