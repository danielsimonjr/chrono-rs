#!/usr/bin/env bash
# Usage: modal-cms-system.sh BUILD OUT [--links]. The item lists of ChCmsAssembly (Chrono::Modal) and the
# reduced assembly stepped in a ChSystemNSC with boundary bodies.
# The scene: a boundary body b1, a fixed boundary body, a boundary mesh with one node nB, an internal
# Euler beam of 4 elements from b1 to nB, an internal body b3 fixed to the beam, a fixed internal
# body, a disabled internal link, a disabled boundary link and a load container with a body force on
# b3. Rows, each matrix as rows, columns, then the entries by rows:
#   1,op, counts after the list operation op (see Counts);
#   2,0,boundary,fixed,mass,inertia,pos,rot: a body (boundary bodies, then internal bodies);
#   2,1,boundary,pos,rot,mass,inertia: a mesh node (boundary meshes, then internal meshes);
#   2,2,node a,node b,K,R,M: a beam element, nodes as indices in the list of bodies then nodes;
#   2,3,boundary,active,item 1,item 2,Cq: a link, Cq with 12 columns (item 1, then item 2);
#   3,M,K,R,Cq: GetSubassemblyMatrices;
#   4,settings, F0, x0, eigenvalues, eigenvectors, frequencies, the reduced model (Psi, M, K, R);
#   5,step,time,state x,state v,modal accelerations,floating frame, after each DoStepDynamics;
#   6,fill,Md,err: IntLoadLumpedMass_Md with c = 0.7 into Md filled with `fill`, err from 0.5;
#   7,state x,state v,modal accelerations: after ForceToRest;
#   8,step,L: the multipliers of the active internal links after each step, recovered by
#     IntStateScatterReactions in the reduced state (IntStateGatherReactions of each link);
#   9,x_new,x,Dv: IntStateGetIncrement from the state of step 39 to that of step 40;
#   10,before,after: SupportsCheckpoint before and after the reduction;
#   11,v_loc,J: ComputeQuadraticVelocityJacobian(v_loc) at step 40, v_loc the corotated velocities;
#   12,lu,Psi,M,K,R: the reduction with SetModalSolver(ChSolverSparseLU) and the same modes
#     (lu: GetModalSolver is a ChSolverSparseLU).
# With --links OUT/modal-cms-links.csv: rows 2, 4 and 5 of the scene with active boundary links in place of the disabled one,
# a ChLinkMotionImposed from b1 to the fixed body and a ChLinkMateGeneric z, rx from the node nB to b1, both with initial
# violations, one of them above the recovery speed of 0.6 m/s in the first steps; and
#   13,link,x,y,z,rx,ry,rz,frame 1,frame 2,imposed,laws: the constrained movements of a boundary link, its frames in the
#     axes of the bodies, and the laws of the position and of the angles (Cardan XYZ) of an imposed motion: six times the
#     kind (0 constant, 1 ramp, 2 sine) and four parameters;
#   14,step,L,C: the multipliers (ChCmsAssembly::IntStateGatherReactions) and the violations (GetConstraintViolation) of
#     the boundary links after each step.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono_core and Chrono_modal shared build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/main.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include "chrono/core/ChMatrix.h"
// The steps of the reduction and the reduced model are private members.
#define private public
#define protected public
#include "chrono_modal/ChCmsAssembly.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotionImposed.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#undef private
#undef protected

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::modal;

std::ofstream out;
std::ostream* sink = &out;  // where emit writes

template <class M>
void emit(const M& m) {
    const Eigen::MatrixXd d = m;
    *sink << ',' << d.rows() << ',' << d.cols();
    for (int i = 0; i < d.rows(); i++)
        for (int j = 0; j < d.cols(); j++)
            *sink << ',' << d(i, j);
}
void emit(const ChSparseMatrix& m) { emit(Eigen::MatrixXd(m)); }
void emit(const ChVector3d& v) { emit(v.eigen()); }
void emit(const ChQuaternion<>& q) { emit(q.eigen()); }
void emit(const ChMatrix33<>& m) { emit(Eigen::Matrix3d(m)); }

std::shared_ptr<ChBeamSectionEulerAdvancedGeneric> MakeSection() {
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvancedGeneric>();
    section->SetAxialRigidity(5.03e6);
    section->SetTorsionRigidityX(6.047e5);
    section->SetBendingRigidityY(33.08);
    section->SetBendingRigidityZ(566.6);
    section->SetMassPerUnitLength(0.2019);
    section->SetInertiaJxxPerUnitLength(2.28e-5);
    section->SetArtificialJyyJzzFactor(1.0 / 500.0);
    section->SetRayleighDampingAlpha(0);
    section->SetRayleighDampingBeta(0.002);
    return section;
}

std::shared_ptr<ChBody> MakeBody(double mass, const ChVector3d& pos, const ChQuaternion<>& rot) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(mass);
    body->SetInertiaXX(ChVector3d(0.01, 0.02, 0.015) * mass);
    body->SetInertiaXY(ChVector3d(0.001, -0.002, 0.0005) * mass);
    body->SetPos(pos);
    body->SetRot(rot);
    return body;
}

struct Scene {
    std::unique_ptr<ChSystemNSC> sys;
    std::shared_ptr<ChCmsAssembly> a;
    std::shared_ptr<ChBody> b1, bfix, b3, bifix;
    std::shared_ptr<ChMesh> interior, boundary;
    std::shared_ptr<ChNodeFEAxyzrot> nB;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
    std::shared_ptr<ChLinkMateFix> fix1, fix3, off, bound;
    std::shared_ptr<ChLoadContainer> loads;
};

bool with_links = false;

// Counts of the assembly, after Setup, then the sizes of the item lists.
void Counts(int op, ChCmsAssembly& a) {
    a.Setup();
    out << 1 << ',' << op;
    for (unsigned int n : std::vector<unsigned int>
         {a.GetNumBodiesInternal(), a.GetNumLinksInternal(), a.GetNumMeshesInternal(), a.GetNumOtherPhysicsItemsInternal(), a.GetNumCoordinatesPosInternal(),
          a.GetNumCoordinatesVelInternal(), a.GetNumConstraintsInternal(), a.GetNumConstraintsBilateralInternal(), a.GetNumConstraintsUnilateralInternal(),
          a.GetNumBodiesBoundary(), a.GetNumLinksBoundary(), a.GetNumMeshesBoundary(), a.GetNumOtherPhysicsItemsBoundary(), a.GetNumCoordinatesPosBoundary(),
          a.GetNumCoordinatesVelBoundary(), a.GetNumConstraintsBoundary(), a.GetNumConstraintsBilateralBoundary(), a.GetNumConstraintsUnilateralBoundary(),
          a.GetNumCoordsPosLevel(), a.GetNumCoordsVelLevel(), a.GetNumConstraints(), a.GetNumConstraintsBilateral(), a.GetNumConstraintsUnilateral(),
          (unsigned int)a.GetNumCoordinatesModal()})
        out << ',' << n;
    for (size_t n : {a.GetBodies().size(), a.GetLinks().size(), a.GetMeshes().size(), a.GetOtherPhysicsItems().size(), a.GetBodiesInternal().size(),
                     a.GetLinksInternal().size(), a.GetMeshesInternal().size(), a.GetOtherPhysicsItemsInternal().size()})
        out << ',' << n;
    out << '\n';
}

Scene Build() {
    Scene s;
    s.sys = std::make_unique<ChSystemNSC>();
    s.sys->SetGravitationalAcceleration(ChVector3d(0.3, -9.81, 0.5));
    s.a = chrono_types::make_shared<ChCmsAssembly>();
    s.sys->Add(s.a);
    s.b1 = MakeBody(1.5, ChVector3d(0, 0, 0), QuatFromAngleZ(0.1));
    s.bfix = MakeBody(2.0, ChVector3d(0.5, -1, 0), QUNIT);
    s.bfix->SetFixed(true);
    s.b3 = MakeBody(0.4, ChVector3d(0.5, 0.12, 0.01), QuatFromAngleX(0.2));
    s.bifix = MakeBody(0.3, ChVector3d(0.2, 0.3, 0), QUNIT);
    s.bifix->SetFixed(true);
    s.interior = chrono_types::make_shared<ChMesh>();
    s.boundary = chrono_types::make_shared<ChMesh>();
    s.interior->SetAutomaticGravity(false);
    s.boundary->SetAutomaticGravity(false);
    s.nB = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(1, 0.1, 0), QUNIT));
    s.nB->SetMass(0.05);
    s.boundary->AddNode(s.nB);
    auto n0 = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(0, 0, 0), QUNIT));
    n0->SetMass(0);
    n0->GetInertia().setZero();
    s.interior->AddNode(n0);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(s.interior, MakeSection(), 4, n0, s.nB, VECT_Y);
    // The builder adds the end node nB to the internal mesh too: keep it in the boundary mesh only.
    s.interior->vnodes.erase(std::remove(s.interior->vnodes.begin(), s.interior->vnodes.end(), s.nB), s.interior->vnodes.end());
    for (auto& node : s.interior->GetNodes())
        s.nodes.push_back(std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node));
    s.fix1 = chrono_types::make_shared<ChLinkMateFix>();
    s.fix1->Initialize(n0, s.b1);
    s.fix3 = chrono_types::make_shared<ChLinkMateFix>();
    s.fix3->Initialize(s.nodes[2], s.b3);
    s.off = chrono_types::make_shared<ChLinkMateFix>();
    s.off->Initialize(s.nodes[1], s.b3);
    s.off->SetDisabled(true);
    s.bound = chrono_types::make_shared<ChLinkMateFix>();
    s.bound->Initialize(s.b1, s.bfix);
    s.bound->SetDisabled(true);
    s.loads = chrono_types::make_shared<ChLoadContainer>();
    s.loads->Add(chrono_types::make_shared<ChLoadBodyForce>(s.b3, ChVector3d(0.8, -0.3, 0.5), false, VNULL, true));
    s.a->AddBody(s.b1);
    s.a->AddBody(s.bfix);
    s.a->AddMesh(s.boundary);
    s.a->AddLink(s.bound);
    if (with_links) {
        // Violations of 5e-4 m (0.25 m/s in a step of 2e-3 s), 3e-3 m (1.5 m/s) and small angles.
        auto drive = chrono_types::make_shared<ChLinkMotionImposed>();
        auto position = chrono_types::make_shared<ChFunctionPositionXYZFunctions>();
        position->SetFunctionX(chrono_types::make_shared<ChFunctionSine>(0.01, 2.0));
        position->SetFunctionY(chrono_types::make_shared<ChFunctionRamp>(0, -0.05));
        drive->SetPositionFunction(position);
        auto angles = chrono_types::make_shared<ChFunctionRotationABCFunctions>();
        angles->SetFunctionAngleC(chrono_types::make_shared<ChFunctionRamp>(0, 0.4));
        drive->SetRotationFunction(angles);
        const ChQuaterniond tilt = QuatFromAngleX(0.4);
        const ChFrame<> at(ChVector3d(0.1, 0.2, -0.1), tilt);
        drive->Initialize(s.b1, s.bfix, false, at, ChFrame<>(at.GetPos() + ChVector3d(5e-4, 0, 3e-3), tilt * QuatFromAngleX(1e-4)));
        s.a->AddLink(drive);
        auto rest = chrono_types::make_shared<ChLinkMateGeneric>(false, false, true, true, false, false);
        rest->Initialize(s.nB, s.b1, false, ChFrame<>(s.nB->GetPos(), tilt), ChFrame<>(s.nB->GetPos(), tilt * QuatFromAngleX(2e-4)));
        s.a->AddLink(rest);
    }
    s.a->AddInternalBody(s.b3);
    s.a->AddInternalBody(s.bifix);
    s.a->AddInternalMesh(s.interior);
    s.a->AddInternalLink(s.fix1);
    s.a->AddInternalLink(s.fix3);
    s.a->AddInternalLink(s.off);
    s.a->AddInternalOtherPhysicsItem(s.loads);
    return s;
}

// The list operations of the item lists, each followed by the counts.
void ListOperations() {
    Scene s = Build();
    ChCmsAssembly& a = *s.a;
    Counts(0, a);
    a.RemoveInternalBody(s.b3);
    Counts(1, a);
    a.RemoveInternalLink(s.fix3);
    Counts(2, a);
    a.AddInternal(s.b3);
    a.AddInternal(s.fix3);
    Counts(3, a);
    a.RemoveInternal(s.loads);
    Counts(4, a);
    a.AddInternal(s.loads);
    a.RemoveInternalMesh(s.interior);
    Counts(5, a);
    a.AddInternal(s.interior);
    a.RemoveInternal(s.off);
    Counts(6, a);
    a.RemoveAllInternalBodies();
    Counts(7, a);
    a.RemoveAllInternalLinks();
    Counts(8, a);
    a.RemoveAllInternalMeshes();
    Counts(9, a);
    a.RemoveAllInternalOtherPhysicsItems();
    Counts(10, a);
    a.Clear();
    Counts(11, a);
}

void Items(Scene& s) {
    std::vector<ChBodyFrame*> frames;
    for (const auto& list : {s.a->bodylist, s.a->m_internal_bodies})
        for (auto& body : list) {
            frames.push_back(body.get());
            out << "2,0," << (list == s.a->bodylist) << ',' << body->IsFixed() << ',' << body->GetMass();
            emit(body->GetInertia());
            emit(body->GetPos());
            emit(body->GetRot());
            out << '\n';
        }
    for (const auto& list : {s.a->meshlist, s.a->m_internal_meshes})
        for (auto& mesh : list)
            for (auto& n : mesh->GetNodes()) {
                auto node = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(n);
                frames.push_back(node.get());
                out << "2,1," << (list == s.a->meshlist);
                emit(node->GetPos());
                emit(node->GetRot());
                out << ',' << node->GetMass();
                emit(node->GetInertia());
                out << '\n';
            }
    auto index = [&](ChBodyFrame* f) { return std::find(frames.begin(), frames.end(), f) - frames.begin(); };
    for (auto& e : s.interior->GetElements()) {
        auto beam = std::dynamic_pointer_cast<ChElementBeamEuler>(e);
        out << "2,2," << index(beam->GetNodeA().get()) << ',' << index(beam->GetNodeB().get());
        ChMatrixDynamic<> H(12, 12);
        for (auto f : {std::array<double, 3>{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}) {
            beam->ComputeKRMmatricesGlobal(H, f[0], f[1], f[2]);
            emit(H);
        }
        out << '\n';
    }
    for (const auto& list : {s.a->linklist, s.a->m_internal_links})
        for (auto& l : list) {
            auto link = std::dynamic_pointer_cast<ChLinkMateGeneric>(l);
            link->Update(0, UpdateFlags::UPDATE_ALL);
            out << "2,3," << (list == s.a->linklist) << ',' << link->IsActive() << ',' << index(link->GetBody1()) << ',' << index(link->GetBody2());
            const unsigned int n = link->GetLinkMask().GetNumConstraints();
            ChMatrixDynamic<> cq(n, 12);
            for (unsigned int i = 0; i < n; i++) {
                cq.block(i, 0, 1, 6) = link->GetLinkMask().GetConstraint(i).Get_Cq_a();
                cq.block(i, 6, 1, 6) = link->GetLinkMask().GetConstraint(i).Get_Cq_b();
            }
            emit(cq);
            out << '\n';
        }
}

// The active boundary links: their law and frames.
void Links(ChCmsAssembly& a) {
    int k = 0;
    for (auto& l : a.linklist) {
        auto link = std::dynamic_pointer_cast<ChLinkMateGeneric>(l);
        if (link->IsActive()) {
            out << "13," << k;
            for (bool on : {link->IsConstrainedX(), link->IsConstrainedY(), link->IsConstrainedZ(), link->IsConstrainedRx(), link->IsConstrainedRy(), link->IsConstrainedRz()})
                out << ',' << on;
            for (const auto& f : {link->GetFrame1Rel(), link->GetFrame2Rel()}) {
                emit(f.GetPos());
                emit(f.GetRot());
            }
            const bool imposed = std::dynamic_pointer_cast<ChLinkMotionImposed>(l) != nullptr;
            out << ',' << imposed << (imposed ? ",2,0.01,2,0,0,1,0,-0.05,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,0.4,0,0" : "");
            out << '\n';
        }
        ++k;
    }
}

std::ostringstream extra;
ChMatrixDynamic<std::complex<double>> saved_eigvect;
ChVectorDynamic<std::complex<double>> saved_eigvals;
ChVectorDynamic<double> saved_freq;

void Run() {
    Scene s = Build();
    ChCmsAssembly& a = *s.a;
    a.SetInternalNodesUpdate(true);
    s.sys->Setup();
    s.sys->Update(UpdateFlags::UPDATE_ALL);
    const bool checkpoint_before = a.SupportsCheckpoint();
    extra << std::setprecision(17);
    Items(s);
    if (with_links)
        Links(a);
    ChSparseMatrix K, R, M, Cq;
    a.GetSubassemblyMatrices(&K, &R, &M, &Cq);
    out << 3;
    emit(M);
    emit(K);
    emit(R);
    emit(Cq);
    out << '\n';
    // DoModalReduction(M, K, Cq, modal, damping), step by step, printing the modes.
    const int num_modes = 4;
    auto solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
    solver->SetTolerance(1e-10);
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal(num_modes, 0, true, false, solver);
    ChCmsDampingRayleigh damping(0.01, 2e-4);
    a.InitializeItems();
    a.Setup();
    a.Update(a.ChTime, UpdateFlags::UPDATE_ALL);
    a.Initialize();
    for (auto& mesh : a.meshlist)
        mesh->SetAutomaticGravity(false);
    for (auto& mesh : a.m_internal_meshes)
        mesh->SetAutomaticGravity(false);
    out << 4 << ',' << num_modes << ',' << damping.m_alpha << ',' << damping.m_beta;
    emit(s.sys->GetGravitationalAcceleration());
    emit(a.m_floating_frame_F0.GetPos());
    emit(a.m_floating_frame_F0.GetRot());
    emit(a.m_full_state_x0);
    a.ComputeLocalFullKMCqMatrices(M, K, Cq);
    a.PartitionLocalSystemMatrices();
    a.ComputeModesExternalData(a.m_M_II_loc, a.m_K_II_loc, a.m_Cq_II_loc, modal);
    emit(a.m_modal_eigvals.real());
    emit(a.m_modal_eigvect.real());
    emit(a.m_modal_freq);
    saved_eigvect = a.m_modal_eigvect;
    saved_eigvals = a.m_modal_eigvals;
    saved_freq = a.m_modal_freq;
    a.FlagModelAsReduced();
    a.SetupModalData(a.m_modal_eigvect.cols());
    a.UpdateTransformationMatrix();
    a.ApplyModeAccelerationTransformation(damping);
    a.ComputeProjectionMatrix();
    a.ComputeInertiaInvariants();
    a.ComputeModalKRMmatricesGlobal();
    emit(a.m_Psi);
    emit(a.m_M_red);
    emit(a.m_K_red);
    emit(a.m_R_red);
    out << '\n';
    // Initial velocities of the boundary items, then the time steps.
    s.b1->SetPosDt(ChVector3d(0.2, 0.1, -0.05));
    s.b1->SetAngVelLocal(ChVector3d(0.3, -0.5, 1.2));
    s.nB->SetPosDt(ChVector3d(0.2, 0.1, -0.05) + ChVector3d(0.3, -0.5, 1.2).Cross(s.nB->GetPos()));
    s.nB->SetAngVelLocal(ChVector3d(0.31, -0.48, 1.19));
    s.sys->SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    s.sys->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    s.sys->Setup();
    s.sys->Update(UpdateFlags::UPDATE_ALL);
    const unsigned int nb = a.m_num_coords_vel_boundary / 6, nm = a.m_num_coords_modal;
    ChState x39(7 * nb + nm, nullptr);
    for (int step = 0; step <= 40; step++) {
        if (step > 0)
            s.sys->DoStepDynamics(2e-3);
        ChState x(7 * nb + nm, nullptr);
        ChStateDelta v(6 * nb + nm, nullptr);
        double t;
        a.IntStateGather(0, x, 0, v, t);
        out << 5 << ',' << step << ',' << s.sys->GetChTime();
        emit(x);
        emit(v);
        emit(a.m_modal_q_dtdt);
        const auto& F = a.m_floating_frame_F;
        emit(F.GetPos());
        emit(F.GetRot());
        out << '\n';
        if (step > 0 && with_links) {
            ChVectorDynamic<> L(a.GetNumConstraints());
            L.setZero();
            a.IntStateGatherReactions(0, L);
            extra << 14 << ',' << step;
            ChVectorDynamic<> boundary = L.head(a.m_num_constr_boundary);
            sink = &extra;
            emit(boundary);
            for (auto& link : a.linklist)
                if (link->IsActive())
                    emit(link->GetConstraintViolation());
            sink = &out;
            extra << '\n';
        }
        if (step > 0) {
            extra << 8 << ',' << step;
            for (auto& link : a.m_internal_links) {
                if (!link->IsActive())
                    continue;
                ChVectorDynamic<> L(link->GetNumConstraints());
                link->IntStateGatherReactions(0, L);
                for (int i = 0; i < L.size(); i++)
                    extra << ',' << L(i);
            }
            extra << '\n';
        }
        if (step == 39)
            x39 = x;
        if (step == 40) {
            ChStateDelta Dv(6 * nb + nm, nullptr);
            Dv.setZero(6 * nb + nm, nullptr);
            a.IntStateGetIncrement(0, x, x39, 0, Dv);
            ChVectorDynamic<> xn = x, xo = x39, dv = Dv;
            sink = &extra;
            extra << 9;
            emit(xn);
            emit(xo);
            emit(dv);
            extra << '\n';
            ChVectorDynamic<> vv = v;
            ChVectorDynamic<> v_loc = a.TransformAbsToCorotational(vv);
            extra << 11;
            emit(v_loc);
            emit(a.ComputeQuadraticVelocityJacobian(v_loc));
            extra << '\n';
            sink = &out;
        }
    }
    // Lumped mass of the reduced assembly, scaled by c = 0.7, into a zero vector and into one
    // that already holds 0.25 per entry, with err starting at 0.5; then ForceToRest.
    const unsigned int nv = 6 * nb + nm;
    for (double fill : {0.0, 0.25}) {
        ChVectorDynamic<> Md = ChVectorDynamic<>::Constant(nv, fill);
        double err = 0.5;
        a.IntLoadLumpedMass_Md(a.GetOffset_w(), Md, err, 0.7);
        out << 6 << ',' << fill;
        emit(Md);
        out << ',' << err << '\n';
    }
    a.ForceToRest();
    ChState x(7 * nb + nm, nullptr);
    ChStateDelta v(nv, nullptr);
    double t;
    a.IntStateGather(0, x, 0, v, t);
    out << 7;
    emit(x);
    emit(v);
    emit(a.m_modal_q_dtdt);
    out << '\n';
    out << extra.str();
    out << 10 << ',' << checkpoint_before << ',' << a.SupportsCheckpoint() << '\n';
}

// The same reduction with the sparse LU solver of K_IIc and the modes of Run.
void RunLu() {
    Scene s = Build();
    ChCmsAssembly& a = *s.a;
    a.SetInternalNodesUpdate(true);
    a.SetModalSolver(chrono_types::make_shared<ChSolverSparseLU>());
    s.sys->Setup();
    s.sys->Update(UpdateFlags::UPDATE_ALL);
    ChCmsDampingRayleigh damping(0.01, 2e-4);
    a.InitializeItems();
    a.Setup();
    a.Update(a.ChTime, UpdateFlags::UPDATE_ALL);
    a.Initialize();
    for (auto& mesh : a.meshlist)
        mesh->SetAutomaticGravity(false);
    for (auto& mesh : a.m_internal_meshes)
        mesh->SetAutomaticGravity(false);
    ChSparseMatrix K, R, M, Cq;
    a.GetSubassemblyMatrices(&K, &R, &M, &Cq);
    a.ComputeLocalFullKMCqMatrices(M, K, Cq);
    a.PartitionLocalSystemMatrices();
    a.m_modal_eigvect = saved_eigvect;
    a.m_modal_eigvals = saved_eigvals;
    a.m_modal_freq = saved_freq;
    a.FlagModelAsReduced();
    a.SetupModalData(a.m_modal_eigvect.cols());
    a.UpdateTransformationMatrix();
    a.ApplyModeAccelerationTransformation(damping);
    a.ComputeProjectionMatrix();
    a.ComputeInertiaInvariants();
    a.ComputeModalKRMmatricesGlobal();
    out << 12 << ',' << (std::dynamic_pointer_cast<ChSolverSparseLU>(a.GetModalSolver()) != nullptr);
    emit(a.m_Psi);
    emit(a.m_M_red);
    emit(a.m_K_red);
    emit(a.m_R_red);
    out << '\n';
}

int main(int argc, char** argv) {
    out.open(argv[1]);
    out << std::setprecision(17);
    if (argc > 2) {
        with_links = true;
        Run();
        return 0;
    }
    ListOperations();
    Run();
    RunLu();
}
CPP
read -ra flags <<< "${CHRONO_MODAL_CXXFLAGS:--O1 -DNDEBUG}"
"${CXX:-$compiler}" -std=c++17 "${flags[@]}" -g0 -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$out/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_modal -lChrono_core -o "$out/modal-cms-system"
if [ "${3:-}" = "--links" ]; then
    "$out/modal-cms-system" "$out/all.csv" links > "$out/messages.txt"
    grep -E '^(2|4|5|13|14),' "$out/all.csv" > "$out/modal-cms-links.csv"
else
    "$out/modal-cms-system" "$out/modal-cms-system.csv" > "$out/messages.txt"
fi
