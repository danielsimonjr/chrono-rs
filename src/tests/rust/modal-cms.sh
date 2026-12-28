#!/usr/bin/env bash
# Usage: modal-cms.sh BUILD OUT. Component mode synthesis by ChCmsAssembly (Chrono::Modal) on
# ten models: one 5-element part of the slewing beam with the Craig-Bampton and the Herting
# reduction and each damping model, a free floating beam with an internal body fixed to it (internal
# constraints, gravity, a body load and the static correction mode) and a Reissner shell clamped on
# one edge, then the static correction mode with the Herting basis (floating beam, shell) and with
# the two boundary nodes of the beam part. The steps of DoModalReduction(M, K, Cq, ...) are run one by one, as the template in
# ChCmsAssembly.h does, to print the eigenvectors before the reduction transforms them.
# Row "model": id, settings, inputs (F0, x0, M, K, R, Cq, the modes) and the reduced model.
# Row "state": id, state, reduced state, then the floating frame, the local deformations, the forces,
# the tangent matrices and the full state of the internal items, after ChCmsAssembly::Update.
# Each matrix is printed as rows, columns, then the entries by rows.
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
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChMaterialShellReissner.h"
#include "chrono/solver/ChGeneralizedEigenSolver.h"
#undef private
#undef protected

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::modal;

// The table; Chrono writes its messages to the standard output.
std::ofstream out;

template <class M>
void emit(const M& m) {
    const Eigen::MatrixXd d = m;
    out << ',' << d.rows() << ',' << d.cols();
    for (int i = 0; i < d.rows(); i++)
        for (int j = 0; j < d.cols(); j++)
            out << ',' << d(i, j);
}
void emit(const ChSparseMatrix& m) { emit(Eigen::MatrixXd(m)); }
void emit(const ChVector3d& v) { emit(v.eigen()); }
void emit(const ChQuaternion<>& q) { emit(q.eigen()); }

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
    section->SetRayleighDampingBeta(0.005);
    return section;
}

std::shared_ptr<ChMesh> MakeMesh() {
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    return mesh;
}

std::shared_ptr<ChNodeFEAxyzrot> MakeNode(const ChVector3d& p) {
    auto node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p, QUNIT));
    node->SetMass(0);
    node->GetInertia().setZero();
    return node;
}

struct Model {
    int kind;
    std::unique_ptr<ChSystemNSC> sys;
    std::shared_ptr<ChCmsAssembly> part;
    std::shared_ptr<ChLoadBodyForce> load;
    std::shared_ptr<ChBody> body;
};

// Kind 0: slewing beam part, 5 Euler elements from (0, 0, 0) to (1, 0, 0), both end nodes on the
// boundary. Kind 1: free floating beam with one boundary node, 4 internal elements and an internal
// body fixed to the last node, gravity and a body load. Kind 2: Reissner shell of 2 x 2 elements,
// clamped edge nodes on the boundary.
Model Build(int kind) {
    Model m;
    m.kind = kind;
    m.sys = std::make_unique<ChSystemNSC>();
    m.part = chrono_types::make_shared<ChCmsAssembly>();
    m.sys->Add(m.part);
    auto interior = MakeMesh();
    auto boundary = MakeMesh();
    m.part->AddInternalMesh(interior);
    m.part->AddMesh(boundary);
    if (kind == 0) {
        m.sys->SetGravitationalAcceleration(VNULL);
        auto first = MakeNode(ChVector3d(0, 0, 0));
        auto last = MakeNode(ChVector3d(1, 0, 0));
        boundary->AddNode(first);
        boundary->AddNode(last);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(interior, MakeSection(), 5, first, last, VECT_Y);
    } else if (kind == 1) {
        m.sys->SetGravitationalAcceleration(ChVector3d(0.5, -9.81, 1.2));
        auto first = MakeNode(ChVector3d(0, 0, 0));
        boundary->AddNode(first);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(interior, MakeSection(), 4, first, ChVector3d(2, 0.3, -0.1), VECT_Y);
        auto tip = builder.GetLastBeamNodes().back();
        m.body = chrono_types::make_shared<ChBody>();
        m.body->SetPos(ChVector3d(2.1, 0.32, -0.1));
        m.body->SetRot(QuatFromAngleZ(0.3));
        m.body->SetMass(0.7);
        m.body->SetInertiaXX(ChVector3d(0.01, 0.02, 0.015));
        m.body->SetInertiaXY(ChVector3d(0.001, -0.002, 0.0005));
        m.part->AddInternalBody(m.body);
        auto link = chrono_types::make_shared<ChLinkMateFix>();
        link->Initialize(tip, m.body, ChFrame<>(ChVector3d(2, 0.3, -0.1), QUNIT));
        m.part->AddInternalLink(link);
        auto loads = chrono_types::make_shared<ChLoadContainer>();
        m.load = chrono_types::make_shared<ChLoadBodyForce>(m.body, ChVector3d(3, -1, 2), false, ChVector3d(0.1, 0.05, 0), true);
        loads->Add(m.load);
        m.part->AddInternalOtherPhysicsItem(loads);
    } else {
        m.sys->SetGravitationalAcceleration(VNULL);
        auto material = chrono_types::make_shared<ChMaterialShellReissnerIsothropic>(7800, 2.1e9, 0.3);
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> nodes;
        for (int j = 0; j < 3; j++)
            for (int i = 0; i < 3; i++) {
                auto node = MakeNode(ChVector3d(0.5 * i, 0.4 * j, 0.05 * i * j));
                nodes.push_back(node);
                (i == 0 ? boundary : interior)->AddNode(node);
            }
        for (int j = 0; j < 2; j++)
            for (int i = 0; i < 2; i++) {
                auto element = chrono_types::make_shared<ChElementShellReissner4>();
                element->SetNodes(nodes[3 * j + i], nodes[3 * j + i + 1], nodes[3 * j + i + 4], nodes[3 * j + i + 3]);
                element->AddLayer(0.01, 0, material);
                interior->AddElement(element);
            }
    }
    m.sys->Setup();
    m.sys->Update(UpdateFlags::UPDATE_ALL);
    return m;
}

// The body of the template DoModalReduction(full_M, full_K, full_Cq, modal_solver, damping_model),
// printing the inputs and the modes.
template <class Solver>
ChVectorDynamic<> Reduce(ChCmsAssembly& a, ChSparseMatrix& M, ChSparseMatrix& K, ChSparseMatrix& Cq, const ChModalAnalysisUndamped<Solver>& modal, const ChCmsDamping& damping) {
    a.InitializeItems();
    a.Setup();
    a.Update(a.ChTime, UpdateFlags::UPDATE_ALL);
    a.Initialize();
    if (a.m_modal_automatic_gravity) {
        for (auto& mesh : a.meshlist)
            mesh->SetAutomaticGravity(false);
        for (auto& mesh : a.m_internal_meshes)
            mesh->SetAutomaticGravity(false);
    }
    emit(a.m_floating_frame_F0.GetPos());
    emit(a.m_floating_frame_F0.GetRot());
    emit(a.m_full_state_x0);
    a.ComputeLocalFullKMCqMatrices(M, K, Cq);
    a.PartitionLocalSystemMatrices();
    if (a.m_modal_reduction_type == ChCmsAssembly::ReductionType::HERTING)
        a.ComputeModesExternalData(a.m_full_M_loc, a.m_full_K_loc, a.m_full_Cq_loc, modal);
    else
        a.ComputeModesExternalData(a.m_M_II_loc, a.m_K_II_loc, a.m_Cq_II_loc, modal);
    emit(a.m_modal_eigvals.real());
    emit(a.m_modal_eigvect.real());
    emit(a.m_modal_freq);
    auto frequencies = a.GetUndampedFrequencies();  // Cleared by ApplyModeAccelerationTransformation.
    a.FlagModelAsReduced();
    a.SetupModalData(a.m_modal_eigvect.cols());
    a.UpdateTransformationMatrix();
    a.ApplyModeAccelerationTransformation(damping);
    a.ComputeProjectionMatrix();
    a.ComputeInertiaInvariants();
    a.ComputeModalKRMmatricesGlobal();
    return frequencies;
}

void Outputs(ChCmsAssembly& a) {
    emit(a.m_Psi);
    emit(a.m_M_red);
    emit(a.m_K_red);
    emit(a.m_R_red);
    emit(a.m_Q_0);
    emit(a.m_P_perp_0);
    for (auto& N : a.m_N_red)
        emit(N);
    emit(a.m_C_red);
    emit(a.m_modal_M);
    emit(a.m_modal_K);
    emit(a.m_modal_R);
}

// One reduced state: a rigid motion of the boundary items from the initial configuration, a small
// elastic part and modal coordinates, then the update of the assembly and its outputs.
void State(int id, int state, Model& m) {
    ChCmsAssembly& a = *m.part;
    const unsigned int nb = a.m_num_coords_vel_boundary / 6, nm = a.m_num_coords_modal;
    ChState x(7 * nb + nm, nullptr);
    ChStateDelta v(6 * nb + nm, nullptr);
    x.setZero(7 * nb + nm, nullptr);
    v.setZero(6 * nb + nm, nullptr);
    // The Newton iteration of the floating frame uses the rigid-body modes of the current configuration
    // as its Jacobian. Their rotation rows differ from the derivative of the rotations of the boundary
    // nodes by the angle of those rotations, and the shell has large rotational entries in its reduced
    // mass (the static modes of the clamped edge carry the plate): the iteration then diverges for any
    // rotation of the boundary or for modal displacements, which rotate the frame. The shell states
    // translate the boundary and have modal velocities only.
    const double angle = state == 0 || m.kind == 2 ? 0.0 : (state == 1 ? 0.7 : 2.5);
    const ChQuaternion<> rot = QuatFromAngleAxis(angle, ChVector3d(0.3, -0.2, 0.9).GetNormalized());
    const ChVector3d shift = state == 0 ? VNULL : ChVector3d(0.5, -0.2, 0.1) * (m.kind == 2 ? 0.02 * state : 1.0);
    const ChVector3d spin = state == 0 ? VNULL : ChVector3d(0.2, -0.4, 1.1) * state;
    const ChVector3d drift = state == 0 ? VNULL : ChVector3d(0.1, 0, -0.05);
    for (unsigned int i = 0; i < nb; i++) {
        ChVector3d p0(a.m_full_state_x0.segment(7 * i, 3));
        ChQuaternion<> q0(a.m_full_state_x0.segment(7 * i + 3, 4));
        ChVector3d p = shift + rot.Rotate(p0);
        ChQuaternion<> q = rot * q0;
        ChVector3d w = spin;
        if (state > 0 && i == 0) {
            p += ChVector3d(1e-3, -2e-3, 5e-4);
            if (m.kind != 2) {
                q = q * QuatFromAngleX(0.01);
                w += ChVector3d(0.02, 0.01, -0.03);
            }
        }
        x.segment(7 * i, 3) = p.eigen();
        x.segment(7 * i + 3, 4) = q.eigen();
        v.segment(6 * i, 3) = (drift + spin.Cross(p)).eigen();
        v.segment(6 * i + 3, 3) = q.RotateBack(w).eigen();
    }
    for (unsigned int k = 0; k < nm; k++) {
        const double sign = (k % 2) ? -1.0 : 1.0;
        x(7 * nb + k) = state == 0 || m.kind == 2 ? 0.0 : 1e-3 * (k + 1) * sign / state;
        v(6 * nb + k) = state == 0 ? 0.0 : 1e-2 * sign / (k + 1);
    }
    a.IntStateScatter(0, x, 0, v, 0.0, UpdateFlags::UPDATE_ALL);
    a.Update(0.0, UpdateFlags::UPDATE_ALL);
    out << id << ',' << state;
    emit(x);
    emit(v);
    const auto& F = a.m_floating_frame_F;
    emit(F.GetPos());
    emit(F.GetRot());
    emit(F.GetPosDt());
    emit(F.GetAngVelLocal());
    emit(a.m_res_CF);
    ChVectorDynamic<> u, e, edt;
    a.GetLocalDeformations(u, e, edt);
    emit(u);
    emit(e);
    emit(edt);
    ChVectorDynamic<> g = a.ComputeQuadraticVelocityTerms(a.TransformAbsToCorotational(v));
    emit(g);
    ChVectorDynamic<> R = ChVectorDynamic<>::Zero(6 * nb + nm);
    a.IntLoadResidual_F(0, R, 1.0);
    emit(R);
    ChVectorDynamic<> applied = ChVectorDynamic<>::Zero(a.m_num_coords_vel_internal);
    if (m.load)
        applied.segment(m.body->GetOffset_w() - a.offset_w - a.m_num_coords_vel_boundary, 6) = m.load->GetQ();
    emit(applied);
    emit(a.m_full_forces_internal);
    a.ComputeModalKRMmatricesGlobal(1.0, 1.0, 1.0);
    emit(a.m_Psi);
    emit(a.m_M_red);
    emit(a.m_K_red);
    emit(a.m_modal_M);
    emit(a.m_modal_K);
    emit(a.m_modal_R);
    if (!a.m_internal_nodes_update)
        a.UpdateInternalState(UpdateFlags::UPDATE_ALL);
    emit(a.m_full_state_x);
    std::vector<double> speeds;
    for (auto& body : a.m_internal_bodies)
        for (const auto& s : {body->GetPosDt(), body->GetAngVelLocal()})
            speeds.insert(speeds.end(), {s.x(), s.y(), s.z()});
    for (auto& mesh : a.m_internal_meshes)
        for (auto& node : mesh->GetNodes())
            if (auto n = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node))
                for (const auto& s : {n->GetPosDt(), n->GetAngVelLocal()})
                    speeds.insert(speeds.end(), {s.x(), s.y(), s.z()});
    emit(Eigen::Map<Eigen::VectorXd>(speeds.data(), speeds.size()));
    out << '\n';
}

// Damping: 0 none, 1 Rayleigh, 2 factors of the modes, 3 factors and Rayleigh for the boundary,
// 4 reduction of the full damping matrix of the assembly, 5 reduction of a given full matrix,
// 6 given reduced matrix.
void Run(int id, int kind, bool herting, int num_modes, int damping, double alpha, double beta, std::vector<double> factors, bool correction) {
    Model m = Build(kind);
    ChCmsAssembly& a = *m.part;
    a.SetReductionType(herting ? ChCmsAssembly::ReductionType::HERTING : ChCmsAssembly::ReductionType::CRAIG_BAMPTON);
    a.SetInternalNodesUpdate(correction || kind == 1);
    a.SetUseStaticCorrection(correction);
    a.SetModalAutomaticGravity(kind == 1);
    ChSparseMatrix K, R, M, Cq;
    a.GetSubassemblyMatrices(&K, &R, &M, &Cq);
    const int n = M.rows();
    ChSparseMatrix custom(n, n);
    for (int i = 0; i < n; i++) {
        custom.coeffRef(i, i) = 0.02 + 0.001 * i;
        if (i + 1 < n) {
            custom.coeffRef(i, i + 1) = -0.004;
            custom.coeffRef(i + 1, i) = -0.004;
        }
    }
    const int nr = a.GetNumCoordinatesVelBoundary() + num_modes + (correction ? 1 : 0);
    ChSparseMatrix reduced(nr, nr);
    for (int i = 0; i < nr; i++)
        reduced.coeffRef(i, i) = 0.1 + 0.01 * i;
    std::unique_ptr<ChCmsDamping> model;
    ChVectorDynamic<> z = Eigen::Map<Eigen::VectorXd>(factors.data(), factors.size());
    switch (damping) {
        case 0: model = std::make_unique<ChCmsDampingNone>(); break;
        case 1: model = std::make_unique<ChCmsDampingRayleigh>(alpha, beta); break;
        case 2: model = std::make_unique<ChCmsDampingFactorRmm>(z); break;
        case 3: model = std::make_unique<ChCmsDampingFactorRayleigh>(z, alpha, beta); break;
        case 4: model = std::make_unique<ChCmsDampingReductionR>(a); break;
        case 5: model = std::make_unique<ChCmsDampingReductionR>(custom); break;
        default: model = std::make_unique<ChCmsDampingCustom>(reduced); break;
    }
    auto solver = chrono_types::make_shared<ChGeneralizedEigenSolverKrylovSchur>();
    solver->SetTolerance(1e-10);
    ChModalAnalysisUndamped<ChGeneralizedEigenSolverKrylovSchur> modal(num_modes, 0, true, false, solver);
    out << id << ',' << kind << ',' << herting << ',' << num_modes << ',' << damping << ',' << alpha << ',' << beta << ',' << correction;
    emit(z);
    emit(m.sys->GetGravitationalAcceleration());
    out << ',' << a.GetNumCoordinatesVelBoundary() / 6 << ',' << a.GetNumCoordinatesVelInternal() / 6 << ',' << a.GetNumConstraintsBoundary() << ','
              << a.GetNumConstraintsInternal();
    emit(M);
    emit(K);
    emit(R);
    emit(Cq);
    emit(custom);
    emit(reduced);
    ChVectorDynamic<> frequencies;
    if (id == 94 || id == 95) {
        // Exercise the public entry point and retry on the same constrained assembly.
        a.m_internal_meshes.front()->SetAutomaticGravity(true);
        ChSparseMatrix wrong(n + 1, n + 1);
        bool rejected = false;
        try {
            if (id == 94)
                a.DoModalReduction(M, K, Cq, modal, ChCmsDampingReductionR(wrong));
            else
                a.DoModalReduction(M, K, Cq, modal, ChCmsDampingCustom(wrong));
        } catch (const std::invalid_argument&) {
            rejected = true;
        }
        if (!rejected || a.m_is_model_reduced || !a.m_internal_meshes.front()->GetAutomaticGravity())
            throw std::runtime_error("Damping error left the assembly partially reduced");
        a.DoModalReduction(M, K, Cq, modal, *model);
        if (!a.m_is_model_reduced || a.m_internal_meshes.front()->GetAutomaticGravity())
            throw std::runtime_error("Damping retry did not complete reduction");
    } else {
        frequencies = Reduce(a, M, K, Cq, modal, *model);
    }
    if (id >= 90) {
        auto check = [id](bool ok, const char* message) {
            if (!ok)
                throw std::runtime_error("CMS regression " + std::to_string(id) + " " + message);
        };
        check(a.m_R_red.rows() == nr && a.m_R_red.cols() == nr && a.m_R_red.allFinite(), "damping dimensions");
        const int boundary = a.GetNumCoordinatesVelBoundary();
        if (damping == 2 || damping == 3) {
            check(frequencies.size() == num_modes, "dynamic frequencies");
            ChMatrixDynamic<> expected = ChMatrixDynamic<>::Zero(nr, nr);
            if (damping == 3)
                expected.topLeftCorner(boundary, boundary) = alpha * a.m_M_red.topLeftCorner(boundary, boundary)
                                                            + beta * a.m_K_red.topLeftCorner(boundary, boundary);
            for (int i = 0; i < num_modes && !factors.empty(); ++i) {
                double ratio = factors[std::min(static_cast<size_t>(i), factors.size() - 1)];
                expected(boundary + i, boundary + i) = 2 * CH_2PI * frequencies(i) * ratio;
            }
            check(a.m_R_red.isApprox(expected, 1e-11), "dynamic factors or static correction");
        } else {
            check(a.GetNumConstraintsInternal() > 0 && a.m_Psi.rows() > n, "constrained control");
            const ChMatrixDynamic<> original = a.m_Psi;
            const ChMatrixDynamic<> full(damping == 4 ? R : custom);
            auto check_projection = [&]() {
                ChMatrixDynamic<> V = a.m_Psi.topRows(n);
                if (damping == 4) {
                    // The assembly's damping acts on absolute translations and local rotations.
                    const auto& rotation = a.m_floating_frame_F0.GetRotMat();
                    for (int i = 0; i < n; i += 6)
                        V.middleRows(i, 3) = (rotation * V.middleRows(i, 3)).eval();
                    const auto local = a.m_Psi.topRows(n);
                    check(!a.m_R_red.isApprox(local.transpose() * full * local, 1e-6), "anisotropic rotated control");
                }
                const ChMatrixDynamic<> expected = V.transpose() * full * V;
                check(a.m_R_red.isApprox(expected, 1e-10), "velocity projection");
                check(a.m_R_red.isApprox(a.m_R_red.transpose(), 1e-10), "symmetry");
                ChVectorDynamic<> q = ChVectorDynamic<>::LinSpaced(nr, -1., 2.);
                ChVectorDynamic<> v = V * q;
                const double work = v.dot(full * v);
                check(std::abs(q.dot(a.m_R_red * q) - work) <= 1e-10 * std::max(1., std::abs(work)), "dissipation");
                return expected;
            };
            const auto expected = check_projection();
            auto changed = original;
            changed.bottomRows(changed.rows() - n).setConstant(1234.);
            ChMatrixDynamic<> actual;
            model->ComputeR(a, a.m_M_red, a.m_K_red, changed, actual);
            check(actual.isApprox(expected, 1e-10) && a.m_Psi == original, "multiplier rows");
            ChSparseMatrix wrong(n + 1, n + 1);
            bool rejected = false;
            try {
                ChCmsDampingReductionR(wrong).ComputeR(a, a.m_M_red, a.m_K_red, original, actual);
            } catch (const std::invalid_argument&) {
                rejected = true;
            }
            check(rejected, "custom damping dimensions");

            model.reset();  // The reduction must own the full damping needed for future loads.
            for (double start : {0.1, -0.5}) {
                const ChMatrixDynamic<> previous = a.m_R_red;
                a.m_full_forces_internal = ChVectorDynamic<>::LinSpaced(a.GetNumCoordinatesVelInternal(), start, 1.3);
                a.UpdateStaticCorrectionMode();
                check(!previous.rightCols(1).isApprox(a.m_R_red.rightCols(1)), "static damping must change");
                check(previous.topLeftCorner(nr - 1, nr - 1) == a.m_R_red.topLeftCorner(nr - 1, nr - 1), "unchanged dynamic modes");
                check_projection();
            }
        }

        // Isolate the lumping contract with known diagonal and signed couplings.
        a.m_modal_M.setIdentity(nr, nr);
        for (double coupling : {0., 0.25}) {
            a.m_modal_M(0, 1) = a.m_modal_M(1, 0) = coupling;
            a.m_modal_M(1, 2) = a.m_modal_M(2, 1) = -0.5 * coupling;
            for (double fill : {0., 0.25}) {
                ChVectorDynamic<> md = ChVectorDynamic<>::Constant(nr + 5, fill);
                md(1) = -17;
                md(nr + 4) = 53;
                ChVectorDynamic<> expected = md;
                expected.segment(3, nr).array() += 0.7;
                double err = 0.5;
                a.IntLoadLumpedMass_Md(3, md, err, 0.7);
                check(md == expected && err == 0.5 + 0.5 * coupling, "lumped diagonal or error accumulation");
            }
        }
        return;
    }
    out << ',' << a.m_scaling_factor_CqI;
    Outputs(a);
    out << '\n';
    for (int state = 0; state < 3; state++)
        State(id, state, m);
}

int main(int argc, char** argv) {
    out.open(argv[1]);
    out << std::setprecision(17);
    if (argc == 3) {
        const int test = std::stoi(argv[2]);
        if (test == 90) Run(90, 0, false, 4, 2, 0, 0, {}, false);
        if (test == 91) Run(91, 0, false, 4, 3, 0.05, 2e-4, {}, false);
        if (test == 92) Run(92, 0, false, 4, 2, 0, 0, {0.02}, true);
        if (test == 93) Run(93, 0, false, 4, 3, 0.05, 2e-4, {0.02}, true);
        if (test == 94) Run(94, 1, false, 6, 5, 0, 0, {}, true);
        if (test == 95) Run(95, 1, false, 6, 4, 0, 0, {}, true);
        if (test == 96) Run(96, 0, false, 4, 2, 0, 0, {0.01, 0.02, 0.03, 0.04, 0.99}, true);
        if (test == 97) Run(97, 0, false, 4, 3, 0.05, 2e-4, {0.01, 0.02}, false);
        return 0;
    }
    Run(0, 0, false, 6, 1, 0, 0.005, {}, false);
    Run(1, 0, true, 10, 3, 0.05, 2e-4, {0.01, 0.02, 0.03}, false);
    Run(2, 0, false, 4, 2, 0, 0, {0.01, 0.02, 0.03, 0.04, 0.05, 0.06}, false);
    Run(3, 0, false, 5, 4, 0, 0, {}, false);
    Run(4, 0, true, 8, 6, 0, 0, {}, false);
    Run(5, 1, false, 6, 1, 0.1, 1e-4, {}, true);
    Run(6, 2, false, 6, 5, 0, 0, {}, false);
    // The static correction mode with the Herting basis and with several boundary items.
    Run(7, 1, true, 8, 1, 0.1, 1e-4, {}, true);
    Run(8, 0, false, 4, 1, 0, 0.005, {}, true);
    Run(9, 2, true, 8, 0, 0, 0, {}, true);
}
CPP
read -ra flags <<< "${CHRONO_MODAL_CXXFLAGS:--O1 -DNDEBUG}"
"${CXX:-$compiler}" -std=c++17 "${flags[@]}" -g0 -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$out/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_modal -lChrono_core -o "$out/modal-cms"
"$out/modal-cms" "$out/modal-cms.csv" > "$out/messages.txt"
# Run edge cases independently so the original ten model rows stay reproducible.
for id in {90..97}; do
    "$out/modal-cms" "$out/regression.tmp" "$id" >> "$out/messages.txt"
done
