#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-ffrf-body.sh BUILD OUT (shared Chrono_core)
# ChFfrfBody and ChFfrfHistoryWriter (ChFfrfBody.h, ChFfrfHistoryWriter.h) in a ChSystemSMC with the sparse LU solver and
# the EULER_IMPLICIT_LINEARIZED timestepper (1 ms steps, gravity (0.3, -9.81, 0.5)), for two reduced models written as
# component documents:
#   model 0, OUT/fea-ffrf-body-xyz.json: a block of 10 linear tetrahedra (ChFfrfReduction::Build, three xyz boundary
#     nodes, 4 fixed-interface modes and the gravity shapes) with Rayleigh damping 0.5 and 1e-4;
#   model 1, OUT/fea-ffrf-body-rot.json: six Euler beams (ChFfrfReduction::BuildWithRotations, both end nodes xyzrot,
#     3 modes and the gravity shapes) with modal damping 0.02.
# Headerless OUT/fea-ffrf-body.csv, one record per row, 17 significant digits: model,code,values. Codes:
#   0 Initialize arguments: frame (pos, quat), linear and angular velocity, modal coordinates, modal velocity
#   1 one row per step k = 0..20: k, time, state x, state v, the six mean-axis reactions
#   2..14 Evaluate(true) after Initialize: q, qd, z, conv, force, constraint, constraint_rate, R, B, Mz, mass, jac,
#     stiffness (matrices row-major after their rows and columns)
#   15 GetLocalSpeed, 16 evaluation statistics (requests, evaluations, tangents) after ResetEvaluationStatistics,
#   Evaluate(), Evaluate(), Evaluate(true), 17 GetFrame, 18 counts (GetNumCoordinatesModal, nq, positions, velocities,
#   constraints)
#   19 loads on the boundary nodes after step 20 (force; for xyzrot nodes also the torque in node axes),
#   20 IntLoadResidual_F and 21 IntLoadResidual_F_applied with the factor 0.7 on a vector of ones, 22 as code 1 for five
#   further steps with these loads
# OUT/fea-ffrf-body-history.txt: the ChFfrfHistoryWriter file of model 1, rows at steps 0, 10 and 20.
# OUT/fea-ffrf-body.txt: "label<TAB>what()" of each refused call.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-ffrf-body.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/body.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <string>
#include <vector>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfHistoryWriter.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;
using namespace chrono::fea;

static void Row(int model, int code, const std::vector<double>& v) {
    std::printf("%d,%d", model, code);
    for (double x : v)
        std::printf(",%.17g", x);
    std::printf("\n");
}
static std::vector<double> Flat(const ChMatrixDynamic<>& m, bool dims) {
    std::vector<double> v;
    if (dims)
        v = {double(m.rows()), double(m.cols())};
    for (int i = 0; i < m.rows(); ++i)
        for (int j = 0; j < m.cols(); ++j)
            v.push_back(m(i, j));
    return v;
}

ChFfrfReductionResult TetModel() {
    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChContinuumElastic>(2.1e5, 0.27, 7.8e-3);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    const int nx = 2, ny = 1, nz = 1;
    auto id = [&](int i, int j, int k) { return (k * (ny + 1) + j) * (nx + 1) + i; };
    for (int k = 0; k <= nz; ++k)
        for (int j = 0; j <= ny; ++j)
            for (int i = 0; i <= nx; ++i) {
                const int n = id(i, j, k);
                ChVector3d p(1.3 * i + 0.05 * std::sin(1.1 * n), 0.9 * j + 0.04 * std::cos(0.7 * n), 0.7 * k + 0.03 * std::sin(0.3 * n + 1));
                nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
                mesh->AddNode(nodes.back());
            }
    for (int i = 0; i < nx; ++i) {
        int c[8] = {id(i, 0, 0), id(i + 1, 0, 0), id(i + 1, 1, 0), id(i, 1, 0), id(i, 0, 1), id(i + 1, 0, 1), id(i + 1, 1, 1), id(i, 1, 1)};
        int t[5][4] = {{0, 1, 3, 4}, {1, 2, 3, 6}, {1, 4, 5, 6}, {3, 6, 7, 4}, {1, 3, 4, 6}};
        for (auto& q : t) {
            auto e = chrono_types::make_shared<ChElementTetraCorot_4>();
            e->SetNodes(nodes[c[q[0]]], nodes[c[q[1]]], nodes[c[q[2]]], nodes[c[q[3]]]);
            e->SetMaterial(material);
            mesh->AddElement(e);
        }
    }
    sys.Add(mesh);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    auto r = ChFfrfReduction::Build(*mesh, std::vector<std::shared_ptr<ChNodeFEAxyz>>{nodes[0], nodes[2], nodes[9]}, 4, true);
    ChFfrfReduction::SetRayleighDamping(r.model, 0.5, 1e-4);
    return r;
}

ChFfrfReductionResult BeamModel() {
    ChSystemNSC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
    section->SetAsRectangularSection(0.03, 0.02);
    section->SetYoungModulus(2e8);
    section->SetShearModulusFromPoisson(0.3);
    section->SetDensity(1000);
    ChBuilderBeamEuler builder;
    builder.BuildBeam(mesh, section, 6, ChVector3d(0, 0, 0), ChVector3d(1.2, 0.1, -0.05), ChVector3d(0, 1, 0.2));
    const auto& nodes = builder.GetLastBeamNodes();
    sys.Add(mesh);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
    auto r = ChFfrfReduction::BuildWithRotations(*mesh, {nodes.front(), nodes.back()}, 3, true);
    ChFfrfReduction::SetModalDamping(r.model, 0.02);
    return r;
}

// k, time, x, v and the reactions.
std::vector<double> State(ChSystem& sys, int k) {
    ChState x(sys.GetNumCoordsPosLevel(), &sys);
    ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys);
    ChVectorDynamic<> l(sys.GetNumConstraints());
    double t;
    sys.StateGather(x, v, t);
    sys.StateGatherReactions(l);
    std::vector<double> row = {double(k), t};
    for (int i = 0; i < x.size(); ++i)
        row.push_back(x[i]);
    for (int i = 0; i < v.size(); ++i)
        row.push_back(v[i]);
    for (int i = 0; i < l.size(); ++i)
        row.push_back(l[i]);
    return row;
}

int main() {
    std::ofstream txt(OUT_TXT);
    auto reject = [&](const std::string& label, const std::function<void()>& f) {
        try {
            f();
            txt << label << "\tok\n";
        } catch (const std::exception& e) {
            txt << label << '\t' << e.what() << '\n';
        }
    };
    const ChFfrfReductionResult models[2] = {TetModel(), BeamModel()};
    models[0].WriteFile(OUT_DIR "/fea-ffrf-body-xyz.json");
    models[1].WriteFile(OUT_DIR "/fea-ffrf-body-rot.json");
    for (int m = 0; m < 2; ++m) {
        // Every number of the run comes from the model as the document stores it.
        const auto model = ChFfrfReductionResult::ReadFile(m ? OUT_DIR "/fea-ffrf-body-rot.json" : OUT_DIR "/fea-ffrf-body-xyz.json").model;
        ChSystemSMC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0.3, -9.81, 0.5));
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        sys.SetMaxPenetrationRecoverySpeed(0.6);
        auto body = chrono_types::make_shared<ChFfrfBody>(model);
        sys.Add(body);
        const int nd = int(body->GetNumCoordinatesModal());
        ChFrame<> frame(ChVector3d(0.2, 0.5, -0.3), QuatFromAngleAxis(0.4, ChVector3d(0.2, 1, 0.3).GetNormalized()));
        ChVector3d lin(0.5, -0.2, 0.1), ang(0.3, -0.7, 1.1);
        ChVectorDynamic<> eta(nd), etad(nd);
        for (int k = 0; k < nd; ++k)
            eta[k] = 2e-4 * std::sin(1.7 * k + 0.3), etad[k] = 3e-3 * std::cos(0.8 * k + 0.1);
        std::vector<double> init;
        for (double x : {frame.GetPos().x(), frame.GetPos().y(), frame.GetPos().z(), frame.GetRot().e0(), frame.GetRot().e1(), frame.GetRot().e2(), frame.GetRot().e3(),
                         lin.x(), lin.y(), lin.z(), ang.x(), ang.y(), ang.z()})
            init.push_back(x);
        for (int k = 0; k < nd; ++k)
            init.push_back(eta[k]);
        for (int k = 0; k < nd; ++k)
            init.push_back(etad[k]);
        Row(m, 0, init);
        body->Initialize(frame, lin, ang, eta, etad);
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
        body->ResetEvaluationStatistics();
        body->Evaluate();
        body->Evaluate();
        const auto& e = body->Evaluate(true);
        const auto& s = body->GetEvaluationStatistics();
        Row(m, 2, Flat(e.q, false));
        Row(m, 3, Flat(e.qd, false));
        Row(m, 4, Flat(e.z, false));
        Row(m, 5, Flat(e.conv, false));
        Row(m, 6, Flat(e.force, false));
        Row(m, 7, Flat(e.constraint, false));
        Row(m, 8, Flat(e.constraint_rate, false));
        Row(m, 9, Flat(e.R, false));
        Row(m, 10, Flat(e.B, true));
        Row(m, 11, Flat(e.Mz, true));
        Row(m, 12, Flat(e.mass, true));
        Row(m, 13, Flat(e.jac, true));
        Row(m, 14, Flat(e.stiffness, true));
        Row(m, 15, Flat(body->GetLocalSpeed(), false));
        Row(m, 16, {double(s.requests), double(s.evaluations), double(s.tangents)});
        const auto f = body->GetFrame();
        Row(m, 17, {f.GetPos().x(), f.GetPos().y(), f.GetPos().z(), f.GetRot().e0(), f.GetRot().e1(), f.GetRot().e2(), f.GetRot().e3()});
        Row(m, 18, {double(nd), double(model.Kbar.rows()), double(sys.GetNumCoordsPosLevel()), double(sys.GetNumCoordsVelLevel()), double(sys.GetNumConstraints())});
        std::unique_ptr<ChFfrfHistoryWriter> history;
        if (m == 1)
            history = std::make_unique<ChFfrfHistoryWriter>(body, OUT_DIR "/fea-ffrf-body-history.txt");
        for (int k = 0; k <= 20; ++k) {
            if (k > 0)
                sys.DoStepDynamics(1e-3);
            Row(m, 1, State(sys, k));
            if (history && k % 10 == 0)
                history->Write(sys.GetChTime());
        }
        if (history)
            history->Close();
        std::vector<double> loads;
        for (size_t i = 0; i < body->GetBoundaryNodesXYZ().size(); ++i) {
            const ChVector3d f(3.0 + i, -2.5 * i, 1.75);
            body->GetBoundaryNodesXYZ()[i]->SetForce(f);
            loads.insert(loads.end(), {f.x(), f.y(), f.z()});
        }
        for (size_t i = 0; i < body->GetBoundaryNodesXYZrot().size(); ++i) {
            const ChVector3d f(0.3 + i, -0.25 * i, 0.175), t(0.02, -0.01 * i, 0.03);
            body->GetBoundaryNodesXYZrot()[i]->SetForce(f);
            body->GetBoundaryNodesXYZrot()[i]->SetTorque(t);
            loads.insert(loads.end(), {f.x(), f.y(), f.z(), t.x(), t.y(), t.z()});
        }
        Row(m, 19, loads);
        ChVectorDynamic<> all = ChVectorDynamic<>::Ones(sys.GetNumCoordsVelLevel()), applied = all;
        body->IntLoadResidual_F(0, all, 0.7);
        body->IntLoadResidual_F_applied(0, applied, 0.7);
        Row(m, 20, Flat(all, false));
        Row(m, 21, Flat(applied, false));
        for (int k = 0; k <= 5; ++k) {
            if (k > 0)
                sys.DoStepDynamics(1e-3);
            Row(m, 22, State(sys, k));
        }
    }

    // Refused calls.
    const auto model = ChFfrfReductionResult::ReadFile(OUT_DIR "/fea-ffrf-body-xyz.json").model;
    const auto rot = ChFfrfReductionResult::ReadFile(OUT_DIR "/fea-ffrf-body-rot.json").model;
    reject("dimensions", [&] {
        auto bad = model;
        bad.H.conservativeResize(bad.H.rows() - 1, bad.H.cols());
        ChFfrfBody b(bad);
    });
    reject("nonfinite", [&] {
        auto bad = model;
        bad.C(2, 3) = NAN;
        ChFfrfBody b(bad);
    });
    reject("mass", [&] {
        auto bad = model;
        bad.M0.topLeftCorner<3, 3>() *= -1;
        ChFfrfBody b(bad);
    });
    reject("gyration", [&] {
        auto bad = model;
        bad.M0.block<3, 3>(3, 3).setZero();
        ChFfrfBody b(bad);
    });
    reject("rbar_size", [&] {
        auto bad = model;
        bad.Rbar.conservativeResize(bad.Rbar.rows() - 1, bad.Rbar.cols() - 1);
        ChFfrfBody b(bad);
    });
    reject("rbar_symmetry", [&] {
        auto bad = model;
        bad.Rbar(0, 1) += 1e-3 * bad.Rbar.norm();
        ChFfrfBody b(bad);
    });
    reject("orientation", [&] {
        auto bad = rot;
        bad.boundary_rotations[1] = ChQuaternion<>(1, 1e-3, 0, 0);
        ChFfrfBody b(bad);
    });
    reject("mean_axis_row", [&] {
        auto bad = model;
        bad.Gamma.col(2).setZero();
        ChFfrfBody b(bad);
    });
    reject("mean_axis_rank", [&] {
        auto bad = model;
        bad.Gamma.col(5) = bad.Gamma.col(4) * 2;
        ChFfrfBody b(bad);
    });
    ChSystemSMC sys;
    auto body = chrono_types::make_shared<ChFfrfBody>(model);
    sys.Add(body);
    const int nd = int(body->GetNumCoordinatesModal());
    ChVectorDynamic<> z6 = ChVectorDynamic<>::Zero(6 + nd), znd = ChVectorDynamic<>::Zero(nd);
    reject("state_position", [&] { body->SetState(ChFrame<>(ChVector3d(NAN, 0, 0)), znd, z6, z6); });
    reject("state_quaternion", [&] { body->SetState(ChFrame<>(VNULL, ChQuaternion<>(1, 0.1, 0, 0)), znd, z6, z6); });
    reject("state_eta", [&] { body->SetState(ChFrame<>(), ChVectorDynamic<>::Zero(nd + 1), z6, z6); });
    reject("state_velocity", [&] { body->SetState(ChFrame<>(), znd, ChVectorDynamic<>::Zero(5 + nd), z6); });
    reject("state_acceleration", [&] {
        ChVectorDynamic<> a = z6;
        a[0] = INFINITY;
        body->SetState(ChFrame<>(), znd, z6, a);
    });
    reject("elastic_size", [&] { body->Initialize(ChFrame<>(), VNULL, VNULL, ChVectorDynamic<>::Zero(nd + 1)); });
    reject("elastic_nonfinite", [&] {
        ChVectorDynamic<> q = znd;
        q[0] = NAN;
        body->Initialize(ChFrame<>(), VNULL, VNULL, q);
    });
    reject("mean_axes", [&] {
        ChVectorDynamic<> q = ChVectorDynamic<>::Zero(model.Kbar.rows());
        q[0] = 1e-3;
        body->Initialize(ChFrame<>(), VNULL, VNULL, q);
    });
    reject("lumped_mass", [&] {
        ChVectorDynamic<> md;
        double err = 0;
        body->IntLoadLumpedMass_Md(0, md, err, 1);
    });
    reject("clone", [&] { body->Clone(); });
}
CPP
"$compiler" -std=c++17 -O2 -DOUT_TXT="\"$out/fea-ffrf-body.txt\"" -DOUT_DIR="\"$out\"" -I"$root/src" -I"$build" -I"$eigen" \
    ${CPATH:+-I"$CPATH"} "$tmp/body.cpp" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/body"
"$tmp/body" > "$out/fea-ffrf-body.csv"
