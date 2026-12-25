#!/usr/bin/env bash
# Usage: bash fea-mixed-step.sh BUILD OUT [--mate | --pressure | --rows | --state | --checkpoint] (FEA-enabled shared Chrono_core)
# One ChMesh with every node type, together with a rigid body, in a ChSystemSMC with
# ChTimestepperEulerImplicitLinearized and ChSolverSparseLU, gravity (0, 0, -9.81), 40 steps of 1 ms:
#   node 0       ChBody, mass 1, inertia [[0.02, 0.002, -0.001], [0.002, 0.03, 0.0015], [-0.001, 0.0015, 0.04]],
#                at (0, 0, 1), rotation SetFromRotVec(0.1, 0.2, 0.3), velocity (0.05, -0.02, 0.1) and angular
#                velocity in the body frame (0.3, -0.2, 0.4) set after the rotation;
#   nodes 1-4    ChNodeFEAxyz of one ChElementTetraCorot_4 (density 1000, E 2e6, nu 0.3, Rayleigh alpha 0.1,
#                beta 0.001); nodes 1-3 fixed, node 4 held by a ChLinkNodeFrame on the body;
#   nodes 5-8    ChNodeFEAxyzD of one ChElementShellANCF_3423 (0.3 x 0.3, one layer 0.01 of ChMaterialShellANCF
#                density 500, E 1e6, nu 0.3, alpha damping 0.01); nodes 5 and 8 held by a ChLinkNodeFrame and a
#                ChLinkNodeSlopeFrame on the body; node 6 starts with the velocity (0, 0, 0.1);
#   nodes 9-16   ChNodeFEAxyzDD of one ChElementShellANCF_3833 (0.3 x 0.3, one layer 0.02 of density 500,
#                E 5e7, nu 0.3, alpha damping 0.01, ContInt); nodes 9, 12 and 16 fixed, node 14 held by a
#                ChLinkNodeFrame on the body;
#   nodes 17-20  ChNodeFEAxyzrot of one ChElementShellReissner4 (0.3 x 0.3, one layer 0.01 of density 500,
#                ChElasticityReissnerIsothropic E 1e6, nu 0.3, shear factor 1, torque factor 0.1, Rayleigh
#                beta 0.01); nodes 17 and 18 fixed, node 19 loaded by the force (0, 0, -0.5) and the torque
#                (0.01, 0, 0), node 20 starts with the angular velocity (0.2, 0, 0) set after its rotation.
# With --mate, nodes 17 and 18 are free and each is held to the body by a ChLinkMateFix (Initialize(node, body)),
# created after the other links, and the table is OUT/fea-mixed-mate.csv (the reactions of the mates are not written).
# With --pressure, a ChLoadContainer holds three ChLoad<ChLoaderPressure>: 200 Pa on the 3423 shell with two
# integration points per direction, -1500 Pa on the 3833 shell with the default one, 800 Pa on the Reissner shell with
# two; the table is OUT/fea-mixed-pressure.csv.
# The pressure of the 3423 shell is 200 Pa: at 2000 Pa the shell flips (its slope rate reaches -820 1/s at step 40)
# and the replay error, 1e-10 for 33 steps, follows the motion to 4e-7 (5e-10 of the rates), as it does at any load
# that makes the motion violent.
# With --rows, one ChElementShellANCF_3423 (0.3 x 0.3, one layer 0.01 of density 500, E 1e6, nu 0.3) on four xyzD
# nodes at (0, 0, 0), (0.3, 0, 0.02), (0.3, 0.3, 0), (0, 0.3, -0.01), slopes (0, 0, 1), the second node fixed, carries
# a ChLoad<ChLoaderPressure> of 1000 Pa with two points per direction in a ChLoadContainer; after Setup and Update the
# table OUT/fea-mixed-rows.csv holds two records: "3, Q" with the 24 values of ChLoad::GetLoader()->Q (the load of
# each node in element order) and "4, R" with the 24 values of the residual after ChLoadContainer::IntLoadResidual_F
# (ChLoad::LoadIntLoadResidual_F), in the order of the system coordinates of the three free nodes (18 values) padded
# with 6 zeros.
# With --state, no step is made. The state functions of the ChMesh run on the initial state after Setup and Update, and
# OUT/fea-mixed-state.csv holds one record for each, on the coordinates of the free nodes in order. The patterns are
# w_i = sin(1 + i), the increment 1e-2 w and the acceleration 3 cos(i):
#   10, GetNumCoordsPosLevel, GetNumCoordsVelLevel, GetNumNodes, GetNumElements;
#   11, x; 12, v (IntStateGather); 13, a (IntStateGatherAcceleration after IntStateScatterAcceleration of the pattern);
#   14, the state x + 1e-2 w (IntStateIncrement); 15, its increment from x (IntStateGetIncrement);
#   16, IntLoadResidual_F with c = 1; 17, the same without automatic gravity; 18, IntLoadResidual_F_applied with c = 2;
#   19, IntLoadResidual_Mv of w with c = 0.7; 20, IntLoadLumpedMass_Md with c = 1, then its error;
#   21, mass, center of mass and inertia tensor (rows) of ComputeMassProperties;
#   22, IntLoadResidual_F with c = 1 after IntStateScatter of the state of record 14 with the velocities v + w;
#   23, GetNumCallsInternalForces and GetNumCallsJacobianLoad after ResetCounters, three calls of IntLoadResidual_F and
#       two of LoadKRMMatrices;
#   24, the same two counts after ResetCounters and two steps of 1 ms;
#   25, the indices of AddAccumulators, -1 for NO_ACCUMULATOR, where the first node had one accumulator before;
#   26, the residual F at the state of record 11 with the velocities of the increment, with the force
#       (sin i, cos i, i / 10) N accumulated in node i of the mesh and, in a rotation node, the torque
#       (0.02, -0.01 i, 0.03) N m in its axes;
#   27, the same residual after EmptyAccumulators;
#   28, a mesh surface with AddFacesFromNodeSet of the first three nodes, an empty one and a node cloud of 5 mm on two
#       nodes: GetNumMeshSurfaces, the numbers of faces, GetNumContactSurfaces and the number of cloud nodes, then the
#       numbers of surfaces after ClearMeshSurfaces and ClearContactSurfaces.
# With --checkpoint, the body is fixed and has no links, so the free nodes of the mesh move alone. After 10 steps of 1 ms the
# mesh is saved; a second mesh, which is new, takes the state and the block and makes the next 10 steps.
# OUT/fea-mixed-checkpoint.csv holds, on the free nodes in order as above:
#   30, x; 31, v; 32, a after step 10 (IntStateGather, IntStateGatherAcceleration);
#   33, the entries of ChMesh::SaveInternalState after step 10; 34, its entries before the first step;
#   35, SupportsCheckpoint;
#   40 + k, x and v after step k of 1 to 10 that follow, of the first mesh; 60 + k, the same of the second mesh.
# OUT/fea-mixed-step.csv, headerless, 17 significant digits:
#   1, node, kind (0 xyz, 1 xyzD, 2 xyzDD, 3 xyzrot, 4 body), fixed, position-level coordinates, velocity-level
#      coordinates (the initial state);
#   2, step, time, then the position-level and velocity-level coordinates of the nodes 0-20 in order, then the
#      GetReactionOnNode of the links in creation order (3 values each): frame on node 4, frame on node 5, slope on
#      node 5, frame on node 8, slope on node 8, frame on node 14. A frame gives the force in the link frame, a slope
#      the torque C^T (C^T ~(A^T d))^T (0, l1, l2) of its multipliers l (ChLinkNodeSlopeFrame::GetReactionOnBody, negated).
# Position-level coordinates: xyz position; xyzD position and slope; xyzDD position and both slopes; xyzrot and
# body position and quaternion (scalar first). Velocity level: their derivatives, the angular velocity in the
# node frame for xyzrot and body.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
mate=0
table=fea-mixed-step
if [ "${3:-}" = "--mate" ]; then
    mate=1
    table=fea-mixed-mate
elif [ "${3:-}" = "--pressure" ]; then
    mate=2
    table=fea-mixed-pressure
elif [ "${3:-}" = "--rows" ]; then
    mate=3
    table=fea-mixed-rows
elif [ "${3:-}" = "--state" ]; then
    mate=4
    table=fea-mixed-state
elif [ "${3:-}" = "--checkpoint" ]; then
    mate=5
    table=fea-mixed-checkpoint
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/mixed.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <sstream>
#include <string>
#include <iostream>
#include <vector>

#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChLinkNodeSlopeFrame.h"
#include "chrono/fea/ChMaterialShellANCF.h"
#include "chrono/fea/ChMaterialShellReissner.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChMeshSurface.h"
#include "chrono/fea/ChNodeFEAxyzDD.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/fea/ChLoaderPressure.h"
#include "chrono/input_output/ChCheckpointBlock.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

static void put(std::vector<double>& row, const Vec& v) {
    row.push_back(v.x());
    row.push_back(v.y());
    row.push_back(v.z());
}

static void put(std::vector<double>& row, const ChQuaterniond& q) {
    row.push_back(q.e0());
    row.push_back(q.e1());
    row.push_back(q.e2());
    row.push_back(q.e3());
}

// The rows of ChLoad::LoadIntLoadResidual_F for a shell with one fixed node.
static int load_rows() {
    ChSystemSMC sys;
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
    for (const Vec& p : {Vec(0., 0., 0.), Vec(0.3, 0., 0.02), Vec(0.3, 0.3, 0.), Vec(0., 0.3, -0.01)}) {
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzD>(p, Vec(0., 0., 1.)));
        mesh->AddNode(nodes.back());
    }
    nodes[1]->SetFixed(true);
    auto ancf = chrono_types::make_shared<ChElementShellANCF_3423>();
    ancf->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    ancf->SetDimensions(0.3, 0.3);
    ancf->AddLayer(0.01, 0., chrono_types::make_shared<ChMaterialShellANCF>(500., 1e6, 0.3));
    mesh->AddElement(ancf);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto loader = chrono_types::make_shared<ChLoaderPressure>(ancf);
    loader->SetPressure(1000.);
    loader->SetIntegrationPoints(2);
    auto load = chrono_types::make_shared<ChLoad>(loader);
    loads->Add(load);
    sys.Setup();
    sys.Update(false);
    ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
    R.setZero();
    loads->IntLoadResidual_F(0, R, 1.);
    std::cout << std::setprecision(17) << 3;
    for (int i = 0; i < 24; ++i)
        std::cout << ',' << loader->Q(i);
    std::cout << '\n' << 4;
    for (int i = 0; i < 24; ++i)
        std::cout << ',' << (i < R.size() ? R(i) : 0.);
    std::cout << '\n';
    return 0;
}

int main(int argc, char** argv) {
    const int mode = argc > 1 ? std::stoi(argv[1]) : 0;
    if (mode == 3)
        return load_rows();
    const bool mate = mode == 1;
    std::cout << std::setprecision(17);
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(Vec(0., 0., -9.81));
    sys.SetNumThreads(1, 1, 1);
    sys.SetTimestepper(chrono_types::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());

    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(1.);
    ChMatrix33<> inertia;
    inertia << 0.02, 0.002, -0.001, 0.002, 0.03, 0.0015, -0.001, 0.0015, 0.04;
    body->SetInertia(inertia);
    body->SetPos(Vec(0., 0., 1.));
    ChQuaterniond rot;
    rot.SetFromRotVec(Vec(0.1, 0.2, 0.3));
    body->SetRot(rot);
    body->SetPosDt(Vec(0.05, -0.02, 0.1));
    body->SetAngVelLocal(Vec(0.3, -0.2, 0.4));
    sys.Add(body);

    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);

    // Tetrahedron.
    std::vector<std::shared_ptr<ChNodeFEAxyz>> tet;
    for (const Vec& p : {Vec(-0.3, -0.3, 0.4), Vec(0.1, -0.3, 0.4), Vec(-0.3, 0.1, 0.4), Vec(-0.2, -0.2, 0.8)}) {
        tet.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        tet.back()->SetFixed(tet.size() < 4);
        mesh->AddNode(tet.back());
    }
    auto elastic = chrono_types::make_shared<ChContinuumElastic>();
    elastic->SetDensity(1000.);
    elastic->SetYoungModulus(2e6);
    elastic->SetPoissonRatio(0.3);
    elastic->SetRayleighDampingAlpha(0.1);
    elastic->SetRayleighDampingBeta(0.001);
    auto tetra = chrono_types::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(tet[0], tet[1], tet[2], tet[3]);
    tetra->SetMaterial(elastic);
    mesh->AddElement(tetra);

    // ANCF 3423 shell.
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> shell;
    for (const Vec& p : {Vec(0.4, -0.15, 0.6), Vec(0.7, -0.15, 0.6), Vec(0.7, 0.15, 0.6), Vec(0.4, 0.15, 0.6)}) {
        shell.push_back(chrono_types::make_shared<ChNodeFEAxyzD>(p, Vec(0., 0., 1.)));
        mesh->AddNode(shell.back());
    }
    shell[1]->SetPosDt(Vec(0., 0., 0.1));
    auto ancf = chrono_types::make_shared<ChElementShellANCF_3423>();
    ancf->SetNodes(shell[0], shell[1], shell[2], shell[3]);
    ancf->SetDimensions(0.3, 0.3);
    ancf->AddLayer(0.01, 0., chrono_types::make_shared<ChMaterialShellANCF>(500., 1e6, 0.3));
    ancf->SetAlphaDamp(0.01);
    mesh->AddElement(ancf);

    // ANCF 3833 shell: corners A, B, C, D, then the midside nodes of AB, BC, CD, DA.
    std::vector<std::shared_ptr<ChNodeFEAxyzDD>> quad;
    for (const Vec& p : {Vec(-0.7, -0.15, 0.5), Vec(-0.4, -0.15, 0.5), Vec(-0.4, 0.15, 0.5), Vec(-0.7, 0.15, 0.5),
                         Vec(-0.55, -0.15, 0.5), Vec(-0.4, 0., 0.5), Vec(-0.55, 0.15, 0.5), Vec(-0.7, 0., 0.5)}) {
        quad.push_back(chrono_types::make_shared<ChNodeFEAxyzDD>(p, Vec(0., 0., 1.), Vec(0., 0., 0.)));
        mesh->AddNode(quad.back());
    }
    quad[0]->SetFixed(true);
    quad[3]->SetFixed(true);
    quad[7]->SetFixed(true);
    auto ancf8 = chrono_types::make_shared<ChElementShellANCF_3833>();
    ancf8->SetNodes(quad[0], quad[1], quad[2], quad[3], quad[4], quad[5], quad[6], quad[7]);
    ancf8->SetDimensions(0.3, 0.3);
    ancf8->AddLayer(0.02, 0., chrono_types::make_shared<ChMaterialShellANCF>(500., 5e7, 0.3));
    ancf8->SetAlphaDamp(0.01);
    mesh->AddElement(ancf8);

    // Reissner shell.
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> rnodes;
    for (const Vec& p : {Vec(-0.15, 0.4, 0.7), Vec(0.15, 0.4, 0.7), Vec(0.15, 0.7, 0.7), Vec(-0.15, 0.7, 0.7)}) {
        rnodes.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p, QUNIT)));
        mesh->AddNode(rnodes.back());
    }
    rnodes[0]->SetFixed(!mate);
    rnodes[1]->SetFixed(!mate);
    rnodes[2]->SetForce(Vec(0., 0., -0.5));
    rnodes[2]->SetTorque(Vec(0.01, 0., 0.));
    rnodes[3]->SetRot(QUNIT);
    rnodes[3]->SetAngVelLocal(Vec(0.2, 0., 0.));
    auto iso = chrono_types::make_shared<ChElasticityReissnerIsothropic>(1e6, 0.3, 1.0, 0.1);
    auto damping = chrono_types::make_shared<ChDampingReissnerRayleigh>(iso, 0.01);
    auto rmat = chrono_types::make_shared<ChMaterialShellReissner>(iso, nullptr, damping);
    rmat->SetDensity(500.);
    auto reissner = chrono_types::make_shared<ChElementShellReissner4>();
    reissner->SetNodes(rnodes[0], rnodes[1], rnodes[2], rnodes[3]);
    reissner->AddLayer(0.01, 0., rmat);
    mesh->AddElement(reissner);

    // Links on the body.
    std::vector<std::shared_ptr<ChLinkNodeFrame>> frames;
    std::vector<std::shared_ptr<ChLinkNodeSlopeFrame>> slopes;
    auto frame = [&](std::shared_ptr<ChNodeFEAxyz> node) {
        auto link = chrono_types::make_shared<ChLinkNodeFrame>();
        link->Initialize(node, body);
        sys.Add(link);
        frames.push_back(link);
    };
    auto slope = [&](std::shared_ptr<ChNodeFEAxyzD> node) {
        auto link = chrono_types::make_shared<ChLinkNodeSlopeFrame>();
        link->Initialize(node, body);
        sys.Add(link);
        slopes.push_back(link);
    };
    frame(tet[3]);
    frame(shell[0]);
    slope(shell[0]);
    frame(shell[3]);
    slope(shell[3]);
    frame(quad[5]);
    if (mode == 2) {
        auto loads = chrono_types::make_shared<ChLoadContainer>();
        sys.Add(loads);
        auto pressure = [&](std::shared_ptr<ChLoadableUV> loadable, double p, int points) {
            auto loader = chrono_types::make_shared<ChLoaderPressure>(loadable);
            loader->SetPressure(p);
            if (points > 1)
                loader->SetIntegrationPoints(points);
            loads->Add(chrono_types::make_shared<ChLoad>(loader));
        };
        pressure(ancf, 200., 2);
        pressure(ancf8, -1500., 1);
        pressure(reissner, 800., 2);
    }
    if (mate) {
        for (int i = 0; i < 2; ++i) {
            auto link = chrono_types::make_shared<ChLinkMateFix>();
            link->Initialize(rnodes[i], body);
            sys.Add(link);
        }
    }

    auto state = [&](std::vector<double>& row, int node) {
        if (node == 0) {
            put(row, body->GetPos());
            put(row, body->GetRot());
            put(row, body->GetPosDt());
            put(row, body->GetAngVelLocal());
        } else if (node <= 4) {
            put(row, tet[node - 1]->GetPos());
            put(row, tet[node - 1]->GetPosDt());
        } else if (node <= 8) {
            auto& n = shell[node - 5];
            put(row, n->GetPos());
            put(row, n->GetSlope1());
            put(row, n->GetPosDt());
            put(row, n->GetSlope1Dt());
        } else if (node <= 16) {
            auto& n = quad[node - 9];
            put(row, n->GetPos());
            put(row, n->GetSlope1());
            put(row, n->GetSlope2());
            put(row, n->GetPosDt());
            put(row, n->GetSlope1Dt());
            put(row, n->GetSlope2Dt());
        } else {
            auto& n = rnodes[node - 17];
            put(row, n->GetPos());
            put(row, n->GetRot());
            put(row, n->GetPosDt());
            put(row, n->GetAngVelLocal());
        }
    };
    auto print = [](const std::vector<double>& row) {
        for (size_t i = 0; i < row.size(); ++i)
            std::cout << (i ? "," : "") << row[i];
        std::cout << '\n';
    };
    if (mode == 4) {
        sys.Setup();
        sys.Update(false);
        const unsigned int ox = mesh->GetOffset_x(), ow = mesh->GetOffset_w();
        const int nx = mesh->GetNumCoordsPosLevel(), nw = mesh->GetNumCoordsVelLevel();
        const int sx = sys.GetNumCoordsPosLevel(), sw = sys.GetNumCoordsVelLevel();
        auto record = [&](double id, const auto& values, int first, int count, std::vector<double> more = {}) {
            std::vector<double> row{id};
            for (int i = 0; i < count; ++i)
                row.push_back(values(first + i));
            row.insert(row.end(), more.begin(), more.end());
            print(row);
        };
        print({10., double(nx), double(nw), double(mesh->GetNumNodes()), double(mesh->GetNumElements())});
        ChState x(sx, &sys), x_new(sx, &sys);
        ChStateDelta v(sw, &sys), a(sw, &sys), back(sw, &sys), w(sw, &sys), dv(sw, &sys);
        x.setZero(sx, &sys), x_new.setZero(sx, &sys);
        for (auto* d : {&v, &a, &back, &w, &dv})
            d->setZero(sw, &sys);
        double T;
        mesh->IntStateGather(ox, x, ow, v, T);
        record(11., x, ox, nx);
        record(12., v, ow, nw);
        for (int i = 0; i < nw; ++i) {
            w(ow + i) = std::sin(1. + i);
            dv(ow + i) = 1e-2 * w(ow + i);
            a(ow + i) = 3. * std::cos(double(i));
        }
        mesh->IntStateScatterAcceleration(ow, a);
        a.setZero(sw, &sys);
        mesh->IntStateGatherAcceleration(ow, a);
        record(13., a, ow, nw);
        mesh->IntStateIncrement(ox, x_new, x, ow, dv);
        record(14., x_new, ox, nx);
        mesh->IntStateGetIncrement(ox, x_new, x, ow, back);
        record(15., back, ow, nw);
        ChVectorDynamic<> R(sw);
        R.setZero();
        mesh->IntLoadResidual_F(ow, R, 1.);
        record(16., R, ow, nw);
        mesh->SetAutomaticGravity(false);
        R.setZero();
        mesh->IntLoadResidual_F(ow, R, 1.);
        record(17., R, ow, nw);
        mesh->SetAutomaticGravity(true);
        R.setZero();
        mesh->IntLoadResidual_F_applied(ow, R, 2.);
        record(18., R, ow, nw);
        R.setZero();
        mesh->IntLoadResidual_Mv(ow, R, w, 0.7);
        record(19., R, ow, nw);
        double error = 0;
        R.setZero();
        mesh->IntLoadLumpedMass_Md(ow, R, error, 1.);
        record(20., R, ow, nw, {error});
        const auto mass = mesh->ComputeMassProperties();
        std::vector<double> row{21., mass.mass};
        put(row, mass.com);
        for (int i = 0; i < 9; ++i)
            row.push_back(mass.inertia(i / 3, i % 3));
        print(row);
        v += w;
        mesh->IntStateScatter(ox, x_new, ow, v, 0., UpdateFlags::UPDATE_ALL);
        R.setZero();
        mesh->IntLoadResidual_F(ow, R, 1.);
        record(22., R, ow, nw);
        mesh->ResetCounters();
        for (int i = 0; i < 3; ++i)
            mesh->IntLoadResidual_F(ow, R, 1.);
        for (int i = 0; i < 2; ++i)
            mesh->LoadKRMMatrices(1., 1., 1.);
        print({23., double(mesh->GetNumCallsInternalForces()), double(mesh->GetNumCallsJacobianLoad())});
        mesh->IntStateScatter(ox, x, ow, dv, 0., UpdateFlags::UPDATE_ALL);
        mesh->ResetCounters();
        sys.DoStepDynamics(1e-3);
        sys.DoStepDynamics(1e-3);
        print({24., double(mesh->GetNumCallsInternalForces()), double(mesh->GetNumCallsJacobianLoad())});
        std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(0))->AddAccumulator();
        const auto slots = mesh->AddAccumulators();
        std::vector<double> indices{25.};
        for (auto slot : slots)
            indices.push_back(slot == ChMesh::NO_ACCUMULATOR ? -1. : double(slot));
        print(indices);
        mesh->IntStateScatter(ox, x, ow, dv, 0., UpdateFlags::UPDATE_ALL);
        for (size_t i = 0; i < slots.size(); ++i) {
            const ChVector3d force(std::sin(double(i)), std::cos(double(i)), 0.1 * double(i));
            if (auto node = std::dynamic_pointer_cast<ChNodeFEAxyz>(mesh->GetNode(i)))
                node->AccumulateForce(slots[i], force);
            else if (auto frame = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(mesh->GetNode(i))) {
                frame->AccumulateForce(slots[i], force, frame->GetPos(), false);
                frame->AccumulateTorque(slots[i], ChVector3d(0.02, -0.01 * double(i), 0.03), true);
            }
        }
        R.setZero();
        mesh->IntLoadResidual_F(ow, R, 1.);
        record(26., R, ow, nw);
        mesh->EmptyAccumulators(slots);
        R.setZero();
        mesh->IntLoadResidual_F(ow, R, 1.);
        record(27., R, ow, nw);
        auto faces = chrono_types::make_shared<ChMeshSurface>(), empty = chrono_types::make_shared<ChMeshSurface>();
        mesh->AddMeshSurface(faces);
        mesh->AddMeshSurface(empty);
        std::vector<std::shared_ptr<ChNodeFEAbase>> corners{tet[0], tet[1], tet[2]};
        faces->AddFacesFromNodeSet(corners);
        auto cloud = chrono_types::make_shared<ChContactSurfaceNodeCloud>(chrono_types::make_shared<ChContactMaterialSMC>());
        mesh->AddContactSurface(cloud);
        cloud->AddNode(tet[0], 0.005);
        cloud->AddNode(tet[1], 0.005);
        std::vector<double> surfaces{28., double(mesh->GetNumMeshSurfaces()), double(mesh->GetMeshSurface(0)->GetFaces().size()),
                                     double(mesh->GetMeshSurfaces()[1]->GetFaces().size()), double(mesh->GetNumContactSurfaces()),
                                     double(cloud->GetNumNodes())};
        mesh->ClearMeshSurfaces();
        mesh->ClearContactSurfaces();
        surfaces.push_back(mesh->GetNumMeshSurfaces());
        surfaces.push_back(mesh->GetNumContactSurfaces());
        print(surfaces);
        return 0;
    }
    if (mode >= 5) {
        body->SetFixed(true);
        sys.RemoveAllLinks();
        sys.Setup();
        sys.Update(false);
        const unsigned int ox = mesh->GetOffset_x(), ow = mesh->GetOffset_w();
        const int nx = mesh->GetNumCoordsPosLevel(), nw = mesh->GetNumCoordsVelLevel();
        ChState x(sys.GetNumCoordsPosLevel(), &sys);
        ChStateDelta v(sys.GetNumCoordsVelLevel(), &sys), a(sys.GetNumCoordsVelLevel(), &sys);
        double T;
        auto add = [](std::vector<double>& row, const auto& values, int first, int count) {
            for (int i = 0; i < count; ++i)
                row.push_back(values(first + i));
        };
        auto block = [&](double id) {
            ChCheckpointWriter writer;
            mesh->SaveInternalState(writer);
            std::vector<double> row{id};
            for (const auto& entry : writer.GetEntries())
                row.push_back(entry.value);
            print(row);
        };
        auto advance = [&](double id) {
            for (int k = 1; k <= 10; ++k) {
                sys.DoStepDynamics(1e-3);
                mesh->IntStateGather(ox, x, ow, v, T);
                std::vector<double> row{id + k};
                add(row, x, ox, nx);
                add(row, v, ow, nw);
                print(row);
            }
        };
        if (mode == 5) {
            block(34.);
            print({35., mesh->SupportsCheckpoint() ? 1. : 0.});
            for (int k = 0; k < 10; ++k)
                sys.DoStepDynamics(1e-3);
            mesh->IntStateGather(ox, x, ow, v, T);
            mesh->IntStateGatherAcceleration(ow, a);
            std::vector<double> rx{30.}, rv{31.}, ra{32.};
            add(rx, x, ox, nx);
            add(rv, v, ow, nw);
            add(ra, a, ow, nw);
            print(rx);
            print(rv);
            print(ra);
            block(33.);
            advance(40.);
            return 0;
        }
        // The saved records on the standard input.
        std::string line;
        std::vector<ChCheckpointEntry> entries;
        while (std::getline(std::cin, line)) {
            std::stringstream fields(line);
            std::string field;
            std::vector<double> row;
            while (std::getline(fields, field, ','))
                row.push_back(std::stod(field));
            for (size_t i = 1; i < row.size(); ++i) {
                if (row[0] == 30.)
                    x(ox + i - 1) = row[i];
                else if (row[0] == 31.)
                    v(ow + i - 1) = row[i];
                else if (row[0] == 32.)
                    a(ow + i - 1) = row[i];
                else if (row[0] == 33.) {
                    entries.emplace_back();
                    entries.back().value = row[i];
                }
            }
        }
        mesh->IntStateScatter(ox, x, ow, v, 0., UpdateFlags::UPDATE_ALL);
        mesh->IntStateScatterAcceleration(ow, a);
        ChCheckpointReader reader(entries);
        mesh->LoadInternalState(reader);
        reader.CheckAtEnd();
        advance(60.);
        return 0;
    }
    for (int node = 0; node <= 20; ++node) {
        const double kind = node == 0 ? 4 : node <= 4 ? 0 : node <= 8 ? 1 : node <= 16 ? 2 : 3;
        bool fixed = node == 0 ? body->IsFixed() : std::dynamic_pointer_cast<ChNodeFEAbase>(mesh->GetNode(node - 1))->IsFixed();
        std::vector<double> row{1., double(node), kind, fixed ? 1. : 0.};
        state(row, node);
        print(row);
    }
    for (int step = 1; step <= 40; ++step) {
        sys.DoStepDynamics(1e-3);
        std::vector<double> row{2., double(step), sys.GetChTime()};
        for (int node = 0; node <= 20; ++node)
            state(row, node);
        auto reaction = [&](const Vec& r, bool) { put(row, r); };
        reaction(frames[0]->GetReactionOnNode(), false);
        reaction(frames[1]->GetReactionOnNode(), false);
        reaction(slopes[0]->GetReactionOnNode(), false);
        reaction(frames[2]->GetReactionOnNode(), false);
        reaction(slopes[1]->GetReactionOnNode(), false);
        reaction(frames[3]->GetReactionOnNode(), false);
        print(row);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/mixed.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mixed"
"$out/mixed" "$mate" > "$out/$table.csv"
if [ "$mate" = 5 ]; then
    "$out/mixed" 6 < "$out/$table.csv" > "$out/$table-restart.csv"
    cat "$out/$table-restart.csv" >> "$out/$table.csv"
fi
