#!/usr/bin/env bash
# Usage: bash system-mesh-beam.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Beams of a ChMesh on the bodies of a ChSystemSMC, stepped together by ChTimestepperEulerImplicitLinearized with
# ChSolverSparseLU, gravity (0, 0, -9.81), 20 steps of 1 ms. The body has the mass 5 and the inertia diag(0.2, 0.3, 0.4).
#   scene 0  a cantilever of three ChElementCableANCF (ChBuilderCableANCF, from (0.2, 0, 1) to (1.1, 0, 1), diameter 0.02,
#            density 1000, E 1e8, SetAlphaDamp 0.002) whose first node is held by a ChLinkNodeFrame and a
#            ChLinkNodeSlopeFrame on the free body at (0, 0, 1), which moves with the velocity (0.3, -0.2, 0.5) and the
#            angular velocity (0.4, 1.2, -0.7) in the body frame, set after the rotation SetFromRotVec(0.1, 0.2, 0.3);
#   scene 1  a cantilever of three ChElementBeamEuler (ChBuilderBeamEuler, the same ends, Y direction (0, 1, 0),
#            ChBeamSectionEulerSimple 0.02 x 0.03, density 1000, E 1e8, G 4e7, Rayleigh alpha 0.05 and beta 0.002) whose
#            first node is held by a ChLinkMateFix on the same body;
#   scene 2  a cable of three ChElementCableANCF from (0, 0, 2) to (0, 0, 1.1), the same section, with its first node fixed;
#            the body at (0, 0, 1) hangs on the last node by a ChLinkNodeFrame, with the velocity (0.5, 0.1, 0) and the
#            angular velocity (0.2, -0.1, 0.3), set after the rotation of scene 0.
# OUT/system-mesh-beam.csv, headerless, 17 significant digits, one row for each scene and step 0 to 20:
#   scene, step, reaction of the ChLinkNodeFrame on the node (3; zero in scene 1), then for the body and the nodes 0-3:
#   position level, velocity level, acceleration level. Position level: position and slope of a cable node, position and
#   quaternion (scalar first) of a beam node and the body. Velocity and acceleration level: world derivatives, and for a beam
#   node and the body the angular velocity and acceleration in its frame.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/system-mesh-beam.cpp" <<'CPP'
#include <cstdio>
#include <memory>
#include <vector>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChLinkNodeSlopeFrame.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"
using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

static void put(std::vector<double>& row, const Vec& v) {
    row.insert(row.end(), {v.x(), v.y(), v.z()});
}
static void put(std::vector<double>& row, const ChQuaternion<>& q) {
    row.insert(row.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
}

static void scene(int id) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(Vec(0., 0., -9.81));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(5.);
    body->SetInertiaXX(Vec(0.2, 0.3, 0.4));
    body->SetPos(Vec(0., 0., 1.));
    ChQuaternion<> q;
    q.SetFromRotVec(Vec(0.1, 0.2, 0.3));
    body->SetRot(q);
    body->SetPosDt(id == 2 ? Vec(0.5, 0.1, 0.) : Vec(0.3, -0.2, 0.5));
    body->SetAngVelLocal(id == 2 ? Vec(0.2, -0.1, 0.3) : Vec(0.4, 1.2, -0.7));
    sys.AddBody(body);
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> cable;
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> beam;
    std::shared_ptr<ChLinkNodeFrame> frame;
    if (id == 1) {
        auto section = chrono_types::make_shared<ChBeamSectionEulerSimple>();
        section->SetAsRectangularSection(0.02, 0.03);
        section->SetDensity(1000.);
        section->SetYoungModulus(1e8);
        section->SetShearModulus(4e7);
        section->SetRayleighDampingAlpha(0.05);
        section->SetRayleighDampingBeta(0.002);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 3, Vec(0.2, 0., 1.), Vec(1.1, 0., 1.), Vec(0., 1., 0.));
        beam = builder.GetLastBeamNodes();
        auto mate = chrono_types::make_shared<ChLinkMateFix>();
        mate->Initialize(beam[0], body);
        sys.Add(mate);
    } else {
        auto section = chrono_types::make_shared<ChBeamSectionCableANCF>();
        section->SetDiameter(0.02);
        section->SetDensity(1000.);
        section->SetYoungModulus(1e8);
        ChBuilderCableANCF builder;
        if (id == 0)
            builder.BuildBeam(mesh, section, 3, Vec(0.2, 0., 1.), Vec(1.1, 0., 1.));
        else
            builder.BuildBeam(mesh, section, 3, Vec(0., 0., 2.), Vec(0., 0., 1.1));
        cable = builder.GetLastBeamNodes();
        for (auto& element : builder.GetLastBeamElements())
            element->SetAlphaDamp(0.002);
        if (id == 2)
            cable[0]->SetFixed(true);
        auto node = id == 0 ? cable.front() : cable.back();
        frame = chrono_types::make_shared<ChLinkNodeFrame>();
        frame->Initialize(node, body);
        sys.Add(frame);
        if (id == 0) {
            auto slope = chrono_types::make_shared<ChLinkNodeSlopeFrame>();
            slope->Initialize(node, body);
            sys.Add(slope);
        }
    }
    sys.Add(mesh);
    for (int step = 0; step <= 20; ++step) {
        if (step)
            sys.DoStepDynamics(1e-3);
        std::vector<double> row{double(id), double(step)};
        put(row, step && frame ? frame->GetReactionOnNode() : Vec(0.));
        auto rigid = [&](const ChFrameMoving<>& f) {
            put(row, f.GetPos());
            put(row, f.GetRot());
            put(row, f.GetPosDt());
            put(row, f.GetAngVelLocal());
            put(row, f.GetPosDt2());
            put(row, f.GetAngAccLocal());
        };
        rigid(*body);
        for (auto& n : beam)
            rigid(*n);
        for (auto& n : cable) {
            put(row, n->GetPos());
            put(row, n->GetSlope1());
            put(row, n->GetPosDt());
            put(row, n->GetSlope1Dt());
            put(row, n->GetPosDt2());
            put(row, n->GetSlope1Dt2());
        }
        for (size_t i = 0; i < row.size(); ++i)
            std::printf(i ? ",%.17g" : "%.17g", row[i]);
        std::printf("\n");
    }
}

int main() {
    for (int id = 0; id < 3; ++id)
        scene(id);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/system-mesh-beam.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/system-mesh-beam"
"$out/system-mesh-beam" > "$out/system-mesh-beam.csv"
