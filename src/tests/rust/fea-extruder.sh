#!/usr/bin/env bash
# Run ChExtruderBeamEuler and ChExtruderBeamIGA (ChBuilderBeam.cpp) in a stepped ChSystemSMC and log each Update.
# Usage: fea-extruder.sh BUILD OUT   (BUILD: a Chrono build with the core library; writes OUT/cpp.csv and
# OUT/motion.csv)
#
# Rows (each starts with its kind and the run):
#  0, run, order (0: Euler), element length h, speed, outlet position (3), outlet rotation (4), contact radius,
#     Update after which SetContact comes (-1: never)
#  1, run, Update, position of the newest node before it, 1 when the Update made a node, node count, element count,
#     GetMotionOffset, frame 2 of the motor (position, rotation), nodes in the contact cloud, index of the last (-1)
#  2, run, Update, node, position, rotation, velocity, X0 position, X0 rotation: the new node after the Update
#  3, run, Update, node, position: the nodes of the first IGA element, which the Update puts in a row
#  4, run, Update, element, nodes of the element, knots of the element: the last p + 2 elements after the Update
#
# OUT/motion.csv holds the steps between the Updates: run, Update, time after its step, number of nodes, then for the
# first node and the newest three nodes (all nodes of an Euler beam and of order 3) position, rotation, velocity and local angular velocity.
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
build=$(cd "$1" && pwd)
mkdir -p "$2"
out=$(cd "$2" && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
eigen=$(setting EIGEN3_INCLUDE_DIR)
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/extruder.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;
using namespace chrono::fea;

std::ofstream csv, motion;
void N(double x) { csv << ',' << x; }
void N(const ChVector3d& v) {
    for (int i = 0; i < 3; ++i) N(v[i]);
}
void N(const ChQuaternion<>& q) {
    for (int i = 0; i < 4; ++i) N(q[i]);
}

std::vector<double> knots(ChElementBeamEuler&) {
    return {};
}
std::vector<double> knots(ChElementBeamIGA& e) {
    auto& k = e.GetKnotSequence();
    return std::vector<double>(k.data(), k.data() + k.size());
}

template <class Extruder>
void run(int id, ChSystemSMC& sys, std::shared_ptr<ChMesh> mesh, Extruder& ex, int order, double h, double speed, const ChCoordsys<>& outlet,
         double radius, int contact, int updates) {
    csv << 0 << ',' << id << ',' << order;
    N(h);
    N(speed);
    N(outlet.pos);
    N(outlet.rot);
    N(radius);
    csv << ',' << contact << '\n';
    auto index = [&](const void* n) {
        auto& nodes = ex.GetLastBeamNodes();
        for (size_t i = 0; i < nodes.size(); ++i)
            if (nodes[i].get() == n) return (int)i;
        return -1;
    };
    for (int u = 0; u < updates; ++u) {
        if (u == contact) ex.SetContact(chrono_types::make_shared<ChContactMaterialSMC>(), radius);
        size_t n0 = ex.GetLastBeamNodes().size(), e0 = ex.GetLastBeamElements().size();
        csv << 1 << ',' << id << ',' << u;
        N(ex.GetLastBeamNodes().back()->GetPos());
        ex.Update();
        auto& nodes = ex.GetLastBeamNodes();
        auto& elements = ex.GetLastBeamElements();
        std::shared_ptr<ChLinkMotorLinearSpeed> motor;
        for (auto& l : sys.GetLinks())
            if (auto m = std::dynamic_pointer_cast<ChLinkMotorLinearSpeed>(l)) motor = m;
        csv << ',' << (nodes.size() > n0) << ',' << nodes.size() << ',' << elements.size();
        N(motor->GetMotionOffset());
        N(motor->GetFrame2Rel().GetPos());
        N(motor->GetFrame2Rel().GetRot());
        int count = 0, last = -1;
        if (mesh->GetNumContactSurfaces()) {
            auto cloud = std::dynamic_pointer_cast<ChContactSurfaceNodeCloud>(mesh->GetContactSurface(0));
            count = cloud->GetNumNodesRot();
            last = index(cloud->GetNodesRot().back()->GetNode());
        }
        csv << ',' << count << ',' << last << '\n';
        if (nodes.size() > n0) {
            auto n = nodes.back();
            csv << 2 << ',' << id << ',' << u << ',' << nodes.size() - 1;
            N(n->GetPos());
            N(n->GetRot());
            N(n->GetPosDt());
            N(n->GetX0().GetPos());
            N(n->GetX0().GetRot());
            csv << '\n';
            if (order > 0 && e0 == 0 && elements.size() == 1)
                for (int i = 0; i <= order; ++i) {
                    csv << 3 << ',' << id << ',' << u << ',' << nodes.size() - 1 - i;
                    N(nodes[nodes.size() - 1 - i]->GetPos());
                    csv << '\n';
                }
            for (size_t e = elements.size() - std::min<size_t>(elements.size(), order + 2); e < elements.size(); ++e) {
                csv << 4 << ',' << id << ',' << u << ',' << e;
                for (unsigned int i = 0; i < elements[e]->GetNumNodes(); ++i) csv << ',' << index(elements[e]->GetNode(i).get());
                for (double k : knots(*elements[e])) N(k);
                csv << '\n';
            }
        }
        sys.DoStepDynamics(0.01);
        motion << id << ',' << u << ',' << sys.GetChTime() << ',' << nodes.size();
        for (size_t i = 0; i < nodes.size(); ++i) {
            if ((order == 1 || order == 2) && i > 0 && i + 3 < nodes.size()) continue;
            auto& n = *nodes[i];
            for (double x : {n.GetPos().x(), n.GetPos().y(), n.GetPos().z(), n.GetRot().e0(), n.GetRot().e1(), n.GetRot().e2(), n.GetRot().e3(),
                             n.GetPosDt().x(), n.GetPosDt().y(), n.GetPosDt().z(), n.GetAngVelLocal().x(), n.GetAngVelLocal().y(),
                             n.GetAngVelLocal().z()})
                motion << ',' << x;
        }
        motion << '\n';
    }
}

void scene(int id, int order, double h, double speed, const ChCoordsys<>& outlet, double radius, int contact, int updates) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, -2, 0.5));
    auto solver = chrono_types::make_shared<ChSolverSparseQR>();
    sys.SetSolver(solver);
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    if (order == 0) {
        auto section = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
        section->SetAsCircularSection(0.01);
        section->SetYoungModulus(5e8);
        section->SetShearModulus(3.5e8);
        section->SetDensity(2700);
        section->SetRayleighDamping(1e-3);
        ChExtruderBeamEuler ex(&sys, mesh, section, h, outlet, speed);
        run(id, sys, mesh, ex, order, h, speed, outlet, radius, contact, updates);
    } else {
        auto inertia = chrono_types::make_shared<ChInertiaCosseratSimple>();
        inertia->SetAsCircularSection(0.01, 2700);
        auto elasticity = chrono_types::make_shared<ChElasticityCosseratSimple>();
        elasticity->SetYoungModulus(5e8);
        elasticity->SetShearModulus(3.5e8);
        elasticity->SetAsCircularSection(0.01);
        auto section = chrono_types::make_shared<ChBeamSectionCosserat>(inertia, elasticity);
        section->SetCircular(true);
        section->SetDrawCircularRadius(0.005);
        ChExtruderBeamIGA ex(&sys, mesh, section, h, outlet, speed, order);
        run(id, sys, mesh, ex, order, h, speed, outlet, radius, contact, updates);
    }
}

int main(int argc, char** argv) {
    csv.open(std::string(argv[1]) + "/cpp.csv");
    csv << std::setprecision(17);
    motion.open(std::string(argv[1]) + "/motion.csv");
    motion << std::setprecision(17);
    ChCoordsys<> along(VNULL, Q_ROTATE_Z_TO_X);
    ChCoordsys<> tilted(VNULL, QuatFromAngleAxis(0.7, ChVector3d(1, 2, 2).GetNormalized()));
    ChCoordsys<> away(ChVector3d(0.004, -0.002, 0.003), tilted.rot);
    scene(0, 0, 0.015, 0.08, along, 0.006, 0, 120);
    scene(1, 0, 0.02, 0.15, tilted, 0.004, 45, 100);
    scene(2, 0, 0.015, 0.08, away, 0, -1, 80);
    scene(3, 1, 0.015, 0.08, along, 0.006, 0, 120);
    scene(4, 2, 0.02, 0.15, tilted, 0.004, 0, 100);
    scene(5, 3, 0.02, 0.15, tilted, 0.005, 50, 120);
    scene(6, 3, 0.015, 0.08, away, 0, -1, 80);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/extruder.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/extruder"
"$out/extruder" "$out" > "$out/log"
