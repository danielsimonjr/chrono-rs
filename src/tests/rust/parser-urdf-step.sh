#!/usr/bin/env bash
# Usage: bash src/tests/rust/parser-urdf-step.sh BUILD OUT [ITERATIONS] (shared Chrono_core, liburdfdom-dev)
# OUT/parser-urdf-step.csv from the real ChParserURDF: PopulateSystem of the four-link model of
# rust/tests/parser-urdf-step.urdf with each joint type and actuation type, then 20 steps of 2 ms of ChSystemNSC, gravity
# -9.81 m/s^2 along Z and ChSolverPSOR with ITERATIONS iterations (default 60000), tolerance zero (20000 give the same to 2.4e-12). Rows:
#   case,CASE,TYPE,ACTUATION,FREE,SPIN,FIXES: the joint type (0 revolute, 1 continuous, 2 prismatic, 3 planar, 4 floating, 5
#     fixed), the actuation type of all joints (-1 passive, 0 position, 1 speed, 2 force), whether the base has inertia,
#     the initial speed along the joint axis and whether the links are changed after the load to the documented ones:
#     the limits of revolute and prismatic joints on the coordinate of the child, ChLinkLockPlanar for a planar joint and
#     the joint axis for linear motors (the class makes other links; see rust/src/urdf/populate.rs).
#   body,CASE,NAME,TAG,FIXED,mass,inertia XX,inertia XY,COM position,COM rotation,reference position,reference rotation: after the load.
#   link,CASE,NAME,TAG,BODY1,BODY2,frame 1 in the reference axes of body 1 (position, rotation),frame 2 likewise.
#   step,CASE,STEP,NAME,COM position,rotation,velocity,angular velocity in body axes: steps 0 (the assigned state), 1, 2, 5,
#     10 and 20.
#   motor,CASE,STEP,value of GetMotorPos/GetMotorAngle of the joint under test.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-urdf-step.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/chrono_parsers"
sed 's/^@CHRONO_[A-Z]*@$//' "$root/src/chrono_parsers/ChConfigParsers.h.in" > "$tmp/chrono_parsers/ChConfigParsers.h"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorLinear.h"
#include "chrono/physics/ChLinkMotorRotation.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_parsers/urdf/ChParserURDF.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace chrono;
using chrono::parsers::ChParserURDF;
void Put(double x) { std::cout << ',' << x; }
void Put(const ChVector3d& v) { Put(v.x()), Put(v.y()), Put(v.z()); }
void Put(const ChQuaterniond& q) { Put(q.e0()), Put(q.e1()), Put(q.e2()), Put(q.e3()); }
void Replace(std::string& text, const std::string& key, const std::string& value) {
    text.replace(text.rfind(key), key.size(), value);
}
struct Case { int type, act; bool free; double spin; bool fixes; };
int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    std::ifstream in(argv[1]);
    std::stringstream text;
    text << in.rdbuf();
    const std::string dir = argv[2];
    const int iterations = std::stoi(argv[3]);
    const char* names[] = {"revolute", "continuous", "prismatic", "planar", "floating", "fixed"};
    std::vector<Case> cases;
    for (int type = 0; type < 6; type++) cases.push_back({type, -1, true, 2, false});
    cases.push_back({0, -1, false, -2, false});
    for (int type = 0; type < 3; type++)
        for (int act = 0; act < 3; act++) cases.push_back({type, act, true, 0.5, false});
    cases.push_back({0, -1, true, 2, true});
    cases.push_back({0, -1, false, -2, true});
    cases.push_back({2, -1, true, 2, true});
    cases.push_back({2, -1, false, -2, true});
    cases.push_back({3, -1, true, 2, true});
    for (int act = 0; act < 3; act++) cases.push_back({2, act, true, 0.5, true});
    for (size_t k = 0; k < cases.size(); k++) {
        const Case c = cases[k];
        std::cout << "case," << k << ',' << c.type << ',' << c.act << ',' << c.free << ',' << c.spin << ',' << c.fixes << '\n';
        std::string model = text.str();
        Replace(model, "\"TYPE\"", std::string("\"") + names[c.type] + "\"");
        Replace(model, "\"base\">ROOT", c.free ? "\"base\"><inertial><origin xyz='0.02 0.01 -0.1' rpy='0 0 0.3'/><mass value='6'/>"
            "<inertia ixx='0.1' ixy='0.01' ixz='0' iyy='0.12' iyz='0' izz='0.15'/></inertial>" : "\"base\">");
        const std::string file = dir + "/case.urdf";
        std::ofstream(file) << model;
        ChParserURDF parser(file);
        parser.SetRootInitPose(ChFrame<>(ChVector3d(0.1, -0.2, 0.5), QuatFromAngleX(0.2) * QuatFromAngleZ(0.4)));
        if (c.act >= 0) parser.SetAllJointsActuationType(ChParserURDF::ActuationType(c.act));
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        sys.SetSolverType(ChSolver::Type::PSOR);
        sys.GetSolver()->AsIterative()->SetMaxIterations(iterations);
        sys.GetSolver()->AsIterative()->SetTolerance(0);
        parser.PopulateSystem(sys);
        auto base = parser.GetRootChBody();
        auto arm = parser.GetChBody("arm");
        auto hand = parser.GetChBody("hand");
        // The joint axis in the arm, from the text.
        const ChVector3d axis = ChVector3d(1, 2, -0.5).GetNormalized();
        ChVector3d d1, d2, d3;
        ChVector3d(1, 2, -0.5).GetDirectionAxesAsX(d1, d2, d3);
        if (c.fixes) {
            auto link = sys.SearchLink("hinge");
            auto joint = std::dynamic_pointer_cast<ChLinkLock>(link);
            ChFrame<> frame = arm->GetFrameRefToAbs();
            frame.SetRot(frame.GetRotMat() * ChMatrix33<>(d2, d3, d1));
            // The coordinate of marker 1 (the parent) in marker 2 is the opposite of the joint coordinate.
            if (c.type == 0) joint->LimitRz().SetMin(-0.03), joint->LimitRz().SetMax(0.02);
            if (c.type == 2 && c.act < 0) {
                joint->LimitRz().SetActive(false);
                joint->LimitZ().SetActive(true);
                joint->LimitZ().SetMin(-0.03);
                joint->LimitZ().SetMax(0.02);
            }
            if (c.type == 3) {
                sys.RemoveLink(link);
                auto planar = chrono_types::make_shared<ChLinkLockPlanar>();
                planar->Initialize(base, arm, frame);
                planar->SetName("hinge");
                sys.AddLink(planar);
            }
            if (auto motor = std::dynamic_pointer_cast<ChLinkMotorLinear>(link)) motor->Initialize(base, arm, frame);
        }
        for (auto body : {std::shared_ptr<ChBody>(base), arm, hand}) {
            auto aux = std::dynamic_pointer_cast<ChBodyAuxRef>(body);
            std::cout << "body," << k << ',' << body->GetName() << ',' << body->GetTag() << ',' << body->IsFixed();
            Put(body->GetMass()), Put(body->GetInertiaXX()), Put(body->GetInertiaXY());
            Put(body->GetPos()), Put(body->GetRot()), Put(aux->GetFrameRefToAbs().GetPos()), Put(aux->GetFrameRefToAbs().GetRot());
            std::cout << '\n';
        }
        for (const char* name : {"hinge", "wrist"}) {
            auto link = std::dynamic_pointer_cast<ChLink>(parser.GetChLink(name));
            ChFrame<> f[2];
            ChBody* b[2] = {dynamic_cast<ChBody*>(link->GetBody1()), dynamic_cast<ChBody*>(link->GetBody2())};
            if (auto lock = std::dynamic_pointer_cast<ChLinkMarkers>(link)) {
                f[0] = ChFrame<>(lock->GetMarker1()->GetAbsCoordsys());
                f[1] = ChFrame<>(lock->GetMarker2()->GetAbsCoordsys());
            } else {
                f[0] = link->GetFrame1Abs();
                f[1] = link->GetFrame2Abs();
            }
            std::cout << "link," << k << ',' << name << ',' << link->GetTag() << ',' << b[0]->GetName() << ',' << b[1]->GetName();
            for (int i = 0; i < 2; i++) {
                ChFrame<> local = ChFrame<>(b[i]->GetFrameRefToAbs().GetCoordsys()).TransformParentToLocal(f[i]);
                Put(local.GetPos()), Put(local.GetRot());
            }
            std::cout << '\n';
        }
        if (c.act == 0) parser.SetMotorFunction("hinge", chrono_types::make_shared<ChFunctionSine>(0.05, 3, 0.2, -0.01));
        if (c.act == 1) parser.SetMotorFunction("hinge", chrono_types::make_shared<ChFunctionRamp>(0.5, 20));
        if (c.act == 2) parser.SetMotorFunction("hinge", chrono_types::make_shared<ChFunctionSine>(3, 5, 0.7, 0.4));
        // The base moves with a rigid velocity field, the arm also along or about the joint axis.
        const ChVector3d v(0.3, -0.2, 0.1), w = c.free ? ChVector3d(0.5, -0.4, 0.6) : VNULL;
        const ChVector3d origin = arm->GetFrameRefToAbs().GetPos();
        const ChVector3d n = arm->GetFrameRefToAbs().TransformDirectionLocalToParent(axis) * c.spin;
        const ChVector3d v0 = c.free ? v : VNULL;
        const bool slides = c.type == 2, turns = c.type < 2 || c.type == 4;
        auto Move = [&](ChBody& b, bool moving) {
            if (b.IsFixed()) return;
            const ChVector3d ww = w + (moving && turns ? n : VNULL);
            b.SetPosDt(v0 + w.Cross(origin - base->GetPos()) + ww.Cross(b.GetPos() - origin) + (moving && slides ? n * 0.25 : VNULL));
            b.SetAngVelParent(ww);
        };
        Move(*base, false);
        Move(*arm, true);
        Move(*hand, true);
        for (int step = 0; step <= 20; step++) {
            if (step) sys.DoStepDynamics(2e-3);
            if (step != 0 && step != 1 && step != 2 && step != 5 && step != 10 && step != 20) continue;
            for (auto body : {std::shared_ptr<ChBody>(base), arm, hand}) {
                std::cout << "step," << k << ',' << step << ',' << body->GetName();
                Put(body->GetPos()), Put(body->GetRot()), Put(body->GetPosDt()), Put(body->GetAngVelLocal());
                std::cout << '\n';
            }
            if (c.act < 0 || !step) continue;
            auto motor = parser.GetChMotor("hinge");
            double value = 0;
            if (auto r = std::dynamic_pointer_cast<ChLinkMotorRotation>(motor)) value = r->GetMotorAngle();
            if (auto l = std::dynamic_pointer_cast<ChLinkMotorLinear>(motor)) value = l->GetMotorPos();
            std::cout << "motor," << k << ',' << step << ',' << value << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$tmp" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    -I/usr/include/urdfdom -I/usr/include/urdfdom_headers "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/urdf/ChParserURDF.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -lurdfdom_model -lconsole_bridge -ltinyxml2 -o "$tmp/reference"
"$tmp/reference" "$root/rust/tests/parser-urdf-step.urdf" "$tmp" "${3:-60000}" 2>/dev/null > "$out/parser-urdf-step.csv"
