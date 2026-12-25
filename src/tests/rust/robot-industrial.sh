#!/usr/bin/env bash
# Usage: bash robot-industrial.sh BUILD OUT (shared Chrono_core)
# The procedural and CAD industrial robots on a ChSystemNSC with SPARSE_LU, or SPARSE_QR for the SCARA: IndustrialRobot, IndustrialRobot6dof,
# IndustrialRobotSCARA, IndustrialRobot6dofCAD and IndustrialRobotSCARA_CAD. cpp.csv without a header:
#   0,run,step,time, GetMotorsPos, GetMotorsPosDt, GetMotorsPosDt2, GetMotorsForce, GetEncoderReading [n each],
#     TCP pose, pose of the attached body or of the base (poses are xyz, wxyz)
#   1,run,flag,limit, target pose, TCP pose, GetMotorsPos, setpoints   SetPoseTCP: the exit flag and the iteration limit
#   2,run,index, mass, center of mass pose            GetBodies after the constructor and after SetBaseFrame
#   3,run,index, pose                                  GetMarkers at the same times
#   4,run, GetMass, GetLengths
#   5,run,angles[6], GetMotorsPos(true)[6]             wrapped angles
# Runs: 0 a six-axis arm through reversals with a tilted base, 1 the same with a body attached at step 20 and released at
# step 40, the motors disabled at step 60 and active again at step 70, 2 a SCARA whose screw stays at zero, 3 and 4 the CAD
# robots, 5 a six-axis CAD robot without a base; 10 to 15 SetPoseTCP.
# The linear motor of the compiled SCARA is horizontal and its passive links weld the screw, so motors 3 and 4 keep zero
# and their efforts, which depend on the solver, are written as 0.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/robot-industrial.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/industrial/IndustrialRobot6dof.h"
#include "chrono_models/robot/industrial/IndustrialRobot6dofCAD.h"
#include "chrono_models/robot/industrial/IndustrialRobotSCARA.h"
#include "chrono_models/robot/industrial/IndustrialRobotSCARA_CAD.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
using namespace chrono;
using namespace chrono::industrial;

void put(double x) {
    if (!std::isfinite(x)) throw std::runtime_error("value is not finite");
    std::cout << ',' << x;
}
void put(const ChVectorDynamic<>& v) { for (int i = 0; i < v.size(); ++i) put(v[i]); }
void put(const ChVector3d& p) { put(p.x()); put(p.y()); put(p.z()); }
void put(const ChFramed& f) {
    put(f.GetPos());
    const auto& q = f.GetRot();
    put(q.e0()); put(q.e1()); put(q.e2()); put(q.e3());
}
void setup(ChSystemNSC& sys, bool scara = false) {
    sys.SetNumThreads(1);
    // The rows of the compiled SCARA are redundant.
    sys.SetSolverType(scara ? ChSolver::Type::SPARSE_QR : ChSolver::Type::SPARSE_LU);
    sys.SetGravitationalAcceleration({0, -9.81, 0});
}
void layout(int run, IndustrialRobot& robot) {
    int i = 0;
    for (auto& b : robot.GetBodies()) {
        std::cout << 2 << ',' << run << ',' << i++;
        put(b->GetMass());
        put(ChFramed(b->GetFrameCOMToAbs()));
        std::cout << '\n';
    }
    i = 0;
    for (auto& m : robot.GetMarkers()) {
        // UpdateFlags::UPDATE_ALL refreshes the absolute frame after SetBaseFrame.
        m->GetBody()->Update(0, UpdateFlags::UPDATE_ALL);
        std::cout << 3 << ',' << run << ',' << i++;
        put(ChFramed(m->GetAbsFrame()));
        std::cout << '\n';
    }
}
template <class Robot>
void size(int run, Robot& robot) {
    std::cout << 4 << ',' << run;
    put(robot.GetMass());
    for (double l : robot.GetLengths()) put(l);
    std::cout << '\n';
}
void row(int run, int step, IndustrialRobot& robot, const ChFramed& other, bool scara) {
    auto force = robot.GetMotorsForce();
    if (scara) force[2] = force[3] = 0;
    std::cout << 0 << ',' << run << ',' << step << ',' << robot.GetSystem()->GetChTime();
    put(robot.GetMotorsPos()); put(robot.GetMotorsPosDt()); put(robot.GetMotorsPosDt2()); put(force);
    put(robot.GetEncoderReading());
    put(ChFramed(robot.GetMarkerTCP()->GetAbsFrame()));
    put(other);
    std::cout << '\n';
}
ChVectorDynamic<> command(double t, int n) {
    const double amplitude[] = {.5, .25, -.375, .625, .375, -.5};
    ChVectorDynamic<> q(n);
    for (int i = 0; i < n; ++i) q[i] = n == 4 && i > 1 ? 0 : amplitude[i] * std::sin((i % 2 ? 2 : 3) * CH_2PI * t) + .25 * t;
    return q;
}
void drive(int run, IndustrialRobot& robot, int n, int steps, std::shared_ptr<ChBody> box) {
    auto& sys = *robot.GetSystem();
    for (int step = 1; step <= steps; ++step) {
        const double t = sys.GetChTime();
        if (box && step == 20) robot.AttachBody(box, robot.GetEndEffector(), ChFramed(robot.GetMarkerTCP()->GetAbsFrame()));
        if (box && step == 40) robot.DetachBody(box, false);
        if (box && step == 60) robot.SetMotorsDisabled(true);
        if (box && step == 70) {
            // Continue from the pose that the free arm reached.
            robot.SetMotorsDisabled(false);
            robot.SetSetpoints(robot.GetMotorsPos(), t);
        }
        if (!box || step < 60) robot.SetSetpoints(command(t, n), t);
        if (!sys.DoStepDynamics(1. / 256)) throw std::runtime_error("failed step");
        robot.UpdateEncoder();
        // A disabled motor and a linear one do not get the accelerations of the step from the solver: refresh the reading.
        for (auto& m : robot.GetMotors())
            if (robot.GetMotorsDisabled() || std::dynamic_pointer_cast<ChLinkMotorLinear>(m))
                static_cast<ChLinkBase&>(*m).Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
        row(run, step, robot, ChFramed(box ? box->GetFrameCOMToAbs() : robot.GetBase() ? robot.GetBase()->GetFrameCOMToAbs() : sys.GetBodies()[0]->GetFrameCOMToAbs()), n == 4);
    }
}
std::shared_ptr<ChBody> load(ChSystemNSC& sys) {
    auto box = std::make_shared<ChBody>();
    box->SetMass(2.75);
    box->SetInertiaXX({.04, .065, .085});
    box->SetPos({.5, -.25, .125});
    box->SetRot(QuatFromAngleX(.25));
    box->SetFixed(true);
    sys.AddBody(box);
    return box;
}
void teach(int run, IndustrialRobot& robot, const ChFramed& target, unsigned int limit) {
    const int flag = (int)robot.SetPoseTCP(target, limit);
    std::cout << 1 << ',' << run << ',' << flag << ',' << limit;
    put(target);
    put(ChFramed(robot.GetMarkerTCP()->GetAbsFrame()));
    put(robot.GetMotorsPos());
    for (auto& f : robot.GetMotionFunctions()) put(f->GetVal(0));
    std::cout << '\n';
}
// Bodies and markers as the SolidWorks export names them, at the assembly pose of the procedural robot.
template <class Robot>
void imported(ChSystemNSC& sys, Robot& source, const std::vector<std::string>& names, int first, bool base) {
    auto ground = std::make_shared<ChBodyAuxRef>();
    ground->SetName("SLDW_GROUND");
    ground->SetFixed(true);
    sys.Add(ground);
    int i = 0;
    for (auto& b : source.GetBodies()) {
        auto copy = std::make_shared<ChBodyAuxRef>();
        copy->SetName(names[i] + "-1");
        copy->SetMass(.5 + .25 * i);
        copy->SetInertiaXX({.0625 + .03125 * i, .125, .09375});
        copy->SetPos(b->GetPos());
        copy->SetRot(QuatFromAngleY(.125 * i));
        copy->SetFixed(i == 0);
        if (i || base) sys.Add(copy);
        ++i;
    }
    auto markers = source.GetMarkers();
    for (size_t k = 0; k < markers.size(); ++k) {
        auto marker = std::make_shared<ChMarker>();
        marker->SetName(k + 1 == markers.size() ? "MARKER_TCP" : "MARKER_" + std::to_string(k + first));
        ground->AddMarker(marker);
        marker->ImposeAbsoluteTransform(ChFramed(markers[k]->GetAbsFrame()));
    }
}
const std::array<double, 4> lengths = {.18, .25, .317, .258};
const std::array<double, 5> scara = {.5, .375, .25, .125, .0625};
const std::vector<std::string> six = {"base", "shoulder", "biceps", "elbow", "forearm", "wrist", "end_effector"};

int main() {
    std::cout << std::setprecision(17);
    const ChFramed base({.125, -.5, 1.25}, QuatFromAngleX(.5) * QuatFromAngleY(-.375));
    const ChFramed second({-.25, .375, .5}, QuatFromAngleZ(.25));
    for (int run : {0, 1}) {
        ChSystemNSC sys;
        setup(sys);
        auto box = run ? load(sys) : nullptr;
        IndustrialRobot6dof robot(&sys, lengths, base);
        for (int i = 1; i < 7; ++i) robot.GetBodies()[i]->SetMass(.25 + .25 * i);
        layout(run, robot);
        size(run, robot);
        drive(run, robot, 6, run ? 90 : 80, box);
    }
    {
        ChSystemNSC sys;
        setup(sys, true);
        IndustrialRobotSCARA robot(&sys, scara);
        layout(2, robot);
        size(2, robot);
        drive(2, robot, 4, 60, nullptr);
    }
    for (int run : {3, 5}) {
        ChSystemNSC other, sys;
        setup(sys);
        IndustrialRobot6dof source(&other, lengths);
        auto names = six;
        if (run == 3) names[1] = "turret";
        imported(sys, source, names, 1, run == 3);
        if (run == 5) names.erase(names.begin());
        IndustrialRobot6dofCAD robot(&sys, base, 7, names);
        layout(run, robot);
        size(run, robot);
        drive(run, robot, 6, 30, nullptr);
    }
    {
        ChSystemNSC other, sys;
        setup(sys, true);
        // The axes of the CAD assembly are those that the lengths are read along.
        IndustrialRobotSCARA source(&other, scara, ChFramed(VNULL, Q_ROTATE_Y_TO_Z));
        imported(sys, source, {"base", "biceps", "forearm", "screw", "end_effector"}, 0, true);
        IndustrialRobotSCARA_CAD robot(&sys, ChFramed({.25, .5, -.125}, Q_ROTATE_Z_TO_Y), 2, {"base", "biceps", "forearm", "screw", "end_effector"});
        layout(4, robot);
        size(4, robot);
        drive(4, robot, 4, 30, nullptr);
    }
    // SetBaseFrame at rest and from a pose in motion. The compiled function adds the frame to the present one.
    {
        ChSystemNSC sys;
        setup(sys);
        IndustrialRobot6dof robot(&sys, lengths);
        drive(6, robot, 6, 10, nullptr);
        robot.SetBaseFrame(base);
        layout(6, robot);
        robot.SetBaseFrame(second);
        layout(7, robot);
        // SetBaseFrame leaves the links with the rows of the old place, so the next step would push the arm apart.
        sys.ForceUpdate();
        drive(7, robot, 6, 10, nullptr);
    }
    // SetPoseTCP: the target of known joint values, too few iterations, the present frame, a body in the gripper, a large
    // turn and a pose taught in motion, each with three steps after it.
    for (int run : {10, 11, 12, 13, 14, 15}) {
        ChSystemNSC sys;
        setup(sys);
        ChFramed target;
        {
            ChSystemNSC other;
            setup(other);
            IndustrialRobot6dof guide(&other, lengths, base);
            const double goal = run == 14 ? .75 : .25;
            for (int i = 0; i < 40; ++i) {
                ChVectorDynamic<> q(6);
                q << goal, -goal, .5 * goal, goal, -.5 * goal, 1.5 * goal;
                // Run 15 teaches a pose close to the one of its motion, because the jump becomes the rate of the motors.
                if (run == 15) q = command(9. / 256, 6).array() + .02;
                q *= std::min(1., i / 20.);
                guide.SetSetpoints(q, other.GetChTime());
                other.DoStepDynamics(1. / 256);
            }
            target = ChFramed(guide.GetMarkerTCP()->GetAbsFrame());
        }
        auto box = run == 13 ? load(sys) : nullptr;
        IndustrialRobot6dof robot(&sys, lengths, base);
        if (run == 12) target = ChFramed(robot.GetMarkerTCP()->GetAbsFrame());
        if (box) robot.AttachBody(box, robot.GetEndEffector(), ChFramed(robot.GetMarkerTCP()->GetAbsFrame()));
        if (run == 15) drive(run, robot, 6, 10, nullptr);
        teach(run, robot, target, run == 11 ? 2 : 10);
        for (int step = 1; step <= 3; ++step) {
            if (!sys.DoStepDynamics(1. / 256)) throw std::runtime_error("failed step");
            robot.UpdateEncoder();
            row(run, step + 100, robot, ChFramed(box ? box->GetFrameCOMToAbs() : robot.GetBase()->GetFrameCOMToAbs()), false);
        }
    }
    // Wrapped angles beyond half a turn and a whole turn.
    {
        ChSystemNSC sys;
        setup(sys);
        IndustrialRobot6dof robot(&sys, lengths);
        for (int i = 1; i <= 80; ++i) {
            ChVectorDynamic<> q(6);
            q << .1 * i, -.05 * i, 0, .1 * i, 0, -.1 * i;
            robot.SetSetpoints(q, sys.GetChTime());
            if (!sys.DoStepDynamics(1. / 64)) throw std::runtime_error("failed step");
            if (i % 8 == 0) {
                std::cout << 5 << ',' << i;
                put(robot.GetMotorsPos());
                put(robot.GetMotorsPos(true));
                std::cout << '\n';
            }
        }
    }
}
CPP
models="$root/src/chrono_models/robot/industrial"
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" "$models"/IndustrialRobot*.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
