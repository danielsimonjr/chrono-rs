#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-setup.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv with rows of case, index, value. Every case lists the values of one state of the default
# constructors and setters of the industrial kinematics, of TrajectoryInterpolator and of ChRobotActuation:
#  0 spherical default: joints, verbose, tool pose at zero
#  1 the same object after SetupCoords, SetupGeomData, SetVerbose(true): joints, verbose, tool pose at zero, GetFK(q, 6)
#  2 a constructed arm after SetupCoords with moved frames and SetupGeomData: joints, tool pose, GetIK
# 10 SCARA default: joints, verbose, tool pose at zero
# 11 the same object after SetupCoords and SetupGeomData: joints, tool pose
# 12 a constructed SCARA after SetupCoords with moved frames and SetupGeomData (left elbow): joints, tool pose, GetIK
# 13 a SCARA constructed from the moved frames: joints, tool pose, GetIK
# 20 numerical default: joints, verbose
# 21 the same object after SetupCoords: joints, tool pose
# 22 a constructed arm after SetupCoords with moved frames: joints, tool pose
# 23, 24, 25 GetIK without a solution (no substeps, failing substeps, quiet): the joints, 26 GetIK by the substeps
# 27 GetIK of a reachable pose with 1 to 8 iterations and no substeps: the joints of each
# 33, 34, 35, 36 the size and the characters printed by the cases 23 to 26
# 40 joint space default: total, durations and cumulative counts
# 41 after Setup, SetTotalMotionTime and SetDurations: times and the motion at 4 times
# 42 after a second Setup with given durations: times and the motion at 6 times
# 50 operation space default: total, durations and cumulative counts
# 51 after Setup, SetTotalMotionTime and SetDurations: times, GetPositions, GetRotations
# 52, 53, 54 GetPositionFunction and GetRotationFunction of the three pairs of functions at 5 times
# 60 the size and the characters printed by a verbose ChRobotActuation, 61 the current phase names, 62 a quiet one
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
industrial="$root/src/chrono_models/robot/industrial"
cat > "$out/setup.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "chrono_models/robot/ChRobotActuation.h"
#include "chrono_models/robot/industrial/IndustrialKinematics6dofSpherical.h"
#include "chrono_models/robot/industrial/IndustrialKinematicsNdofNumerical.h"
#include "chrono_models/robot/industrial/IndustrialKinematicsSCARA.h"
#include "chrono_models/robot/industrial/TrajectoryInterpolator.h"

using namespace chrono;
using namespace chrono::industrial;
using models::ChRobotActuation;

template <class T>
struct Open : T {
    using T::T;
    bool Verbose() const { return this->m_verbose; }
};
using Spherical = Open<IndustrialKinematics6dofSpherical>;
using Scara = Open<IndustrialKinematicsSCARA>;
using Numerical = Open<IndustrialKinematicsNdofNumerical>;
using Joint = TrajectoryInterpolatorJointSpace;
using Pose = TrajectoryInterpolatorOperationSpace;

struct Table {
    int id, index = 0;
    explicit Table(int i) : id(i) {}
    Table& operator<<(double v) {
        std::cout << id << ',' << index++ << ',' << v << '\n';
        return *this;
    }
    Table& operator<<(const ChVector3d& p) { return *this << p.x() << p.y() << p.z(); }
    Table& operator<<(const ChQuaterniond& q) { return *this << q.e0() << q.e1() << q.e2() << q.e3(); }
    Table& operator<<(const ChCoordsysd& c) { return *this << c.pos << c.rot; }
    Table& operator<<(const ChVectorDynamic<>& v) {
        for (int i = 0; i < v.size(); ++i)
            *this << v(i);
        return *this;
    }
    Table& operator<<(const std::vector<double>& v) {
        for (double d : v)
            *this << d;
        return *this;
    }
    Table& operator<<(const std::string& s) {
        for (unsigned char c : s)
            *this << double(c);
        return *this;
    }
};

// Text that a call prints with the default precision of a stream.
template <class F>
std::string Printed(F call) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    const auto precision = std::cout.precision(6);
    call();
    std::cout.precision(precision);
    std::cout.rdbuf(old);
    return text.str();
}

ChVectorDynamic<> Values(std::initializer_list<double> list) {
    ChVectorDynamic<> v(list.size());
    int i = 0;
    for (double d : list)
        v(i++) = d;
    return v;
}

int main() {
    std::cout << std::setprecision(17);
    const ChCoordsysd base({-.75, .125, 1.}, QuatFromAngleZ(.625) * QuatFromAngleX(-.375));
    const auto q6 = Values({.25, -.5, .375, .75, -.625, .125});
    {
        const double h = .180, a = .250, b = .317, c = .258;
        const auto tcp = Q_ROTATE_Y_TO_Z * Q_FLIP_AROUND_Z;
        std::array<ChCoordsysd, 7> frames{ChCoordsysd(VNULL, Q_ROTATE_Z_TO_Y),
                                          ChCoordsysd({0, h, 0}, QUNIT),
                                          ChCoordsysd({0, h + a, 0}, QUNIT),
                                          ChCoordsysd({0, h + a, 0}, Q_ROTATE_Z_TO_X * Q_ROTATE_X_TO_Y),
                                          ChCoordsysd({b, h + a, 0}, Q_ROTATE_X_TO_Y),
                                          ChCoordsysd({b, h + a, 0}, tcp),
                                          ChCoordsysd({b, h + a - c, 0}, tcp)};
        Spherical arm;
        ChVectorDynamic<> zero(6);
        zero.setZero();
        Table(0) << arm.GetNumJoints() << arm.Verbose() << arm.GetFK(zero);
        arm.SetupCoords(frames);
        arm.SetupGeomData({0., CH_PI_2}, {h, a, b, c});
        arm.SetVerbose(true);
        Table(1) << arm.GetNumJoints() << arm.Verbose() << arm.GetFK(zero) << arm.GetFK(q6, 6);
        Spherical made(frames, {.5, .5}, {1., 1., 1., 1.});
        for (auto& f : frames)
            f = base * f;
        made.SetupCoords(frames);
        made.SetupGeomData({0., CH_PI_2}, {h, a, b, c});
        const auto tool = made.GetFK(q6);
        Table(2) << made.GetNumJoints() << tool << made.GetIK(tool);
    }
    {
        const std::array<double, 5> lengths = {.5, 1, .75, .25, .125};
        std::array<ChCoordsysd, 5> frames;
        const ChVector3d points[] = {VNULL, {1, 0, 0}, {1.75, 0, 0}, {1.75, 0, -.25}, {1.875, 0, -.25}};
        for (int i = 0; i < 5; ++i)
            frames[i] = ChCoordsysd(points[i], QUNIT);
        const auto q = Values({.25, .5, .125, .0625});
        Scara robot;
        ChVectorDynamic<> zero(4);
        zero.setZero();
        Table(10) << robot.GetNumJoints() << robot.Verbose() << robot.GetFK(zero);
        robot.SetupCoords(frames);
        robot.SetupGeomData(lengths, true);
        Table(11) << robot.GetNumJoints() << robot.GetFK(q);
        Scara made(frames, {1, 1, 1, 1, 1}, true);
        for (auto& f : frames)
            f = base * f;
        made.SetupCoords(frames);
        made.SetupGeomData(lengths, false);
        const auto tool = made.GetFK(q);
        Table(12) << made.GetNumJoints() << tool << made.GetIK(tool);
        Scara fresh(frames, lengths, false);
        Table(13) << fresh.GetNumJoints() << fresh.GetFK(q) << fresh.GetIK(tool);
    }
    {
        std::vector<ChCoordsysd> frames = {CSYSNORM, ChCoordsysd({1, 0, 0}), ChCoordsysd({1.5, .5, 0}),
                                           ChCoordsysd({1.75, .5, 0})};
        const auto q = Values({.25, -.5, .375});
        const auto seed = Values({0., -.25, 0.});
        Numerical arm;
        Table(20) << arm.GetNumJoints() << arm.Verbose();
        arm.SetupCoords(frames);
        Table(21) << arm.GetNumJoints() << arm.GetFK(q);
        auto moved = frames;
        for (auto& f : moved)
            f = base * f;
        Numerical made(frames, 1e-8, 20, false, 10);
        made.SetupCoords(moved);
        Table(22) << made.GetNumJoints() << made.GetFK(q);
        const ChCoordsysd far({9, 0, 0});
        struct Run {
            bool substeps, verbose, near;
        };
        const Run runs[] = {{false, true, false}, {true, true, false}, {true, false, false}, {true, true, true}};
        for (int i = 0; i < 4; ++i) {
            // One joint reaches the turn of 2.4 rad only by the substeps.
            const bool near = runs[i].near;
            Numerical solver(near ? std::vector<ChCoordsysd>{CSYSNORM, CSYSNORM} : frames, 1e-8, near ? 3 : 8,
                             runs[i].substeps, near ? 24 : 4);
            solver.SetVerbose(runs[i].verbose);
            ChVectorDynamic<> result;
            const auto text = Printed([&] {
                result = solver.GetIK(near ? solver.GetFK(Values({2.4})) : far, near ? Values({0.}) : seed);
            });
            Table(23 + i) << result;
            Table(33 + i) << double(text.size()) << text;
        }
        Table limited(27);
        for (unsigned int n = 1; n <= 8; ++n) {
            Numerical solver(frames, 1e-8, n, false, 0);
            limited << solver.GetIK(solver.GetFK(q), seed);
        }
    }
    {
        const std::vector<ChVectorDynamic<>> points = {Values({1., -2.}), Values({4., 2.}), Values({4., 0.}),
                                                       Values({2., 1.})};
        const std::vector<ChVectorDynamic<>> next = {Values({0., 0.}), Values({1., -1.}), Values({3., 1.})};
        Joint path;
        auto times = [&](int id) {
            Table t(id);
            t << path.GetTotalMotionTime() << path.GetDurations().size() << path.GetMotionTimesCumulative().size()
              << path.GetDurations() << path.GetMotionTimesCumulative();
            return t;
        };
        times(40);
        path.Setup(8., points, Joint::SpacefunType::POLY345);
        path.SetTotalMotionTime(5.);
        path.SetDurations({1., 2., 3.});
        auto t = times(41);
        for (double s : {0., 2.5, 5.5, 7.75})
            t << path.GetInterpolation(s);
        std::vector<double> given = {1.5, .5};
        path.Setup(2., next, Joint::SpacefunType::LINEAR, &given);
        t = times(42);
        for (double s : {.5, 1.75, 5.5, 8.5, 9.75, 10.})
            t << path.GetInterpolation(s);
    }
    {
        const std::vector<ChCoordsysd> points = {{{0., 0., 0.}, {1., 0., 0., 0.}},
                                                 {{1., 0., 0.}, {.8, .6, 0., 0.}},
                                                 {{1., 2., 0.}, {.5, .5, .5, -.5}},
                                                 {{1., 2., -2.}, {-.6, 0., .8, 0.}}};
        Pose path;
        auto times = [&](int id) {
            Table t(id);
            t << path.GetTotalMotionTime() << path.GetDurations().size() << path.GetMotionTimesCumulative().size()
              << path.GetDurations() << path.GetMotionTimesCumulative();
            return t;
        };
        times(50);
        for (int i = 0; i < 3; ++i) {
            path.Setup(5., points, Pose::PosfunType(i), Pose::SpacefunType::POLY345, Pose::RotfunType(i),
                       Pose::SpacefunType::POLY345);
            if (i == 0) {
                path.SetTotalMotionTime(7.);
                path.SetDurations({1., 2., 3.});
                auto t = times(51);
                for (auto& p : path.GetPositions())
                    t << p;
                for (auto& q : path.GetRotations())
                    t << q;
            }
            Table t(52 + i);
            for (double s : {0., .75, 2.5, 3.25, 4.875})
                t << path.GetPositionFunction()->GetPos(s) << path.GetRotationFunction()->GetQuat(s);
        }
    }
    {
        std::ofstream("setup-start.txt") << "0 0.5\n0.5 1\n";
        std::ofstream("setup-cycle.txt") << "0 1\n0.75 2\n1.5 1\n";
        for (bool verbose : {true, false}) {
            ChRobotActuation act(1, "setup-start.txt", "setup-cycle.txt", "", true);
            act.SetTimeOffsets(.25, .5);
            act.SetVerbose(verbose);
            std::string phases;
            const auto text = Printed([&] {
                for (int i = 0; i <= 24; ++i) {
                    act.Update(i / 8. + 1. / 3.);
                    phases += act.GetCurrentPhase() + "\n";
                }
            });
            Table(verbose ? 60 : 62) << double(text.size()) << text;
            if (verbose) {
                for (int p = 0; p < 5; ++p) {
                    act.SetPhase(static_cast<ChRobotActuation::Phase>(p));
                    phases += act.GetCurrentPhase() + "\n";
                }
                Table(61) << phases;
            }
        }
    }
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/setup.cpp" \
    "$industrial/IndustrialKinematics.cpp" "$industrial/IndustrialKinematics6dofSpherical.cpp" \
    "$industrial/IndustrialKinematicsSCARA.cpp" "$industrial/IndustrialKinematicsNdofNumerical.cpp" \
    "$industrial/TrajectoryInterpolator.cpp" "$root/src/chrono_models/robot/ChRobotActuation.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/setup"
"$out/setup" > "$out/cpp.csv"
