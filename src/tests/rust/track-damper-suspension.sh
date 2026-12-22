#!/usr/bin/env bash
# Usage: bash track-damper-suspension.sh BUILD OUT
# Run the original utils::*SpringTorque, *DamperTorque and *DamperForce functors,
# and the arm-placement lines of ChRotationalDamperSuspension::Construct and
# ChTranslationalDamperSuspension::Construct with M113 hardpoints and a real rigid body
# chassis. The joint and spring objects of those methods are not built.
# cpp.csv (no header). Curve rows: 0, kind, point index, x, y. Law rows: 1, kind,
# coefficient (or 0 for a curve), preload, rest angle, displacement, rate, value.
# Kinds: 0 spring torque linear, 1 spring torque curve, 2 damper torque linear,
# 3 damper torque curve, 4 damper force linear, 5 damper force curve.
# Placement rows: 2, topology (0 rotational, 1 translational), chassis pose, suspension
# location, arm pose, chassis pin, wheel pin, joint orientation wxyz, shock chassis
# point, shock arm point (all xyz in the world frame; shock points are 0 when rotational).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
vehicle="$root/src/chrono_vehicle/tracked_vehicle/suspension"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/damper-suspension.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/utils/ChForceFunctors.h"

using namespace chrono;
struct ChChassis {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    ChSystemNSC system;
    ChChassis() { system.AddBody(body); }
    std::shared_ptr<ChBody> GetBody() { return body; }
    ChSystem* GetSystem() { return &system; }
};
struct Suspension {
    enum PointId { SHOCK_C, SHOCK_A, SPRING_C, SPRING_A, ARM_CHASSIS, ARM_WHEEL, ARM, NUM_POINTS };
    std::string m_name = "arm";
    int m_obj_tag = 0;
    std::shared_ptr<ChBody> m_arm;
    bool translational = false;
    std::vector<ChVector3d> points;
    ChQuaternion<> z2yout;
    ChVector3d GetLocation(PointId which) {
        static const ChVector3d table[NUM_POINTS] = {{-0.3, -0.12, 0.3}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0},
                                                      {0.288, -0.12, 0.134}, {0, -0.12, 0}, {0.144, -0.12, 0.067}};
        if (which == SHOCK_A) return {0.184, -0.12, -0.106};
        return table[which];
    }
    double GetArmMass() { return 75.26; }
    ChVector3d GetArmInertia() { return {0.37, 0.77, 0.77}; }
    void ConstructRotational(std::shared_ptr<ChChassis> chassis, const ChVector3d& location);
    void ConstructTranslational(std::shared_ptr<ChChassis> chassis, const ChVector3d& location);
};
CPP
emit() {  # emit NAME FILE: the placement lines of one Construct, then the exported points.
  {
    echo "void Suspension::Construct$1(std::shared_ptr<ChChassis> chassis, const ChVector3d& location) {"
    sed -n '/^    ChFrame<> susp_to_abs(location);/,/^    m_arm->SetRot(rot);/p' "$vehicle/$2"
    sed -n '/^    ChQuaternion<> z2y = /p' "$vehicle/$2"
    echo "    z2yout = z2y;"
    echo "    this->points = points;"
    echo "}"
  } >> "$tmp/reference.cpp"
}
emit Rotational ChRotationalDamperSuspension.cpp
emit Translational ChTranslationalDamperSuspension.cpp
cat >> "$tmp/reference.cpp" <<'CPP'
void xyz(ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void pose(const ChBody& body) {
    xyz(body.GetPos());
    auto q = body.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}
int main() {
    std::cout << std::setprecision(17);
    const std::vector<std::pair<double, double>> spring = {{-0.5, -8000}, {-0.1, -1000}, {0, 0}, {0.2, 3000}, {0.6, 12000}};
    const std::vector<std::pair<double, double>> damper = {{-3, -900}, {-1, -200}, {0, 0}, {1, 300}, {4, 1500}};
    for (int kind : {1, 3, 5})
        for (size_t i = 0; i < 5; ++i)
            std::cout << "0," << kind << ',' << i << ',' << (kind == 1 ? spring : damper)[i].first << ','
                      << (kind == 1 ? spring : damper)[i].second << '\n';
    ChLinkRSDA rsda;
    ChLinkTSDA tsda;
    utils::LinearSpringTorque linear_spring(2.5e4, -1e4);
    utils::NonlinearSpringTorque curve_spring(spring, -1e4);
    utils::LinearDamperTorque linear_torque(5e2);
    utils::NonlinearDamperTorque curve_torque(damper);
    utils::LinearDamperForce linear_force(1e2);
    utils::NonlinearDamperForce curve_force(damper);
    const double rest = 0.05;
    for (double x : {-1.0, -0.6, -0.5, -0.3, -0.1, -0.05, 0.0, 0.05, 0.1, 0.25, 0.65, 0.6, 0.7, 1.0}) {
        std::cout << "1,0,25000,-10000," << rest << ',' << x << ",0," << linear_spring.evaluate(0, rest, rest + x, 0, rsda) << '\n';
        std::cout << "1,1,0,-10000," << rest << ',' << x << ",0," << curve_spring.evaluate(0, rest, rest + x, 0, rsda) << '\n';
    }
    for (double v : {-5.0, -3.0, -2.0, -1.0, -0.2, 0.0, 0.5, 1.0, 2.5, 4.0, 4.1, 9.0}) {
        std::cout << "1,2,500,0,0,0," << v << ',' << linear_torque.evaluate(0, 0, 0, v, rsda) << '\n';
        std::cout << "1,3,0,0,0,0," << v << ',' << curve_torque.evaluate(0, 0, 0, v, rsda) << '\n';
        std::cout << "1,4,100,0,0,0," << v << ',' << linear_force.evaluate(0, 0, 0, v, tsda) << '\n';
        std::cout << "1,5,0,0,0,0," << v << ',' << curve_force.evaluate(0, 0, 0, v, tsda) << '\n';
    }
    const ChFrame<> frames[] = {ChFrame<>(),
                                ChFrame<>({0, 0, 0}, QuatFromAngleZ(.3)),
                                ChFrame<>({1, -2, .75}, QuatFromAngleX(.4) * QuatFromAngleZ(-.16)),
                                ChFrame<>({-3, .5, 1.25}, QuatFromAngleY(-.2) * QuatFromAngleX(.1))};
    const ChVector3d locations[] = {{-0.655, 1.0795, -0.215}, {-1.322, -1.0795, -0.215}, {-3.322, 1.0795, -0.215},
                                    {0, 0, 0}, {0.1, 0.2, -0.3}};
    for (int topology : {0, 1})
        for (const auto& frame : frames)
            for (const auto& location : locations) {
                auto chassis = std::make_shared<ChChassis>();
                chassis->body->SetPos(frame.GetPos());
                chassis->body->SetRot(frame.GetRot());
                Suspension suspension;
                if (topology) suspension.ConstructTranslational(chassis, location);
                else suspension.ConstructRotational(chassis, location);
                std::cout << "2," << topology;
                pose(*chassis->body);
                xyz(location);
                pose(*suspension.m_arm);
                xyz(suspension.points[Suspension::ARM_CHASSIS]);
                xyz(suspension.points[Suspension::ARM_WHEEL]);
                auto q = suspension.z2yout;
                std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                if (topology) {
                    xyz(suspension.points[Suspension::SHOCK_C]);
                    xyz(suspension.points[Suspension::SHOCK_A]);
                } else {
                    xyz(ChVector3d(0, 0, 0));
                    xyz(ChVector3d(0, 0, 0));
                }
                std::cout << '\n';
            }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
