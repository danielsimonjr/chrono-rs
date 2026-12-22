#!/usr/bin/env bash
# Usage: bash track-idler.sh BUILD OUT
# Run the original DistanceIdlerFunction, the utils::LinearSpringDamperForce and
# NonlinearSpringDamperForce functors, and the carrier placement lines of
# ChDistanceIdler::Construct and ChTranslationalIdler::Construct with M113 hardpoints
# and a real rigid body chassis. The joint, actuator and spring objects are not built.
# cpp.csv (no header). Curve rows: 0, kind, point index, x, y (kind 1 spring, 3 damper).
# Law rows: 1, kind (0 linear, 1 curve), spring coefficient, damping coefficient, preload,
# free length, length, rate, force. Ramp rows: 3, time, initial, final, t, value.
# Placement rows: 2, topology (0 distance, 1 translational), pitch angle, chassis pose,
# idler location, carrier pose, chassis point, wheel point, joint orientation wxyz, tensioner
# end points A and B, then the length of the end point separation (xyz in the world frame).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
idler="$root/src/chrono_vehicle/tracked_vehicle/idler"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/idler.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/functions/ChFunctionBase.h"
#include "chrono/physics/ChBody.h"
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
CPP
sed -n '/^class DistanceIdlerFunction/,/^};/p' "$idler/ChDistanceIdler.cpp" >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'
struct Idler {
    enum PointId { CARRIER, CARRIER_WHEEL, CARRIER_CHASSIS, MOTOR_CARRIER, MOTOR_ARM, NUM_POINTS };
    enum TsdaId { TSDA_CARRIER = MOTOR_CARRIER, TSDA_CHASSIS = MOTOR_ARM };
    std::string m_name = "idler";
    int m_obj_tag = 0;
    std::shared_ptr<ChBody> m_carrier;
    std::vector<ChVector3d> m_points;
    ChQuaternion<> joint;
    double init_dist = 0;
    double pitch = 0;
    double GetCarrierMass() { return 10; }
    ChVector3d GetCarrierInertia() { return {0.04, 0.04, 0.04}; }
    double GetPrismaticPitchAngle() { return pitch; }
    ChVector3d GetLocation(PointId which) {
        // M113_RS carrier hardpoints, with the distance and translational tensioner points.
        return table(which);
    }
    ChVector3d table(int which) {
        static const ChVector3d distance[NUM_POINTS] = {{0, -0.1, 0}, {0, 0, 0}, {0, -0.1, 0.1275}, {-0.09, -0.1, -0.09}, {-0.22, -0.1, 0.1}};
        static const ChVector3d translational[NUM_POINTS] = {{0, -0.1, 0}, {0, 0, 0}, {0, -0.2, 0}, {0, -0.2, 0}, {-0.5, -0.2, 0}};
        return use_distance ? distance[which] : translational[which];
    }
    bool use_distance = true;
    void ConstructDistance(std::shared_ptr<ChChassis> chassis, const ChVector3d& location);
    void ConstructTranslational(std::shared_ptr<ChChassis> chassis, const ChVector3d& location);
};
CPP
emit() {  # emit NAME FILE POINTS: placement lines of one Construct, plus the tensioner and joint values.
  {
    echo "void Idler::Construct$1(std::shared_ptr<ChChassis> chassis, const ChVector3d& location) {"
    sed -n '/^    ChFrame<> idler_to_abs(location);/,/^    m_carrier->SetRot(idler_to_abs.GetRot());/p' "$idler/$2"
    if [ "$1" = Translational ]; then
      echo "    m_points = points;"
      echo "    joint = idler_to_abs.GetRot() * QuatFromAngleY(CH_PI_2 + GetPrismaticPitchAngle());"
    else
      echo "    joint = idler_to_abs.GetRot() * QuatFromAngleX(CH_PI_2);"
      sed -n '/^    double init_dist = /p' "$idler/$2"
      echo "    this->init_dist = init_dist;"
    fi
    echo "}"
  } >> "$tmp/reference.cpp"
}
emit Distance ChDistanceIdler.cpp
emit Translational ChTranslationalIdler.cpp
cat >> "$tmp/reference.cpp" <<'CPP'
void xyz(ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void pose(const ChBody& body) {
    xyz(body.GetPos());
    auto q = body.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}
int main() {
    std::cout << std::setprecision(17);
    const std::vector<std::pair<double, double>> spring = {{-0.2, -9e4}, {-0.05, -2e4}, {0, 0}, {0.1, 3e4}, {0.4, 2e5}};
    const std::vector<std::pair<double, double>> damper = {{-2, -6e3}, {-0.5, -1e3}, {0, 0}, {0.5, 2e3}, {3, 1.5e4}};
    for (int kind : {1, 3})
        for (size_t i = 0; i < 5; ++i)
            std::cout << "0," << kind << ',' << i << ',' << (kind == 1 ? spring : damper)[i].first << ','
                      << (kind == 1 ? spring : damper)[i].second << '\n';
    ChLinkTSDA tsda;
    utils::LinearSpringDamperForce linear(1e6, 1.4e4, 2e4);
    utils::NonlinearSpringDamperForce curve(spring, damper, 2e4);
    for (double length : {0.5, 0.7, 0.75, 0.76, 0.9, 1.2, 1.5})
        for (double rate : {-3.0, -0.5, -0.1, 0.0, 0.5, 4.0}) {
            std::cout << "1,0,1000000,14000,20000,0.75," << length << ',' << rate << ','
                      << linear.evaluate(0, 0.75, length, rate, tsda) << '\n';
            std::cout << "1,1,0,0,20000,0.75," << length << ',' << rate << ','
                      << curve.evaluate(0, 0.75, length, rate, tsda) << '\n';
        }
    for (double t : {-0.1, 0.0, 0.05, 0.1, 0.299, 0.3, 0.31, 2.0}) {
        DistanceIdlerFunction f(0.3, 0.24, 0.35);
        std::cout << "3,0.3,0.24,0.35," << t << ',' << f.GetVal(t) << '\n';
    }
    const ChFrame<> frames[] = {ChFrame<>(),
                                ChFrame<>({0, 0, 0}, QuatFromAngleZ(.3)),
                                ChFrame<>({1, -2, .75}, QuatFromAngleX(.4) * QuatFromAngleZ(-.16)),
                                ChFrame<>({-3, .5, 1.25}, QuatFromAngleY(-.2) * QuatFromAngleX(.1))};
    const ChVector3d locations[] = {{-3.95, 1.0795, -0.12}, {-3.95, -1.0795, -0.12}, {0, 0, 0}, {0.1, 0.2, -0.3}};
    for (int topology : {0, 1})
        for (double pitch : (topology ? std::vector<double>{0, 0.2, -0.35} : std::vector<double>{0}))
            for (const auto& frame : frames)
                for (const auto& location : locations) {
                    auto chassis = std::make_shared<ChChassis>();
                    chassis->body->SetPos(frame.GetPos());
                    chassis->body->SetRot(frame.GetRot());
                    Idler idler;
                    idler.pitch = pitch;
                    idler.use_distance = topology == 0;
                    idler.m_points.assign(Idler::NUM_POINTS, ChVector3d(0, 0, 0));
                    if (topology) idler.ConstructTranslational(chassis, location);
                    else idler.ConstructDistance(chassis, location);
                    std::cout << "2," << topology << ',' << pitch;
                    pose(*chassis->body);
                    xyz(location);
                    pose(*idler.m_carrier);
                    xyz(idler.m_points[Idler::CARRIER_CHASSIS]);
                    xyz(idler.m_points[Idler::CARRIER_WHEEL]);
                    auto q = idler.joint;
                    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                    auto a = topology ? idler.m_points[Idler::TSDA_CHASSIS] : idler.m_points[Idler::MOTOR_ARM];
                    auto b = topology ? idler.m_points[Idler::TSDA_CARRIER] : idler.m_points[Idler::MOTOR_CARRIER];
                    xyz(a);
                    xyz(b);
                    std::cout << ',' << (b - a).Length() << ',' << (topology ? 0.0 : idler.init_dist) << '\n';
                }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
