#!/usr/bin/env bash
# Usage: bash track-wheel.sh BUILD OUT
# Run the pose lines of ChTrackWheel::Initialize and the contact lines of
# ChDoubleTrackWheel::Construct and ChSingleTrackWheel::Construct on a real rigid body wheel,
# then read the collision shapes back from the body. The material, joint and system calls
# of those methods are not run.
# cpp.csv (no header). Wheel rows: 0, topology (0 single, 1 double), radius, width, gap,
# chassis pose (xyz, wxyz), location, wheel pose, joint orientation wxyz, shape count.
# Shape rows: 1, topology, wheel index, shape index, local frame (xyz, wxyz), world frame,
# radius, height.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
wheels="$root/src/chrono_vehicle/tracked_vehicle/track_wheel"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/track-wheel.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactMaterialNSC.h"

using namespace chrono;
struct ChChassis {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    std::shared_ptr<ChBody> GetBody() { return body; }
};
struct Wheel {
    std::shared_ptr<ChBody> m_wheel = std::make_shared<ChBody>();
    std::shared_ptr<ChContactMaterial> m_material = std::make_shared<ChContactMaterialNSC>();
    std::string m_name = "wheel";
    int m_obj_tag = 0;
    double radius = 0, width = 0, gap = 0;
    ChQuaternion<> joint;
    double GetRadius() { return radius; }
    double GetWidth() { return width; }
    double GetGap() { return gap; }
    void Place(std::shared_ptr<ChChassis> chassis, const ChVector3d& location);
    void ConstructDouble();
    void ConstructSingle();
};
CPP
{
  echo "void Wheel::Place(std::shared_ptr<ChChassis> chassis, const ChVector3d& location) {"
  sed -n '/^    ChFrame<> wheel_to_abs(location);/,/^    m_wheel->SetRot(wheel_to_abs.GetRot());/p' "$wheels/../ChTrackWheel.cpp"
  echo "    joint = $(sed -n 's/^ *ChFrame<>(wheel_to_abs.GetPos(), \(wheel_to_abs.GetRot() \* QuatFromAngleX(CH_PI_2)\)));$/\1/p' "$wheels/../ChTrackWheel.cpp");"
  echo "}"
  for kind in Double Single; do
    echo "void Wheel::Construct$kind() {"
    sed -n '/^    \/\/ Add contact geometry/,/^}/p' "$wheels/Ch${kind}TrackWheel.cpp"
  done
} >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'
void xyz(ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void quat(ChQuaternion<> q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
void frame(const ChFrame<>& f) { xyz(f.GetPos()); quat(f.GetRot()); }
int main() {
    std::cout << std::setprecision(17);
    struct Spec { int topology; double radius, width, gap; };
    const Spec specs[] = {{0, 0.3, 0.15, 0}, {1, 0.305, 0.181, 0.051}, {1, 0.255, 0.181, 0.051},
                          {1, 0.2, 0.1, 0}, {1, 0.35, 0.2, 0.19}, {0, 0.08, 0.3, 0}};
    const ChFrame<> frames[] = {ChFrame<>(),
                                ChFrame<>({0, 0, 0}, QuatFromAngleZ(.3)),
                                ChFrame<>({1, -2, .75}, QuatFromAngleX(.4) * QuatFromAngleZ(-.16)),
                                ChFrame<>({-3, .5, 1.25}, QuatFromAngleY(-.2) * QuatFromAngleX(.1))};
    const ChVector3d locations[] = {{-0.655, 1.0795, -0.215}, {0, 0, 0}, {0.1, 0.2, -0.3}};
    int index = 0;
    for (const auto& spec : specs)
        for (const auto& pose : frames)
            for (const auto& location : locations) {
                auto chassis = std::make_shared<ChChassis>();
                chassis->body->SetPos(pose.GetPos());
                chassis->body->SetRot(pose.GetRot());
                Wheel wheel;
                wheel.radius = spec.radius;
                wheel.width = spec.width;
                wheel.gap = spec.gap;
                wheel.Place(chassis, location);
                if (spec.topology) wheel.ConstructDouble();
                else wheel.ConstructSingle();
                const auto& shapes = wheel.m_wheel->GetCollisionModel()->GetShapeInstances();
                std::cout << "0," << spec.topology << ',' << spec.radius << ',' << spec.width << ',' << spec.gap;
                frame(*chassis->body);
                xyz(location);
                frame(*wheel.m_wheel);
                quat(wheel.joint);
                std::cout << ',' << shapes.size() << '\n';
                for (size_t i = 0; i < shapes.size(); ++i) {
                    auto cylinder = std::static_pointer_cast<ChCollisionShapeCylinder>(shapes[i].shape);
                    std::cout << "1," << spec.topology << ',' << index << ',' << i;
                    frame(shapes[i].frame);
                    frame(wheel.m_wheel->GetFrameRefToAbs() * shapes[i].frame);
                    std::cout << ',' << cylinder->GetGeometry().GetRadius() << ',' << cylinder->GetGeometry().GetHeight() << '\n';
                }
                ++index;
            }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
