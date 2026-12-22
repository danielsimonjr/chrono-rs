#!/usr/bin/env bash
# Usage: bash track-double-pin.sh BUILD OUT
# Run the original ChTrackAssemblyDoublePin::Assemble and CreateTrackShoe and the
# original ChTrackShoeDoublePin::Initialize with chassis-local getters, real
# rigid bodies and no dynamic vehicle. The bodies record the poses that the
# assembly gives to the shoe and connector bodies.
# cpp.csv (no header). Configuration row: case, -1, count, topology (0 one
# connector, 1 two), mirrored, left, teeth, sprocket assembly radius, idler
# radius, road wheel radius, shoe length, connector length, shoe width, shoe
# height. Then one row per shoe: case, index, ccw, shoe pose, left connector pose,
# right connector pose, with each pose as xyz and wxyz.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
vehicle="$root/src/chrono_vehicle/tracked_vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/double-pin.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/core/ChVector2.h"
#include "chrono/physics/ChBody.h"

using namespace chrono;
enum class DoublePinTrackShoeType { TWO_CONNECTORS, ONE_CONNECTOR };
struct ChChassis {
    ChFrame<> local;
    ChFrame<>* GetBody() { return &local; }
};
struct Wheel {
    ChVector3d pos;
    double radius;
    unsigned int teeth = 10;
    Wheel* GetGearBody() { return this; }
    Wheel* GetWheelBody() { return this; }
    const ChVector3d& GetPos() const { return pos; }
    double GetWheelRadius() const { return radius; }
    double GetAssemblyRadius() const { return radius; }
    unsigned int GetNumTeeth() const { return teeth; }
};
struct ChTrackShoe {
    void Initialize(std::shared_ptr<ChChassis>, const ChVector3d&, const ChQuaternion<>&) {}
};
struct ChTrackShoeDoublePin : ChTrackShoe {
    DoublePinTrackShoeType m_topology = DoublePinTrackShoeType::ONE_CONNECTOR;
    std::shared_ptr<ChBody> m_shoe = std::make_shared<ChBody>();
    std::shared_ptr<ChBody> m_connector_L = std::make_shared<ChBody>();
    std::shared_ptr<ChBody> m_connector_R = std::make_shared<ChBody>();
    double shoe_length = .0984, connector_length = .054, shoe_width = .2781, height = .06;
    size_t id = 0;
    double GetShoeLength() const { return shoe_length; }
    double GetShoeWidth() const { return shoe_width; }
    double GetConnectorLength() const { return connector_length; }
    double GetPitch() const { return GetShoeLength() + GetConnectorLength(); }
    double GetHeight() const { return height; }
    void SetIndex(size_t index) { id = index; }
    void Initialize(std::shared_ptr<ChChassis> chassis, const ChVector3d& loc_shoe, const ChQuaternion<>& rot_shoe,
                    const ChVector3d& loc_connector_L, const ChVector3d& loc_connector_R,
                    const ChQuaternion<>& rot_connector);
};
struct ChTrackAssemblyDoublePin {
    std::shared_ptr<Wheel> m_sprocket, m_idler;
    std::vector<std::shared_ptr<Wheel>> m_suspensions;
    std::vector<std::shared_ptr<ChTrackShoeDoublePin>> m_shoes;
    double m_sprocket_offset = 0, m_connector_offset = 0;
    bool Assemble(std::shared_ptr<ChChassis> chassis);
    void CreateTrackShoe(std::shared_ptr<ChChassis> chassis, size_t index, ChVector2d ps, ChVector2d pc, double as,
                         double ac);
};
CPP
sed -n '/^void ChTrackShoeDoublePin::Initialize(/,/^}/p' \
    "$vehicle/track_shoe/ChTrackShoeDoublePin.cpp" >> "$tmp/reference.cpp"
sed -n '/^bool ChTrackAssemblyDoublePin::Assemble(/,/^}/p' \
    "$vehicle/track_assembly/ChTrackAssemblyDoublePin.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChTrackAssemblyDoublePin::CreateTrackShoe(/,/^}/p' \
    "$vehicle/track_assembly/ChTrackAssemblyDoublePin.cpp" >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'
void xyz(ChVector3d p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); }
void pose(const ChBody& body) {
    xyz(body.GetPos());
    auto q = body.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}
struct Config {
    size_t count;
    bool two, mirrored, left;
    unsigned int teeth;
    double sprocket_radius, idler_radius, wheel_radius, shoe_length, connector_length, shoe_width, height;
};
int main() {
    std::cout << std::setprecision(17);
    const Config base{63, false, false, true, 10, .242, .255, .305, .0984, .054, .2781, .06};
    std::vector<Config> cases;
    auto with = [&](auto edit) {
        Config c = base;
        edit(c);
        cases.push_back(c);
    };
    with([](Config&) {});
    with([](Config& c) { c.left = false; c.count = 64; });
    with([](Config& c) { c.two = true; });
    with([](Config& c) { c.left = false; c.count = 64; c.two = true; });
    with([](Config& c) { c.mirrored = true; });
    for (size_t count : {56, 58, 60, 61, 62, 65, 66, 70})
        with([count](Config& c) { c.count = count; });
    with([](Config& c) { c.count = 40; c.two = true; });
    with([](Config& c) {
        c.count = 70; c.two = true; c.teeth = 12; c.sprocket_radius = .26; c.idler_radius = .2; c.wheel_radius = .25;
        c.shoe_length = .08; c.connector_length = .06; c.shoe_width = .3; c.height = .05;
    });
    with([](Config& c) { c.count = 6; });
    int test = 0;
    for (const auto& c : cases) {
        double sign = c.mirrored ? -1 : 1, y = c.left ? 1.0795 : -1.0795;
        auto chassis = std::make_shared<ChChassis>();
        ChTrackAssemblyDoublePin track;
        track.m_sprocket = std::make_shared<Wheel>(Wheel{{0, y, 0}, c.sprocket_radius, c.teeth});
        track.m_idler = std::make_shared<Wheel>(Wheel{{-3.83 * sign, y, -.12}, c.idler_radius});
        for (double x : (c.left ? std::vector<double>{-.655, -1.322, -1.989, -2.656, -3.322}
                                : std::vector<double>{-.740, -1.407, -2.074, -2.740, -3.407}))
            track.m_suspensions.push_back(std::make_shared<Wheel>(Wheel{{sign * x, y, -.215}, c.wheel_radius}));
        for (size_t i = 0; i < c.count; ++i) {
            auto shoe = std::make_shared<ChTrackShoeDoublePin>();
            shoe->m_topology = c.two ? DoublePinTrackShoeType::TWO_CONNECTORS : DoublePinTrackShoeType::ONE_CONNECTOR;
            shoe->shoe_length = c.shoe_length;
            shoe->connector_length = c.connector_length;
            shoe->shoe_width = c.shoe_width;
            shoe->height = c.height;
            track.m_shoes.push_back(shoe);
        }
        bool ccw = track.Assemble(chassis);
        if (ccw != !c.mirrored) return 1;
        std::cout << test << ",-1," << c.count << ',' << c.two << ',' << c.mirrored << ',' << c.left << ',' << c.teeth
                  << ',' << c.sprocket_radius << ',' << c.idler_radius << ',' << c.wheel_radius << ','
                  << c.shoe_length << ',' << c.connector_length << ',' << c.shoe_width << ',' << c.height << '\n';
        for (const auto& shoe : track.m_shoes) {
            std::cout << test << ',' << shoe->id << ',' << ccw;
            pose(*shoe->m_shoe);
            pose(*shoe->m_connector_L);
            pose(*shoe->m_connector_R);
            std::cout << '\n';
        }
        ++test;
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
