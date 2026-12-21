#!/usr/bin/env bash
# Usage: bash track-single-pin.sh BUILD OUT
# Run the original Assemble and GetProfile methods with chassis-local M113
# getters and a shoe pose recorder in place of building a dynamic vehicle.
# cpp.csv (no header): case 0 left, 1 right, 2 mirrored left, 3 short left,
# index, center xyz, rotation wxyz, incoming and outgoing pins xyz.
# Case 4: tooth index, four profile points xy, center xy, radius, arc angles.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
vehicle="$root/src/chrono_vehicle/tracked_vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/single-pin.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;
struct ChChassis {
    ChFrame<> local;
    ChFrame<>* GetBody() { return &local; }
};
struct Wheel {
    ChVector3d pos;
    double radius;
    Wheel* GetGearBody() { return this; }
    Wheel* GetWheelBody() { return this; }
    const ChVector3d& GetPos() const { return pos; }
    double GetWheelRadius() const { return radius; }
    double GetAssemblyRadius() const { return radius; }
};
struct Shoe {
    size_t id;
    ChFrame<> pose;
    double GetPitch() const { return .154; }
    double GetHeight() const { return .06; }
    void SetIndex(size_t index) { id = index; }
    void Initialize(std::shared_ptr<ChChassis>, ChVector3d center, ChQuaternion<> rotation) {
        pose = ChFrame<>(center, rotation);
    }
};
struct ChTrackAssemblySinglePin {
    Wheel *m_sprocket, *m_idler;
    std::vector<Wheel*> m_suspensions;
    std::vector<Shoe*> m_shoes;
    bool Assemble(std::shared_ptr<ChChassis>);
};
struct ChSprocketSinglePin {
    int GetNumTeeth() const { return 10; }
    double GetOuterRadius() const { return .2605; }
    double GetArcCentersRadius() const { return .3; }
    double GetArcRadius() const { return .089; }
    std::shared_ptr<ChLinePath> GetProfile() const;
};
CPP
sed -n '/^bool ChTrackAssemblySinglePin::Assemble(/,/^}/p' \
    "$vehicle/track_assembly/ChTrackAssemblySinglePin.cpp" >> "$tmp/reference.cpp"
sed -n '/^std::shared_ptr<ChLinePath> ChSprocketSinglePin::GetProfile()/,/^}/p' \
    "$vehicle/sprocket/ChSprocketSinglePin.cpp" >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'
void xyz(ChVector3d p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); }
int main() {
    std::cout << std::setprecision(17);
    for (int test = 0; test < 4; ++test) {
        // M113_Vehicle and M113_TrackAssemblySinglePin, in chassis coordinates.
        double y = test == 1 ? -1.0795 : 1.0795;
        double sign = test == 2 ? -1 : 1;
        Wheel sprocket{{0,y,0}, .245}, idler{{-3.95*sign,y,-.12}, .255};
        ChTrackAssemblySinglePin track{&sprocket,&idler};
        std::vector<Wheel> road;
        for (double x : (test == 1 ? std::vector<double>{-.740,-1.407,-2.074,-2.740,-3.407}
                                   : std::vector<double>{-.655,-1.322,-1.989,-2.656,-3.322}))
            road.push_back({{sign*x,y,-.215}, .305});
        for (auto& wheel : road) track.m_suspensions.push_back(&wheel);
        std::vector<Shoe> shoes(test == 1 ? 64 : test == 3 ? 62 : 63);
        for (auto& shoe : shoes) track.m_shoes.push_back(&shoe);
        bool ccw = track.Assemble(std::make_shared<ChChassis>());
        if (ccw != (test != 2)) return 1;
        for (const auto& shoe : shoes) {
            std::cout << test << ',' << shoe.id;
            xyz(shoe.pose.GetPos());
            const auto& q = shoe.pose.GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            ChVector3d pin(.5*sign*shoe.GetPitch(),0,0);
            xyz(shoe.pose.TransformPointLocalToParent(-pin));
            xyz(shoe.pose.TransformPointLocalToParent(pin));
            std::cout << '\n';
        }
    }
    auto path = ChSprocketSinglePin().GetProfile();
    for (size_t i = 0; i < path->GetSubLinesCount(); i += 3) {
        auto first = path->GetSubLineN(i);
        auto arc = std::dynamic_pointer_cast<ChLineArc>(path->GetSubLineN(i+1));
        auto last = path->GetSubLineN(i+2);
        if (!arc || !arc->counterclockwise) return 1;
        std::cout << "4," << i/3;
        for (auto p : {first->GetEndA(),first->GetEndB(),last->GetEndA(),last->GetEndB(),arc->origin.pos})
            std::cout << ',' << p.x() << ',' << p.y();
        std::cout << ',' << arc->radius << ',' << arc->angle1 << ',' << arc->angle2 << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
