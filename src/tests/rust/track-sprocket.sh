#!/usr/bin/env bash
# Usage: bash track-sprocket.sh BUILD OUT
# Run Chrono's original SprocketSinglePinContactCB with M113 getters, actual
# rigid bodies and a recording contact container. No force law or time stepping.
# cpp.csv: case,lateral flag,gear pose xyz+wxyz,shoe pose xyz+wxyz,count,
# then for each contact: guide flag,gap,normal xyz,gear xyz,shoe xyz,effective radius.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
vehicle="$root/src/chrono_vehicle/tracked_vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/track-sprocket.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChSystemSMC.h"

using namespace chrono;
struct Capture : ChContactContainerSMC {
    std::vector<ChCollisionInfo> hits;
    std::vector<bool> guides;
    void AddContact(const ChCollisionInfo& c, std::shared_ptr<ChContactMaterial> a,
                    std::shared_ptr<ChContactMaterial> b) override {
        hits.push_back(c);
        guides.push_back(a == b); // The lateral pin uses one zero-friction material.
    }
};
struct ChSprocketSinglePin {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    auto GetGearBody() {return body;}
    auto GetContactMaterial() {return std::make_shared<ChContactMaterialSMC>();}
};
struct ChTrackShoeSinglePin {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    auto GetShoeBody() {return body;}
    auto GetSprocketContactMaterial() {return std::make_shared<ChContactMaterialSMC>();}
};
struct ChTrackAssembly {
    auto GetSprocket() {return gear;}
    auto GetTrackShoe(size_t) {return shoe;}
    size_t GetNumTrackShoes() {return 1;}
    std::shared_ptr<ChSprocketSinglePin> gear = std::make_shared<ChSprocketSinglePin>();
    std::shared_ptr<ChTrackShoeSinglePin> shoe = std::make_shared<ChTrackShoeSinglePin>();
};
CPP
sed -n '/^class SprocketSinglePinContactCB :/,/^ChSprocketSinglePin::ChSprocketSinglePin(/{ /^ChSprocketSinglePin::ChSprocketSinglePin(/!p; }' \
    "$vehicle/sprocket/ChSprocketSinglePin.cpp" >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'
void xyz(ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void pose(const ChBody& body) {
    xyz(body.GetPos());
    auto q = body.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}
int main() {
    ChSystemSMC sys;
    auto capture = std::make_shared<Capture>();
    sys.SetContactContainer(capture);
    ChTrackAssembly track;
    auto gear = track.gear->body;
    auto shoe = track.shoe->body;
    for (auto body : {gear,shoe}) {
        body->EnableCollision(true);
        sys.AddBody(body);
    }
    int test = 0;
    std::cout << std::setprecision(17);
    auto sample = [&](const ChFrame<>& base, const ChFrame<>& local, bool lateral) {
        auto absolute = base * local;
        gear->SetPos(base.GetPos()); gear->SetRot(base.GetRot());
        shoe->SetPos(absolute.GetPos()); shoe->SetRot(absolute.GetRot());
        capture->hits.clear();
        capture->guides.clear();
        SprocketSinglePinContactCB callback(&track,.005,10,.2605,.3,.089,.225,
                                            .0535,-.061,.015,lateral,.02,{.045,0,.0375});
        callback.OnCustomCollision(&sys);
        std::cout << test++ << ',' << lateral;
        pose(*gear);
        pose(*shoe);
        std::cout << ',' << capture->hits.size();
        for (size_t i=0; i<capture->hits.size(); ++i) {
            const auto& c = capture->hits[i];
            std::cout << ',' << capture->guides[i] << ',' << c.distance;
            xyz(c.vN); xyz(c.vpA); xyz(c.vpB);
            std::cout << ',' << c.eff_radius;
        }
        std::cout << '\n';
    };
    // Front roller centered on the bottom pocket. Cross both the physical
    // and inflated clearance limits and then pass outside the gear.
    for (double z : {.205,.225,.2265,.235,.237,.25,.29,.4})
        sample(ChFrame<>(),ChFrame<>({-.0535,0,-z}),true);
    // Guide pin at and beyond the backlash boundary on either side.
    for (double y : {-.04,-.02,-.019,.019,.02,.04})
        for (bool lateral : {false,true})
            sample(ChFrame<>(),ChFrame<>({0,y,-.23}),lateral);
    // A skewed shoe traverses all ten pockets of a translated, rotated gear.
    ChFrame<> base({1,-2,.75}, QuatFromAngleX(.4)*QuatFromAngleZ(-.16));
    for (int i=0;i<80;++i) {
        auto q=QuatFromAngleY(i*CH_2PI/80+.013);
        auto pos=q.Rotate({.016,.022,-.235});
        sample(base,ChFrame<>(pos,q*QuatFromAngleX(.08)*QuatFromAngleZ(-.07)),true);
    }
    // Deep overlap: both origins coincide, then the front roller is on
    // the sprocket axis. Keep Chrono's atan2 and half-tooth tie behavior.
    sample(ChFrame<>(),ChFrame<>(),true);
    sample(ChFrame<>(),ChFrame<>(ChVector3d(-.0535,0,0)),true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
