#!/usr/bin/env bash
# Usage: bash track-double-sprocket.sh BUILD OUT
# Run Chrono's original SprocketDoublePinContactCB and ChSprocketDoublePin::GetProfile
# with M113 getters, actual rigid bodies and a recording contact container.
# No force law or time stepping. The callback is compiled twice. Variant 0 changes
# one token of CheckCircleProfile, which passes the arc centre p3R where the left
# arc passes its end point p2L, so the right concave arc never reports a contact.
# Variant 1 is the callback as shipped.
# cpp.csv (no header), contact rows: variant, case, topology (0 one connector,
# 1 two), lateral flag, gear, shoe, left and right connector poses (xyz+wxyz each),
# count, then for each contact: guide flag, gap, normal xyz, gear xyz, shoe xyz,
# effective radius.
# Profile rows: 2, piece, then 8 numbers: 0, segment ends A and B, 0 or
# 1, arc origin xyz, radius, angle1, angle2, counterclockwise flag.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
vehicle="$root/src/chrono_vehicle/tracked_vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/double-sprocket.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/head.cpp" <<'CPP'
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChUtils.h"

using namespace chrono;
enum class DoublePinTrackShoeType { TWO_CONNECTORS, ONE_CONNECTOR };
struct Capture : ChContactContainerSMC {
    std::vector<ChCollisionInfo> hits;
    std::vector<bool> guides;
    void AddContact(const ChCollisionInfo& c, std::shared_ptr<ChContactMaterial> a,
                    std::shared_ptr<ChContactMaterial> b) override {
        hits.push_back(c);
        guides.push_back(a == b); // The guide pin uses one zero-friction material.
    }
};
struct ChSprocketDoublePin {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    auto GetGearBody() {return body;}
    auto GetContactMaterial() {return std::make_shared<ChContactMaterialSMC>();}
    unsigned int GetNumTeeth() const {return 10;}
    double GetOuterRadius() const {return .2715;}
    double GetArcRadius() const {return .0223;}
    double GetArcCenterHeight() const {return .2371;}
    double GetArcCenterOffset() const {return .0464;}
    std::shared_ptr<ChLinePath> GetProfile() const;
};
struct ChTrackShoe {
    virtual ~ChTrackShoe() {}
    std::shared_ptr<ChBody> m_shoe = std::make_shared<ChBody>();
    auto GetShoeBody() {return m_shoe;}
    auto GetSprocketContactMaterial() {return std::make_shared<ChContactMaterialSMC>();}
};
struct ChTrackShoeDoublePin : ChTrackShoe {
    DoublePinTrackShoeType m_topology = DoublePinTrackShoeType::ONE_CONNECTOR;
    std::shared_ptr<ChBody> m_connector_L = std::make_shared<ChBody>();
    std::shared_ptr<ChBody> m_connector_R = std::make_shared<ChBody>();
    double GetShoeWidth() const {return .2781;}
};
struct ChTrackAssembly {
    std::shared_ptr<ChSprocketDoublePin> gear = std::make_shared<ChSprocketDoublePin>();
    std::shared_ptr<ChTrackShoeDoublePin> shoe = std::make_shared<ChTrackShoeDoublePin>();
    auto GetSprocket() {return gear;}
    std::shared_ptr<ChTrackShoe> GetTrackShoe(size_t) {return shoe;}
    size_t GetNumTrackShoes() {return 1;}
};
CPP
sed -n '/^class SprocketDoublePinContactCB :/,/^ChSprocketDoublePin::ChSprocketDoublePin(/{ /^ChSprocketDoublePin::ChSprocketDoublePin(/!p; }' \
    "$vehicle/sprocket/ChSprocketDoublePin.cpp" > "$tmp/cb-shipped.cpp"
grep -q 'p3R, m_gear_R, p3R, p4R' "$tmp/cb-shipped.cpp" || { echo "right-arc call not found" >&2; exit 1; }
sed 's/p3R, m_gear_R, p3R, p4R/p3R, m_gear_R, p2R, p4R/' "$tmp/cb-shipped.cpp" > "$tmp/cb-patched.cpp"
sed -n '/^std::shared_ptr<ChLinePath> ChSprocketDoublePin::GetProfile()/,/^}/p' \
    "$vehicle/sprocket/ChSprocketDoublePin.cpp" > "$tmp/profile.cpp"
cat > "$tmp/main.cpp" <<'CPP'
void xyz(ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void pose(const ChBody& body) {
    xyz(body.GetPos());
    auto q = body.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}
int main(int argc, char** argv) {
    int variant = std::atoi(argv[1]);
    ChSystemSMC sys;
    auto capture = std::make_shared<Capture>();
    sys.SetContactContainer(capture);
    ChTrackAssembly track;
    auto gear = track.gear->body;
    auto& shoe = *track.shoe;
    auto left = shoe.m_connector_L, right = shoe.m_connector_R, base_body = shoe.m_shoe;
    for (auto body : {gear, base_body, left, right}) {
        body->EnableCollision(true);
        sys.AddBody(body);
    }
    std::cout << std::setprecision(17);
    if (variant == 0) {
        auto path = ChSprocketDoublePin().GetProfile();
        for (size_t k = 0; k < path->GetSubLinesCount(); ++k) {
            auto line = path->GetSubLineN(k);
            std::cout << "2," << k;
            if (auto arc = std::dynamic_pointer_cast<ChLineArc>(line)) {
                std::cout << ",1";
                xyz(arc->origin.pos);
                std::cout << ',' << arc->radius << ',' << arc->angle1 << ',' << arc->angle2 << ','
                          << arc->counterclockwise << '\n';
            } else {
                std::cout << ",0";
                xyz(line->GetEndA());
                xyz(line->GetEndB());
                std::cout << ",0\n";
            }
        }
    }
    auto place = [](std::shared_ptr<ChBody> b, const ChFrame<>& f) {
        b->SetPos(f.GetPos());
        b->SetRot(f.GetRot());
    };
    int test = 0;
    auto sample = [&](DoublePinTrackShoeType topology, bool lateral, const ChFrame<>& base,
                      const ChFrame<>& shoe_local, const ChFrame<>& left_local, const ChFrame<>& right_local) {
        place(gear, base);
        place(base_body, base * shoe_local);
        place(left, base * left_local);
        place(right, base * right_local);
        shoe.m_topology = topology;
        capture->hits.clear();
        capture->guides.clear();
        SprocketDoublePinContactCB callback(&track, .005, 10, .2715, .0223, .2371, .0464, .278, .054, .02, lateral,
                                            .02, {.045, 0, .0375});
        callback.OnCustomCollision(&sys);
        std::cout << variant << ',' << test++ << ',' << (topology == DoublePinTrackShoeType::TWO_CONNECTORS) << ','
                  << lateral;
        pose(*gear);
        pose(*base_body);
        pose(*left);
        pose(*right);
        std::cout << ',' << capture->hits.size();
        for (size_t i = 0; i < capture->hits.size(); ++i) {
            const auto& c = capture->hits[i];
            std::cout << ',' << capture->guides[i] << ',' << c.distance;
            xyz(c.vN);
            xyz(c.vpA);
            xyz(c.vpB);
            std::cout << ',' << c.eff_radius;
        }
        std::cout << '\n';
    };
    const ChFrame<> none;
    const ChFrame<> skew({1, -2, .75}, QuatFromAngleX(.4) * QuatFromAngleZ(-.16));
    const double len = .054, width = .2781;
    // Guide pin on either side of the backlash, with the connectors far outside
    // the broad phase: one contact, none, or one at exactly zero gap.
    for (double y : {-.04, -.02, -.0199999, -.019, 0., .019, .02, .0200001, .04})
        for (bool lateral : {false, true})
            for (const auto& base : {none, skew})
                sample(DoublePinTrackShoeType::ONE_CONNECTOR, lateral, base, ChFrame<>({0, y, .2}),
                       ChFrame<>({0, 0, 1}), ChFrame<>({0, 0, 1}));
    // The guide pin beyond the addendum circle, and the shoe at the origin.
    sample(DoublePinTrackShoeType::ONE_CONNECTOR, true, none, ChFrame<>({0, .03, .3}), ChFrame<>({0, 0, 1}), none);
    sample(DoublePinTrackShoeType::ONE_CONNECTOR, true, none, none, none, none);
    sample(DoublePinTrackShoeType::TWO_CONNECTORS, true, none, none, none, none);
    // Connector end caps all around the tooth space of a plain and of a moved
    // gear. The generator is a fixed Mersenne twister, so the poses repeat.
    std::mt19937 rng(20241221);
    auto uniform = [&](double lo, double hi) { return lo + (hi - lo) * (rng() / 4294967296.0); };
    for (int i = 0; i < 480; ++i) {
        // The first cap goes to a random point near the tooth space of a random tooth.
        double tooth = CH_2PI / 10 * std::floor(uniform(0, 10));
        ChVector3d target(uniform(-.09, .09), uniform(-.03, .03), uniform(.17, .30));
        target = QuatFromAngleY(tooth).Rotate(target);
        auto q = QuatFromAngleY(uniform(-CH_PI, CH_PI)) * QuatFromAngleX(uniform(-.12, .12)) *
                 QuatFromAngleZ(uniform(-.12, .12));
        auto topology = (i % 2) ? DoublePinTrackShoeType::TWO_CONNECTORS : DoublePinTrackShoeType::ONE_CONNECTOR;
        ChVector3d pos = target - q.Rotate(ChVector3d(len / 2, 0, 0));
        ChFrame<> connector_left(pos, q);
        ChFrame<> connector_right(pos - q.Rotate(ChVector3d(0, width, 0)), q * QuatFromAngleY(uniform(-.1, .1)));
        ChFrame<> shoe_frame(pos, q);
        sample(topology, true, (i / 2) % 2 ? skew : none, shoe_frame, connector_left, connector_right);
    }
    // Caps on the tooth-space boundary between two teeth, the shoe at the gear
    // axis, and an end cap that lies outside the broad phase.
    for (int k = 0; k < 10; ++k) {
        double angle = CH_2PI / 10 * (k + .5);
        ChVector3d centre(.2 * std::sin(angle), 0, .2 * std::cos(angle));
        ChFrame<> frame(centre, QuatFromAngleY(angle + CH_PI_2));
        sample(DoublePinTrackShoeType::ONE_CONNECTOR, false, none, frame, frame, frame);
    }
    sample(DoublePinTrackShoeType::ONE_CONNECTOR, true, none, none, ChFrame<>({.4, 0, .4}), none);
}
CPP
build_variant() {
    cat "$tmp/head.cpp" "$1" "$tmp/profile.cpp" "$tmp/main.cpp" > "$tmp/$2.cpp"
    "${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
        -ffunction-sections -fdata-sections -Wl,--gc-sections \
        -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/$2.cpp" \
        -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/$2"
}
build_variant "$tmp/cb-patched.cpp" patched
build_variant "$tmp/cb-shipped.cpp" shipped
{ "$tmp/patched" 0; "$tmp/shipped" 1; } > "$out/cpp.csv"
