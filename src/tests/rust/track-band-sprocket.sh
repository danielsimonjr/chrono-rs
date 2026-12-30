#!/usr/bin/env bash
# Usage: bash track-band-sprocket.sh BUILD OUT [--legacy]
# (shared Chrono_core and Chrono_vehicle)
# The custom collision callback that ChSprocketBand registers (SprocketBandContactCB, ChSprocketBand.cpp), run on
# the gear and the first tread of the M113 band bushing assembly in a ChTrackTestRig, 600 times: the gear at a
# random pose, the tread near one tooth space at random depth, angle, tilt and side offset, the other treads far
# away. Private members are read with -fno-access-control.
# The last pose puts the tip exactly 1 mm inside the outer circle at mid-pitch.
# --legacy verifies that the archived callback misses it and emits just the
# original 600 poses. The current table also records the controlled pose.
# Headerless cpp.csv, the kind first:
#   0, case, gear position xyz and rotation wxyz, tread position xyz and rotation wxyz, contact count
#   1, case, pA xyz, pB xyz, normal xyz, distance (gear is A, tread is B), in callback order
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/contact.cpp" <<'CPP'
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
using namespace chrono;
using namespace chrono::vehicle;

struct Report : ChContactContainer::ReportContactCallback {
    std::ostringstream rows;
    int test = 0, count = 0;
    double gap = 0;
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance,
                         double, const ChVector3d&, const ChVector3d&, ChContactable*, ChContactable*, int) override {
        count++;
        gap = distance;
        rows << std::setprecision(17) << 1 << ',' << test;
        for (const auto& v : {pA, pB, plane.GetAxisX()})
            rows << ',' << v.x() << ',' << v.y() << ',' << v.z();
        rows << ',' << distance << '\n';
        return true;
    }
};

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    ChTrackTestRig rig(ReadTrackAssemblyJSON(GetVehicleDataFile("M113/track_assembly/"
                                                                "M113_TrackAssemblyBandBushing_Left.json")),
                       true, ChContactMethod::NSC, true);  // with detracking control: the guide pin contact
    auto sys = rig.GetSystem();
    auto track = rig.GetTrackAssembly();
    auto gear = track->GetSprocket()->GetGearBody();
    auto tread = track->GetTrackShoe(0)->GetShoeBody();
    for (size_t i = 1; i < track->GetNumTrackShoes(); i++)
        track->GetTrackShoe(i)->GetShoeBody()->SetPos(ChVector3d(100, 0, 0));
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    uint64_t state = 1;
    auto random = [&](double a, double b) {
        state = state * 6364136223846793005ull + 1442695040888963407ull;
        return a + (b - a) * double(state >> 33) / double(1ull << 31);
    };
    const double pitch = CH_2PI / 17;
    auto container = sys->GetContactContainer();
    for (int test = 0; test <= 600; test++) {
        ChVector3d axis(random(-1, 1), random(-1, 1), random(-1, 1));
        ChFrame<> base(ChVector3d(random(-2, 2), random(-2, 2), random(-2, 2)),
                       QuatFromAngleAxis(random(-3, 3), axis.GetNormalized()));
        // The tread points its tooth (+Z) to the gear centre, near the tooth space at the angle phi.
        double phi = pitch * (std::floor(random(0, 17)) + random(-0.6, 0.6));
        double r = random(0.236, 0.262);
        double turn = std::atan2(-std::cos(phi), -std::sin(phi)) + random(-0.2, 0.2);
        ChFrame<> local(ChVector3d(r * std::cos(phi), random(-0.03, 0.03), r * std::sin(phi)),
                        QuatFromAngleY(turn) * QuatFromAngleX(random(-0.03, 0.03)));
        ChFrame<> pose = base * local;
        if (test == 600) {
            const double angle = pitch / 2;
            const double outer = 0.240;
            const double z = 0.04004 + 0.019552 / 2;
            const auto radial = ChVector3d(std::cos(angle), 0, std::sin(angle));
            base = ChFrame<>(VNULL, QUNIT);
            pose = ChFrame<>(radial * (outer - 0.001 + z), QuatFromAngleY(std::atan2(-radial.x(), -radial.z())));
        }
        gear->SetPos(base.GetPos());
        gear->SetRot(base.GetRot());
        tread->SetPos(pose.GetPos());
        tread->SetRot(pose.GetRot());
        container->BeginAddContact();
        for (auto& callback : sys->collision_callbacks)
            callback->OnCustomCollision(sys);
        container->EndAddContact();
        auto report = std::make_shared<Report>();
        report->test = test;
        container->ReportAllContacts(report);
        if (test == 600) {
#ifdef LEGACY_BAND_TIP
            if (report->count != 0)
                return 1;
            continue;
#else
            if (report->count != 1 || !(std::abs(report->gap + 0.001) <= 1e-12))
                return 1;
#endif
        }
        csv << 0 << ',' << test;
        for (const auto& b : {gear, tread}) {
            const auto p = b->GetPos();
            const auto q = b->GetRot();
            csv << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2()
                << ',' << q.e3();
        }
        csv << ',' << report->count << '\n' << report->rows.str();
    }
}
CPP
callback=()
if [[ ${3:-} == --legacy ]]; then
    # Restore only the narrow-phase height in a temporary translation unit.
    file=$root/src/chrono_vehicle/tracked_vehicle/sprocket/ChSprocketBand.cpp
    sed '/m_tread_arc_radius = shoe->GetToothArcRadius()/i\        m_tread_tip_height = shoe->GetToothHeight() + shoe->GetTreadThickness() / 2;' \
        "$file" > "$out/legacy.cpp"
    grep -q 'GetTreadThickness() / 2;' "$out/legacy.cpp"
    callback=(-rdynamic -DCH_API_COMPILE_VEHICLE -DLEGACY_BAND_TIP "$out/legacy.cpp")
fi
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG ${CH_REF_ABI_FLAGS:-} -fno-access-control -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -I"$root/src/chrono/collision/bullet" -isystem "$eigen" "$out/contact.cpp" "${callback[@]}" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/contact"
"$out/contact" "$out/cpp.csv" "$repo/data" > "$out/log.txt"
