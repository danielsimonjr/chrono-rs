#!/usr/bin/env bash
# Usage: bash track-vehicle.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Load the five M113 TrackedVehicle files with the real file constructor and initialize each vehicle at one pose.
# ChTrackAssemblyBandANCF::Assemble reads the collision system of the vehicle without a check, so the vehicles get one.
# Headerless cpp.csv, one row per file in this order: SinglePin, DoublePin, DoublePin_BDS, BandBushing, BandANCF:
#   file index, left and right offsets (read with -fno-access-control), chassis mass,
#   chassis reference frame position xyz and rotation e0..e3 after Initialize,
#   driveline kind (0 simple, 1 BDS) followed by the bias, or the driveshaft inertia, differential box inertia,
#   conical gear ratio and locking limit,
#   then per side (left, right): shoe count, sprocket gear position xyz, idler wheel position xyz.
# speed.csv: file index, initial forward speed, chassis COM position and velocity,
# then left and right shoe count and the first shoe velocity (rigid track files only).
# band-speed.csv: elements along and across a web, signed speed, chassis COM position and velocity,
# then per side: shoe count, maximum shoe speed, nodes, elements, maximum absolute node
# velocity coordinate (position and slope rates).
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
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/vehicle.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include <iomanip>
#include <string>
#include <vector>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/driveline/ChSimpleTrackDriveline.h"
#include "chrono_vehicle/tracked_vehicle/driveline/ChTrackDrivelineBDS.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    const std::vector<std::string> files = {"SinglePin", "DoublePin", "DoublePin_BDS", "BandBushing", "BandANCF"};
    const bool moving = argc > 3;
    if (argc == 5) {
        // Use the file constructor again for each direction. Only the two web
        // counts differ from the distributed M113 vehicle and part catalog.
        for (double speed : {3.25, -1.75}) {
            TrackedVehicle v(GetVehicleDataFile("M113/vehicle/M113_Vehicle_BandANCF.json"));
            auto sys = v.GetSystem();
            sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            v.Initialize(ChCoordsys<>(ChVector3d(1.5, -0.7, 0.9), QuatFromAngleZ(0.4) * QuatFromAngleX(0.05)), speed);
            if (sys->GetMeshes().size() != 2)
                return 1;
            csv << argv[4] << ',' << speed;
            for (auto vec : {v.GetChassisBody()->GetPos(), v.GetChassisBody()->GetPosDt()})
                csv << ',' << vec.x() << ',' << vec.y() << ',' << vec.z();
            for (auto side : {LEFT, RIGHT}) {
                auto track = v.GetTrackAssembly(side);
                double tread = 0;
                for (size_t i = 0; i < track->GetNumTrackShoes(); ++i) {
                    double rate = track->GetTrackShoeLinVel(i).Length();
                    if (!std::isfinite(rate))
                        return 2;
                    tread = std::max(tread, rate);
                }
                auto mesh = sys->GetMeshes().at(side == LEFT ? 0 : 1);
                double rate = 0;
                for (auto& base : mesh->GetNodes()) {
                    auto node = std::dynamic_pointer_cast<fea::ChNodeFEAxyzD>(base);
                    if (!node)
                        return 3;
                    for (auto vec : {node->GetPosDt(), node->GetSlope1Dt()}) {
                        for (int k = 0; k < 3; ++k) {
                            if (!std::isfinite(vec[k]))
                                return 4;
                            rate = std::max(rate, std::abs(vec[k]));
                        }
                    }
                }
                csv << ',' << track->GetNumTrackShoes() << ',' << tread << ',' << mesh->GetNumNodes() << ','
                    << mesh->GetNumElements() << ',' << rate;
            }
            csv << '\n';
        }
        return csv.good() ? 0 : 5;
    }
    for (size_t f = 0; f < files.size(); f++) {
        if (moving && files[f] == "BandANCF")
            continue;
        TrackedVehicle v(GetVehicleDataFile("M113/vehicle/M113_Vehicle_" + files[f] + ".json"));
        v.GetSystem()->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        const double speed = moving ? (f % 2 ? -1.75 : 3.25) : 0;
        v.Initialize(ChCoordsys<>(ChVector3d(1.5, -0.7, 0.9), QuatFromAngleZ(0.4) * QuatFromAngleX(0.05)), speed);
        if (moving) {
            csv << f << ',' << speed;
            auto vec = [&](const ChVector3d& p) { csv << ',' << p.x() << ',' << p.y() << ',' << p.z(); };
            vec(v.GetChassisBody()->GetPos());
            vec(v.GetChassisBody()->GetPosDt());
            for (auto side : {LEFT, RIGHT}) {
                auto track = v.GetTrackAssembly(side);
                csv << ',' << track->GetNumTrackShoes();
                vec(track->GetTrackShoeLinVel(0));
            }
            csv << '\n';
            continue;
        }
        const auto& ref = v.GetChassisBody()->GetFrameRefToAbs();
        csv << f << ',' << v.m_track_offset[0] << ',' << v.m_track_offset[1] << ',' << v.GetChassis()->GetBodyMass();
        csv << ',' << ref.GetPos().x() << ',' << ref.GetPos().y() << ',' << ref.GetPos().z();
        csv << ',' << ref.GetRot().e0() << ',' << ref.GetRot().e1() << ',' << ref.GetRot().e2() << ','
            << ref.GetRot().e3();
        auto line = v.GetDriveline();
        if (auto s = std::dynamic_pointer_cast<ChSimpleTrackDriveline>(line)) {
            csv << ",0," << s->GetDifferentialMaxBias();
        } else {
            auto b = std::dynamic_pointer_cast<ChTrackDrivelineBDS>(line);
            csv << ",1," << b->GetDriveshaftInertia() << ',' << b->GetDifferentialBoxInertia() << ','
                << b->GetConicalGearRatio() << ',' << b->GetDifferentialLockingLimit();
        }
        for (auto side : {LEFT, RIGHT}) {
            auto t = v.GetTrackAssembly(side);
            const auto g = t->GetSprocket()->GetGearBody()->GetPos();
            const auto w = t->GetIdler()->GetWheelBody()->GetPos();
            csv << ',' << t->GetNumTrackShoes() << ',' << g.x() << ',' << g.y() << ',' << g.z() << ',' << w.x() << ','
                << w.y() << ',' << w.z();
        }
        csv << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -fno-access-control -I"$root/src" -I"$here" -I"$build" -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
    -I"$root/src/chrono/collision/bullet" -isystem "$eigen" "$out/vehicle.cpp" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/vehicle"
"$out/vehicle" "$out/cpp.csv" "$repo/data" > "$out/log.txt"
"$out/vehicle" "$out/speed.csv" "$repo/data" moving >> "$out/log.txt"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/track-vehicle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/vehicle"
cp -R "$repo/data/vehicle/M113" "$tmp/vehicle/"
shoe=M113/track_shoe/M113_TrackShoeBandANCF.json
for grid in 1-1 2-1 1-2 2-2 3-1 4-1 1-3 1-4 3-4; do
    length=${grid%-*}
    width=${grid#*-}
    sed -e "s/Number Elements Length\": 3/Number Elements Length\": $length/" \
        -e "s/Number Elements Width\": 4/Number Elements Width\": $width/" "$repo/data/vehicle/$shoe" > "$tmp/vehicle/$shoe"
    "$out/vehicle" "$tmp/$grid.csv" "$tmp" band "$length,$width" >> "$out/log.txt"
done
cat "$tmp/1-1.csv" "$tmp/2-1.csv" "$tmp/1-2.csv" "$tmp/2-2.csv" "$tmp/3-1.csv" "$tmp/4-1.csv" "$tmp/1-3.csv" "$tmp/1-4.csv" "$tmp/3-4.csv" > "$out/band-speed.csv"
