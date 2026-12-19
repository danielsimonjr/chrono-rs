#!/bin/sh
# Run from the repository root. The viewer and Node examples share this layout.
set -eu
out=${1:-dist}
target=${CARGO_TARGET_DIR:-target}
cargo build --locked --release --target wasm32-unknown-unknown
mkdir -p "$out"
cargo run --locked --example checkpoint -- save "$out/native.bin"
cp "$target/wasm32-unknown-unknown/release/chrono_rs.wasm" \
    data/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.json \
    data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json \
    data/vehicle/sedan/powertrain/Sedan_ManualTransmissionShafts.json \
    data/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.json \
    data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json \
    data/vehicle/hmmwv/powertrain/HMMWV_EngineSimple.json \
    data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json \
    data/vehicle/mtv/driveline/FMTV_Driveline4WD.json \
    data/vehicle/articulated_chassis/ACV_FrontChassis.json \
    data/vehicle/articulated_chassis/ACV_RearChassis.json \
    data/vehicle/articulated_chassis/ACV_Connector.json \
    data/vehicle/articulated_chassis/ACV_Vehicle.json \
    data/vehicle/articulated_chassis/ACV_BrakeSimple.json \
    data/vehicle/articulated_chassis/ACV_Driveline2WD.json \
    data/vehicle/articulated_chassis/ACV_RigidSuspension.json \
    data/vehicle/articulated_chassis/ACV_Wheel.json \
    data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_4WD.json \
    data/vehicle/hmmwv/driveline/HMMWV_Driveline4WD.json \
    data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Rear.json \
    data/vehicle/hmmwv/chassis/HMMWV_Chassis.json \
    data/vehicle/Polaris/Polaris.json \
    data/vehicle/Polaris/Polaris_BrakeShafts.json \
    data/vehicle/Polaris/Polaris_Chassis.json \
    data/vehicle/Polaris/Polaris_DrivelineSimple.json \
    data/vehicle/Polaris/Polaris_Front_DoubleWishbone.json \
    data/vehicle/Polaris/Polaris_PitmanArm.json \
    data/vehicle/Polaris/Polaris_Wheel.json \
    data/vehicle/Polaris/Polaris_Rear_TrailingArm.json \
    data/vehicle/Polaris/Polaris_Antirollbar.json \
    data/vehicle/hmmwv/steering/HMMWV_PitmanArm.json \
    data/vehicle/hmmwv/steering/HMMWV_RackPinion.json \
    data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_bushings.json \
    data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_mapShock.json \
    data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront.json \
    data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneRear.json \
    data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedFront.json \
    data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReducedRear.json \
    data/vehicle/gator/json/Gator_Vehicle.json \
    data/vehicle/gator/json/Gator_Chassis.json \
    data/vehicle/gator/json/Gator_SingleWishboneFront.json \
    data/vehicle/gator/json/Gator_RigidSuspensionRear.json \
    data/vehicle/gator/json/Gator_Wheel.json \
    data/vehicle/gator/json/Gator_BrakeShafts.json \
    data/vehicle/gator/json/Gator_RackPinion.json \
    data/vehicle/gator/json/Gator_Driveline2WD.json \
    data/vehicle/generic/suspension/MacPhersonStrut.json \
    data/vehicle/generic/suspension/MultiLink.json \
    data/vehicle/generic/steering/PitmanArm.json \
    data/vehicle/generic/suspension/RigidSuspension.json \
    data/vehicle/generic/suspension/RigidPinnedAxle.json \
    data/vehicle/hmmwv/wheel/HMMWV_Wheel.json \
    data/vehicle/hmmwv/tire/HMMWV_FialaTire.json \
    data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Front.json \
    data/vehicle/M113/brake/M113_TrackBrakeSimple.json \
    data/vehicle/mtv/brake/FMTV_BrakeShafts.json \
    data/vehicle/generic/driveline/DrivelineSimple.json \
    data/vehicle/truck/json/truck_DrivelineSimpleXWD.json \
    data/vehicle/M113/driveline/M113_TrackDrivelineBDS.json \
    data/vehicle/M113/driveline/M113_SimpleTrackDriveline.json \
    data/vehicle/M113/brake/M113_TrackBrakeShafts.json \
    data/vehicle/generic/brake/BrakeShafts.json \
    data/robot/r2d2/r2d2.urdf \
    data/robot/r2d2/meshes/l_finger*.dae \
    data/robot/robosimian/rs.urdf \
    data/robot/robosimian/stl/robosim_sled_coll.stl \
    data/fea/electrostatics.INP \
    rust/web/quadratic.inp \
    data/vehicle/hmmwv/tire/HMMWV_lugged_coarse.inp \
    data/fea/beam.node \
    data/fea/beam.ele \
    LICENSE \
    data/vehicle/paths/ISO_double_lane_change.txt \
    rust/README.md \
    rust/web/*.mjs \
    rust/web/index.html \
    "$out/"
