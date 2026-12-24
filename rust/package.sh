#!/bin/sh
# From the workspace root, use --runtime to omit the viewer and examples.
set -eu
if [ "${1:-}" = --runtime ]; then
    runtime=true
    shift
    out=${1:-dist-runtime}
else
    runtime=false
    out=${1:-dist}
fi
if [ "$#" -gt 1 ]; then
    echo "Usage: sh rust/package.sh [--runtime] [output-directory]" >&2
    exit 2
fi
target=${CARGO_TARGET_DIR:-target}
cargo build --locked --offline --lib --release --target wasm32-unknown-unknown --target-dir "$target"
mkdir -p "$out"
cp "$target/wasm32-unknown-unknown/release/chrono_rs.wasm" LICENSE "$out/"
printf "\nlibccd (scalar intersection test)\n\n" >> "$out/LICENSE"
cat rust/libccd-LICENSE >> "$out/LICENSE"
printf "\nSEA-Stack (vertical potential-flow calculations)\n\n" >> "$out/LICENSE"
cat rust/seastack-LICENSE >> "$out/LICENSE"
printf "\ntinyobjloader (connected OBJ import, rust/src/surface/import.rs)\n\n" >> "$out/LICENSE"
cat rust/tinyobjloader-LICENSE >> "$out/LICENSE"
printf "\nBullet, Stan Melax convex hull and ODE box-box (collision geometry, zlib license)\n\n" >> "$out/LICENSE"
cat rust/zlib-NOTICES >> "$out/LICENSE"
printf "\nLibraries bundled with Chrono that the port follows (V-HACD, HACDv2, RapidXml, stb, FlatBuffers)\n\n" >> "$out/LICENSE"
cat rust/thirdparty-NOTICES >> "$out/LICENSE"
printf "\nApache License 2.0 (FlatBuffers)\n\n" >> "$out/LICENSE"
cat rust/Apache-2.0.txt >> "$out/LICENSE"
# Keep the exact covered source available even for offline distributions.
printf '\nEigen sparse QR and COLAMD\n\n' >> "$out/LICENSE"
cat rust/MPL-2.0.txt >> "$out/LICENSE"
printf '\nCovered Rust source (rust/src/linear/ordered.rs)\n\n' >> "$out/LICENSE"
cat rust/src/linear/ordered.rs >> "$out/LICENSE"
if [ "$runtime" = true ]; then
    # Static imports, plus the lazy particle emitter and WebGPU kernels.
    cp rust/web/chrono.mjs rust/web/chrono-net.mjs rust/web/loads.mjs rust/web/image.mjs \
        rust/web/render.mjs rust/web/render-gpu.mjs rust/web/render-glsl.mjs rust/web/controls.mjs \
        rust/web/emitter.mjs rust/web/dem-gpu.mjs rust/web/matrix-gpu.mjs rust/web/ray-tracer.mjs rust/web/sph-gpu.mjs rust/web/scm-gpu.mjs \
        rust/web/*-shader.mjs "$out/"
    # The same folder is the npm package @danielsimonjr/chronojs (rust/npm).
    node rust/npm/assemble.mjs "$out"
    exit 0
fi

cargo run --locked --offline --example checkpoint -- save "$out/native.bin"
cp data/vehicle/hmmwv/powertrain/HMMWV_EngineShafts.json \
    data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json \
    data/vehicle/sedan/powertrain/Sedan_ManualTransmissionShafts.json \
    data/vehicle/hmmwv/powertrain/HMMWV_EngineSimpleMap.json \
    data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json \
    data/vehicle/hmmwv/powertrain/HMMWV_EngineSimple.json \
    data/vehicle/hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleCVT.json \
    data/vehicle/mtv/vehicle/MTV_Vehicle_WalkingBeam.json \
    data/vehicle/mtv/chassis/FMTV_Chassis.json \
    data/vehicle/mtv/chassis/MTV_RearChassis.json \
    data/vehicle/mtv/chassis/MTV_ChassisConnector.json \
    data/vehicle/mtv/chassis/MTV_Balancer.json \
    data/vehicle/mtv/suspension/FMTV_ToeBarLeafSpringAxle.json \
    data/vehicle/mtv/suspension/MTV_SolidThreeLinkAxleF.json \
    data/vehicle/mtv/suspension/MTV_SolidThreeLinkAxleR.json \
    data/vehicle/mtv/wheel/FMTV_Wheel.json \
    data/vehicle/mtv/steering/FMTV_RotaryArm.json \
    data/vehicle/mtv/driveline/FMTV_Driveline4WD.json \
    data/vehicle/articulated_chassis/ACV_FrontChassis.json \
    data/vehicle/articulated_chassis/ACV_RearChassis.json \
    data/vehicle/articulated_chassis/ACV_Connector.json \
    data/vehicle/articulated_chassis/ACV_Vehicle.json \
    data/vehicle/articulated_chassis/ACV_BrakeSimple.json \
    data/vehicle/articulated_chassis/ACV_Driveline2WD.json \
    data/vehicle/articulated_chassis/ACV_RigidSuspension.json \
    data/vehicle/articulated_chassis/ACV_Wheel.json \
    data/vehicle/hmmwv/vehicle/HMMWV_Vehicle.json \
    data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_replica.json \
    data/vehicle/hmmwv/driveline/HMMWV_Driveline2WD.json \
    data/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneFront_replica.json \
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
    data/vehicle/duro/brakes/duro_brake_shafts.json \
    data/vehicle/duro/chassis/duro_chassis.json \
    data/vehicle/duro/drivelines/duro_driveline_4x4.json \
    data/vehicle/duro/steering/duro_steering.json \
    data/vehicle/duro/suspension/duro_dedion_axle.json \
    data/vehicle/duro/suspension/duro_toebar_dedion.json \
    data/vehicle/duro/vehicle/duro_vehicle.json \
    data/vehicle/duro/wheels/duro_wheel.json \
    data/vehicle/gclass/brake/G500_BrakeShafts_Front.json \
    data/vehicle/gclass/brake/G500_BrakeShafts_Rear.json \
    data/vehicle/gclass/chassis/G500_Chassis.json \
    data/vehicle/gclass/driveline/G500_Driveline4WD.json \
    data/vehicle/gclass/steering/G500_RotaryArm.json \
    data/vehicle/gclass/suspension/G500_FrontAxle.json \
    data/vehicle/gclass/suspension/G500_RearAxle.json \
    data/vehicle/gclass/vehicle/G500_Vehicle.json \
    data/vehicle/gclass/wheel/G500_Wheel.json \
    data/vehicle/uaz/suspension/UAZBUS_FrontPushPipeAxle.json \
    data/vehicle/uaz/suspension/UAZBUS_RearPushPipeAxle.json \
    data/vehicle/uaz/vehicle/UAZBUS_VehicleT.json \
    data/vehicle/citybus/brake/CityBus_BrakeSimple.json \
    data/vehicle/citybus/chassis/CityBus_Chassis.json \
    data/vehicle/citybus/driveline/CityBus_Driveline2WD.json \
    data/vehicle/citybus/steering/CityBus_RotaryArm.json \
    data/vehicle/citybus/suspension/CityBus_LeafspringAxle.json \
    data/vehicle/citybus/suspension/CityBus_ToeLeafspringAxle.json \
    data/vehicle/citybus/vehicle/CityBus_Vehicle.json \
    data/vehicle/citybus/wheel/CityBus_Wheel.json \
    data/vehicle/uaz/brake/UAZBUS_BrakeSimple_Front.json \
    data/vehicle/uaz/brake/UAZBUS_BrakeSimple_Rear.json \
    data/vehicle/uaz/chassis/UAZ469_Chassis.json \
    data/vehicle/uaz/chassis/UAZBUS_Chassis.json \
    data/vehicle/uaz/driveline/UAZBUS_Driveline2WD.json \
    data/vehicle/uaz/steering/UAZ469_RotaryArm.json \
    data/vehicle/uaz/steering/UAZBUS_RotaryArm.json \
    data/vehicle/uaz/suspension/UAZ469_FrontLeafspringAxle.json \
    data/vehicle/uaz/suspension/UAZBUS_FrontLeafspringAxle.json \
    data/vehicle/uaz/suspension/UAZBUS_RearLeafspringAxle.json \
    data/vehicle/uaz/vehicle/UAZ469_Vehicle.json \
    data/vehicle/uaz/vehicle/UAZBUS_SAEVehicle.json \
    data/vehicle/uaz/vehicle/UAZBUS_SAEVehicle_replica.json \
    data/vehicle/uaz/suspension/UAZBUS_FrontSAELeafspringAxle.json \
    data/vehicle/uaz/suspension/UAZBUS_FrontSAELeafspringAxle_replica.json \
    data/vehicle/uaz/suspension/UAZBUS_RearSAELeafspringAxle.json \
    data/vehicle/uaz/vehicle/UAZBUS_Vehicle.json \
    data/vehicle/uaz/wheel/UAZBUS_Wheel.json \
    data/vehicle/gator/json/Gator_Vehicle.json \
    data/vehicle/gator/json/Gator_Chassis.json \
    data/vehicle/gator/json/Gator_SingleWishboneFront.json \
    data/vehicle/gator/json/Gator_RigidSuspensionRear.json \
    data/vehicle/gator/json/Gator_Wheel.json \
    data/vehicle/gator/json/Gator_BrakeShafts.json \
    data/vehicle/gator/json/Gator_RackPinion.json \
    data/vehicle/gator/json/Gator_Driveline2WD.json \
    data/vehicle/generic/vehicle/Vehicle_ThreeAxles.json \
    data/vehicle/generic/vehicle/Vehicle_SolidAxles.json \
    data/vehicle/generic/vehicle/Vehicle_HendricksonPRIMAXX.json \
    data/vehicle/generic/vehicle_multisteer/Vehicle_DualFront_Independent.json \
    data/vehicle/generic/vehicle_multisteer/Vehicle_DualFront_Shared.json \
    data/vehicle/generic/chassis/Chassis.json \
    data/vehicle/generic/wheel/WheelSimple.json \
    data/vehicle/generic/brake/BrakeSimple.json \
    data/vehicle/generic/driveline/Driveline4WD.json \
    data/vehicle/generic/driveline/Driveline2WD.json \
    data/vehicle/generic/steering/RackPinion.json \
    data/vehicle/generic/suspension/SolidAxle.json \
    data/vehicle/generic/suspension/HendricksonPRIMAXX.json \
    data/vehicle/generic/suspension/MacPhersonStrut.json \
    data/vehicle/generic/suspension/MultiLink.json \
    data/vehicle/generic/steering/PitmanArm.json \
    data/vehicle/generic/suspension/RigidSuspension.json \
    data/vehicle/generic/suspension/RigidPinnedAxle.json \
    data/vehicle/hmmwv/wheel/HMMWV_Wheel.json \
    data/vehicle/hmmwv/tire/HMMWV_FialaTire.json \
    data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json \
    data/vehicle/hmmwv/brake/HMMWV_BrakeSimple_Front.json \
    data/vehicle/M113/brake/M113_TrackBrakeSimple.json \
    data/vehicle/mtv/brake/FMTV_BrakeShafts.json \
    data/vehicle/generic/driveline/DrivelineSimple.json \
    data/vehicle/MAN/brake/MAN_5t_BrakeSimple.json \
    data/vehicle/MAN/chassis/MAN_10t_Chassis.json \
    data/vehicle/MAN/chassis/MAN_5t_Chassis.json \
    data/vehicle/MAN/chassis/MAN_7t_Chassis.json \
    data/vehicle/MAN/driveline/MAN_5t_DrivelineSimple.json \
    data/vehicle/MAN/driveline/MAN_5t_DrivelineSimpleXWD.json \
    data/vehicle/MAN/steering/MAN_10t_RotaryArm2.json \
    data/vehicle/MAN/steering/MAN_5t_RotaryArm.json \
    data/vehicle/MAN/suspension/MAN_10t_Front1SolidThreeLinkAxle.json \
    data/vehicle/MAN/suspension/MAN_10t_Front2SolidThreeLinkAxle.json \
    data/vehicle/MAN/suspension/MAN_5t_FrontSolidThreeLinkAxle.json \
    data/vehicle/MAN/suspension/MAN_5t_RearSolidThreeLinkAxle.json \
    data/vehicle/MAN/suspension/MAN_7t_RearSolidThreeLinkAxle.json \
    data/vehicle/MAN/vehicle/MAN_10t_Vehicle_8WD.json \
    data/vehicle/MAN/vehicle/MAN_5t_Vehicle_4WD.json \
    data/vehicle/MAN/vehicle/MAN_7t_Vehicle_6WD.json \
    data/vehicle/MAN/wheel/MAN_5t_Wheel.json \
    data/vehicle/truck/json/truck_BrakeSimple.json \
    data/vehicle/VW_microbus/json/van_Chassis.json \
    data/vehicle/VW_microbus/van_chassis_col.obj data/vehicle/truck/truck_chassis_col.obj \
    data/vehicle/truck/json/truck_Chassis.json \
    data/vehicle/truck/json/truck_FrontSolidThreeLinkAxle.json \
    data/vehicle/truck/json/truck_RearSolidThreeLinkAxle.json \
    data/vehicle/truck/json/truck_RotaryArm.json \
    data/vehicle/truck/json/truck_Vehicle.json \
    data/vehicle/truck/json/truck_Wheel.json \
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
    data/vehicle/paths/ISO_double_lane_change.txt \
    rust/README.md \
    rust/web/*.mjs \
    rust/web/index.html \
    "$out/"
