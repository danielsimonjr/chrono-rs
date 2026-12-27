#!/bin/sh
# Stream the committed Rust workspace and its assets from a full Git checkout.
# Run from the repository root with sh rust/package-source.sh > chrono-rust-src.tar.gz
set -eu
# git archive pathspecs match recursively. Keep fixture additions in sync
# with the paths used by the Rust workflow.
git archive --format=tar.gz --prefix=chrono-rs/ HEAD -- \
    Cargo.toml Cargo.lock rust-toolchain.toml LICENSE README.md .gitignore .github/workflows/rust.yml rust \
    'data/robot/*.urdf' 'data/robot/r2d2/meshes/l_finger*.dae' \
    data/robot/robosimian/stl/robosim_sled_coll.stl data/robot/robosimian/obj/robosim_sled_coll.obj 'data/robot/robosimian/actuation/driving_*.txt' data/robot/robosimian/actuation/motor_names.txt \
    'data/yaml/mbs/*.yaml' 'data/yaml/fea/*.yaml' 'data/yaml/fsi/*.yaml' 'data/yaml/vehicle/*.yaml' \
    'data/opensim/*.osim' \
    'data/testing/joints/adams_models/test_Revolute_Case0[1-2].adm' \
    'data/testing/joints/adams_models/test_Spherical_Case0[1-2].adm' \
    'data/testing/joints/adams_models/test_Prismatic_Case0[1-3].adm' \
    'data/testing/joints/adams_models/test_Cylindrical_Case0[1-3].adm' \
    'data/testing/joints/adams_models/test_Universal_Case0[1-3].adm' \
    data/urdf/meshes/box.obj 'data/urdf/*.urdf' 'data/fea/beam.*' \
    'data/sensor/json/Velodyne/*.json' 'data/dem/*.json' \
    'data/robot/turtlebot/*.obj' 'data/robot/curiosity/col/*.obj' 'data/robot/viper/col/*.obj' 'data/cascade/*.stp' 'data/sensor/json/generic/*.json' data/fea/electrostatics.INP 'data/fea/*.mesh' 'data/colormaps/*.csv' \
    data/models/cube.obj 'data/vehicle/*.json' 'data/vehicle/paths/*.txt' 'data/vehicle/*/test_rig/*.dat' 'data/vehicle/*/suspensionTest/*.dat' \
    data/vehicle/hmmwv/tire/HMMWV_lugged_coarse.inp data/vehicle/hmmwv/tire/HMMWV_Pac02Tire.tir \
    data/vehicle/sedan/tire/Sedan_Pac02Tire.tir data/vehicle/citybus/tire/CityBus_Pac02Tire.tir \
    data/vehicle/generic/tire/Generic_Pac02Tire.tir data/vehicle/uaz/tire/UAZBUS_Pac02Tire.tir \
    'data/vehicle/feda/tires/*.tir' \
    'data/vehicle/*[cC]ol*.obj' \
    data/vehicle/cosim/tire/tire_coarse.obj data/vehicle/generic/tire/generic_tire_coarse.obj \
    data/vehicle/hmmwv/hmmwv_tire_coarse.obj 'data/vehicle/M113/meshes/*.obj' 'data/vehicle/Marder/*.obj' \
    data/vehicle/MAN/meshes/MAN_tire_collision_mesh.obj data/vehicle/citybus/CityBusTire.obj data/vehicle/duro/Duro_Tire.obj data/vehicle/feda/meshes/feda_tire_fine.obj data/vehicle/gator/gator_tireF_coarse.obj data/vehicle/gator/gator_tireR_coarse.obj data/vehicle/mtv/meshes/MTV_tire.obj data/vehicle/mtv/meshes/m1078_rear.obj data/vehicle/mtv/meshes/m1083_rear.obj data/vehicle/uaz/uaz_tire_fine.obj data/vehicle/unimog/U401_Tire.obj \
    data/vehicle/terrain/meshes/test_terrain_irregular.obj data/vehicle/terrain/meshes/halfround_100mm.obj data/vehicle/terrain/meshes/halfround_50mm.obj data/vehicle/terrain/meshes/bump.obj \
    data/vehicle/terrain/height_maps/bump64.bmp \
    'data/vehicle/terrain/crg_roads/*.crg' \
    data/vehicle/generic/driver/Sample_Maneuver.txt data/fsi-tdpf/sphere_5.0/sphere.h5 data/fsi-tdpf/sphere_0.12/sphere.h5 data/fsi-tdpf/oswec/oswec.h5 data/fsi-tdpf/rm3/rm3.h5
