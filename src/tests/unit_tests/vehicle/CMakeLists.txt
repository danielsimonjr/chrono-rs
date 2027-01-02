set(TESTS
    utest_VEH_suspension_rig_terrain
    utest_VEH_track_body_list
    utest_VEH_track_guide_pin_type
    utest_VEH_tracked_export_components
    utest_VEH_distance_idler_offset
    utest_VEH_destructors
    utest_VEH_track_checkpoint_shoes
    utest_VEH_connector_inertia
    utest_VEH_ancf_steel_material
    utest_VEH_band_bushing_components
    utest_VEH_export_rot_spring
    utest_VEH_track_bending_stiffness
    utest_VEH_path_follower_sr
    utest_VEH_sprocket_torque
    utest_VEH_track_checkpoint_roadwheel
    utest_VEH_driveline_4wd_inertia
    utest_VEH_driveline_4wd_disconnect
    utest_VEH_driveline_6wd_params
    utest_VEH_pushpipe_inertia
    utest_VEH_track_driveline_bds_disconnect
    utest_VEH_track_rig_files
    utest_VEH_translational_damper_report
    utest_VEH_driveline_init_speeds
    utest_VEH_track_wheel_visuals
    utest_VEH_band_ground_geometry
    utest_VEH_wheel_rack
    utest_VEH_track_bending_functor
    utest_VEH_tire_contact
    utest_VEH_scm_backend
    utest_VEH_scm
    utest_VEH_scm_gpu_fallback
    utest_VEH_track_driveline_bds_inputs
    utest_VEH_parking_brake_state
    utest_VEH_powertrain_component_list
    utest_VEH_max_steering_angle
)

if(CH_ENABLE_MODULE_FEA)
    list(APPEND TESTS utest_VEH_fea_tires utest_VEH_ancf_teardown utest_VEH_ancf_shoe_inertia_tension
         utest_VEH_ancf_assembly_guards)
endif()

set(UTILS
   ../ut_utils.h)

list(APPEND LIBS Chrono_core)
list(APPEND LIBS Chrono_vehicle)

message(STATUS "Add unit test programs for VEHICLE module")
build_utests(YES "${TESTS}" "vehicle" "${LIBS}" "${UTILS}")
target_compile_definitions(utest_VEH_wheel_rack PRIVATE CH_WHEEL_RACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_checkpoint_shoes PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_connector_inertia PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_ancf_steel_material PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_band_bushing_components PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_export_rot_spring PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_bending_stiffness PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_path_follower_sr PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_sprocket_torque PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_checkpoint_roadwheel PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_driveline_4wd_inertia PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_driveline_4wd_disconnect PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_driveline_6wd_params PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_pushpipe_inertia PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_driveline_bds_disconnect PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_rig_files PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_translational_damper_report PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_driveline_init_speeds PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_wheel_visuals PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_band_ground_geometry PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/vehicle/")
target_compile_definitions(utest_VEH_distance_idler_offset PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_tracked_export_components PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_guide_pin_type PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_track_body_list PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
target_compile_definitions(utest_VEH_suspension_rig_terrain PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")

if(TARGET utest_VEH_ancf_teardown)
    target_compile_definitions(utest_VEH_ancf_teardown PRIVATE
        CH_ANCF_SHOE_JSON="${CMAKE_SOURCE_DIR}/data/vehicle/M113/track_shoe/M113_TrackShoeBandANCF.json")
endif()

if(TARGET utest_VEH_ancf_assembly_guards)
    target_compile_definitions(utest_VEH_ancf_assembly_guards PRIVATE CH_TRACK_DATA="${CMAKE_SOURCE_DIR}/data/")
endif()

# Run the SCM backend tests a second time with every GPU hidden. A library built with GPU support must then
# select the CPU at run time, including when the GPU backend is requested explicitly. SCM_UTEST_EXPECT_NO_GPU=1
# makes the test fail if a GPU is still visible.
add_test(NAME utest_VEH_scm_backend_without_device
    COMMAND utest_VEH_scm_backend
    WORKING_DIRECTORY $<TARGET_FILE_DIR:utest_VEH_scm_backend>)
set_tests_properties(utest_VEH_scm_backend_without_device PROPERTIES
    LABELS "vehicle"
    ENVIRONMENT "CUDA_VISIBLE_DEVICES=-1;HIP_VISIBLE_DEVICES=-1;SCM_UTEST_EXPECT_NO_GPU=1")

# Run the SCM GPU fallback test a second time with every GPU hidden. A build with the SCM GPU backend
# must then run SCM on the CPU instead of aborting. In a build without that backend this is a plain
# CPU run.
add_test(NAME utest_VEH_scm_gpu_fallback_nodevice
         COMMAND utest_VEH_scm_gpu_fallback
         WORKING_DIRECTORY $<TARGET_FILE_DIR:utest_VEH_scm_gpu_fallback>)
set_tests_properties(utest_VEH_scm_gpu_fallback_nodevice PROPERTIES
                     LABELS "vehicle"
                     ENVIRONMENT "CUDA_VISIBLE_DEVICES=-1;HIP_VISIBLE_DEVICES=-1;SCM_UTEST_EXPECT_NO_GPU=1")

if(TARGET Chrono_vehicle_cosim)
    build_utests(YES "utest_VEH_cosim_obstacle" "vehicle" "Chrono_vehicle_cosim")
endif()

if(TARGET ChronoModels_vehicle)
    build_utests(YES "utest_VEH_uazbus_brakes" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_duro_u401_wheelbase" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_uazbus_driven_axles" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_uazbus_sae_shackle_mass" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_track_shoe_mesh_vis" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_track_assembly_set_output" "vehicle" "${LIBS};ChronoModels_vehicle")
    target_compile_definitions(utest_VEH_track_shoe_mesh_vis PRIVATE CH_VEH_DATA="${CMAKE_SOURCE_DIR}/data/vehicle/")
    build_utests(YES "utest_VEH_citybus_solidaxle" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_fmtv_converter_map" "vehicle" "${LIBS};ChronoModels_vehicle")
    target_compile_definitions(utest_VEH_fmtv_converter_map PRIVATE CH_VEH_DATA="${CMAKE_SOURCE_DIR}/data/vehicle/")
    build_utests(YES "utest_VEH_duro_driven_axles" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_u401_driven_axles" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_lmtv_driven_axles" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_uazbus_sae_lat_damping" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_transmission_neutral" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_track_brake_type" "vehicle" "${LIBS};ChronoModels_vehicle")
    build_utests(YES "utest_VEH_duro_powertrain" "vehicle" "${LIBS};ChronoModels_vehicle")
endif()

if(CH_ENABLE_MODULE_FSI_SPH)
    build_utests(YES "utest_VEH_crm_moving_patch" "vehicle" "Chrono_core;Chrono_vehicle;Chrono_fsisph")
endif()

if(TARGET ChronoModels_vehicle)
    build_utests(YES "utest_VEH_mrole_reduced" "vehicle" "${LIBS};ChronoModels_vehicle")
endif()
