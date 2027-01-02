set(TESTS
  utest_PARSERS_opensim_unknown_transform
)

if(CHRONO_YAML_ENABLED)
  list(APPEND TESTS utest_PARSERS_mbs_instances)
endif()

if(CH_USE_URDF)
  set(TESTS ${TESTS}
    utest_PARSERS_URDF_simple
    utest_PARSERS_URDF_package
  )
endif()

list(APPEND LIBS Chrono_core)
list(APPEND LIBS Chrono_parsers)
if(CH_USE_ROS)
  list(APPEND LIBS Chrono_ros)
endif()

message(STATUS "Add unit test programs for PARSERS module")
build_utests(YES "${TESTS}" "parsers" "${LIBS}")
if(CHRONO_YAML_ENABLED)
  target_compile_definitions(utest_PARSERS_mbs_instances PRIVATE CH_MBS_FIXTURE_DIR="${CMAKE_SOURCE_DIR}/rust/tests")
endif()

# utest_PARSERS_URDF_package uses ament_index_cpp directly (guarded by
# CHRONO_HAS_ROS). Chrono_parsers links ament PRIVATE, so the test target does
# not inherit its include dirs / link - provide them to the test target itself.
if(CH_USE_ROS)
  find_package(ament_index_cpp QUIET)
  set(_ament_prefix_path "$ENV{AMENT_PREFIX_PATH}")
  foreach(PROGRAM ${TESTS})
    foreach(_ros2_packages_path IN LISTS _ament_prefix_path)
      string(REPLACE ":" ";" _ros2_packages_path ${_ros2_packages_path})
      target_include_directories(${PROGRAM} PRIVATE "${_ros2_packages_path}/include")
    endforeach()
    # plain signature to match build_utests' target_link_libraries (no mixing)
    target_link_libraries(${PROGRAM} ament_index_cpp::ament_index_cpp)
  endforeach()
endif()

if(CHRONO_YAML_ENABLED)
  # The SPH probe constructs SPHParameters directly. Chrono_parsers links SPH privately.
  set(YAML_SESSION_LIBS ${LIBS})
  if(CH_ENABLE_MODULE_FSI_SPH)
    list(APPEND YAML_SESSION_LIBS Chrono_fsisph)
    if(CH_ENABLE_MODULE_VSG)
      list(APPEND YAML_SESSION_LIBS Chrono_fsisph_vsg)
    endif()
  endif()
  build_utests(YES "utest_PARSERS_yaml_sessions" "parsers" "${YAML_SESSION_LIBS}")
  target_compile_definitions(utest_PARSERS_yaml_sessions PRIVATE CH_WAVE_TANK_DIR="${CMAKE_SOURCE_DIR}/data/yaml/fsi/wave_tank")
endif()
