set(TESTS
)

# The rollback tests drive the in-memory mock through mock::script and read a YAML participant file.
if(CH_PRECICE_USE_MOCK AND CHRONO_YAML_ENABLED)
    set(TESTS ${TESTS}
        utest_PRECICE_rollback
    )
endif()

set(LIBS Chrono_core Chrono_precice)

message(STATUS "Add unit test programs for PRECICE module")
build_utests(YES "${TESTS}" "precice" "${LIBS}")

if(CH_PRECICE_USE_MOCK AND CHRONO_YAML_ENABLED AND CH_ENABLE_MODULE_FSI_TDPF)
    build_utests(YES utest_PRECICE_tdpf_direct "precice" "${LIBS};Chrono_fsitdpf")
    target_compile_definitions(utest_PRECICE_tdpf_direct PRIVATE
        CHRONO_PRECICE_TEST_DATA="${PROJECT_SOURCE_DIR}/data"
        CHRONO_PRECICE_TEST_CFG="${PROJECT_SOURCE_DIR}/rust/tests/precice"
    )
endif()
