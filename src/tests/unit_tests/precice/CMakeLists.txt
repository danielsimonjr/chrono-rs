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
