set(TESTS
    utest_POST_blender_background
    utest_POST_gnuplot
)

set(LIBS Chrono_core Chrono_postprocess)

message(STATUS "Add unit test programs for POSTPROCESS module")
build_utests(YES "${TESTS}" "postprocess" "${LIBS}")
