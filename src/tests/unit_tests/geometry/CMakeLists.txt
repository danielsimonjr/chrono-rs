set(TESTS
    utest_CH_mesh_mass
    utest_CH_Delaunay2D
    utest_CH_cone_centroid
    )

set(LIBS Chrono_core)

message(STATUS "Add unit test programs for GEOMETRY module")
build_utests(${BUILD_TESTING_BASE} "${TESTS}" "base" "${LIBS}")
