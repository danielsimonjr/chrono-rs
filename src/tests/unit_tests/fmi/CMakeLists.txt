set(TESTS
    utest_FMI_resource_location
    )

set(LIBS Chrono_core)

message(STATUS "Add unit test programs for FMI module")
build_utests(${BUILD_TESTING_FMI} "${TESTS}" "fmi" "${LIBS}")
build_utests(${BUILD_TESTING_FMI} "utest_FMI_visual_shapes" "fmi" "${LIBS}" "${FMU_FORGE_DIR}/fmi2/FmuForgeExport.cpp")

# These tests exercise fmu-forge headers directly, so they need its top-level directory on the include path.
# Honor a user override of FMU_FORGE_DIR rather than assuming the in-tree submodule.
foreach(PROGRAM ${TESTS} utest_FMI_visual_shapes)
    target_include_directories(${PROGRAM} PRIVATE "${FMU_FORGE_DIR}" "${FMU_FORGE_DIR}/fmi2/fmi2_headers")
endforeach()
if(TARGET utest_FMI_visual_shapes)
    target_compile_definitions(utest_FMI_visual_shapes PRIVATE
        FMU_GUID="{utest-fmi-visual-shapes}"
        FMU_MODEL_IDENTIFIER="utest_FMI_visual_shapes"
    )
endif()
