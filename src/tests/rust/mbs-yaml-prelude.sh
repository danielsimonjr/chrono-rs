# Sourced by the generators that run the real ChParserMbsYAML: mbs_yaml_build BUILD OUT NAME compiles reference.cpp of
# the current directory with the parser, its base class and the bundled YAML reader against the shared Chrono_core of
# BUILD, so a core that was built without the YAML options suffices. The parser keeps its FEA part, which the core holds.
mbs_yaml_init() {
    build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
    mkdir -p "${2:?Provide the output directory}"
    out=$(realpath "$2")
    tmp=$(mktemp -d "${TMPDIR:-/tmp}/mbs-yaml.XXXXXXXX")
    trap 'rm -rf -- "$tmp"' EXIT
    root=$(sed -n 's/^CMAKE_HOME_DIRECTORY:[^=]*=//p' "$build/CMakeCache.txt")
    cd "$tmp"
}

mbs_yaml_build() {
    local compiler eigen yaml="$root/src/chrono_thirdparty/yaml-cpp"
    compiler=${CXX:-$(sed -n 's/^CMAKE_CXX_COMPILER:[^=]*=//p' "$build/CMakeCache.txt")}
    eigen=${EIGEN3_INCLUDE_DIR:-$(sed -n 's/^EIGEN3_INCLUDE_DIR:[^=]*=//p' "$build/CMakeCache.txt")}
    printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n' > yaml_settings.h
    local -a extra
    read -r -a extra <<< "${CXXFLAGS:-}"
    local flags=(-std=c++17 -g0 -O0 -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$root/src" -I"$build"
        -I"$yaml/include" -isystem "$eigen" -isystem "$root/src/chrono_thirdparty" -isystem "$root/src/chrono/collision/bullet" -include "$PWD/yaml_settings.h" "${extra[@]}")
    # A YAML-enabled core already defines the reader and registers ChVisualShapeFEA.
    # Compiling the visual shape a second time unregisters the same tag twice at exit.
    local -a libraries=()
    local -a support=()
    if grep -q '^CH_ENABLE_YAML:BOOL=ON$' "$build/CMakeCache.txt"; then
        libraries=(-lyaml-cpp)
    else
        support=("$yaml"/src/*.cpp "$root/src/chrono/input_output/ChUtilsYAML.cpp"
            "$root/src/chrono/input_output/ChOutput.cpp" "$root/src/chrono/assets/ChVisualSystem.cpp"
            "$root/src/chrono/assets/ChVisualShapeFEA.cpp")
    fi
    {
        printf '%s\n' "${support[@]}" \
            "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserMbsYAML.cpp" \
            "$PWD/reference.cpp"
    } | xargs -P "${JOBS:-4}" -n 1 "$compiler" "${flags[@]}" -I"$yaml/src" -c
    "$compiler" "${extra[@]}" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core "${libraries[@]}" -pthread -o reference
}
