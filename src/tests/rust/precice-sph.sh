#!/usr/bin/env bash
# Usage: bash precice-sph.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_FSI=ON, CH_ENABLE_MODULE_FEA=ON and CH_ENABLE_HDF5=ON.
# The real ChPreciceAdapterSph.cpp and ChPreciceAdapter.cpp compiled against the
# in-memory precice::Participant of precice-mock.hpp and the scripted fluid of
# precice-sph-mock.hpp, which stands in for the CUDA solver of Chrono::FSI-SPH: what the adapter hands to the fluid
# and what it writes back. Inputs: rust/tests/precice/{sph.xml,yaml-sph*}. Headerless OUT/precice-sph.csv: case,
# event, numbers; events 11-16 of precice-mock.hpp, 60-65 of precice-sph-mock.hpp, 99 an exception.
# Cases: 0 yaml-sph.yaml: two bodies and two cable meshes, initial data, steps
# of 0.04 s in windows of 0.1 s; 1 the same with a frame acceleration 0.5 + 4 t; 2 yaml-sph-part.yaml: two read blocks and an unused mesh
# without data, the other states keep their initial values; 3 an implicit window (no checkpoints); then yaml-sph.yaml with one text
# replaced: 4 a segment with an unknown node, 5 a node on no segment, 6 node directions EXACT, 7 an unknown pattern, 8 a body
# without shapes or points, 9 rotations read on the cable nodes, 10 torques written on the cable nodes, 11 displacements read on
# the bodies, 12 a coupling mesh of body points, 13 cable nodes without a mesh.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-sph.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
mkdir -p precice inputs chrono_fsi/sph chrono_parsers/yaml
cp "$root/src/tests/rust/precice-mock.hpp" precice/precice.hpp
cp "$root/src/tests/rust/precice-sph-mock.hpp" .
cp "$root"/rust/tests/precice/{sph.xml,yaml-sph*,yaml-ball.txt,yaml-net.txt} inputs
# The headers of the solver and its parser give way to the stand-in.
for header in chrono_fsi/sph/ChFsiProblemSPH.h chrono_fsi/sph/ChFsiFluidSystemSPH.h chrono_parsers/yaml/ChParserSphYAML.h; do
    echo '#include "precice-sph-mock.hpp"' > "$header"
done
cat > reference.cpp <<'CPP'
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include "chrono_precice/ChPreciceAdapterSph.h"
using namespace chrono;
using namespace chrono::ch_precice;

static void run(int id, const std::string& dir, const std::string& yaml, mock::Script s) {
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    try {
        ChPreciceAdapterSph sph(dir + "/sph.xml", yaml);
        sph.InitializeSimulation();
        sph.RunSimulation();
        sph.FinalizeSimulation();
    } catch (const std::exception& e) {
        std::cerr << "case " << id << ": " << e.what() << std::endl;
        mock::row(99, {});
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    mock::script.csv = &csv;
    const std::string dir = argv[2];
    run(0, dir, dir + "/yaml-sph.yaml", {0.1, 0.2, 1, true});
    parsers::ChParserSphYAML::accelerate = true;
    run(1, dir, dir + "/yaml-sph.yaml", {0.1, 0.1, 1, false});
    parsers::ChParserSphYAML::accelerate = false;
    run(2, dir, dir + "/yaml-sph-part.yaml", {0.1, 0.1, 1, false});
    run(3, dir, dir + "/yaml-sph.yaml", {0.1, 0.1, 2, false});
    // Text and replacement: also in precice_sph.rs and .mjs.
    const std::vector<std::array<std::string, 2>> bad = {
        {"        - [4, 2]", "        - [5, 2]"},
        {"        - [3, 2]\n", ""},
        {"node_directions: average", "node_directions: exact"},
        {"bce_pattern_1D: STAR", "bce_pattern_1D: CROSS"},
        {"      points: yaml-ball.txt\n", ""},
        {"      mesh_type: FEA_MESH_NODES\n      read_data:\n        - name: Position\n          type: POSITIONS",
         "      mesh_type: FEA_MESH_NODES\n      read_data:\n        - name: Rotation\n          type: ROTATIONS"},
        {"type: LINEAR_ACCELERATIONS\n      write_data:\n        - name: Force\n          type: FORCES",
         "type: LINEAR_ACCELERATIONS\n      write_data:\n        - name: Torque\n          type: TORQUES"},
        {"type: POSITIONS", "type: DISPLACEMENTS"},
        {"mesh_type: RIGID_BODY_REFS", "mesh_type: RIGID_BODY_POINTS"},
        {"  meshes:", "  unused:"}};
    std::stringstream text;
    text << std::ifstream(dir + "/yaml-sph.yaml").rdbuf();
    int id = 4;
    for (const auto& [from, to] : bad) {
        std::string s = text.str();
        auto at = s.find(from);
        if (at == std::string::npos)
            throw std::logic_error("missing text: " + from);
        s.replace(at, from.size(), to);
        std::ofstream(dir + "/changed.yaml") << s;
        run(id++, dir, dir + "/changed.yaml", {0.1, 0.1, 1, false});
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n#define CHRONO_PARSERS\n' > settings.h
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE -include settings.h
    -I"$tmp" -I"$root/src" -I"$yaml/include" -I"$build" -isystem "$eigen" $(pkg-config --cflags hdf5))
jobs=()
for source in "$root/src/chrono/input_output/ChUtilsYAML.cpp" "$root/src/chrono_precice/ChPreciceAdapterSph.cpp" \
    "$root/src/chrono_precice/ChPreciceAdapter.cpp" reference.cpp; do
    "$compiler" "${flags[@]}" -c "$source" & jobs+=($!)
done
for job in "${jobs[@]}"; do wait "$job"; done
"$compiler" ./*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsi -lChrono_core -lyaml-cpp -o reference
./reference "$out/precice-sph.csv" "$tmp/inputs"
