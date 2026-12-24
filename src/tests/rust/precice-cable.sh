#!/usr/bin/env bash
# Usage: bash precice-cable.sh BUILD OUT
# BUILD has the FEA module. The FEA meshes of the real ChPreciceAdapterMbs.cpp (LoadMeshesYAML,
# AddCouplingFEAMesh, RegisterFeaMeshEdges, ReadFeaNodeData, WriteFeaNodeData) with the real ChParserMbsYAML,
# compiled against the in-memory precice::Participant of precice-mock.hpp. Inputs:
# rust/tests/precice/{cable.xml,yaml-cable*}: two ANCF cables with two bodies. The
# scripted forces are scaled by 1e-5 and the system uses the SparseLU solver instead of MINRES, so that the
# results do not depend on a stopping rule. Headerless OUT/precice-cable.csv: rows as in precice-mbs.csv,
# 17 the vertex ids of the registered edges (mesh, two per edge), case,51,hex a line of the output file.
# Cases: 0 windows of 0.002 s in steps of 0.001 s, with edges, initial data and output; 1 without edges; 2 a
# mesh that the model lacks (throws); 3 no coupled mesh (throws).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-cable.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
mkdir -p precice inputs/rust/tests/precice inputs/data/fsi-tdpf results
cp "$root/src/tests/rust/precice-mock.hpp" precice/precice.hpp
cp "$root"/rust/tests/precice/{yaml-cable*,cable.xml} inputs/rust/tests/precice
cat > reference.cpp <<'CPP'
#include "chrono_precice/ChPreciceAdapterMbs.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace chrono;
using namespace chrono::ch_precice;
using mock::row;

static void run(int id, const std::string& dir, const std::string& yaml, const mock::Script& script) {
    mock::Script s = script;
    s.id = id;
    s.csv = mock::script.csv;
    s.scale = 1e-5;
    mock::script = s;
    try {
        {
            ChPreciceAdapterMbs mbs(dir + "/cable.xml", yaml);
            mbs.GetSystem().SetSolverType(ChSolver::Type::SPARSE_LU);
            mbs.EnableOutput(id == 0);
            mbs.SetOutputDir("results");
            mbs.InitializeSimulation();
            mbs.RunSimulation();
            mbs.FinalizeSimulation();
        }
        if (id == 0) {
            std::ifstream file("results/mbs_results.FRAMES.txt");
            for (std::string line; std::getline(file, line);) {
                std::ostringstream hex;
                for (unsigned char c : line)
                    hex << std::hex << std::setw(2) << std::setfill('0') << int(c);
                *mock::script.csv << id << ",51," << hex.str() << '\n';
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "case " << id << ": " << e.what() << std::endl;
        row(99, {});
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    mock::script.csv = &csv;
    const std::string dir = argv[2];
    mock::Script script = {0.002, 0.01, 1, true};
    script.connectivity = true;
    run(0, dir, dir + "/yaml-cable.yaml", script);
    script.connectivity = false;
    script.end = 0.004;
    run(1, dir, dir + "/yaml-cable.yaml", script);
    std::stringstream text;
    text << std::ifstream(dir + "/yaml-cable.yaml").rdbuf();
    int id = 2;
    for (const std::string& to : {std::string("    - name: beam3\n"), std::string()}) {
        std::string s = text.str();
        const std::string from = "    - name: beam2\n    - name: beam1\n";
        s.replace(s.find(from), from.size(), to);
        if (to.empty())
            s.replace(s.find("  meshes:\n"), 10, "");
        std::ofstream(dir + "/changed.yaml") << s;
        run(id++, dir, dir + "/changed.yaml", script);
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
hdf5=$(pkg-config --cflags hdf5)
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE -DCH_API_COMPILE_PARSERS
    -I"$tmp" -I"$root/src" -I"$yaml/include" -I"$build" -isystem "$eigen" $hdf5)
# The bundled YAML reader and the parser, for a core built without them.
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n#define CHRONO_PARSERS\n' > settings.h
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp & jobs=($!)
"$compiler" "${flags[@]}" -include settings.h -c "$root/src/chrono/input_output/ChUtilsYAML.cpp" \
    "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" & jobs+=($!)
for source in "$root/src/chrono_parsers/yaml/ChParserMbsYAML.cpp" "$root/src/chrono_precice/ChPreciceAdapterMbs.cpp" \
    "$root/src/chrono_precice/ChPreciceAdapter.cpp" reference.cpp; do
    "$compiler" "${flags[@]}" -include settings.h -c "$source" & jobs+=($!)
done
for job in "${jobs[@]}"; do wait "$job"; done
"$compiler" ./*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o reference
./reference "$out/precice-cable.csv" "$tmp/inputs/rust/tests/precice"
