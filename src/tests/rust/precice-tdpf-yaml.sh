#!/usr/bin/env bash
# Usage: bash precice-tdpf-yaml.sh BUILD OUT
# BUILD as for precice-tdpf.sh. The YAML constructor of the real
# ChPreciceAdapterTdpf.cpp with the real ChParserTdpfYAML, compiled against the
# in-memory precice::Participant of precice-mock.hpp. Inputs:
# rust/tests/precice/yaml-tdpf*. Headerless OUT/precice-tdpf-yaml.csv: rows as
# in precice-tdpf.csv, then case,41,has database,characters of its file after FinalizeSimulation
# (OnWriteOutput is empty), or case,99 for an exception.
# Cases: 0 yaml-tdpf.yaml with output; then with one text replaced, which the
# constructor rejects: 1 a body without a location, 2 no interfaces, 3 an unknown HDF5 file name in the model.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sea=$(setting CH_SEASTACK_DIR)
hdf5=$(setting HDF5_INCLUDE_DIR)
if [[ ! -f "$build/lib/libChrono_fsitdpf.so" ]]; then
    echo "Build Chrono_fsitdpf in $build first." >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-tdpf-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/precice"
cp "$root/src/tests/rust/precice-mock.hpp" "$tmp/precice/precice.hpp"
yaml="$root/src/chrono_thirdparty/yaml-cpp"
cd "$tmp"
mkdir -p inputs/rust/tests/precice inputs/data/fsi-tdpf results
cp "$root"/rust/tests/precice/{yaml-tdpf*,tdpf.xml} inputs/rust/tests/precice
ln -s "$root/data/fsi-tdpf/oswec" inputs/data/fsi-tdpf/oswec
cat > reference.cpp <<'CPP'
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include "chrono_precice/ChPreciceAdapterTdpf.h"
using namespace chrono;
using namespace chrono::ch_precice;
using mock::row;

class Tdpf : public ChPreciceAdapterTdpf {
  public:
    using ChPreciceAdapterTdpf::ChPreciceAdapterTdpf;
    bool Close() {
        bool open = m_output_db != nullptr;
        m_output_db.reset();
        return open;
    }
};

static std::string slurp(const std::string& name) {
    std::stringstream text;
    text << std::ifstream(name).rdbuf();
    return text.str();
}

static void run(int id, const std::string& dir, const std::string& yaml) {
    mock::Script s = {0.1, 0.4, 1, true};
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    try {
        Tdpf tdpf(dir + "/tdpf.xml", yaml);
        tdpf.EnableOutput(true);
        tdpf.SetOutputDir("results");
        tdpf.InitializeSimulation();
        tdpf.RunSimulation();
        tdpf.FinalizeSimulation();
        bool open = tdpf.Close();
        row(41, {double(open), double(slurp("results/mbs_results.FRAMES.txt").size())});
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
    run(0, dir, dir + "/yaml-tdpf.yaml");
    // File, text and replacement: also in precice_tdpf_yaml.rs and .mjs.
    const std::vector<std::array<std::string, 3>> bad = {
        {"yaml-tdpf.yaml", "      location: [0, 0, -10.9]", "      place: [0, 0, -10.9]"},
        {"yaml-tdpf.yaml", "  interfaces:", "  meshes:"},
        {"yaml-tdpf-model.yaml", "h5_file: oswec.h5", "h5_file: absent.h5"}};
    int id = 1;
    for (const auto& [name, from, to] : bad) {
        const std::string text = slurp(dir + "/" + name);
        std::string s = text;
        s.replace(s.find(from), from.size(), to);
        std::ofstream(dir + "/" + name) << s;
        run(id++, dir, dir + "/yaml-tdpf.yaml");
        std::ofstream(dir + "/" + name) << text;
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PRECICE -DCH_API_COMPILE_PARSERS
    -I"$tmp" -I"$root/src" -I"$yaml/include" -I"$build" -I"$build/src" -isystem "$eigen" -isystem "$hdf5"
    -I"$sea/libs/core/include" -I"$sea/libs/hydro/include" -I"$sea/libs/hydro_io/include" -I"$sea/libs/infrastructure/include")
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n#define CHRONO_PARSERS\n' > settings.h
jobs=()
for source in chrono/input_output/ChUtilsYAML.cpp chrono_parsers/yaml/ChParserYAML.cpp chrono_parsers/yaml/ChParserCfdYAML.cpp \
    chrono_parsers/yaml/ChParserTdpfYAML.cpp chrono_precice/ChPreciceAdapterTdpf.cpp chrono_precice/ChPreciceAdapter.cpp; do
    "$compiler" "${flags[@]}" -include settings.h -c "$root/src/$source" & jobs+=($!)
done
"$compiler" "${flags[@]}" -include settings.h -c reference.cpp & jobs+=($!)
for job in "${jobs[@]}"; do wait "$job"; done
"$compiler" ./*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_fsitdpf -lChrono_fsi -lChrono_core -lyaml-cpp -o reference
./reference "$out/precice-tdpf-yaml.csv" "$tmp/inputs/rust/tests/precice"
