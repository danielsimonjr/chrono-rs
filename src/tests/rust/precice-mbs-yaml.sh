#!/usr/bin/env bash
# Usage: bash precice-mbs-yaml.sh BUILD OUT
# The YAML constructor of the real ChPreciceAdapterMbs.cpp with the real
# ChParserMbsYAML, compiled against the in-memory precice::Participant of
# precice-mock.hpp: the model, its solver, motors and frame acceleration, the
# coupling bodies with their points, LoadAddedMassYAML and OnWriteOutput.
# Inputs are rust/tests/precice/yaml-*. Headerless OUT/precice-mbs-yaml.csv:
# rows as in precice-mbs.csv (the body rows list the coupling bodies in the order they were added), then
#   case,51,hex   one line of the output file mbs_results.FRAMES.txt, its bytes in hexadecimal
#   case,99       an exception
# Cases: 0 yaml-mbs.yaml with output; 1 yaml-am.yaml with soft real time; 2 yaml-h5.yaml; then
# yaml-am.yaml or yaml-h5.yaml with one text replaced, which the constructor
# rejects: 3 an unknown body; 4 no added mass where it is expected; 5 axes
# next to a file; 6 the blocks in another body order; 7 neither a file nor blocks; 8 unknown axes; 9 one
# reference point for another body. The build defines CHRONO_PARSERS.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/precice-mbs-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
mkdir -p precice inputs/rust/tests/precice inputs/data/fsi-tdpf results
cp "$root/src/tests/rust/precice-mock.hpp" precice/precice.hpp
cp "$root"/rust/tests/precice/{yaml-*,mbs.xml,mbs-am-static.xml} inputs/rust/tests/precice
ln -s "$root/data/fsi-tdpf/sphere_5.0" inputs/data/fsi-tdpf/sphere_5.0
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

static void push(std::vector<double>& v, const ChVector3d& a) {
    v.insert(v.end(), {a.x(), a.y(), a.z()});
}

struct Before : public ChPreciceAdapterMbs::BeforeStepDynamicsCallback {
    std::vector<std::shared_ptr<ChBodyAuxRef>> bodies;
    void OnStepDynamics(double time, double) override {
        std::vector<double> v = {time};
        for (const auto& b : bodies) {
            push(v, b->GetAccumulatedForce(0));
            push(v, b->GetAccumulatedTorque(0));
        }
        row(2, v);
    }
};

struct After : public ChPreciceAdapterMbs::AfterStepDynamicsCallback {
    std::vector<std::shared_ptr<ChBodyAuxRef>> bodies;
    void OnStepDynamics(double time, double step) override {
        std::vector<double> v = {time, step};
        for (const auto& b : bodies) {
            const auto& ref = b->GetFrameRefToAbs();
            push(v, ref.GetPos());
            const auto& q = ref.GetRot();
            v.insert(v.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
            push(v, b->GetPosDt());
            push(v, b->GetAngVelParent());
        }
        row(5, v);
    }
};

static void run(int id, const std::string& dir, const std::string& xml, const std::string& yaml, const std::vector<std::string>& names, double end) {
    mock::Script s = {0.05, end, 1, false};
    s.id = id;
    s.csv = mock::script.csv;
    mock::script = s;
    try {
        {
            ChPreciceAdapterMbs mbs(dir + "/" + xml, yaml);
            mbs.EnableOutput(id == 0);
            mbs.SetOutputDir("results");
            auto before = chrono_types::make_shared<Before>();
            auto after = chrono_types::make_shared<After>();
            for (const auto& n : names) {
                auto b = std::dynamic_pointer_cast<ChBodyAuxRef>(mbs.GetSystem().SearchBody(n));
                before->bodies.push_back(b);
                after->bodies.push_back(b);
            }
            mbs.RegisterBeforeStepDynamicsCallback(before);
            mbs.RegisterAfterStepDynamicsCallback(after);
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
    const std::string dir = argv[2], am = "mbs-am-static.xml";
    run(0, dir, "mbs.xml", dir + "/yaml-mbs.yaml", {"rotor", "ball"}, 0.2);
    run(1, dir, am, dir + "/yaml-am.yaml", {"first", "second"}, 0.2);
    run(2, dir, am, dir + "/yaml-h5.yaml", {"second"}, 0.2);
    // File, text and replacement: also in precice_mbs_yaml.rs and .mjs.
    const std::vector<std::array<std::string, 3>> bad = {
        {"yaml-am.yaml", "    - name: second\n  added_mass", "    - name: third\n  added_mass"},
        {"yaml-am.yaml", "  added_mass:", "  other_mass:"},
        {"yaml-h5.yaml", "    h5_filename: sphere.h5", "    h5_filename: sphere.h5\n    frame: INERTIAL"},
        {"yaml-am.yaml", "      - name: first\n        data", "      - name: second\n        data"},
        {"yaml-am.yaml", "    blocks:", "    parts:"},
        {"yaml-am.yaml", "    frame: body", "    frame: world"},
        {"yaml-am.yaml", "      - name: first\n        location", "      - name: second\n        location"}};
    int id = 3;
    for (const auto& [name, from, to] : bad) {
        std::stringstream text;
        text << std::ifstream(dir + "/" + name).rdbuf();
        std::string s = text.str();
        s.replace(s.find(from), from.size(), to);
        std::ofstream(dir + "/changed.yaml") << s;
        run(id++, dir, am, dir + "/changed.yaml", {}, 0.1);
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
./reference "$out/precice-mbs-yaml.csv" "$tmp/inputs/rust/tests/precice"
