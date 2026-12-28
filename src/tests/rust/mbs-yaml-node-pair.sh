#!/usr/bin/env bash
# Usage: JOBS=1 bash mbs-yaml-node-pair.sh BUILD OUT (shared Chrono_core, FEA)
# Gravity drives two placements of the same two-mesh pendulum, one tilted.
# Reference units are m, m/s and N. Rust and Wasm check absolute errors for
# the positions and residuals (1e-10), velocities (1e-8) and forces (1e-6).
# CSV columns: step, instance, p1, p2, v1, v2, p1-p2, force1, force2 (world XYZ).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
checkout=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
mbs_yaml_init "$@"
root=$checkout
cat > reference.cpp <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "chrono/fea/ChLinkNodeNode.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono_parsers/yaml/ChParserMbsYAML.h"

using namespace chrono;

int main(int argc, char** argv) {
    parsers::ChParserMbsYAML parser;
    parser.LoadSimData(YAML::Load("simulation:\n  end_time: 1\n  gravity: [0, 0, -9.81]\n"));
    parser.LoadSolverData(YAML::Load(
        "chrono-version: 11.0\ncontact_method: SMC\nintegrator:\n  type: EULER_IMPLICIT_LINEARIZED\n  time_step: 1e-3\n"
        "solver:\n  type: SPARSE_LU\n"));
    parser.LoadModelData(YAML::LoadFile(argv[1]));
    auto sys = parser.CreateSystem();
    parser.Populate(*sys, ChFramed(), "a_");
    parser.Populate(*sys, ChFramed(ChVector3d(2, 3, 4), ChQuaterniond(0.8, 0, 0.36, 0.48)), "b_");

    std::vector<std::shared_ptr<fea::ChLinkNodeNode>> pairs(2);
    for (const auto& link : sys->GetLinks()) {
        if (auto pair = std::dynamic_pointer_cast<fea::ChLinkNodeNode>(link)) {
            for (int i = 0; i < 2; ++i) {
                if (pair->GetNode1() == parser.FindNodeXYZ("cable", 4, i) &&
                    pair->GetNode2() == parser.FindNodeXYZ("tail", 0, i))
                    pairs[i] = pair;
            }
        }
    }
    std::cout << std::setprecision(17);
    for (int step = 0; step <= 16; ++step) {
        if (step && !sys->DoStepDynamics(1e-3))
            throw std::runtime_error("step failed");
        for (int i = 0; i < 2; ++i) {
            const auto& pair = pairs[i];
            if (!pair)
                throw std::runtime_error("missing node pair");
            auto first = pair->GetNode1();
            auto second = pair->GetNode2();
            auto gap = pair->GetConstraintViolation();
            std::cout << step << ',' << i;
            for (const auto& v : {first->GetPos(), second->GetPos(), first->GetPosDt(), second->GetPosDt(),
                                  ChVector3d(gap(0), gap(1), gap(2)), pair->GetReactionOnNode1(),
                                  pair->GetReactionOnNode2()})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            std::cout << '\n';
        }
    }
}
CPP
if grep -q '^CH_ENABLE_YAML:BOOL=ON$' "$build/CMakeCache.txt"; then
    compiler=${CXX:-$(sed -n 's/^CMAKE_CXX_COMPILER:[^=]*=//p' "$build/CMakeCache.txt")}
    eigen=${EIGEN3_INCLUDE_DIR:-$(sed -n 's/^EIGEN3_INCLUDE_DIR:[^=]*=//p' "$build/CMakeCache.txt")}
    read -r -a extra <<< "${CXXFLAGS:-}"
    "$compiler" -std=c++17 -O0 -DNDEBUG -DCH_API_COMPILE_PARSERS -DEIGEN_DONT_PARALLELIZE "${extra[@]}" \
        -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" \
        -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "$eigen" \
        "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" "$root/src/chrono_parsers/yaml/ChParserMbsYAML.cpp" \
        reference.cpp -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lyaml-cpp -pthread -o reference
else
    mbs_yaml_build
fi
OMP_NUM_THREADS=1 ./reference "$root/rust/tests/mbs-yaml-node-pair.yaml" > "$out/mbs-yaml-node-pair.csv"
