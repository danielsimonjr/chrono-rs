#!/usr/bin/env bash
# Usage: bash src/tests/rust/parser-fsi-sea.sh BUILD OUT
# Requires Python 3 and shared Chrono_core, Chrono_parsers (YAML),
# Chrono_fsi and Chrono_fsitdpf (SEA-Stack and HDF5). Use the repository's
# pinned SEA-Stack submodule. This program reads the actual hydrodynamic
# file and advances ChParserFsiYAML's coupled system with no recorded loads.
#
# Row order: scene, step, position, velocity, quaternion (w first),
# angular velocity in body axes, absolute fluid force and moment at the COM.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono build}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tests=$(realpath "$(dirname "${BASH_SOURCE[0]}")/../../../rust/tests")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-fsi-sea.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
python3 - "$tests" "$root" <<'PYTHON'
from pathlib import Path
import sys

folder, root = map(Path, sys.argv[1:])
documents = (folder / 'parser-fsi-scenes.txt').read_text().split('=== ')[1:]
scenes = dict(entry.split('\n', 1) for entry in documents)
cases = (folder / 'parser-fsi-sea.yaml').read_text().split('# case ')[1:]
for i, entry in enumerate(cases):
    _, block = entry.split('\n', 1)
    d = Path(str(i))
    d.mkdir()
    for name in ['fluid_only.yaml', 'mbs_quiet.yaml', 'mbs_model.yaml', 'tdpf.yaml',
                 'tdpf_model.yaml', 'tdpf_solver.yaml', 'solver.yaml']:
        text = scenes[name]
        if name == 'mbs_model.yaml':
            text = text.replace('  bodies:\n', block + '  bodies:\n', 1)
        if name == 'solver.yaml':
            text = text.replace('BARZILAI_BORWEIN', 'SPARSE_LU').replace('1e-3', '2e-3')
        (d / name).write_text(text)
    (d / 'sphere.h5').symlink_to(root / 'data/fsi-tdpf/sphere_0.12/sphere.h5')
PYTHON
cat >reference.cpp <<'CPP'
#include <fstream>
#include <iomanip>
#include <string>
#include "chrono/physics/ChSystem.h"
#include "chrono_fsi/ChFsiSystem.h"
#include "chrono_parsers/yaml/ChParserFsiYAML.h"
#include "chrono_parsers/yaml/ChParserMbsYAML.h"

int main(int argc, char** argv) {
    if (argc != 3)
        return 1;
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    for (int test = 0; test < std::stoi(argv[1]); ++test) {
        chrono::parsers::ChParserFsiYAML parser(std::to_string(test) + "/fluid_only.yaml");
        parser.CreateFsiSystem();
        auto fsi = parser.GetFsiSystem();
        auto bodies = parser.GetMbsParser().FindBodiesByName("ball");
        if (bodies.size() != 1 || fsi->GetBodies().size() != 1)
            return 2;
        const auto& ball = *bodies[0];
        for (int step = 1; step <= 20; ++step) {
            fsi->DoStepDynamics(parser.GetTimestep());
            auto p = ball.GetPos();
            auto q = ball.GetRot();
            auto v = ball.GetPosDt();
            auto w = ball.GetAngVelLocal();
            auto f = fsi->GetFsiBodyForce(0);
            auto t = fsi->GetFsiBodyTorque(0);
            csv << test << ',' << step << ',' << p.x() << ',' << p.y() << ',' << p.z()
                << ',' << v.x() << ',' << v.y() << ',' << v.z()
                << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3()
                << ',' << w.x() << ',' << w.y() << ',' << w.z()
                << ',' << f.x() << ',' << f.y() << ',' << f.z()
                << ',' << t.x() << ',' << t.y() << ',' << t.z() << '\n';
        }
        csv.flush();
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$build" -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "$eigen" reference.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_parsers -lChrono_fsitdpf -lChrono_fsi -lChrono_core -lyaml-cpp -o reference
OMP_NUM_THREADS=1 ./reference 28 replay.csv
awk -F, 'NF != 21 || /nan|inf/ { exit 1 } END { if (NR != 560) exit 1 }' replay.csv
cp replay.csv "$out/parser-fsi-sea.csv"
