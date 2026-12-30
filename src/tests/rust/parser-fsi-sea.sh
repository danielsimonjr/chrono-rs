#!/usr/bin/env bash
# Usage: bash src/tests/rust/parser-fsi-sea.sh BUILD OUT [--projected|--implicit|--implicit-legacy|--hht|--hht-legacy|--legacy|--anchored|--inertia|--cable|--cable-qr|--cable-projected|--cable-projected-legacy|--cable-implicit|--cable-implicit-legacy|--cable-hht|--cable-hht-legacy|--cable-legacy]
# --projected, --implicit and --hht select the corresponding stepper for the rigid SEA-Stack cases.
# --cable-implicit, --cable-projected and --cable-hht select implicit Euler, projected Euler and HHT for the dry cable and linked cases.
# Append -legacy to any of these three options on the historical build for the corresponding bushing rows.
# --anchored and --inertia each run only their respective fixture.
# Both include fixed wet bodies and require the inactive-body
# residual fix in #838 and the empty SparseLU solve from #523.
# For --legacy, --implicit-legacy, --hht-legacy and --cable-legacy use a build with the ChLoad.cpp behavior before 62ea45934.
# Only the bushing rows depend on that historical damping probe.
# Requires Python 3 and shared Chrono_core, Chrono_parsers (YAML),
# Chrono_fsi and Chrono_fsitdpf (SEA-Stack and HDF5). Use the repository's
# pinned SEA-Stack submodule. This program reads the actual hydrodynamic
# file and advances ChParserFsiYAML's coupled system with no recorded loads.
#
# Row order: scene, step, position, velocity, quaternion (w first),
# angular velocity in body axes, absolute fluid force and moment at the COM.
# Dry-frame and fixed cases with a payload append the 13 pose and velocity fields of the payload COM.
# --cable appends the position and velocity in world axes for each of the three nodes.
# The linked table mounts the cable to the sphere in 19 rigid scenes and nine scenes with bushings.
# The first eight and the last also report guide wrenches and constraint violations.
# The moving bushing support in case 24 adds a dry body after the three nodes.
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
python3 - "$tests" "$root" "${3:-}" <<'PYTHON'
from pathlib import Path
import sys

folder, root = map(Path, sys.argv[1:3])
documents = (folder / 'parser-fsi-scenes.txt').read_text().split('=== ')[1:]
scenes = dict(entry.split('\n', 1) for entry in documents)
cases = (folder / 'parser-fsi-sea.yaml').read_text().split('# case ')[1:]
frames = (folder / 'parser-fsi-dry-frames.yaml').read_text().split('# case ')[1:]
wet = (folder / 'parser-fsi-wet-frames.yaml').read_text().split('# case ')[1:]
runs = [(prefix, i, entry) for prefix, group in [('', cases), ('dry', frames), ('wet', wet)]
        for i, entry in enumerate(group)]
fixed = (folder / 'parser-fsi-anchored.yaml').read_text().split('# case ')[1:]
runs.extend(('fixed', i, entry) for i, entry in enumerate(fixed))
bodies, *inertias = (folder / 'parser-fsi-inertia.yaml').read_text().split('# case ')
runs.extend(('inertia', i, entry) for i, entry in enumerate(inertias))
rope, *attachments = (folder / 'parser-fsi-dry-cable.yaml').read_text().split('# case ')
runs.extend(('cable', i, entry) for i, entry in enumerate(attachments))
if sys.argv[3].removesuffix('-legacy') in ('--cable', '--cable-qr', '--cable-projected', '--cable-implicit', '--cable-hht'):
    ball, anchor = attachments[2].split('\n', 1)
    assert ball == 'ball' and cases[19].startswith('rod and torque\n')
    assert cases[28].startswith('bushing_lock\n') and cases[33].startswith('bushing_dry_first\n')
    # Keep the bushing first to test the mapping of the following kinematic joint.
    mount = cases[28].replace('name: guide', 'name: mount')
    mixed = mount + cases[3].split('  joints:\n', 1)[1]
    for i, case in enumerate(cases[1:20] + cases[28:36] + [mixed]):
        name, block = case.split('\n', 1)
        runs.append(('linked', i, name + '\n' + anchor + block))
for group, i, entry in runs:
    case, block = entry.split('\n', 1)
    if group == '' and sys.argv[3] in ('--projected', '--implicit', '--implicit-legacy', '--hht', '--hht-legacy'):
        group = sys.argv[3][2:].removesuffix('-legacy')
    d = Path(group + str(i))
    d.mkdir()
    for name in ['fluid_only.yaml', 'mbs_quiet.yaml', 'mbs_model.yaml', 'tdpf.yaml',
                 'tdpf_model.yaml', 'tdpf_solver.yaml', 'solver.yaml']:
        text = scenes[name]
        if name == 'tdpf_model.yaml' and case == 'no_h5_point':
            text = text.replace('  h5_reference_points:\n    - [0, 0, 0.25]\n', '')
        if name == 'mbs_model.yaml' and group == 'fixed':
            text = text[:text.index('  bodies:')] + block + text[text.index('      mass: 3.5'):]
        elif name == 'mbs_model.yaml' and group == 'inertia':
            model = bodies + block if case.endswith(' spin') else block + bodies
            text = text[:text.index('  bodies:')] + model + text[text.index('    - name: floor'):]
        elif name == 'mbs_model.yaml' and group in ('cable', 'linked'):
            if '  bodies:\n' in block:
                block, support = block.split('  bodies:\n', 1)
                text = text.replace('  bodies:\n', '  bodies:\n' + support, 1)
            text += rope + block
        elif name == 'mbs_model.yaml' and group == 'wet':
            text = text.replace('      initial_angular_velocity: [0, 0, 1]\n', block, 1)
        elif name == 'mbs_model.yaml':
            # Some cases prepend a dry payload to the body's YAML list.
            prefix = block if '  bodies:\n' in block else block + '  bodies:\n'
            text = text.replace('  bodies:\n', prefix, 1)
        if name == 'solver.yaml':
            solver = 'SPARSE_QR' if group in ('cable', 'linked') and sys.argv[3] == '--cable-qr' else 'SPARSE_LU'
            text = text.replace('BARZILAI_BORWEIN', solver).replace('1e-3', '2e-3')
            if group in ('cable', 'linked') and sys.argv[3].removesuffix('-legacy') == '--cable-projected':
                text = text.replace('EULER_IMPLICIT_LINEARIZED', 'EULER_IMPLICIT_PROJECTED')
            elif group in ('cable', 'linked') and sys.argv[3].removesuffix('-legacy') == '--cable-implicit':
                text = text.replace('EULER_IMPLICIT_LINEARIZED', 'EULER_IMPLICIT')
            elif group == 'hht' or (group in ('cable', 'linked') and sys.argv[3].removesuffix('-legacy') == '--cable-hht'):
                text = text.replace('EULER_IMPLICIT_LINEARIZED', 'HHT')
            elif group in ('projected', 'implicit'):
                method = 'EULER_IMPLICIT_PROJECTED' if group == 'projected' else 'EULER_IMPLICIT'
                text = text.replace('EULER_IMPLICIT_LINEARIZED', method)
        (d / name).write_text(text)
    (d / 'sphere.h5').symlink_to(root / 'data/fsi-tdpf/sphere_0.12/sphere.h5')
PYTHON
cat >reference.cpp <<'CPP'
#include <fstream>
#include <iomanip>
#include <string>
#include "chrono/physics/ChLink.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono_fsi/ChFsiSystem.h"
#include "chrono_parsers/yaml/ChParserFsiYAML.h"
#include "chrono_parsers/yaml/ChParserMbsYAML.h"

int main(int argc, char** argv) {
    if (argc < 3 || argc > 5)
        return 1;
    std::string group = argc >= 4 ? argv[3] : "";
    bool fixed = group == "fixed";
    std::ofstream csv(argv[2]);
    csv << std::setprecision(17);
    for (int test = 0; test < std::stoi(argv[1]); ++test) {
        chrono::parsers::ChParserFsiYAML parser(group + std::to_string(test) + "/fluid_only.yaml");
        parser.CreateFsiSystem();
        if ((group == "projected" || (argc == 5 && std::string(argv[4]) == "--cable-projected")) &&
            parser.GetMultibodySystem()->GetTimestepperType() != chrono::ChTimestepper::Type::EULER_IMPLICIT_PROJECTED)
            return 5;
        if ((group == "implicit" || (argc == 5 && std::string(argv[4]) == "--cable-implicit")) &&
            parser.GetMultibodySystem()->GetTimestepperType() != chrono::ChTimestepper::Type::EULER_IMPLICIT)
            return 5;
        if ((group == "hht" || (argc == 5 && std::string(argv[4]) == "--cable-hht")) &&
            parser.GetMultibodySystem()->GetTimestepperType() != chrono::ChTimestepper::Type::HHT)
            return 5;
        auto fsi = parser.GetFsiSystem();
        auto bodies = parser.GetMbsParser().FindBodiesByName("ball");
        if (bodies.size() != 1 || fsi->GetBodies().size() != 1)
            return 2;
        auto payload = parser.GetMbsParser().FindBodiesByName("payload");
        bool dry = group == "dry" || group == "inertia" || (fixed && test >= 2);
        if ((fixed || (group == "inertia" && test == 6)) && !bodies[0]->IsFixed())
            return 4;
        if (payload.size() != (dry ? 1u : 0u) && (group == "dry" || group == "inertia" || fixed))
            return 3;
        const auto& ball = *bodies[0];
        for (int step = 1; step <= 20; ++step) {
            if (group == "cable" && test >= 6) {
                if (step == 1 || step == 4 || step == 9 || step == 14) {
                    double scale = step == 1 ? 0.5 : step == 4 ? 1 : step == 9 ? -0.75 : 0;
                    parser.GetMbsParser().ApplyLoadControllerLoads({{"push", {3 * scale, -4 * scale, 2 * scale}}});
                }
                // Refresh the assembled load in the immediate case. Keep the
                // existing assembled load in the last case. An implicit
                // trial updates that load during the step.
                if (test == 6)
                    parser.GetMultibodySystem()->Update(parser.GetMultibodySystem()->GetChTime(),
                                                        chrono::UpdateFlags::UPDATE_ALL);
            }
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
                << ',' << t.x() << ',' << t.y() << ',' << t.z();
            if (group == "cable" || group == "linked") {
                for (int i = 0; i < 3; ++i) {
                    auto node = parser.GetMbsParser().FindNodeXYZ("cable", i);
                    if (!node)
                        return 5;
                    auto x = node->GetPos();
                    auto u = node->GetPosDt();
                    csv << ',' << x.x() << ',' << x.y() << ',' << x.z()
                        << ',' << u.x() << ',' << u.y() << ',' << u.z();
                }
            }
            if (dry || (group == "linked" && test == 24)) {
                if (payload.size() != 1)
                    return 7;
                const auto& body = *payload[0];
                p = body.GetPos();
                v = body.GetPosDt();
                q = body.GetRot();
                w = body.GetAngVelLocal();
                csv << ',' << p.x() << ',' << p.y() << ',' << p.z()
                    << ',' << v.x() << ',' << v.y() << ',' << v.z()
                    << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3()
                    << ',' << w.x() << ',' << w.y() << ',' << w.z();
            }
            if (group == "linked" && (test < 8 || test == 27)) {
                auto link = std::dynamic_pointer_cast<chrono::ChLink>(parser.GetMultibodySystem()->SearchLink("guide"));
                if (!link)
                    return 6;
                auto a = link->GetReaction1();
                auto b = link->GetReaction2();
                for (auto vector : {a.force, b.force, a.torque, b.torque})
                    csv << ',' << vector.x() << ',' << vector.y() << ',' << vector.z();
                auto c = link->GetConstraintViolation();
                for (int i = 0; i < 6; ++i)
                    csv << ',' << (i < c.size() ? c(i) : 0.);
            }
            csv << '\n';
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
if [[ "${3:-}" == --projected || "${3:-}" == --implicit || "${3:-}" == --implicit-legacy || "${3:-}" == --hht || "${3:-}" == --hht-legacy ]]; then
    mode=${3#--}
    mode=${mode%-legacy}
    OMP_NUM_THREADS=1 ./reference 36 "$mode.csv" "$mode"
    awk -F, 'NF != 21 || /nan|inf/ { exit 1 } END { if (NR != 720) exit 1 }' "$mode.csv"
    if [[ "$3" == *-legacy ]]; then
        tail -n 160 "$mode.csv" > "$out/parser-fsi-sea-$mode-legacy.csv"
    else
        cp "$mode.csv" "$out/parser-fsi-sea-$mode.csv"
    fi
    exit
fi
mode=${3:-}
mode=${mode%-legacy}
if [[ "$mode" == --cable || "$mode" == --cable-qr || "$mode" == --cable-projected || "$mode" == --cable-implicit || "$mode" == --cable-hht ]]; then
    table=parser-fsi-dry-cable.csv
    if [[ "$3" == --cable-qr ]]; then table=parser-fsi-dry-cable-qr.csv; fi
    if [[ "$mode" == --cable-projected ]]; then table=parser-fsi-dry-cable-projected.csv; fi
    if [[ "$mode" == --cable-implicit ]]; then table=parser-fsi-dry-cable-implicit.csv; fi
    if [[ "$mode" == --cable-hht ]]; then table=parser-fsi-dry-cable-hht.csv; fi
    OMP_NUM_THREADS=1 ./reference 8 cable.csv cable "$mode"
    awk -F, 'NF != 39 || /nan|inf/ { exit 1 } END { if (NR != 160) exit 1 }' cable.csv
    OMP_NUM_THREADS=1 ./reference 28 linked.csv linked "$mode"
    awk -F, 'NF != ($1 < 8 || $1 == 27 ? 57 : $1 == 24 ? 52 : 39) || /nan|inf/ { exit 1 } END { if (NR != 560) exit 1 }' linked.csv
    if [[ "$3" == *-legacy ]]; then
        # Scenes 19 through 27 are the only ones with bushing damping.
        name=${table/dry-cable/cable-links}
        tail -n 180 linked.csv > "$out/${name%.csv}-legacy.csv"
        exit
    fi
    cp cable.csv "$out/$table"
    cp linked.csv "$out/${table/dry-cable/cable-links}"
    exit
fi
if [[ "${3:-}" == --anchored ]]; then
    OMP_NUM_THREADS=1 ./reference 5 fixed.csv fixed
    awk -F, 'NF != ($1 < 2 ? 21 : 34) || /nan|inf/ { exit 1 } END { if (NR != 100) exit 1 }' fixed.csv
    cp fixed.csv "$out/parser-fsi-anchored.csv"
    exit 0
fi
if [[ "${3:-}" == --inertia ]]; then
    OMP_NUM_THREADS=1 ./reference 7 inertia.csv inertia
    awk -F, 'NF != 34 || /nan|inf/ { exit 1 } END { if (NR != 140) exit 1 }' inertia.csv
    cp inertia.csv "$out/parser-fsi-inertia.csv"
    exit 0
fi
OMP_NUM_THREADS=1 ./reference 4 wet.csv wet
awk -F, 'NF != 21 || /nan|inf/ { exit 1 } END { if (NR != 80) exit 1 }' wet.csv
cp wet.csv "$out/parser-fsi-wet-frames.csv"
OMP_NUM_THREADS=1 ./reference 2 dry.csv dry
awk -F, 'NF != 34 || /nan|inf/ { exit 1 } END { if (NR != 40) exit 1 }' dry.csv
cp dry.csv "$out/parser-fsi-dry-frames.csv"
OMP_NUM_THREADS=1 ./reference 36 replay.csv
awk -F, 'NF != 21 || /nan|inf/ { exit 1 } END { if (NR != 720) exit 1 }' replay.csv
# Bushing Jacobians use differences of nearby wrenches divided by 1e-8.
# Measure the sensitivity of those eight cases to a second C++ direct solver.
python3 - <<'PYTHON'
from pathlib import Path

for case in range(28, 36):
    path = Path(str(case), 'solver.yaml')
    text = path.read_text()
    assert 'SPARSE_LU' in text
    path.write_text(text.replace('SPARSE_LU', 'SPARSE_QR'))
PYTHON
OMP_NUM_THREADS=1 ./reference 36 replay-qr.csv
python3 - <<'PYTHON'
import csv
import math

def bushing_rows(path):
    with open(path) as stream:
        rows = list(csv.reader(stream))
    assert len(rows) == 720
    return rows[560:]

peak = [0.] * 19
for lu, qr in zip(bushing_rows('replay.csv'), bushing_rows('replay-qr.csv')):
    assert lu[:2] == qr[:2] and len(lu) == len(qr) == 21
    for i, (a, b) in enumerate(zip(lu[2:], qr[2:])):
        error = abs(float(a) - float(b))
        assert math.isfinite(error)
        peak[i] = max(peak[i], error)
for name, start, end in [('position', 0, 3), ('velocity', 3, 6), ('quaternion', 6, 10),
                         ('spin', 10, 13), ('force', 13, 16), ('torque', 16, 19)]:
    print(f'C++ SparseLU vs SparseQR peak {name} difference {max(peak[start:end]):.3g}')
PYTHON
case "${3:-}" in
    "") cp replay.csv "$out/parser-fsi-sea.csv" ;;
    --legacy) tail -n 160 replay.csv > "$out/parser-fsi-sea-legacy.csv" ;;
    *) echo "Expected --projected, --implicit, --implicit-legacy, --hht, --hht-legacy, --legacy, --anchored, --inertia, --cable, --cable-qr, --cable-projected, --cable-implicit, --cable-hht, their legacy variants or no third argument" >&2; exit 1 ;;
esac
