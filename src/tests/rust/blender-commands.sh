#!/usr/bin/env bash
# Usage: bash blender-commands.sh BUILD OUT (shared Chrono_core)
# The custom command hooks of ChBlender: the assets script, the frame data
# and the commands of each body, with a removed body, a replaced text and a
# background that the compiled class stores but never writes. OUT/blender-commands.csv
# has one row per custom line: file (0 assets, 1 + frame), the body whose
# state precedes the line (-1 before the first body), key and value.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/blender-commands.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/blender.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_postprocess/ChBlender.h"
using namespace chrono;

int main(int argc, char** argv) {
    ChSystemNSC system;
    std::array<std::shared_ptr<ChBody>, 3> bodies;
    auto shape = std::make_shared<ChVisualShapeTriangleMesh>();
    shape->GetMesh()->GetCoordsVertices() = {{-.375, -.5, 0}, {.375, -.5, 0}, {0, .5, 0}};
    shape->GetMesh()->GetIndicesVertices() = {{0, 1, 2}};
    shape->AddMaterial(std::make_shared<ChVisualMaterial>());
    for (int i = 0; i < 3; ++i) {
        bodies[i] = std::make_shared<ChBody>();
        bodies[i]->SetName("body_" + std::to_string(i));
        bodies[i]->AddVisualShape(shape);
        system.AddBody(bodies[i]);
    }
    postprocess::ChBlender exporter(&system);
    exporter.SetBlenderUp_is_ChronoZ();
    exporter.SetBasePath(argv[1]);
    exporter.SetShowItemsFrames(true, .125);
    // ChBlender.h:140 documents a write to the assets file; ChBlender.cpp never writes it.
    exporter.SetBackground(ChColor(.25f, .5f, .75f));
    exporter.SetCustomBlenderCommandsScript("chrono_custom_script = 1\nchrono_custom_more = 2");
    exporter.AddAll();
    exporter.ExportScript();
    for (int i = 0; i < 4; ++i) {
        for (int b = 0; b < 3; ++b)
            bodies[b]->SetPos({double(b), i / 8., 0});
        switch (i) {
            case 0:
                exporter.SetCustomCommands(bodies[0], "chrono_custom_b0 = 0");
                exporter.SetCustomBlenderCommandsData("chrono_custom_data = 0");
                break;
            case 1:
                exporter.SetCustomCommands(bodies[0], "chrono_custom_b0 = 1");
                exporter.SetCustomCommands(bodies[2], "chrono_custom_b2 = 1\nchrono_custom_c2 = 1");
                exporter.SetCustomBlenderCommandsData("chrono_custom_data = 1");
                break;
            case 2:
                exporter.Remove(bodies[0]);
                exporter.SetCustomBlenderCommandsData("");
                break;
            case 3:
                exporter.AddAll();
                exporter.SetCustomBlenderCommandsData("chrono_custom_data = 3\nchrono_custom_more = 3");
                break;
        }
        exporter.ExportData();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_POSTPROCESS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/blender.cpp" "$root/src/chrono_postprocess/ChBlender.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/blender"
mkdir -p "$out/cpp"
"$tmp/blender" "$out/cpp"
# Classify lines without executing generated Python. The body order of the
# C++ follows an unordered_set, so rows are sorted by body, then by line.
python3 - "$out" <<'PY'
import csv, pathlib, re, sys
root = pathlib.Path(sys.argv[1])
base = root / "cpp"
files = [base / "exported.assets.py"] + [base / "output" / f"state{i:05}.py" for i in range(4)]
with (root / "blender-commands.csv").open("w", newline="") as stream:
    writer = csv.writer(stream, lineterminator="\n")
    for index, path in enumerate(files):
        rows, owner = [], -1
        for number, line in enumerate(path.read_text().splitlines()):
            body = re.match(r"make_chrono_object_assetlist\('body_(\d+)'", line)
            if body:
                owner = int(body.group(1))
            custom = re.fullmatch(r"chrono_custom_(\w+) = (\d+)", line)
            if custom:
                rows.append((owner, number, custom.group(1), custom.group(2)))
            elif line == "# Custom user-added script:":
                rows.append((owner, number, "header", "0"))
            elif re.match(r"chrono_view_item_csys_size = ", line):
                rows.append((owner, number, "setting", repr(float(line.split("=")[1]))))
            elif line.startswith("chrono_background"):
                rows.append((owner, number, "background", "0"))
        for owner, _, key, value in sorted(rows):
            writer.writerow([index, owner, key, value])
PY
