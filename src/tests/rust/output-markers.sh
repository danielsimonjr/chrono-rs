#!/usr/bin/env bash
# Usage: bash src/tests/rust/output-markers.sh BUILD OUT [WASM]
# BUILD is a shared Chrono_core build with HDF5. Requires Python with h5py.
# cpp.csv holds frame, ID and absolute XYZ position, velocity and acceleration.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/output-markers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/input_output/ChOutputASCII.h"
#include "chrono/input_output/ChOutputHDF5.h"
#include "chrono/physics/ChMarker.h"

using namespace chrono;

int main(int argc, char** argv) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetPos({1, 2, 3});
    body->SetPosDt({4, 5, 6});
    body->SetPosDt2({7, 8, 9});
    ChAssembly::Components first, second, empty;
    for (auto set : {&first, &second}) {
        auto marker = chrono_types::make_shared<ChMarker>();
        marker->SetName(set == &first ? "front" : "rear");
        body->AddMarker(marker);
        if (set == &second)
            marker->ImposeRelativeTransform(ChFramed({-2, 1, 5}, QUNIT));
        marker->UpdateState();
        set->markers.push_back(marker);
    }
    ChOutputASCII ascii(argv[1], "markers", ChOutput::Mode::FRAMES);
    ChOutputHDF5 hdf(argv[1], "markers", ChOutput::Mode::FRAMES);
    for (ChOutput* out : std::vector<ChOutput*>{&ascii, &hdf}) {
        out->Write(0, 0, empty);
        out->Write(1, 0.125, first);
        out->Write(2, 0.25, std::vector<const ChAssembly::Components*>{&second, &empty, &first});
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
"${PYTHON:-python3}" - "$out" <<'PY'
from pathlib import Path
import sys
import h5py

root = Path(sys.argv[1])
names = ("id", "x", "y", "z", "xd", "yd", "zd", "xdd", "ydd", "zdd")
text = (root / "markers.FRAMES.txt").read_text()
assert text.count("Marker ") == 3
with h5py.File(root / "markers.FRAMES.h5") as f, (root / "cpp.csv").open("w") as csv:
    assert "Markers" not in f["Frames/Frame_000000"]
    for frame in (1, 2):
        ds = f[f"Frames/Frame_{frame:06}/Markers"]
        assert ds.shape == (frame,)
        assert ds.dtype.names == names and ds.dtype.itemsize == 80
        assert [ds.dtype.fields[k][1] for k in names] == list(range(0, 80, 8))
        for i, row in enumerate(ds[:]):
            assert row.tobytes()[4:8] == bytes(4)
            rear = frame == 2 and i == 0
            name = "rear" if rear else "front"
            assert f"Marker {row['id']} '{name}'" in text
            assert list(row)[1:] == ([-1, 3, 8] if rear else [1, 2, 3]) + [4, 5, 6, 7, 8, 9]
            print(frame, *map(int, row), sep=",", file=csv)
PY

# Optionally regenerate the deterministic port fixture, checking the full
# compound record layout and every byte of its rows against the C++ file.
if [[ -n ${3:-} ]]; then
    node --input-type=module - "$root" "$out" "$3" <<'JS'
import assert from "node:assert/strict";
import { readFile, writeFile } from "node:fs/promises";
import { pathToFileURL } from "node:url";
const [root, out, wasm] = process.argv.slice(2);
const { createOutput } = await import(pathToFileURL(root + "/rust/web/chrono.mjs"));
const rows = (await readFile(out + "/cpp.csv", "utf8")).trim().split("\n").map(line => line.split(",").map(Number));
const db = await createOutput(await readFile(wasm), { format: "hdf5", mode: "frames" });
for (const frame of [0, 1, 2]) {
    const sets = rows.filter(r => r[0] === frame).map(r => ({
        markers: [{ id: r[1], name: r[1] === rows[0][1] ? "front" : "rear", values: r.slice(2) }],
    }));
    assert.equal(db.write(frame, frame / 8, sets), true);
}
await writeFile(out + "/output-markers.FRAMES.h5", db.finish());
JS
    "${PYTHON:-python3}" - "$out" <<'PY'
from pathlib import Path
import sys
import h5py

root = Path(sys.argv[1])
with h5py.File(root / "markers.FRAMES.h5") as cpp, h5py.File(root / "output-markers.FRAMES.h5") as port:
    for frame in range(3):
        group = f"Frames/Frame_{frame:06}"
        a, b = cpp[group], port[group]
        assert a.attrs["Timestamp"] == b.attrs["Timestamp"]
        assert set(a) == set(b)
        if frame:
            x, y = a["Markers"], b["Markers"]
            assert x.dtype == y.dtype and x.shape == y.shape
            assert x[:].tobytes() == y[:].tobytes()
PY
fi
