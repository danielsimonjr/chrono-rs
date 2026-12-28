#!/usr/bin/env bash
# Optional test-only control for window 82. Run from a complete checkout on Linux.
# Usage: bash src/tests/rust/wheeled-high-sweep.sh native|wasm
# The temporary build substitutes the private Chrono BB dispatch budget only.
# No public setting, checkpoint, trace, or FMU input range is enlarged.
set -euo pipefail
mode=${1:?Choose native or wasm}
root=$(cd "$(dirname "$0")/../../.." && pwd)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-control.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
export CARGO_MANIFEST_DIR="$root/rust" CARGO_TARGET_DIR="$tmp/target"
export CARGO_PROFILE_DEV_DEBUG=0 CARGO_PROFILE_DEV_CODEGEN_UNITS=80 CARGO_INCREMENTAL=0
mkdir -p "$tmp/rust/src" "$tmp/tests/support"
cp "$root/rust/"{Cargo.toml,build.rs,README.md,LICENSES.md} "$tmp/rust/"
ln -s "$root/data" "$tmp/data"
python3 - "$root" "$tmp" <<'PYTHON'
import pathlib, sys
root, temp = map(pathlib.Path, sys.argv[1:])
rust = root / "rust"
tests = rust / "tests"
# Verify the code being instrumented. Stop if the dispatch or the test setup has changed.
def edit(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError("Cannot identify exactly one " + old)
    return text.replace(old, new)
for source in (rust / "src").iterdir():
    dest = temp / "rust/src" / source.name
    if source.name == "joints.rs":
        dest.write_text(edit(source.read_text(), "    let (solution, _) = Bb {\n        max_iterations,",
                            "    let (solution, _) = Bb {\n        max_iterations: if max_iterations == 4096 { 16384 } else { max_iterations },"))
    else:
        dest.symlink_to(source)
for source in tests.glob("*.csv"):
    (temp / "tests" / source.name).symlink_to(source)
main_suite = (tests / "wheeled_sync.rs").read_text()
(temp / "tests/wheeled_sync.rs").write_text(main_suite)
(temp / "tests/support/wheeled-windows.tsv").symlink_to(tests / "support/wheeled-windows.tsv")
suite = (tests / "support/wheeled_windows.rs").read_text()
suite = edit(suite, "lagged_scene_with(sweeps);", "lagged_scene_with(4096);")
suite += '''
#[test]
fn isolated_high_budget() {
    run_case!("steering-16384", 16384, include_str!("../steering-16384-reactions.csv"), "");
}
'''
(temp / "tests/support/wheeled_windows.rs").write_text(suite)
suite = (tests / "support/wheeled_windows.mjs").read_text()
suite = edit(suite, "maxIterations: sweeps", "maxIterations: 4096")
(temp / "tests/support/wheeled_windows.mjs").write_text(suite)
source = (tests / "wheeled_sync.mjs").read_text()
setup = source[:source.index("const freeWorst")] + source[source.index("const stateRows"):source.index("// Restore before selecting")]
setup = edit(setup, '"../web/chrono.mjs"', repr(str(rust / "web/chrono.mjs")))
setup = setup.replace("import.meta.url", repr(tests.as_uri() + "/"))
setup += '\nawait vehicleWindows({system, car, vehicleRow, vehicleState, inputs, installed}, "steering", 16384);\n'
(temp / "tests/control.mjs").write_text(setup)
PYTHON
cd "$root/rust"
flags=(--offline -j1 --manifest-path "$tmp/rust/Cargo.toml")
case $mode in
    native)
        cargo rustc "${flags[@]}" --lib --crate-type rlib
        rustc --edition 2021 --test "$tmp/tests/wheeled_sync.rs" --extern chrono_rs="$CARGO_TARGET_DIR/debug/libchrono_rs.rlib" -o "$tmp/control"
        "$tmp/control" windows::isolated_high_budget --exact --nocapture
        ;;
    wasm)
        cargo rustc "${flags[@]}" --lib --crate-type cdylib --target wasm32-unknown-unknown
        node "$tmp/tests/control.mjs" "$CARGO_TARGET_DIR/wasm32-unknown-unknown/debug/chrono_rs.wasm"
        ;;
    *) echo "Expected native or wasm" >&2; exit 1 ;;
esac
