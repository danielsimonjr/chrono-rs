#!/bin/sh
# From the workspace root: sh rust/npm/tests/tarball.sh RUNTIME_DIR WORK_DIR
# Packs the folder that `sh rust/package.sh --runtime RUNTIME_DIR` wrote, checks the tarball size, installs the
# tarball into an empty application in WORK_DIR (a new or empty folder) and runs the package tests, the runtime
# test and a sample of five replay suites against the INSTALLED package. SKIP_TSC=1 skips the TypeScript check,
# which installs typescript from the npm registry.
set -eu
if [ "$#" -ne 2 ]; then
    echo "Usage: sh rust/npm/tests/tarball.sh RUNTIME_DIR WORK_DIR" >&2
    exit 2
fi
root=$(pwd)
tests=$root/rust/npm/tests
[ -f "$tests/tarball.sh" ] || { echo "Run from the workspace root" >&2; exit 2; }
runtime=$(cd "$1" && pwd)
mkdir -p "$2"
work=$(cd "$2" && pwd)
[ -z "$(ls -A "$work")" ] || { echo "$work is not empty" >&2; exit 2; }

(cd "$runtime" && npm pack --json --pack-destination "$work") > "$work/pack.json"
tarball=$(node -p 'require(process.argv[1])[0].filename' "$work/pack.json")
size=$(wc -c < "$work/$tarball" | tr -d ' ')
limit=$(node -p 'require(process.argv[1]).tarballBytes' "$root/rust/npm/size-limit.json")
echo "Tarball $tarball: $size bytes (limit $limit)"
if [ "$size" -gt "$limit" ]; then
    echo "The tarball exceeds the limit of rust/npm/size-limit.json" >&2
    exit 1
fi
node -e 'const p = require(process.argv[1])[0]; console.log(JSON.stringify(p.files.map(f => f.path).sort()))' \
    "$work/pack.json" > "$work/files.json"

# An empty application with its own package.json, so that npm does not walk up to another project.
mkdir "$work/app" "$work/app/tests"
printf '{ "name": "chronojs-tarball-test", "private": true, "type": "module" }\n' > "$work/app/package.json"
(cd "$work/app" && npm install --no-audit --no-fund --ignore-scripts --no-package-lock "$work/$tarball")
installed=$work/app/node_modules/@danielsimonjr/chronojs
# The tarball holds every file of the runtime folder, and the installed copy holds every file of the tarball.
node -e '
    const { readdirSync } = require("node:fs");
    const packed = JSON.stringify(require(process.argv[1]));
    for (const dir of process.argv.slice(2)) {
        const listed = JSON.stringify(readdirSync(dir).sort());
        if (listed !== packed) throw new Error(`${dir} holds ${listed}, the tarball ${packed}`);
    }' "$work/files.json" "$runtime" "$installed"

node "$tests/package.mjs" "$installed"
node "$tests/licenses.mjs" "$installed" "$work/files.json"
node "$root/rust/tests/runtime.mjs" "$installed"
# The tests that resolve the package by name run from a copy beside node_modules.
cp "$tests/common.mjs" "$tests/load.mjs" "$tests/types.mjs" "$tests/readme.mjs" "$tests/licenses.mjs" \
    "$tests/consumer.ts" "$root/rust/npm/licenses.tsv" "$work/app/tests/"
(
    cd "$work/app"
    node tests/load.mjs @danielsimonjr/chronojs
    node tests/types.mjs @danielsimonjr/chronojs
    node tests/readme.mjs @danielsimonjr/chronojs
    node tests/licenses.mjs @danielsimonjr/chronojs
    # A file outside the exports map is internal: the package refuses it.
    node -e 'import("@danielsimonjr/chronojs/loads.mjs").then(() => process.exit(1),
        e => { if (e.code !== "ERR_PACKAGE_PATH_NOT_EXPORTED") throw e; })'
    # Without WebGPU the GPU back-end throws and the Wasm back-end still runs.
    node -e '
        const { load, createDem } = await import("@danielsimonjr/chronojs");
        const config = { radius: 1, mass: 2, stiffness: 200, damping: 4, min: [-10, -10, -10], max: [10, 10, 10],
            particles: [{ position: [0, 0, 0] }] };
        await createDem(await load(), { ...config, backend: "webgpu" }).then(() => { throw new Error("no error"); },
            e => { if (!/WebGPU/.test(e.message)) throw e; });
        (await createDem(await load(), config)).dispose();' --input-type=module
)
for suite in controller_steering core_body_inertia wheel_rig_drop fea_ancf_3443 dem_spheres; do
    CHRONOJS_APP=$work/app node --import "$tests/use-installed.mjs" "$root/rust/tests/$suite.mjs" "$installed/chrono_rs.wasm"
done

if [ "${SKIP_TSC:-}" != 1 ]; then
    mkdir "$work/ts"
    printf '{ "private": true }\n' > "$work/ts/package.json"
    (cd "$work/ts" && npm install --no-audit --no-fund --ignore-scripts --no-package-lock typescript@5.9.3)
    tsc=$work/ts/node_modules/typescript/bin/tsc
    (
        cd "$work/app"
        node "$tsc" --noEmit --strict --target es2022 --lib es2022,dom --module node16 --moduleResolution node16 tests/consumer.ts
        node "$tsc" --noEmit --strict --target es2022 --lib es2022,dom --module esnext --moduleResolution bundler tests/consumer.ts
    )
    echo "TypeScript declarations compile with node16 and bundler resolution."
fi
echo "Packed tarball of @danielsimonjr/chronojs passed on Node.js $(node --version)."
