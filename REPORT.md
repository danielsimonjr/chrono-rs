READY: f24fff73a640653c590d42df4c1c74a836ff1309

# Lane assets-io2: src/chrono/assets and src/chrono/input_output

Branch `rust-assets-io2`. It contains main up to 6e79da44f9. The lead notes were read before the last push.

## Open audit rows

| Folder | Before | After | n/a before and after |
| --- | ---: | ---: | --- |
| src/chrono/assets (27 headers) | 103 | 0 | 25, 25 |
| src/chrono/input_output (11 headers) | 101 | 0 | 2, 2 |

No row was closed with a new "n/a". Both inventory rows read Complete.

## What is ported

| Classes | Fixture and samples | Largest error, native | Largest error, Wasm |
| --- | --- | --- | --- |
| ChVisualSystem (state, items, cameras, counters, real-time factor) | `assets-visual-system`, 105 values | 0 | 0 |
| Archives of 21 classes of chrono/assets, ChGlyphs, ChVisualShapeFEA symbols, ChVisualModelInstance, ChVisualShapeSurface | `assets-archive`, 57 texts and 8 symbol types | 0 (equal texts) | 0 |
| WriteVisualizationAssets, body shape checkpoints, ChOutput names, settings and node states | `exchange-assets`, 3 texts and 7 node states | 8.9e-16 (bound 1e-15, angular velocity only; the rest exact) | 8.9e-16 |
| ChUtilsJSON, ChUtilsYAML (ChMapData, ChYamlFileHandler) | `chrono-io-readers`, 210 documents | 4.0e-16 (bound 1e-15) | 4.0e-16 |
| ChCheckpoint, ChCheckpointASCII, components | `io-checkpoint-ascii`, 12 files, 14 messages | 0 (equal bytes) | 0 |
| ChCheckpoint Save and Load of a ChSystem | the 5 system scenes of the same file | files equal byte for byte; continued C++ runs 6.1e-14 (bound 6e-13); own runs against the C++ file: x 1.5e-14, v 2.0e-13, a 3.1e-12, multipliers 5.3e-12, items 3.8e-12; a restored run is equal to the bit (11 timesteppers) | 6.1e-14, and equal to the bit (5 scenes) |

Peak Wasm memory of one call: 90.6 MiB (options of 2 MiB for a component checkpoint), 70.5 MiB (longest archive), 69.6 MiB (system of 8192 items, text of 16 MiB). One more than each limit is refused.

18 injected faults (a sign, a factor or a branch in the JSON and YAML readers, the checkpoint format and the system checkpoint) each made a test fail.

## What remains

- **The file of a system has zero for the multipliers of revolute, universal and prismatic joints and `Joint::spherical`,** where C++ has the reaction. A step of the port keeps none. It affects only these numbers in the file; states and continued runs are right. The comparison with C++ is therefore not complete for the scene `springs`: the test asserts the gap (C++ 9.8 N, port 0) and fails when it closes. The lead gave the multipliers of ChLinkLockRevolute to physics-links2 (QUESTION.md on this branch). When both branches are in main this test fails by design: remove the `gap` branch in `rust/tests/system_checkpoint.rs`, so that the general comparison covers `springs`, and correct the sentence on revolute joints in README.md and PARITY.md.
- `System::save_checkpoint` refuses by name: joints other than distance, ball, revolute, universal, fixed and prismatic; sleeping bodies, shafts, hydraulic actuators, wheels, SCM terrain, external dynamics, feeders, custom loads, plastic bushings and compiled quirks. At most 8192 bodies and links in one Wasm call.
- `saveSystemCheckpoint` and `loadSystemCheckpoint` are methods of standalone systems only, as `checkpoint` is.
- A body whose spin or acceleration rounding does not give back from the quaternion derivatives adds one more line to the file. C++ skips the line (checked with the compiled class).
- Texture image data and full animated material and light trees are not verified (inventory row of assets).

## C++ defects

The documented behaviour is the default; `compiled_quirks` gives the compiled result where the port has both.

| Place | Input and result |
| --- | --- |
| ChVisualSystem.cpp:59 | `t_last` is a function static: two visual systems share it, so the real-time factor of one uses the time of the other |
| ChVisualSystem.h:204 | `GetSystem(i)` has no range check |
| ChVisualShapeFEA.cpp:1227-1229, 1259 | the archive writes `fem_data_type` twice and the glyph type as `{}`; the glyph type is read from the data type |
| ChVisualShapeFEA.cpp:1110 and 1124 | `ELEM_TENS_STRESS` rotates the stress and then its directions again |
| ChColormap.cpp:141-145 | the archive has no colormap type and cannot be read back |
| ChGlyphs.h:127 | glyphs with properties cannot be read back |
| ChVisualModel.cpp:77 | the FEA shapes of a model are not archived |
| ChVisualMaterial.cpp:203 | emissive power, anisotropy, BSDF, ids and Hapke values are not archived |
| ChBezierCurve.cpp:580 | `ArchiveIn` stores into static constants and stops the program |
| ChUtilsInputOutput.cpp:115, 122 and 281, 286 | a cylinder or cone is written as radius, radius, height and read as radius, height: the height becomes the radius |
| ChUtilsJSON.cpp:150 | an unknown joint type name gives LOCK |
| ChUtilsJSON.cpp:573 | a second `ChMapData::Read` appends, but the count is that of the new array, so `Set` gives the old points |
| ChUtilsJSON.cpp | the readers check their input only with `assert` |
| ChUtilsYAML.cpp:389 | contact shapes without materials throw |
| ChUtilsYAML.h:57, ChUtilsYAML.cpp:29 | documented as absolute, constructed as relative |
| ChCheckpointASCII.cpp:438 and 653 | a spring with two or more ODE states writes a column and reads one line |
| ChCheckpointASCII.cpp:175 | a second `ReadFile` on one object reads the first file again |

No bit was added to `CompiledQuirks` (0 to 8 are in use in `system_set_compiled_quirks`).

## Defects for other lanes

- physics-links2: `rust/src/joints.rs:928-931`, `rust/src/joints.rs:1467` and `rust/src/joints/link.rs:43` keep a `LinkReaction` for LockFixed and LockSpherical only. Input: scene `springs` of `rust/tests/io-checkpoint-ascii.txt`, 60 steps of 1e-3 s. Right multipliers of the wheel: [-0, 9.8, -0, -0, -0]; the port has zeros. The checkpoint uses the values as soon as `System::link_reaction` returns them.
- The turn counts of ChLinkRSDA and ChLinkMotorRotation are open rows of other lanes. `Link::winding` now gives those of the RSDA.

## Reused, removed, new

- Reused: the YAML parser of the model files, `hdf5`, the JSON archive reader, `ImplicitStepper::write` and `read`, `sleeping_links` order, `parent_acceleration`.
- Removed: the separate readers and writers of the polyline, Bezier, NURBS surface and mesh archives (one reader and writer now), and the component text writer of `chrono_checkpoint.rs`, which wrote `0e0` for 0, and `vehicle_json/points.rs`, the archive of a point array, which `geometry/archive.rs` now reads and writes.
- New: `assets/{archive,glyph_shape,record}.rs`, `chrono_io/{checkpoint,checkpoint_record,json_reader,reader_record,yaml_reader}.rs`, `links/winding.rs`, `physics/system_checkpoint.rs`, `render/visual_system.rs`, `surface/property_archive.rs` and three Wasm files.

## Files outside the lane

- `rust/src/physics.rs`: one `mod` line, one field (`loaded_multipliers`) and its initial value.
- `rust/src/physics/state.rs`: `parent_acceleration` is `pub(super)`.
- `rust/src/links.rs`: `mod winding;` (physics-links2 adds `mod` lines there too).
- `rust/src/geometry`, `surface`, `nurbs_surface`, `line_poly.rs`, `chrono_archive/bezier.rs`: use the shared archive reader and writer. Two rejection tests (`mesh_archive.rs`, `nurbs_archive.rs`) edit the archive text at its new spelling, without spaces between tokens.
- `rust/src/wasm/body_shapes.rs`, `rust/tests/utils_body_shapes.rs`: `ShapeLine::new` in place of a removed variant.

## Last gate

Run in a separate clone at the commit above, after `git merge origin/main`. The outputs of an earlier run were moved out first.

| Step | Command | Exit | Result |
| --- | --- | ---: | --- |
| 1 | `cargo fmt --check` | 0 |  |
| 2 | `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps` | 0 |  |
| 3 | `cargo clippy --locked --all-targets -- -D warnings` | 0 |  |
| 4 | `cargo test --locked --no-fail-fast` | 0 | 1116 binaries: 6982 passed, 0 failed, 1 ignored (a doc test of `rust/src/lib.rs` that main ignores) |
| 5 | `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | 0 |  |
| 6 | `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` | 0 | with `web/test.mjs`, every `.mjs` replay and the fuzz ("boundary fuzz: 0 defects") |
| 7a | the step "Verify native and WebAssembly checkpoint exchange" | 0 | makes `target/wasm.bin`, which step 7 compares |
| 7 | every command of "Prepare standalone package" | 0 |  |
| 8 | `bash rust/check-portable.sh` | 0 |  |

Not run: macOS, Windows, GPU and browser tests, and the C# and Python bindings.

Main moved by 35 commits (to 73970e74b6, rust-fsi-rest2) during this gate. A trial merge, not pushed, conflicts only in the generated counts of `rust/PARITY.md` and `rust/audits/README.md`: take either side and run `node rust/check-parity.mjs --write`. On that merge, clippy on all targets is clean and 84 test binaries (archives, checkpoints, links, assets, exchange) pass: 396 tests. The whole gate was not run on it.
