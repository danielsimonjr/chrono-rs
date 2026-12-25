READY: d6713a09c12702835acedaa6212ab9f40347e5b9

# Review of the lane core-utils-assets

Base: main at `eeaf63c6ef`, merged into the branch. All fixes are pushed.

## Defects found and repaired

| # | Place | Input | Wrong result | Right result | Commit |
| --- | --- | --- | --- | --- | --- |
| 1 | `rust/src/math/planar.rs` | hull of repeated points or points on one line, default mode | the early stop of the C++ wrapping was called the documented hull (2x2 square with edge points: P 7.236, A 3) | P 8, A 4; the C++ result only under the quirks | `3ca1908160` |
| 2 | `rust/src/chrono_io/checkpoint_block.rs` | `1e400`, `1e-400`, `x+f` | inf, 0, 15 | refused | `26af210738` |
| 3 | same, `read_matrix` | matrix with only rows or only columns fixed | not possible | each dimension fixed by itself, as in C++ | `e2bbabe46b` |
| 4 | `rust/src/wasm/checkpoint_block.rs` | largest accepted block | 138 MiB of Wasm memory (limit 96) | at most about 69 MiB | `470a05f869` |
| 5 | `rust/src/wasm/display.rs` | FEA shape settings without a valid data type | accepted | refused | `c392267cd6` |
| 6 | `rust/src/assets.rs` | `GetNumShapes` after `AddShapeFEA` | FEA shapes not counted | two more shapes for each FEA shape (compiled: 8) | `ee2723f0a3` |
| 7 | `rust/src/render/model.rs`, `Shape::bounding_box` | shape of size zero | None | box of zeros, as C++ | `39995d7d2e` |
| 8 | `rust/web/chrono.mjs` | `GetDelimiter` in JavaScript | the audit named an item that did not exist | `{ getDelimiter: true }` | `8911275dcc` |
| 9 | `rust/src/assets/point_point.rs` | end points near 1e308 | infinite segments; a value that is not a boolean was accepted by `setGeometryUpdatesDisabled` | refused | `1c8d6c025d` |
| 10 | `rust/tests/assets_visual_settings.mjs` (new) | defaults of the visual system | the cited JavaScript test did not compare them | compared with the C++ table | `a6612cc67b` |
| 11 | `rust/src/math/planar.rs` | 65536 points on one line | about 4e9 comparisons | sorted order | `082ac4b514` |
| 12 | `rust/web/chrono.mjs`, `getPathGeometry` | closed path | the closed flag was lost | `closed` is returned | `0b6ece891c` |
| 13 | audits of `ChUtilsYAML.h`, `ChBodyGeometry.h` | 32 rows with an unnamed test | open in the test column although the replay checks them | marked `(not named)`, with planted faults as evidence (see the sample) | `1331a21e7c`, `d6713a09c1` |
| 14 | `rust/PARITY.md` | open work lists | named checkpoint blocks, GRAHAM hull and `GetGeometry` as open | removed | `3541b3c5f9` |

Commit `cfeecb2cbc` corrects a sample count: `0b6ece891c` was pushed while `check-parity.mjs` failed on that count.

## Faults that no test caught

98 faults were planted in the Rust code and 32 in the JavaScript wrappers, one at a time.

- Rust, native: the first run caught 70 of the 87 that the native tests can reach. After the new tests of `0b6ece891c` it caught 82 of 87. The 5 that remained:
  - an empty line geometry and a line geometry of one piece (2): a general branch gives the same result;
  - the CSV request `q` with a value: a unit test in `csv.rs` catches it, not the replay;
  - the sign of zero in the hull sort: no difference in the vertices was found;
  - 17 digits in place of 6 in the message for a negative block index: `b11d663d41` adds the case, and the fault now makes the test fail.
- The other 11 faults are in Wasm code. The Wasm replays caught 37 faults, some of them also caught natively. Not caught there: limits that the native tests cover; exports called with values that the JavaScript code refuses first; a fractional resolution given to the raw export. Faults 87 to 91 (raw instance of `visual_model`) were not switched on by the harness, so they give no evidence.
- JavaScript: the first run caught 24 of 32. Tests were added for five (undeformed flag, closed path, clone of a PID controller in use, rewind of the writer, `isAtEnd` false). Two are equivalent, one was not run. These faults were not planted again after the tests were added.

## Sample of closed rows

One fault per row, then the test that the row names:

| Folder | Rows | Test failed as it must | Test did not fail |
| --- | ---: | ---: | ---: |
| utils | 7 | 7 | 0 |
| assets | 16 | 16 | 0 |
| input_output | 3 | 3 | 0 |
| faults in the code of `parser_mbs_yaml.rs` rows (utils, input_output) | 34 | 30 | 4 |

The four are `coll_meshes`, `vis_meshes`, `vis_model_file` and the type `NONE` of `ChBodyGeometry.h`. No replayed file has them. They stay open, with the mesh shape rows. The 30 caught faults support 32 rows: each function and each list has its own fault; the rows of a class, of a struct or of an enum type are inferred from the faults of their members. The first commit also closed the test column of the cylinder constructor from a quaternion (`ChBodyGeometry.h:93`). No replayed file reaches it, so `d6713a09c1` opens it again. No open lane of the list changes these two audit files. The sample of the first three lines checks the Rust test of each row, not its Wasm test. A name check over all rows that the lane closed found no test that omits its item. The n/a rows of the lane have valid reasons.

## Bad input at the Wasm boundary

Each of the 37 new exports was called with NaN, both infinities, -1, 2^31, 2^53, 1e308 and other limits in each argument, then 400 random mixes, then 60000 random calls of all of them in one instance: no trap, no hang, at most 2.6 MiB. These raw calls use the buffers as they are in a new instance. Large and wrong buffers were tested through `chrono.mjs`, with the largest accepted size and one above; there the largest checkpoint block needs about 69 MiB.

## C++ defects, each checked against the compiled class or its source

- `src/chrono/utils/ChConvexHull.cpp:87-89`: GRAHAM, more than three points: no hull, perimeter 0, area 0.
- `src/chrono/utils/ChConvexHull.cpp:121-125`: JARVIS, points {0,0},{1,0},{2,0},{2,2},{0,2},{1,2},{1,1}: perimeter 7.236, area 3; right 8 and 4. A repeated corner: area 0. Points 0 to 3 on a line: perimeter 2; right 6.
- `src/chrono/input_output/ChCheckpointASCII.cpp:219`: `std::stod` refuses a subnormal that `WriteBlock` wrote; it accepts `1.5abc` and `0x10`.
- `src/chrono/assets/ChVisualModel.cpp:45-50`: `Erase` removes the first instance only.
- `src/chrono/assets/ChVisualShapeFEA.cpp:1228` and `:1259`: the glyph type has the key `fem_data_type`. Data type 8 and glyph type 3 through JSON give 8 and 8. The data type `NODE_SPEED_NORM` is written as `"8"`, because the mapper has no name for it. Compiled and run. The port has no archive of this shape, so there is no Rust test.

## Claims of the lane that were wrong

- "The documented hull is the boundary of the wrapping method": see defect 1.
- "Checkpoint memory peak 58/64 MiB": only the cheap paths were measured; the peak was 138 MiB.
- The JavaScript items or tests of `GetDelimiter`, the settings defaults and `GetNumShapes`: see defects 6, 8 and 10.
- The centre-of-mass frame test of the display was trivial (identity frame). It now uses a moved frame.

## Second implementations

- `rust/src/scm/patch.rs:21`: monotone chain on integers. Kept: exact integer input, other order.
- `rust/src/render/shapes.rs:692` `unit_spring`: another C++ function.
- `Shape::bounding_box` had its own table of constructors. Removed in `39995d7d2e`.
- `RotSpringShape` uses `rotational_spring` of `rust/src/render/camera.rs:491`; no copy.
- No other open branch implements the same functions. Shared files with other lanes: the documents, `rust/web/chrono.mjs`, `rust/src/wasm.rs`, `regen-map.tsv`, `rust/tests/vsg_display.rs` (also rust-fea-sections).

## Defects for other lanes

None found.

## Open rows

| Folder | Before the lane | Now |
| --- | ---: | ---: |
| utils | 209 | 201 |
| assets | 183 | 103 |
| input_output | 131 | 101 |

What each open row waits for (this is also the list of what is not ported):

- utils: `ChBenchmark.h` 23 (a benchmark fixture over `System`); `ChBodyGeometry.h` 69 (JavaScript items; cone, capsule and geometry constructors; mesh replays); `ChFilters.h` 1 (`GeneratePlotFile`); `ChForceFunctors.h` 15 (`exportJSON`, a named test for `set_stops`); `ChUtilsCreators.h` 23 (JavaScript items, bisphere, some tests); `ChUtilsGenerators.h` 34 (mixtures); `ChUtilsSamplers.h` 25 (JavaScript items, truncated distribution, separation accessors); `ChValidation.h` 11 (JavaScript accessors, constructor).
- assets: archive rows of the shapes (a shape archive); `ChVisualSystem.h` 41 (window loop and state of the run-time visual system); `ChVisualShapeFEA.h` 8 (glyph settings); `ChVisualShapeSurface.h` 6 (surface geometry); `ChGlyphs.h` 6; `ChTexture()`; `ChVisualModelInstance::GetModel`.
- input_output: `ChCheckpoint.h` 23 and `ChCheckpointASCII.h` 19 (state save and load of a whole system); `ChOutput.h` 5; `ChUtilsInputOutput.h` 4 (JavaScript items); `ChUtilsJSON.h` 20 and `ChUtilsYAML.h` 30 (JavaScript items; JSON readers for vectors, frames and colours).

Some of these rows are small (string names of enums, JavaScript accessors). They were left open for lack of budget, not for a technical reason.

## Last gate

Rust 1.100.0, `CARGO_PROFILE_DEV_DEBUG=0`. `origin/main` is an ancestor of the commit.

| Command | Result |
| --- | --- |
| `cargo fmt --check` | exit 0 |
| `cargo doc` with `-D warnings` | exit 0 |
| `cargo clippy --all-targets` | exit 0 |
| `cargo test --locked --no-fail-fast` | exit 0; 1048 result lines: 6475 passed, 0 failed, 1 ignored |
| `cargo clippy --target wasm32-unknown-unknown` | exit 0 |
| `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` | exit 0; boundary fuzz: 0 defects |
| "Verify native and WebAssembly checkpoint exchange" and the three YAML replays | each exit 0 |
| "Prepare standalone package" | 201 commands, 0 failed, with the last `cmp`; independent examples ran 3 at a time |
| `bash rust/check-portable.sh` | exit 0 |
| `node rust/check-parity.mjs` | exit 0 |
| `boundary_fuzz.mjs --modes sweep`, seeds 11 to 14 | 0 defects; up to 1517 exports for each seed, stopped by the clock, so not every export |

The suite and the package step ran on `559ac3d007`. Two commits are later. `b11d663d41` adds a case to `rust/tests/io_checkpoint_block.rs`; that test passes with it, and fmt, doc and clippy were run again. `d6713a09c1` changes one audit row and its counts; the parity check was run again.

## Not read or not run

- The merged lanes of main were not reviewed.
- The generators were run with one compiler and one build type. Each table of the lane was made again and was byte-identical.
- The browser and GPU jobs of the workflow, and its Python, C#, Windows and macOS jobs, were not run.
- The planted faults ran before the last merge of main.
