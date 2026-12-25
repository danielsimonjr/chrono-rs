READY: 272dbe79d

# Lane core-utils-assets

Branch `rust-core-utils-assets`, last pushed commit `272dbe79d` (a merge of origin/main
75554b04a; the last commit of the lane's own work is `7e206d438`).

## Open rows

| Folder | At the start | Now | Closed |
| --- | ---: | ---: | ---: |
| src/chrono/utils | 209 | 201 | 8 |
| src/chrono/assets | 183 | 104 | 79 |
| src/chrono/input_output | 131 | 101 | 30 |

The folders are not done. The rows that stay open go to a later lane (see "What remains").

## Ported, with fixture, samples and largest error

| Item (C++) | Fixture | Samples | Native | Wasm |
| --- | --- | ---: | --- | --- |
| ChUtilsGeometry ClosestLinesPoints | core-utils.csv, case 6 | 9 line pairs (64 rows in the table) | 0 (bit-exact) | 0 (bit-exact) |
| ChWriterCSV SetDelimiter | exchange-writer-csv-delimiter.txt | 1 file | byte-exact | byte-exact |
| ChConvexHull2D GRAHAM | core_planar tests | jarvis hull by default, the empty C++ hull with compiled_quirks | exact | exact |
| ChChaseCamera SetMultLimits | vsg-display tests | upper and lower limits | exact | exact |
| ChControllers PID copy | controller-loop.csv row 22 | unlimited twin | exact | exact |
| ChVisualShapeSegment, ChVisualShapeSpring, ChVisualShapeRotSpring | assets-point-point.csv | 61 | 2.36e-15 m (tolerance 1e-12) | 1.78e-15 m |
| ChCheckpointWriter, ChCheckpointReader, ChCheckpointASCII WriteBlock and ParseBlock | io-checkpoint-block.txt | 15 lines: 47 entries, 45 values read back, 10 failure messages, the subnormal line | 0 (text byte-exact, values to the bit) | 0 |
| ChVisualModel Erase, Clear, EnableWireframe(bool), AddShapeFEA, GetNumShapesFEA, GetShapesFEA, GetShapeFEA | assets-visual-model.txt | 8 lines | exact | exact |
| ChVisualShapeBox(const ChBox&) and the 7 other constructors from geometry, GetGeometry of each | assets-shape-geometry.txt | 16 lines | 0 | 0 |
| ChVisualShapePath SetPathGeometry and GetPathGeometry (JavaScript) | assets-data-shapes | 1 path | exact | exact |
| ChVisualSystem::Settings defaults | assets-visual-settings.txt | 8 fields | exact | (native only; the JavaScript rows cite describeMbsYaml) |

Memory: the largest checkpoint block (2^20 entries, 3 MiB of bytes, a 31 MiB line) peaks at
64 MiB of Wasm memory in the writer and 58 MiB in the reader, below the 96 MiB bound.

## C++ defects (documented behaviour is the default, `compiled_quirks` gives the C++ result)

1. `src/chrono/utils/ChConvexHull.cpp:87-89`: the GRAHAM method comments out ComputeGraham,
   so any input of more than 3 points (for example the square (0,0), (1,0), (1,1), (0,1))
   gives an empty hull with zero perimeter and area.
2. `src/chrono/input_output/ChCheckpointASCII.cpp:219`: ParseBlock reads with std::stod, which
   throws out_of_range on a subnormal number that WriteBlock wrote. Input: a writer with
   Write(4.9406564584124654e-324); WriteBlock gives "1 4.9406564584124654e-324" and ParseBlock
   of that line throws "stod". This contradicts the comment at line 112 ("Write enough digits
   for doubles to be read back exactly").
3. `src/chrono/assets/ChVisualModel.cpp:45-50`: Erase removes only the first instance of the
   shape, while the header documents "Erase the specified visual shape from this model".
   Input: shape A added twice, Erase(A) leaves one instance of A.
4. `src/chrono/assets/ChVisualShapeFEA.cpp:1228` (not ported, reported only): ArchiveOut writes
   the glyph type under the key "fem_data_type", so the key appears twice in the archive.

Also found, not a defect of the C++: the Wasm doc of `visual_shape_query` said 28 values where
it writes 27 (fixed).

## What remains

- utils: ChBenchmark 23, ChBodyGeometry 69, ChFilters 1 (GeneratePlotFile), ChForceFunctors 15,
  ChUtilsCreators 23, ChUtilsGenerators 34, ChUtilsSamplers 25, ChValidation 11.
- assets: the ArchiveOut/ArchiveIn rows of every visual asset class (about 44; a generator
  probe exists locally but is not committed, it needs the geometry archive plumbing of the
  stopped collision-rest lane), ChVisualModelInstance::GetModel, the ChVisualShapeFEA glyph
  settings (8), ChVisualShapeSurface (6), ChGlyphs Reserve, GetGlyphsSize, getProperties and
  AddProperty, ChTexture(), ChCamera 2, ChColormap 2, ChVisualMaterial 2, ChVisualSystem 42.
- input_output: ChCheckpoint 23, ChCheckpointASCII 19, ChOutput 5, ChUtilsInputOutput 4,
  ChUtilsJSON 20, ChUtilsYAML 30.
- `Shape::bounding_box` gives no box for zero sizes where C++ gives a box of zeros; the shapes
  built from default geometry report the zero box in Wasm and their sizes natively.

## Reused, removed, written new

- Reused: `cxx_text::general` for the checkpoint numbers; `render::camera::rotational_spring`
  for ChVisualShapeRotSpring; `geometry::AnyGeometry` and the `sized` geometry constructors
  for the shapes from geometry; `render::fea::Settings` and the FEA settings reader of the
  display module (factored into `fea_settings`, shared by `render_elements` and
  `visual_fea_add`); the piece decoder of `createLinePath` (factored into `linePathData` and
  `encodeLinePiece`, shared with `path.setPathGeometry`); `PlanarHull::jarvis` for GRAHAM.
- Removed: the hand-written "1 0" joint block of `chrono_checkpoint`; it now writes and reads
  the line with CheckpointWriter::write_indexed_blocks and CheckpointReader::read_indexed_blocks.
- New: `rust/src/chrono_io/checkpoint_block.rs`, `rust/src/assets/point_point.rs`,
  `rust/src/wasm/checkpoint_block.rs`, the VisualModel methods, `Shape::from_geometry` and
  `Shape::geometry`; generators io-checkpoint-block, assets-point-point, assets-visual-model,
  assets-shape-geometry, assets-visual-settings.

## Gates (on 7e206d438, and the merge 272dbe79d which adds only rust/gpu files outside the workspace)

1. `git fetch origin main && git merge origin/main`: merged (75554b04a), no conflicts in the
   last merge; the earlier merge had conflicts only in the generated counts, regenerated with
   `check-parity --write`.
2. `cargo fmt --check`: pass.
3. `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: pass.
4. `cargo clippy --locked --all-targets -- -D warnings`: pass.
5. `cargo test --locked --no-fail-fast`: pass (exit 0, no failed test; `wheeled_sync` and
   `vehicle_cosim_wheeled`, named as known failures in LEAD.md, did not fail here).
6. `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: pass.
7. `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: pass (the first run
   failed in core_edits.mjs on a broken createLinePath insert; fixed in 7e206d438 and rerun).
8. "Prepare standalone package": every command passes. Its last `cmp` needs target/wasm.bin
   from the earlier "Verify native and WebAssembly checkpoint exchange" step, which was run
   for it; replay.bin and a fresh replay both equal wasm.bin.
9. `bash rust/check-portable.sh`: pass.

Also: `node rust/web/test.mjs` pass; `node rust/tests/boundary_fuzz.mjs` 0 defects;
`node rust/check-parity.mjs` pass.
