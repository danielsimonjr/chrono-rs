READY: 4305194f

# Lane vehicle-suspension: report

Branch `rust-vehicle-suspension`. The last pushed commit is 4305194f, "Test the track installers, belt layout and shoe shapes by name". It is on top of a merge of origin/main. While the gate ran, main moved on to eeaf63c6 (pull request #372, rust-fea-ffrf). 4305194f does not hold that merge.

## Open audit rows

| Area | Before | After |
| --- | ---: | ---: |
| src/chrono_vehicle/wheeled_vehicle/suspension | 186 | 0 |
| src/chrono_vehicle/tracked_vehicle and subfolders | 207 | 183 |
| Whole repository (check-parity) | 5938 after the main merge | 5908 |

The tracked count before is the count when this session started its tracked rows (183 + 24 closed).

## Classes ported

Each joint goes through `axle::add_vehicle_joint`, which mirrors ChJoint:
- LOCK maps to ChLinkLockLock, SPHERICAL to ChLinkLockSpherical, REVOLUTE to ChLinkLockRevolute and UNIVERSAL to ChLinkUniversal.
- With bushing data, the joint becomes a ChLoadBodyBodyBushingGeneric with the DOF values on its free rotations.
- The spindle hub stays a ChLinkLockRevolute with the spindle first. The double wishbone control arms stay lock joints.

Largest errors are native Rust against the compiled C++. In the Wasm replays (`node rust/tests/axle_replay.mjs`), the same rows stayed within the declared tolerances.

| Class | C++ joint lines | Fixture, samples | Largest error native (position, velocity, force) |
| --- | --- | --- | --- |
| ChMultiLink: tie rod body and bushings | ChMultiLink.cpp:284-317 | axle-multilink.csv, 224 rows, cases 2-4 | 4.7e-11 m, 3.4e-7 m/s, 2.7e-6 N |
| ChMacPhersonStrut: tie rod body and bushings | ChMacPhersonStrut.cpp (tie rod section) | axle-strut.csv | 4.7e-11 m, 2.2e-7 m/s, 8.6e-5 N |
| ChSingleWishbone: arm revolutes, products of inertia, tie rod body, bushings | ChSingleWishbone.cpp:166-176 | axle-single.csv, 122 rows, cases 1-3 | 3.6e-11 m, 4.5e-7 m/s, 5.1e-4 N |
| ChHendricksonPRIMAXX: tie rod bodies (spherical and universal) | ChHendricksonPRIMAXX.cpp:298-324 | axle-generic.csv, 130 rows | 5.0e-12 m, 8.9e-8 m/s, 5.7e-6 N |
| ChThreeLinkIRS: bushing data on all five joints, universal frame | ChThreeLinkIRS.cpp:104-137, 209-213 | axle-three.csv, 142 rows | 2.6e-10 m, 1.0e-6 m/s, 4.1e-4 N |
| ChSemiTrailingArm: pivot as ChJoint with bushing data | ChSemiTrailingArm.cpp (arm pivot) | axle-semi | 9.3e-9 m |
| ChSAELeafspringAxle and ChSAEToeBarLeafspringAxle: shackle, clamp and leafspring bushing data | ChSAELeafspringAxle.cpp:261-282 | unit tests and getters only (see "What remains") | — |

Suspension getters: suspension-getters.csv has 1156 rows. The native and Wasm values match exactly, and the functors match to 4.2e-16 relative.

The variants give nonzero bushing, tie rod and product values for the multi-link, single wishbone, PRIMAXX, three-link and both SAE classes.

The SAE getters replay the compiled reading through `SuspensionSpec::with_compiled_quirks` and `{ compiledQuirks: true }`.

Tracked rows: 24 rows had a test that did not name the item. Each now has a focused test that calls it:
- `BandSpec::assemble` and `TrackAssembly::install` for the band and double-pin assemblies;
- the connector material;
- `BandShoe::web_segment`, `web_visual_shapes`, `tooth_mesh` and `tooth_material`;
- `DoublePinShoeSpec::connector_visual_shapes`;
- `SuspensionRef::has_shock`.

Mutation checks were run, and each one failed its test:
- multi-link tie rod bushing removed;
- single wishbone products removed;
- PRIMAXX bushing removed;
- wrong three-link universal frame;
- the SAE getter replay without `with_compiled_quirks`.

## C++ defects

- The SAE readers store "Leafspring Bushing Data" in m_shackleBushingData (SAELeafspringAxle.cpp:166-168 and SAEToeBarLeafspringAxle.cpp:207-209).
  - Failing input: a file with "Leafspring Bushing Data".
  - getShackleBushingData returns the leafspring data, and getLeafspringBushingData returns null. The right result is the shackle data (or null) and the leafspring data.
  - The port reads the documented keys. `SaeSpec::with_compiled_quirks` gives the C++ result. The analytic test is `bushing_data_documented_and_as_the_compiled_reader_stores_it`.
- The SAE axle with "Clamp Bushing Data" diverges in the compiled C++.
  - Input: the UAZ rear SAE axle with a clamp bushing of 3e6 N/m.
  - The spindle reaches 1e8 m within 40 steps of 1 ms.
  - The right result is a bounded motion.
- m_shockRestLength is uninitialized for damper-only shocks in the JSON suspension classes, for example DoubleWishbone.h:122.
- ChSingleWishbone skews the frame of a slanted arm (ChSingleWishbone.cpp:144-154).
- ChMultiLink skews the frame for a non-unit universal axis (ChMultiLink.cpp:254-260).
- ChIdler and ChTrackSuspension never assign m_type.

## What remains

- No assembly replay for the bushed SAE axles:
  - With clamp bushing data, the compiled C++ diverges (see above).
  - With shackle bushing data alone, the Rust and C++ spindles separate from 5e-14 m after one step to 1e-6 m after 160 steps, about 7 % per step. More damping or a stiffer free axis did not bring the separation under the 1e-9 m tolerance.
  - The SAE bushings are checked by unit tests and by the getter replay.
- 183 tracked rows remain open. They are constructors, Output, checkpoints, LogConstraintViolations, GetType, m_type, the friend declarations, ExportComponentList, the visualization and collision setters of ChTrackedVehicle, ChTrackAssemblyBandANCF (16 rows) and the track shoe headers.

## Code reused, removed and new

- Reused:
  - `add_vehicle_joint`, `TierodSpec::install` and `body_from_object`, `PivotSpec`;
  - `principal_frame`, `moments_and_products` and `valid_tensor` from the double wishbone;
  - `write_arm_and_tierods` in the Wasm layout.
- Removed: the per-template kinematic hinges and the distance tie rods where the data asks for bodies or bushings. They now go through the shared helpers.
- New:
  - `SaeSpec::with_compiled_quirks` and `SuspensionSpec::with_compiled_quirks`;
  - the Wasm export `suspension_add_compiled`, and the `compiledQuirks` option of `addSuspension`;
  - SAE record of 68 values (hinges may be -1, plus 5 bushing IDs per side);
  - `Pivot::world_axes` for the generic and PRIMAXX joints.
- Wasm record lengths: generic 24, single 33, three 39, multi-link 47, SAE 68.

## Gates

LAST GATE at 4305194f, run on a `git archive` export with the shared target directory:
- passed: cargo fmt --check, cargo doc, clippy all-targets, the whole `cargo test --locked --no-fail-fast` (exit 0), clippy wasm, `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`, `bash rust/check-portable.sh`;
- before the last push, also passed: `node rust/web/test.mjs`, `node rust/tests/boundary_fuzz.mjs` (0 defects) and `node rust/check-parity.mjs`.

The known Linux failures `wheeled_sync` and `vehicle_cosim_wheeled` did not fail in this run.

The "Prepare standalone package" step passed in a fresh export, after the checkpoint step of the workflow that writes target/wasm.bin. The first two runs stopped only because the export lacked that file and because the examples refuse to overwrite their outputs.
