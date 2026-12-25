READY: 74d52222fb141375de7ac822fa0945dd00e3b746

# vehicle-tracked2

Branch `rust-vehicle-tracked2`. The three folders have no open audit row.

| Folder | Open at the start | Open now |
| --- | ---: | ---: |
| src/chrono_vehicle/tracked_vehicle | 183 | 0 |
| src/chrono_models/vehicle/m113 | 47 | 0 |
| src/chrono_models/vehicle/marder | 11 | 0 |

No open row does not mean that everything runs. See "What remains".

## Ported in this lane

Errors are absolute unless a cell says otherwise.

| Classes | Fixture | Rows | Largest error, native | Largest error, Wasm |
| --- | --- | ---: | --- | --- |
| ChTrackedVehicle, ChTrackAssembly and their parts: component export, checkpoints, output, names | tracked-record.csv | 29050 | 2.8e-15 | 2.8e-15 |
| Track test rig and vehicle outputs: sprocket meshes, treads, contacts, plots | track-outputs.csv | 12247 | inside the same bounds as Wasm | 5.2e-16 |
| ChTrackedVehicle Synchronize and Advance, m113::M113 and marder::Marder, 60 steps in a row without contacts | tracked-sync.csv | 3933 | 1.1e-11 without tracks, 9.5e-9 on 127 shoes, 8.3e-7 and 1.8e-6 rad/s with compiled bushings | the same; 2.0e-6 with bushings |
| ChTrackShoeBandANCF, ChTrackAssemblyBandANCF, TrackShoeBandANCF, TrackAssemblyBandANCF | track-ancf.csv | 1087 | shape 2.2e-14, inertia 6.2e-13 | nodes 4.7e-11 m, web force 6.9e-5 N, tension 4.1e-7 N, curvature 5.2e-9 1/m |
| M113 with ANCF bands after Initialize | models-tracked-wrapper-ancf.csv | 1032 | 2.1e-14 | the same bounds |
| M113 and Marder wrappers: bodies and materials | models-tracked-wrapper.csv | 420 | 2.9e-15 | 3.7e-15 |
| Contact method, solver, materials, chassis shapes, masks, COLLISION visualization | models-tracked-contact.csv | 935 | 0 | 0 |
| M113 vehicle files, now with the ANCF band file | track-vehicle.csv | 5 | 7.3e-16 relative | inside 1e-12 |

The bounds of the ANCF web forces (1e-4 N with 4 nodes; 5e-4 N and 3e-8 1/m with 8 nodes) come from the sensitivity of the
forces to one unit in the last place of the nodes. They are not 1e-11.

The Wasm replay of models-tracked-contact does not compare the solver, gravity and recovery speed of the system; the native one
does. The force of a smooth contact with the material of a shoe is compared with the Hertz formula (1.0e-8 relative), not
with compiled Chrono.

Planted faults: 9 in the materials and shapes, 11 in the ANCF track, 6 in the chassis material and visuals. All make a test fail.

## What remains

- No tracked vehicle is stepped with contacts on terrain against compiled Chrono. The caller gives the contacts:
  `physics::System` does not detect the shapes of the track or of the chassis (a Body holds one shape of each kind).
  `InstalledTracked::chassis_collision` holds the chassis model.
- Smooth contact is set up and compared after Initialize. No smooth-contact vehicle is stepped against compiled Chrono.
- The M113 with ANCF bands is built and compared after Initialize. A system that steps its bodies and its mesh together is not
  built; it needs the solver work of rust-system-mesh. Such a request is refused.
- The double-pin shoe with two connectors and no track bushings is refused in a system.
- The compiled chassis classes ignore the collision type MESH; the port does the same.

## Defects of the C++ sources

The documented behaviour is the default and `compiled_quirks` gives the C++ result, except where a line says otherwise.
Paths are in src/chrono_vehicle/tracked_vehicle unless a folder is given.

- ChTrackAssembly.cpp:432, :455: the checkpoint of each shoe uses shoe 0. :424 with ChTrackSuspension.cpp:70: road wheels are
  saved twice. :254: SetOutput reaches shoe 0 only. :268, :273: GetBodyList misses the idler and road wheels.
- ChTrackAssembly.cpp:161 and ChTrackedVehicle.cpp:350: the inertia shift is M² S(c), not M S(c). :158, :344: the COM frame has
  the absolute rotation. The wheels count with mass 0.
- ChIdler.h:94, ChTrackSuspension.h:128: `m_type` is never assigned.
- ChTrackShoeBandBushing.cpp:209: the component list is empty without output.
- ChTrackShoeSinglePin.cpp:88, ChTrackShoeDoublePin.cpp:324-331: EnableTrackBendingStiffness is inverted
  (documented in ChTrackAssemblySegmented.h:42).
- ChTranslationalDamperSuspension.cpp:175-176: angle and rate are doubled, 0.06 rad reads 0.12 (ChTrackSuspension.h:51).
- ChTrackedVehicle.cpp:490: the export lacks the rear chassis and the driveline.
- ChTrackAssemblySegmented.cpp:48: wrong sign of the wrap. ChTrackShoeDoublePin.cpp:125-127: wrong axis.
- ChDistanceIdler keeps the default actuator offset of 0.1 m.
- ChTrackBrakeSimple.cpp:72 with ChTrackDrivelineBDS.cpp:122: up to twice the maximum brake torque (ChTrackBrake.h:43).
- ChTrackDrivelineBDS.cpp:149: a disconnected driveline keeps its last torque.
- ChTrackAssemblyBandANCF, TrackAssemblyBandANCF.cpp:214: steel data goes to SetRubberLayerMaterial; :220 overwrites it.
- ChTrackShoeBandANCF.cpp:353: the inertia of each shoe is that of the whole belt, about the origin. :490: GetTension gives the
  force of the first corner node only (ChTrackShoeBandANCF.h:62-63).
- ChTrackAssemblyBandANCF::Assemble reads a null pointer without a collision system. With NSC the belt has no contact surface.
  Its destructor (:52) reads `m_connections[0]` of an empty vector. Initialize reads `m_shoes[0]` without shoes. No Rust counterpart
  of these crashes exists.
- src/chrono_vehicle/ChBodyGeometry.cpp:164: COLLISION visualization skips convex hulls and draws nothing without collision
  shapes (ChBodyGeometry.h:164-169).
- src/chrono_vehicle/ChPart.cpp:408: dangling reference.
- Missing mesh files: Marder_TrackShoeSinglePin.cpp:132, M113_TrackShoeDoublePin.cpp:115 and the sprocket paths of the M113 JSON
  files. The visualization type MESH crashes the C++ program.
- The compiled Marder and M113, M113_TrackAssemblyBandANCF too, ignore SetBrakeType.
- ChSprocket::CreateVisualizationMesh gives rim and ring normals along +Y. The port matches this.

## Defects for other lanes

- rust-fea: src/chrono/fea/ChElementShellANCF_3423.cpp:923 (matrix Gd) and `jacobian_integrand` at rust/src/shell_ancf.rs:1005.
  The geometric stiffness does not fit a reference that is turned against the global axes. Input: a web turned by 18°. K₀₀ is
  655.6e6 N/m; finite differences of the force give 636.6e6 N/m. Measured before the last merge of main, not again after it.
- rust-system-mesh: rust/src/ancf_core/mesh.rs:1946. The implicit step needs one refinement step after `h.solve`.
- Powertrain: src/chrono_vehicle/ChEngine.cpp:27 and ChTransmission.cpp:44 put null shafts in the component lists.

## Reused, removed, new

- Reused: `utils::body_geometry`, `CollisionModel`, `ContactMaterialData`, `HullPoints`, the ANCF shell and mesh step, the vehicle
  record of the wheeled vehicles, the sparse LU, the track readers and rigs.
- Removed: the material reader of `vehicle_cosim/tracked_vehicle.rs` (now `track/materials.rs`) and the material setter of
  `RigDynamics` (now shared with `TrackAssembly`).
- New: `track/{ancf,materials,record,sprocket_mesh}.rs`, `vehicle_core/record/tracked.rs`, `vehicle_models/tracked_sync.rs`,
  `wasm/{track_ancf,tracked_sync}.rs`.
- Two pairs still do related work: `contact_material` with `set_materials` for the rigs, `material_data` with
  `set_smooth_materials` for the vehicles. The COLLISION branch of `InstalledTracked::visual_shapes` draws the chassis from its
  collision model and follows the same rule as `BodyGeometry::create_visualization_assets`.

## For the merge

- Commit 1be88167ae does not compile alone; the next commit, 1c8385ad7a, completes it. A bisect must skip it.
- `track_vehicle` (.rs and .mjs) failed on the pushed commits before 742701e4ea: it still expected that the ANCF file is refused.
- `every_class_renders` failed on the pushed commits before a8ee4823f8: four ANCF classes were added to the table (389 to 393; 402 with the classes of main).
- rust/src/links.rs and rust/src/physics.rs got one new function each (`set_law`, `set_torsion_law`). rust-physics-links2 adds
  rust/src/links/rsda.rs, so a conflict there is possible.

## Gates on 74d52222fb

The commit is the merge of main at f460341590. Gates 6, 7 and 8 ran in a separate clone of the commit.

| Gate | Result |
| --- | --- |
| 1 cargo fmt --check | exit 0 |
| 2 rustdoc with -D warnings | exit 0 |
| 3 clippy, all targets | exit 0 |
| 4 cargo test --locked --no-fail-fast | exit 0: 7080 passed, 0 failed, 1 ignored (a doc example at lib.rs) |
| 5 clippy, wasm32 | exit 0 |
| 6 package.sh --runtime and check-wasm.sh | exit 0 |
| 7 checkpoint exchange, YAML replays and every command of "Prepare standalone package" | exit 0 |
| 8 check-portable.sh | exit 0 |
| web/test.mjs, boundary_fuzz.mjs | passed; 0 defects |

A first run of gate 7 stopped at its last `cmp`, because the checkpoint step that writes target/wasm.bin had not run before
it. The result above is the full run in the order of rust.yml.
