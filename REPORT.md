READY: 0c1156c5

# Peridynamics: src/chrono_peridynamics

Branch `rust-peridynamics`, last pushed commit `0c1156c5` (merged with origin/main at 94ad7c32). Open rows of `node rust/check-parity.mjs --open src/chrono_peridynamics`: 146 before, 0 after (248 entries, 9 headers). The area reads Complete P1.

## Ported

| Group | Items | Reference | Samples | Largest error, native | Largest error, Wasm |
| --- | --- | --- | ---: | ---: | ---: |
| Glyphs, node attributes | ChVisualPeri* of every matter, node and bond attributes | `peri-visuals.csv` (`peri-visuals.sh`) | 4328 rows | below 1e-11 (test bound) | 5.7e-14 |
| Defaults, limits | constructor values, moduli, kernels, damping and break limit of ChMatterPeriLinearElastic | `peri-defaults.csv` (`peri-defaults.sh`) | 68 rows | below 1e-11 (test bound) | 1.6e-16 (relative) |
| Container | GetNnodes, GetNumCoordsPosLevel, GetNumConstraints, GetNproximities, bonds, RemoveNode, AddProximity | `peri-container.csv` (`peri-container.sh`) | 2175 rows, 9 scenes, 8 steps | 2.2e-14 | 2.2e-14 |
| Checkpoints, copies | ArchiveOut, ArchiveIn, copy constructors | `peri-container.csv`, restarted before every step | 7776 values | below 1e-11 (test bound) | 1.6e-14 |

A restored run equals the original bit for bit for every law, with broken bonds, contact, impacts and obstacles.

## Behaviour that differs from the C++ by default

- A pair of nodes with different horizons is bonded within their mean. `HorizonRule::Compiled` (JS `compiledHorizons: true`) gives the compiled order. It is an own option, not the flag `compiled_quirks`.
- `remove_node` drops the bonds of the node. `compiled_quirks` (JS `compiledQuirks`) leaves them as compiled; it is rejected for linear elastic and liquid parts and before the first step, where the C++ crashes or reads uninitialized memory.
- `counts().bonds` leaves out the bonds that the last step broke; the C++ map holds them one evaluation longer.

## C++ defects

- ChMatterPeridynamics.h:246-254: the bond of a pair with different horizons depends on the node addresses.
- ChMatterPeridynamics.h:225: RemoveNode leaves the bonds. Force and family volume of the node add up from step to step. With linear elastic or liquid matter the second step after it crashes (ChMatterPeriLinearElastic.cpp:62, ChMatterPeriLiquid.cpp:40).
- ChNodePeri.cpp:27: vol_accumulator is not initialized; a RemoveNode before the first step gives a different motion in each run.
- ChNodePeri.cpp:31: the copy constructor omits coll_rad and vol_accumulator.
- ChNodePeri.cpp:50, 57: SetHorizonRadius and SetCollisionRadius dereference a collision model that a fresh node does not have.
- ChNodePeri.cpp:107: ContactComputeQ writes three entries past the node.
- ChPeridynamics.cpp:475, 523: IntStateScatterAcceleration and IntLoadLumpedMass_Md test IsFixed() without the negation: only fixed nodes are written.
- ChPeridynamics.cpp:99: ReportAllProximities is empty. The archives of ChPeridynamics and ChMatterPeri store neither nodes nor bonds.
- ChPeridynamics.cpp:294, 308, 311: layered FillBox.
- ChMatterPeriLiquid.h:109-111: AttachDensity writes into the acceleration property (null pointer without it). ChVisualPeriLiquid ignores SetColor.
- ChMatterPeriLiquid.cpp:87: division by a zero volume.
- ChMatterPeriBBimplicit.cpp:87: a local variable hides force_density_val, which stays 0.
- ChMatterPeriLinearElastic: F_per_bond is never written, max_stretch and r_bulk are never read (the damping is commented out at cpp:157).
- ChMatterPeriSprings.cpp:71, ChMatterPeriLinearElastic.cpp:114, ChMatterPeriBBimplicit.cpp:131: erase inside a range-for.

## Repaired in the port

- The largest composite (100,000 nodes, 1,000,000 node indices, 999,990 bonds) took 111 MiB in a removal, 122 MiB in a save and 102 MiB in a restart. Now 67, 82 and 84 MiB (`rust/tests/peri_limits.mjs`).
- Bond-based parts of a JS composite had no default damping; now 0.001 s as in ChMatterPeriBB.

## Remains, and points to check

- The cloud steps on its own, with moving spheres and fixed boxes. It does not join the bodies and joints of `physics::System`: that file belongs to another lane. Lane item 1 (container in a stepping system) is met only in this sense.
- ChMatterPeridynamics.h:171, 173, 176 (GetContainer, SetContainer, container) are n/a as pointers to the owner: `System` owns its parts. This is the reading of "handle" furthest from the accepted list.
- Two runs of `peri-container.sh` differ by up to about 1e-14, as the C++ sums over a map with addresses as keys. The script header says so.

## Reused, new, removed

- Reused: `archive::{Reader, Writer}`, `NeighborGrid`, `ContactMaterialNsc`, the glyph types of `rust/src/glyphs.rs`, `ChronoPsor`.
- New: `peridynamics/{attributes,container,checkpoint}.rs`, `Writer::page`, exports `peri_counts`, `peri_proximities`, `peri_remove_node`, `peri_surface_state`, `peri_info`, `peri_checkpoint`; JS `counts`, `proximities`, `removeNode`, `surfaces`, `checkpoint`, `clone`, `resumePeridynamics`.
- Removed: nothing.

## Defects for other lanes

None found.

## Last gate

All on `0c1156c5`, in a clean export of the commit.

| Gate | Result |
| --- | --- |
| 1 `cargo fmt --check` | pass |
| 2 `cargo doc` with `-D warnings` | pass |
| 3 `cargo clippy --all-targets` | pass |
| 4 `cargo test --locked --no-fail-fast` | pass: 6508 passed, 0 failed, 1 ignored, 1048 binaries. `wheeled_sync` and `vehicle_cosim_wheeled` pass here too |
| 5 wasm32 clippy | pass |
| 6 `package.sh --runtime`, `check-wasm.sh` | pass |
| 7 "Prepare standalone package" | pass in a fresh folder. An earlier run failed only because the output files of a former run were still in the folder (EEXIST) |
| 8 `check-portable.sh` | pass |
| `web/test.mjs`, `boundary_fuzz.mjs`, every `peri*.mjs`, native and Wasm checkpoint exchange | pass, 0 fuzz defects |

Mutations of the node removal, the horizon rule, the checkpoint and the paged writer fail a test, except one that is equivalent (`>=` for `>` in `Writer::page` only computes an unused checksum).
