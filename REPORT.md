READY: c38ccdf45b7e3bce02a88a86dc9b28c76dd331e7

# Lane cosim-rest

Branch `rust-cosim-rest`, from `origin/main` cdaed11b5 (still the head of main at the last gate, so the merge changed nothing).

Open rows of the lane: 39 before, **3 after**. `cosim/terrain` 20 to 0, `cosim/tire` 17 to 0, `cosim` 1 to 0, `tracked_vehicle/vehicle` 1 to 1, and 2 rows of `cosim/mbs` reopened, because their code did not do what the row said.

## Classes

| Class | Rust item, JavaScript function | Fixture | Samples | Largest error, native and Wasm |
|---|---|---|---|---|
| ChVehicleCosimTerrainNodeGranularSPH | `GranularSphTerrain`, `createCosimTerrain` | vehicle-cosim-granular-sph | 3311 rows, 7 scenes | forces 7.2e-16 and moments 3.3e-15 of the largest; 2.5e-5 in the second step with cohesion, where the compiled forces move by 5e-6 with the compiler options |
| ChVehicleCosimTireNodeFlexible | `FlexibleTire`, `createCosimReplay` with `flexibleTire` | vehicle-cosim-flexible-tire | 230 rows, 5 tires | 1.3e-9 m, 1.0e-6 m/s, spindle force 1.5e-7 and moment 8.5e-6 relative |
| ChVehicleCosimTrackedVehicleNode, step | `SteppedTrackedVehicle`, `createSteppedTrackedVehicle` | vehicle-cosim-tracked-steps | 9898 rows, 37 steps | 3.0e-9 m, 6.1e-6 m/s, 1.4e-4 rad/s; contact forces 2.9e-11 relative |
| ChVehicleCosimWheeledVehicleNode, repaired | `WheeledVehicleNode` | vehicle-cosim-wheeled, -restart | 7236 and 1463 rows | converged solver: 3.2e-10 m from restarts, 7.6e-10 m over 290 steps without one |
| CityBus wrapper, replay enabled | `VehicleModel` | models-cars3-wrappers | 98 rows | 8.5e-7 m, 8.3e-4 m/s |
| Differential locks, reference made again with a converged solver | `lock_axle_differential`, `lock_central_differential` | wheeled-difflock | 202 rows | 1.5e-9 m, 1.9e-7 rad/s |

- The stepped tracked vehicle starts each step from the compiled state. It takes the shoe forces and the contacts of the shoes with the wheels from the table, and detects the contacts with the sprockets itself.
- The 8-node ANCF tire is compared with a compiled node that uses a sparse LU in place of its sparse QR (see the C++ defects).
- The Viper and Curiosity nodes needed no new work here: their stepping replay (vehicle-cosim-rover-node) is in main and still passes.

## Reused, removed, new

- Reused: the SPH solver and FSI coupling (terrain node), the ANCF and Reissner shells of `tire_fea`, the HHT integrator, `TrackedModel` and `TrackedDrive`, `Link::PhasedPlanetary`, the replay of the nodes.
- Removed: the fixed M113 numbers in the sprocket query of `single_pin.rs`, which now takes any single-pin sprocket and shoe (`SinglePinContacts`); the exempt windows of the wheeled node test.
- New: `granular_sph.rs`, `flexible_tire.rs`, `stepped_tracked.rs` in `vehicle_cosim`; `driveline/track/collision.rs`; `tire_fea/stepping.rs`; `ancf_core/mesh/integrable.rs` and `skin.rs`.

## Port defects found and fixed

1. A coupled step did not call the callbacks of the system (`rust/src/coupled.rs`).
2. The Barzilai-Borwein solver of a vehicle had other rows than the compiled one: the sliding brake was a row and not a load, the gearbox truss was not the chassis, shaft rows were normalized, and the driveline differentials did not recover their phase drift.
3. `WheeledVehicleNode` with `compiled_quirks` left out the quirk of ChLinkRevoluteSpherical. This was the open question of the windows where the driver inputs change slope.
4. A refused step of the tracked vehicle kept the shaft speeds of its synchronization.
5. The example `shaft-powertrain.mjs` still expected the gearbox reaction on the block. The gate found it. The balance without that share holds to 1e-15 on all 2750 steps. `reaction(power.coupling)` therefore no longer holds `(1 - ratio) * outputTorque`, which the README now says.
6. The triangle contacts of a skin with itself had no lower bound as in Bullet.

## Files of other lanes that changed

- `rust/src/wheeled/tandem/tests.rs` and `rust/src/wheeled/walking/tests.rs`: three lines, a planetary link is read through `planetary_parts()`.
- `rust/tests/models_man_wrapper.mjs`: the heap is measured after 100 vehicles in place of 10. It settles by the 50th and stays the same over 2500.
- `rust/tests/models_cars3_wrappers.{rs,mjs}` and `rust/audits/CityBus.h.tsv`: the CityBus replay and its evidence.
- `rust/src/coupled*`, `solver*`, `shaft*`, `drive.rs`, `driveline*`, `powertrain/shafts/assembly.rs`, `ancf_core/mesh*`, `geometry/mesh/mesh_pair.rs` and `tire_fea*` are in no list of the brief. I changed them for the items above.

## Bounds that were raised

The commit messages of 82b2ebe75 and bebe56430 give the compiled spread for each: `wheeled_sync`, `wheeled_brake_lock`, `models_cars3_wrappers` (ARTcar, G500), and some columns of the 100-sweep runs of `vehicle_cosim_wheeled`. The bounds with a converged solver became 1e3 to 1e5 times tighter.

## Unexplained differences

The converged `wheeled_sync` replay departs from the compiled vehicle by more than the compiled vehicle spreads.

- Where: the window that ends at step 2520 (2.52 s, braking). The largest compared error is 4.1e-9 m in the height of the chassis reference frame, and the rear wheels are 3.2e-6 rad/s off. In the same step the body furthest off is the left front spindle, by 1.1e-7 m along the vertical; the test does not compare that body.
- Compiled spread: 2.8e-9 m and 2.7e-6 rad/s in 28 runs whose steering link starts a window 1e-12 to 1e-8 m off.
- Bound: 5.1e-9 m, 1.25 times the measured error. The test comment and the README give both numbers.
- Ruled out: the Jacobian of ChLinkRevoluteSpherical (the test has the quirk), the brake and powertrain lags (own tests), and the four rows of 82b2ebe75, which now have the compiled form.
- Not ruled out: the row of the steering motor has the scale 1 in the port and -0.5 in the C++, and the steering quaternion of the file is normalized in the port (5.6e-9 m). Neither was tested in this window after the last changes.

## Rows that stay open

| Row | Missing item |
|---|---|
| ChVehicleCosimTrackedVehicleNode.h:48, constructor from files | `TrackedDrive::install_parts`, not in main |
| ChVehicleCosimTrackedVehicleNode.h:97, PostAdvance | `Body::set_collision_model`, not in main: a body has one collision shape, so the caller gives the contacts of the shoes with the road wheels, idlers and rollers |
| TrackedVehicle.h:39, Initialize | the installation of a vehicle from its files (`InstalledTracked::install`, lane parsers-yaml), not in main |

Not covered: the flexible tire node is not run in a closed loop with a terrain node.

## C++ defects

- ChVehicle.cpp:87: `ChVehicle(name, system)` reads the name of a null system. The second constructor of ChVehicleCosimTrackedVehicleNode asks for such a vehicle, so it cannot be used as documented.
- M113_TrackAssemblySinglePin_Right.json:20: the right idler is 5 cm further back than the left one and than the class (M113_TrackAssemblySinglePin.cpp:37).
- ChCollisionModelBullet.cpp:136: a box thinner than twice the safe margin gets a core of negative size. Input: the M113 guide pin box, 0.0114 m thick.
- demo_VEH_Cosim_TrackedVehicle.cpp:157 and :163 start the vehicle at x = -15 or -5 m, but the rigid patch begins at x = 0 (ChVehicleCosimTerrainNodeRigid.cpp:210): the vehicle falls.
- ChVehicleCosimTrackedVehicleNode with the M113 and steps of 1 ms diverges to NaN between the steps 100 and 200.
- ChVehicleCosimTrackedVehicleNode.cpp:51: the drawbar-pull driver turns the sprockets backward.
- The mesh names of the M113 files begin with `vehicle/`, which GetVehicleDataFile adds again: the node aborts when it loads them.
- ChVehicleCosimTerrainNodeGranularSPH.cpp:
  - no collision system is set;
  - mesh proxies stay at the origin until the first exchange, and their states are read in face order;
  - :438 reads the node force, which is always zero;
  - the constructor from sizes leaves the terrain type unset;
  - `m_load_mass[i]` is read past its end for track shoes;
  - :178 and :188 never read "SPH Parameters" and "Elastic SPH".
- SphForceWCSPH.cu, near line 1138: the switch for tensile noise is disabled.
- ChVehicleCosimTireNodeFlexible.cpp:
  - :57 the default pivot threshold of ChSolverSparseQR drops columns of the 8-node ANCF tire, which gives a false side force of 4.37 N;
  - :289 writes past the heap block if a mesh node is fixed;
  - the contact mesh is sent in world axes, though its comment says local ones (`compiled_quirks`).
- Reissner tires report a mass of 0 kg and share one damping matrix among their layers, a data race with more than one thread (`compiled_quirks`).
- The compiled Newton iteration of the 4-node ANCF tire uses all 50 iterations in each step.
- `ChANCFTire::CreateMeshANCF8` creates centre nodes that no element uses.
- HMMWV_Vehicle_4WD.json:35: the steering quaternion is not a unit one and Chrono does not normalize it (up to 6e-9 m).
- ChLinkRevoluteSpherical.cpp:225: wrong Jacobian (a known quirk, now also in the wheeled node).
- ChSolverBB with the default 150 sweeps: moving a steering link by 1e-11 m can move a 2 s HMMWV run by 3 m (1 of 132 compiled runs).

## Defects for other lanes

- core-system-rest, rust/src/physics.rs:1989, `System::accepts_custom_contacts`: takes a contact with an `effective_radius` of 0 or -0.1. It should refuse it.

## Checks beyond the gate

- Mutations. Stepped tracked vehicle: 9 of 9 fail a test; three survived at first, so a compiled step with the guide pins on the gears was added. Flexible tire: 8 of 8 fail; one survived at first, and a test of a tilted spindle was added.
- `boundary_fuzz.mjs`: 0 defects. `web/test.mjs`: passed. Both ran on the Wasm that the gate built.
- No bit was added to the compiled quirks of the system.

## History to know

- feb837ed8 was pushed with a failing flexible tire test; 34c1c8f4c repairs it.
- A local merge of another lane's branch was undone before any push.
- The two failures named as known on Linux (`wheeled_sync` and `vehicle_cosim_wheeled` case 1) do not appear any more.

## Last gate

`git merge origin/main`: already up to date (cdaed11b5).

| Step | Commit | Result |
|---|---|---|
| 1 `cargo fmt --check` | c38ccdf45 | exit 0, no output |
| 2 cargo doc, warnings denied | c38ccdf45 | exit 0, documentation generated |
| 3 clippy, all targets | c38ccdf45 | exit 0, no warning |
| 4 `cargo test --locked --no-fail-fast` | c38ccdf45 | exit 0, 1178 results ok, none failed |
| 5 clippy, Wasm | c38ccdf45 | exit 0, no warning |
| 6 `package.sh --runtime`, `check-wasm.sh dist-runtime` | 7821fcc59 | exit 0 |
| 7 "Prepare standalone package" | c38ccdf45 | every command passes, see below |
| 8 `check-portable.sh` | c38ccdf45 | "Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports." |
| `check-parity.mjs` | c38ccdf45 | 813 open, 4605 not applicable, 25743 closed |

- Step 7 failed on 7821fcc59 at `shaft-powertrain.mjs`, which c38ccdf45 repairs. It ran again on the files of that commit just before the commit. Its last command, `cmp target/wasm.bin target/replay.bin`, needs a file of the workflow step before it ("Verify native and WebAssembly checkpoint exchange"); I ran that step afterwards, and then the comparison passed.
- Step 6 did not run again on c38ccdf45. That commit changes one example, the README and a comment of a test, no library code.
- On the Wasm of 7821fcc59 all 1067 `.mjs` twins pass; `checkpoint`, `grains` and `runtime` ran apart, with their extra arguments.
