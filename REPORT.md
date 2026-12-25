READY 45b93582

# Lane physics-system

Branch `rust-physics-system`, last pushed commit `45b93582` (merged with origin/main in `7b75f171`).

## Classes ported

Each fixture comes from a generator under `src/tests/rust/` that compiles the real C++ class. Native and Wasm replays use the same CSV and the same tolerance, declared before the comparison.

| C++ | Rust / JS | Fixture | Samples | Tolerance | Largest error, native | Largest error, Wasm |
| --- | --- | --- | ---: | --- | ---: | ---: |
| ChBodyAuxRef frame setters (SetRot with a matrix, SetCoordsys, SetRotDt, SetAngVelLocal, SetCoordsysDt, SetPos, SetFrameCOMToAbs); ChBodyFrame operator= | `physics/body_frame.rs` `Body::set_coordsys`, `set_rotation_matrix`, `set_rot_dt`, `set_angular_velocity_local`, `set_coordsys_dt`, `set_moving_frame`, `assign_frame`; world methods of the same names | core-body-motion | 60 × 38 | 1e-14·(1+\|ref\|) | 4.4e-16 | within the tolerance (the replay asserts the same bound) |
| ChSystem::AddShaft, RemoveShaft, RemoveAllShafts, SearchShaft, GetShafts, shaft counts; ChShaftsGear and ChShaftBodyRotation stepped together with the bodies | `physics/shafts.rs` (the system owns an optional shaft train; one solve with the rigid step, joined to `coupled.rs`); `world.addShaft`... | core-system-shafts | 48 × 25 | 1e-12 absolute | 2.1e-14 | 2.11e-14 |
| ChMarker (motion laws, ImposeRelativeTransform, ImposeAbsoluteTransform, UpdatedExternalTime, GetAbsFrame, the search and remove methods) and ChForce (FORCE and TORQUE, BODY and WORLD frames, SetFrame, the seven modulations, Qf); ChBody AddMarker, AddForce, SearchMarker, SearchForce, RemoveMarker... | `physics/marker.rs` `Marker`, `physics/force.rs` `Force`, `System::add_marker`, `add_force`...; `world.addMarker`, `world.addForce`... | core-marker-force | 40 × 157 | 1e-12·max(1,\|ref\|) | 2.46e-14 | 2.46e-14 |
| ChBodyEasyClusterOfSpheres (mass, inertia, barycenter, sphere offsets) | `physics/body_easy.rs` `ClusterOfSpheres`; `clusterOfSpheres` | core-cluster-spheres | 5 × 28 | bit-exact | 0 | 0 |
| ChModalAnalysis, ChModalAnalysisUndamped, ChModalAnalysisDamped (frequency spans, GetNumRequestedModes, SetClipPositionCoords, LoadMatrices, Solve) | `modal_eigen/analysis.rs` `ModalAnalysis`; `createModalEigen(...).analysis` | replay of modal-krylov (17 request sets) | 17 sets | the declared bounds of modal_krylov | 2.48e-3 of the eigenvalue bound | same (modal_krylov.mjs) |
| ChPhysicsItem::GetCenter | `System::model_center`; `world.modelCenter` | collision_bounds (24 models) | 24 | existing | existing | existing |
| ChAssembly::ForceToRest | `System::force_to_rest_all`; `world.forceToRestAll` | core-system-shafts tests | — | exact | 0 | 0 |

The markers and forces replace the two copies in `rust/src/chrono_archive` (force.rs, marker.rs, auxref.rs now call the physics code).

## Audit counts

The 17 headers of the lane, counting rows that have a `missing` column and no n/a reason: 332 at the lane base `575c0f98`, now 103. ChForce, ChMarker, ChBody, ChObject, ChBodyFrame, ChBodyAuxRef, ChModalAnalysisUndamped and ChModalAnalysisDamped are at 0 open.

The checker (`node rust/check-parity.mjs --open src/chrono/physics`) now gives ChSystem 51, ChAssembly 22, ChBodyEasy 21, ChModalAnalysis 5, ChSystemNSC 3, ChSystemSMC 3, ChMassProperties 2, ChProximityContainer 2 and ChPhysicsItem 1 open, which is 110.

All audits, after the merge with origin/main: 5871 open, 3855 not applicable, 21139 closed (78.3 % of the applicable).

## C++ defects and quirks found

- `ChFrameMoving::SetRot` keeps q̇, so PointSpeedLocalToParent (src/chrono/core/ChFrameMoving.h:330) adds a spurious 2·dot(q,q̇)·R·p after the rotation changes. Input: core-body-motion rows after SetRot with a matrix.
- ChForce setters (SetMforce, SetDir, SetVpoint...) reach ChBody::Xforce only at the next ChBody::Update (src/chrono/physics/ChBody.cpp:556). The setters do not reset `is_updated`, so the step that follows uses the old load. Input: core-marker-force step 11 after SetMforce. The port models this as the opt-in `CompiledQuirks::cached_weight`.
- The ChMarker absolute acceleration uses the body acceleration of the previous step: EULER_IMPLICIT_LINEARIZED calls StateScatter (which updates the markers) before StateScatterAcceleration (src/chrono/timestepper/ChTimestepperImplicit.cpp:594-595). A fresh ChBody has q̈ = 0, which does not agree with its angular velocity. Input: core-marker-force, any step with a marker on a rotating body.
- ChMarker::UpdatedExternalTime keeps a finite-difference q̇ that is not tangent to q (src/chrono/physics/ChMarker.cpp, Qsub and the step). Its component along q adds 2·s·ω_body to the absolute angular acceleration. Input: core-marker-force step 21.
- ImposeRelativeTransform does not normalize the motion axis (src/chrono/physics/ChMarker.cpp:126), but UpdateTime does (:179).

## What remains

- AddMesh, RemoveMesh, RemoveAllMeshes, GetMeshes, SearchMesh and GetNumMeshes of ChSystem and ChAssembly. As LEAD.md says, a later lane joins the mesh solve with the bodies of `System`.
- ChAssembly and ChSystem: AddOtherPhysicsItem, Add, AddBatch, FlushBatch, Remove, the other-physics-item lists, Search, GetNumLinksActive (link_mask.rs belongs to physics-links), ShowHierarchy, RemoveRedundantConstraints, the step timers (GetTimer*, ResetTimers, GetRTF, SetRTF: wasm32-unknown-unknown has no clock), EnableSolverMatrixWrite, WriteOutput, CustomEndOfStep, SetMaterialCompositionStrategy, UnregisterCustomCollisionCallback and the JS side of the System copy.
- ChBodyEasy: 21 rows, the ArchiveOut and ArchiveIn constructors (the archive reader does not read ChBodyEasy* tags) and the ChBodyEasyMesh JS and test rows.
- ChModalAnalysis: the three timers, VerboseGuard and m_verbose.
- ChSystemNSC and ChSystemSMC archive rows; SetContactStiff and IsContactStiff; ChMassProperties default constructor; ChProximityContainer archive rows; the ChPhysicsItem constructor.

## Reused, removed and new

- Reused: `coupled.rs` and the shaft train for the shaft solve (no third solver); `modal_eigen` KrylovSchurSolver for the modal analysis; `System::stiffness/damping/mass/constraint_jacobian_matrix` for LoadMatrices; `loads::Modulation` for the marker and force laws; `Body::from_local_inertia` for the cluster.
- Removed: the separate force and marker evaluation of `rust/src/chrono_archive` (force.rs, marker.rs, auxref.rs now call `physics::force` and `physics::marker`).
- New: `physics/force.rs`, `physics/marker.rs`, `physics/body_easy.rs`, `physics/shafts.rs`, `physics/body_frame.rs`, `modal_eigen/analysis.rs`, the Wasm files `wasm/assembly/markers_forces.rs`, `system_shafts.rs` and `body_easy.rs`, four fixtures with their generators, and the tests core_object_info.rs and modal_analysis.rs/.mjs.
- Fixed in this lane: the Wasm test body_reference.mjs expected kind 2 to be refused; kind 2 is GetFrameCOMToRef since the frame setters were ported.

## Gates (last gate, after merging origin/main)

1. `git merge origin/main`: two conflicts, both in generated counts (PARITY.md, audits/README.md), regenerated with check-parity --write. The physics-contact lines of physics.rs are kept.
2. cargo fmt --check, cargo doc -D warnings, clippy all-targets: clean.
3. `cargo test --locked --no-fail-fast`: 6454 passed, 0 failed (wheeled_sync and vehicle_cosim_wheeled passed too).
4. wasm32 clippy: clean.
5. `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: body_reference.mjs failed (fixed in 45b93582); after the fix, body_reference.mjs and every later suite of check-wasm pass. boundary_fuzz: 0 defects (its self-test finds the three planted defects).
6. The "Prepare standalone package" commands of rust.yml, with the outputs written outside the clone: passed (every node script and its native verifier, ending with the checkpoint replay cmp).
7. check-portable.sh: passed ("Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports").
