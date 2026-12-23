# Lane fsi-rest: report

Branch `rust-fsi-rest`, from `port-chain`. Last commit: 6c198522 (merge of the review commits), with 12b50e68 "Run the Holmes boundary of the SPH step" as the last commit of the lane itself.

## Commits

| Commit | Step | Subject |
| --- | --- | --- |
| b7eaf147 | 1 | Replay lateral flow across periodic sides of the SPH step |
| 30f37d91 | 1 | Hold one SPH system per Wasm instance |
| bdfdd502 | 1 | Bound the work of one implicit SPH step |
| c1ba1080 | 2 | Port the FEA marker kernels of SphBceManager |
| 750c50b6 | 9 | Return the absolute Krylov residual |
| 94fb6157 | 6 | Port gravity, frame acceleration and timers of ChFsiSystem |
| 5a98061b | 6 | Time the FSI phases as ChFsiSystem does and pin its stale gravity |
| c563fa13 | 3 | Run the active domains of the SPH step |
| 254714d4 | 7 | Port Advance, RegisterVehicle and the queries of CRMTerrain |
| 6ac8ea3c | 3 | Take the variable time step of the SPH step |
| 12b50e68 | 3 | Run the Holmes boundary of the SPH step |

A review of the lane runs on the same branch (commits ee115c96 to 5c0685df). It closed these items of the first report: the YAML reader and `use_variable_time_step` (a08c6c44), the absolute tolerance and `SetVerbose` of SphLinearSolver (da70c72d), the stale gravity as a compiled quirk, the MBD callback in JavaScript and `SetStepSizeCFD` (819049c0), and the timers in Wasm (08cb7504). The Holmes commit landed after the review read the lane, so it has had no review.

## Ported, with fixtures

| C++ | Fixture | Rows | Largest error, native | Largest error, Wasm |
| --- | --- | ---: | --- | --- |
| ChFsiFluidSystemSPH step, periodic sides with lateral flow (case 16) | sph-run.csv | 2512 | within the declared 1e-11 relative | 7.3e-13 relative |
| SphBceManager.cu: CalcNodeDir1D_D/2D_D, UpdateMeshMarker1D/2DState_D, CalcFeaMesh1D/2DBceAcceleration_D, CalcMeshForces_D, UpdateSegmentNormals1D_D | sph-fea-markers.csv | 19662 | 0 (bit for bit) | 0 (bit for bit) |
| SphLinearSolver::GetResidual (absolute) | krylov tests, residual against the norm of b - Ax | n/a | asserted | asserted |
| ChFsiSystem: SetGravitationalAcceleration, SetFrameAcceleration / ApplyFrameAcceleration, RegisterMBDCallback, SetVerbose, timers, RTF, MBD ratio | fsi-coupling.csv (cases 6, 7, 8) | 378 | 4.7e-12 | 4.7e-12 (336 rows; case 8 is native only) |
| ChFsiFluidSystemSPH active domains (UpdateActivityD, TransformAABB, extended list), SetActiveDomain, SetActiveDomainBody, SetFreeFlowDuration | sph-run.csv case 17 | 11797 | within the declared 1e-11 relative | 6.9e-13 relative |
| SphFluidDynamics::computeTimeStep / GetCurrentStepSize, AdvanceCFD with the variable step | sph-run.csv rows 20 | 60 | within 1e-11 relative | within 1e-11 relative |
| ChFsiFluidSystemSPH::SetBoundaryType, CfdApplyBC and CrmApplyBC with BoundaryMethod::HOLMES | sph-run.csv cases 20 to 23 | 5164 | 8.7e-18 | within the declared 1e-11 |
| CRMTerrain: Advance, RegisterVehicle, SetActiveDomain, SetFreeFlowDuration, GetHeight, GetPoint, GetNormal, GetCoefficientFriction | closed-form test on the case-6 patch (no new fixture) | n/a | exact | exact (terrainQuery) |

The Wasm limits are tested at the largest accepted input and one above it:
- FEA markers: 2^17 markers accepted (46 MiB); 2^17 + 1 refused.
- Implicit work: max_iter 1000 accepted on a 24^3 box; 2000 refused.
- One SPH system per instance: RUN and FSI together peak at 68–74 MiB.

Each replay was shown to fail under mutation:
- Native: frame-acceleration sign; sleepers moving; rotation sign of TransformAABB; free-flow `>=`; envelope factor (killed through the extended-box check); fluid-only time-step filter; tree-to-sequential sum; z-offset sign; the a1d factor; the D = p1 + p0 branch.
- Wasm: sineFrame argument order; active-box size; 11 chrono.mjs mutants of step 1.

## C++ defects

1. In `ChFsiSystem`, the frame acceleration's gravity reaches the multibody system one sub-step late. `ApplyFrameAcceleration` sets the gravity of the ChSystem, but `ChBody::UpdateForces` caches `Xforce = G m` at the last `ChSystem::Update`. That update ends each `DoStepDynamics`, so the first multibody sub-step of every coupling step after the first still uses the previous gravity.
   - Cases 6 and 7 of fsi-coupling call `ChSystem::Update` before the multibody phase, so they measure the intended coupling. The generator changes only the harness; no C++ is edited.
   - Case 8 keeps the untouched C++ path (CONCURRENT, sub-steps of 3e-4 s). It is replayed natively through a callback that hands the first sub-step the previous gravity, and the port's own path fails it as expected.
2. `IntegrationScheme::VERLET` is offered by the enumeration and the YAML reader, but `SphFluidDynamics::DoStepDynamics` (SphFluidDynamics.cu:125) has no case for it: the fluid never moves. The port refuses it.
3. `BCType::INLET_OUTLET` does nothing: the launch of `ApplyInletBoundaryX_D` is commented out (SphFluidDynamics.cu:1010) and nothing sets `V_in` or `x_in`. The kernel is ported in `sph::dynamics`; the step refuses the setting.
4. A defect in our own generator, fixed: the sph-run.sh driver never set `paramsD.cMin`/`cMax`, so the periodic kernels shifted by zero and the reference never wrapped. Cases 0–13 and 15 are byte-identical after the fix.

## Step 8 (data/yaml/fsi runs)

- dam_break: the fluid file builds (26466 markers). The multibody builder refuses the ground box: "contact 'ground': the box must be centered and aligned" (location [0, 0, -0.1]).
- baffle_flow: the baffles are off-center boxes ("contact 'baffle1'").
- cylinder_drop: needs a CYLINDER collision shape ("only one centered sphere or box shape is supported").
- The fluid files of baffle_flow and cylinder_drop exceed the 2^15-marker Wasm limit at their own spacing.
- Branch `rust-core-system` (4ae82e05) still allows one centered sphere, cuboid or capsule per `physics::Body`, and `mbs_yaml/build.rs:462-488` is unchanged. Missing there: a shape frame (offset and rotation), several shapes per body, and a cylinder collision shape.

## For lane cosim5: CRMTerrain names

- `CrmTerrain::advance(&self, &mut fsi::FsiSystem, &mut physics::System, step) -> Result<(), fsi::Error>`
- `CrmTerrain::register_vehicle(&self, &mut fsi::FsiSystem, Rc<fsi::MbdAdvance>)`
- `CrmTerrain::set_active_domain(&self, &mut sph::run::System, box_dim: Vec3, free_flow_duration: f64) -> bool`
- `CrmTerrain::synchronize_system(&mut self, &mut sph::run::System, body_x: f64) -> bool` (existing)
- `CrmTerrain::height(&self, Vec3) -> f64`
- `CrmTerrain::point(&self, Vec3) -> Vec3`
- `CrmTerrain::normal(&self, Vec3) -> Vec3`
- `CrmTerrain::coefficient_friction(&self, Vec3) -> f32`

All are implemented. In JS: `createSphRun(...).terrainQuery`, `setActiveDomain`, `setActiveDomainBody`, `setFreeFlowDuration`, `timeStep`.

## What remains

- Step 3: active domains for FEA nodes, the implicit step, and a proximity search that skips steps (all refused). VERLET and the inlet have no compiled behaviour to port (see C++ defects).
- Step 2: `AddFeaMesh1D/2D` of ChFsiInterface; FEA meshes are not coupled in `FsiSystem`.
- Step 4: ChFsiProblemWavetank / ConstructWaveTank, ProcessBodyMesh, ProcessFeaMesh. Not started.
- Step 5: not started. About 50 references to `fluid::Fluid` remain in 11 files (the fluid, points, shell and sph_run Wasm exports and six fluid_* replays), and `fsi::Coupling` is still in place. A half-finished deletion would leave the branch worse.
- Step 6: the ChFsiInterface.h rows were not revisited.

## Reused, removed, written new

- Reused: `sph::dynamics` (activity kernels), `sph::grid` (search over an active list), `functions::sine`, `timer::Timer`, the sph-host.sh cut-out machinery, `CrmTerrain::moving_patch` and `system`.
- Removed: nothing (step 5 not started).
- Written new:
  - `sph::fea` and `wasm/sph_fea.rs`;
  - the generator `src/tests/rust/sph-fea-markers.sh`;
  - in `fsi.rs`: `FrameAcceleration`, `MbdAdvance` and `Timers`;
  - in `run.rs`: active domains, the variable time step and `transform_aabb`;
  - the CRMTerrain methods;
  - `Config::boundary_method`, `System::set_boundary_method`, the export `sph_run_boundary_method` and `boundaryMethod` of `createSphRun`;
  - the Wasm exports `sph_fsi_gravity/frame`, `fsi_spring_gravity/frame`, `sph_run_active_domain*`, `sph_run_free_flow_duration`, `sph_run_terrain_query`, `sph_run_time_step`.

Open declaration-audit rows, before and after:

| Audit | Before | After |
| --- | --- | --- |
| SphBceManager.cu | 10/10/10 | 0/0/0 |
| SphLinearSolver.h | 1/8/1 | 1/1/1 |
| BiCGStab, GMRES | 0/3/0 each | 0/0/0 |
| ChFsiSystem.h | 27/44/27 | 8/33/8 |
| ChFsiSystemSPH.h | 7/8/6 | 5/8/5 |
| CRMTerrain.h | 6/6/6 | 0/2/0 |

## Defects for other lanes

- core-system: `physics::Body` needs a shape frame, several shapes per body and a cylinder collision shape for dam_break, baffle_flow and cylinder_drop (step 8 above).
- fea-step3: this lane edited `rust/src/linear/krylov.rs` (the `KrylovSolution::residual` field), `rust/src/wasm/linear.rs` and `rust/tests/krylov.rs/.mjs` for step 9.
- The SPH Wasm module now holds one system per instance (RUN or FSI). A successful create of one clears the other.

## Gates

For the Holmes commit, all passed: clippy (native and wasm32), cargo doc, fmt, check-parity, the native tests sph_run (25), fsi_coupling (11), sph_problem (10), sph_boundary (2) and the sph library tests (99), and in Wasm sph_run (63879 checks), sph_yaml, sph_boundary, fsi_coupling, web/test.mjs and boundary_fuzz (0 defects). The Wasm checks ran before the merge 6c198522, which changes only tests and audits. check-portable.sh ran on the merged head and passed.

Holmes mutants: the Adami method in place of Holmes, no 0.5 clamp, always the clamp, no prescribed velocity and a wrong velocity without fluid neighbors all fail the replay. A changed `depth < 0` branch passes it: that branch is unreachable, since the sum over all neighbors is never below the sum over those of the same kind.

For the commits up to 6ac8ea3c:


Run before the last push:
- `cargo clippy --locked --all-targets -- -D warnings`
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`
- `cargo fmt --check`
- the lane's native tests: sph_run (22), fsi_coupling (10), sph_problem (10), sph_fea_markers, krylov, crm_terrain, lib fsi, sph::fea and sph::isph
- the Wasm release build
- the node tests sph_run, sph_fea_markers, krylov, fsi_coupling and sph_yaml
- `node rust/web/test.mjs WASM` (passed)
- `node rust/tests/boundary_fuzz.mjs WASM` (0 defects)
- `node rust/check-parity.mjs`
- `bash rust/check-portable.sh` (offline native and Wasm builds passed)

Not run: the full native `cargo test` of every crate test (only the lane's tests), and `cargo test --release`.
