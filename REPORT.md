READY: 83c47c0d

# Review of lane fea-ffrf (branch rust-fea-ffrf)

Base: main 575c0f98 at the start; main merged again before the last gate. The review read the diff
`git diff origin/main...HEAD` of the lane against the C++ in `src/chrono/fea/ChFfrf*`.

## Defects fixed (one commit each, test first, pushed)

| # | file:line (before the fix) | input | wrong result | right result | commit |
|---|---|---|---|---|---|
| 1 | `rust/src/ffrf/nastran.rs:331` (`read_output4`, sparse map without a bound) | OUTPUT4 file of 32 040 052 bytes (under the 32 MiB limit) holding one dense 2000 x 2000 `KGG` of nonzero doubles, loaded through `ffrf_nastran_load` | the load is refused (no MGG) only after 4 000 000 map entries are stored: Wasm memory grows from 32 MiB to 158 MiB in one call (above the 96 MiB bound) | at most `MAX_OP4_ENTRIES` = 2^19 nonzero entries are stored over all matrices (the dense translational K and M of the largest model of the reduction); the next one is refused with "OUTPUT4 file v.op4 has more than 524288 nonzero entries, above the limit of this port"; the same file stays at 49 MiB | 07515851 |
| 4 | `rust/src/wasm/ffrf/body.rs:155` (`ffrf_body_step`) and `createFfrfBody().step` | `ffrf_body_step(1e-3, NaN)`, `step(1e-3, { recoverySpeed: NaN })` | `(recovery >= 0.).then_some(recovery)` reads NaN as "no clamp"; the step runs and returns 1 | refused with "FFRF step recovery speed is NaN", body state unchanged (tested); the wrapper throws RangeError | 5c9ab52b |
| 2 | `rust/src/wasm/ffrf/body.rs:283` (`ffrf_history` kind 1) | repeated `ffrf_history(1, t)` on the beam body | each row appends to a text in memory without a bound: 100 000 rows take 40 MiB; a body with 85 modal coordinates passes 96 MiB in about 20 000 rows | `HistoryWriter::write_within` refuses a row that would pass `MAX_HISTORY_BYTES` (16 MiB) and keeps the text; tested natively at the exact byte limit and one byte below, and through Wasm until the refusal (memory under 96 MiB) | bc3a4d6f |
| 3 | `rust/src/torque_functors.rs:260` (`rapidjson_double`, outside this lane, no running lane owns the file) | `rapidjson_double(-0.34830635403496998)`; compiled torque functor 7 of `utils-torque-functors` | Rust shortest digits `-0.34830635403496996`; functor 7 text `1.25e22` / `0.000030000000000000004`; the old test kept the difference with `assert_ne!`; a nonfinite value panicked (`expect` on `{:e}` of inf/NaN) | RapidJSON Grisu2 digits `-0.34830635403496998`, `1.2499999999999999e22`, `0.000030000000000000005`; the function now calls `ffrf::dtoa::rapidjson_dtoa` (one Grisu2 implementation in the crate), every compiled text matches byte for byte (native and Wasm); nonfinite prints `null` | 1970f77e |

## Faults that no test caught (mutations; each line changed in a scratch copy, test run, file restored with cmp)

| mutation | test | before | action |
|---|---|---|---|
| `ffrf::scale_operator` drops the column factor | fea_ffrf_surface | killed | — |
| `measured_limit` with 5 digits instead of 6 | fea_ffrf_surface | SURVIVED | killed by fea_ffrf_rotation and fea_ffrf_reduction (re-run under the mutation); no action |
| Rayleigh damping alpha/beta swapped | fea_ffrf_reduction | killed | — |
| `factor_definite` pivot bound 64 n eps -> 0 | fea_ffrf_reduction | killed | — |
| `GROUP_TOLERANCE` 1e-6 -> 1e-3 (grouping of repeated eigenvalues) | fea_ffrf_reduction | SURVIVED | open: no fixture has two fixed-interface eigenvalues within 1e-3 relative; listed for the next lane |
| Nastran rotational roundoff bound, after the new test | fea_ffrf_nastran | killed (65a20d1e) | — |
| Nastran rotational column `c < 3` -> `c < 2` | fea_ffrf_nastran | killed | — |
| Nastran rotational roundoff bound 1e-12 -> 1e-3 | fea_ffrf_nastran | SURVIVED | new test `drops_only_roundoff_on_rotational_components` (1e-13 dropped, 1e-9 refused with the compiled message) |
| History elastic energy 0.5 -> 0.25 | fea_ffrf_body | killed | — |
| Stabilization clamp of `load_constraint_c` removed | fea_ffrf_body | SURVIVED | new test `clamps_the_constraint_stabilization`; killed after (8411c8b1) |
| `force_to_rest` keeps the angular velocity of the nodes | fea_ffrf_body | SURVIVED | new test `forces_the_body_to_rest`; killed after |
| `force_to_rest` keeps the accelerations | fea_ffrf_body | SURVIVED | same test; killed after |

## Tables regenerated with an own reference build

`/tmp/ref` (Release, shared Chrono_core, Eigen 3 of the image). All five generators (`fea-ffrf-surface`, `-reduction`,
`-nastran`, `-component`, `-body`) were run; all 17 output files (CSV, TXT, JSON, VTK, BDF, OP4, F06, history) are
byte for byte the committed files. Each of the five generators includes the `chrono/fea/ChFfrf*.h` headers and links
the shared Chrono_core of the build (checked by grep in each script); the body script was read in full, the other
four only at their headers and includes.

## Tolerances

- body evaluation 1e-12, measured 1.8e-13; body steps 1e-11, measured 4.55e-12 (dense saddle-point solve in place of
  ChSolverSparseLU). Both near the measured error.
- reduction 1e-12 relative, measured 1.33e-13.
- component 1e-13 relative, measured 1.25e-15: about 80 times the measured error. Not changed; listed.
- No tolerance was raised after a failure: `git log -p origin/main..HEAD -- rust/tests/fea_ffrf_*` shows each bound added once and never changed.

## Duplicates

- FINDING (open, question to the lead in QUESTION.md): `rust/src/ffrf/reduction.rs` `Reduction::reduce` (about lines
  760-860: static modes from the fixed-interface factor with one refinement step, fixed-interface eigenmodes, the
  projection of M and K) repeats the Craig-Bampton core of `rust/src/cms/reduction.rs`
  `CmsAssembly::reduce_with_modes` (lines 508-770). They follow two C++ classes (ChFfrfReduction, ChCmsAssembly) with
  different solvers (SimplicialLDLT and dense modes, against SparseQR/LU and Krylov-Schur), and each matches its own
  compiled class to 1e-13. The FFRF code reuses `crate::modal::modes` and `crate::dense::Cholesky`; it has no eigen
  solver of its own. Present decision: keep both. `rust/src/reduction.rs` named in the brief does not exist.
- `rust/src/ffrf/dtoa.rs` (Grisu2) and `torque_functors::rapidjson_double` (shortest digits): two printers of the
  same RapidJSON writer. Kept one (defect 3).
- `rust/src/ffrf/reduction.rs:335` `scale_operator(&Mat, ..)` repeats the scaling of `ffrf::scale_operator`
  (triplets) on a dense matrix. Small; not merged (the dense form avoids a round trip through triplets). Listed.
- `rust/src/ffrf/reduction.rs:299` `skew` wraps `ffrf::skew`: no duplicate.

## Memory at the limits (measured, one Wasm instance, one call)

- Bulk data of 8 MiB with 386 349 free-field GRID cards, F06 of 8 MiB with 44 326 grids, OUTPUT4 of 32 MiB with KGG at
  2^19 - 1 entries and a one-entry MGG (all three files parsed, refused at the grid-set check): 48 MiB -> 88 MiB.
  Under 96 MiB, with a margin of 8 MiB. Not turned into a test.
- Limits tested at the largest accepted size and one above: bulk data (native and Wasm), F06 (native, 83c47c0d),
  OUTPUT4 bytes (exactly 32 MiB read and 32 MiB + 1 refused, native), OUTPUT4 entries (native and Wasm), history
  (native exactly, Wasm until refusal), component document, surface and reduction sizes (the author's tests).

## Audit rows

Open rows of the lane headers: before the review 21 (ChFfrfBody.h 15, ChFfrfReduction.h 6), after 20 (ChFfrfBody.h 14,
ChFfrfReduction.h 6). Closed by the review: `IntStateGetIncrement()` (Body::state_get_increment,
createFfrfBody().stateGetIncrement, tests in fea_ffrf_body.rs and .mjs; 8f7dc426).

Rows that stay open, by folder (src/chrono/fea):
- ChFfrfReduction.h: Build(), BuildWithRotations(), Build() and the three gravity_shapes arguments: the mesh paths need
  a mesh input that gives the element K and M of ChElementTetraCorot_4 and ChElementBeamEuler from rust/src/fea and
  rust/src/beam into `Reduction::build_from_matrices`.
- ChFfrfBody.h: AddContactNodeCloud, GetTotalAABB, AddCollisionModelsToSystem, RemoveCollisionModelsFromSystem,
  SyncCollisionModels: wait for the FEA contact surfaces and collision models of a system.
- ChFfrfBody.h: SupportsCheckpoint, SaveInternalState, LoadInternalState: wait for the checkpoint of the private mesh.
- ChFfrfBody.h: the five timing fields (lookup, mapping, invariants, projection, tangent): portable with the caller
  clock of `crate::timer::Timer` as `cms` does; not done in this review.
- ChFfrfBody.h: IntLoadResidual_F_applied: the body has no load input; waits for loads of a system.

Sample of the "n/a" rows of the lane audits: the copy constructor and assignment (deleted in the C++) and 26 solver
hooks; each hook names the Rust item that does its work (Integrable methods of `Body`). All reasons valid.

Sample of 40 closed rows across all audits (random, seed 20261224): the Rust file and item, the JavaScript item and the
named test files exist for 38; the other 2 (ChFsiProblemSPH RegisterParticlePropertiesCallback, ChSystem copy
constructor) have a JavaScript cell "missing" and are counted open by check-parity, so no closed row failed this check.
The named tests were NOT mutated for these 40 rows (cost); only the rows of this lane were mutation-checked (above).

## C++ defects of the author's report, checked in the C++ text

- `ChFfrfReduction.cpp:103-106` and `:767`: `Positive(factor)` accepts a SimplicialLDLT whose pivots are all positive,
  so a singular Kii (three collinear xyz boundary nodes) passes or fails on the sign of a roundoff pivot. Confirmed in
  the text. The port refuses by a relative pivot test (the documented "singular or indefinite"). No `compiled_quirks`
  option: the compiled outcome depends on the roundoff of the sparse LDLT, which a dense factor cannot reproduce; on
  the fixture both refuse. The claim that a passing pivot ends at the rigid-motion check was not reproduced here.
- `ChFfrfNastranLoader.cpp:164`: three `Real(...)` calls as constructor arguments; the order of evaluation is
  unspecified, GCC evaluates right to left, so the message names field 5. Confirmed; the port follows the compiled
  message (fixture `bad_real`).
- `ChFfrfReduction.cpp:167`: `theta.norm() > CH_PI - 1e-6` is false for NaN, so NaN loads come out. Confirmed. The
  port refuses NaN (invalid input) with the chart-cut message; the header (`ChFfrfReduction.h:72`) documents only the
  chart cut, so this is a rejection of invalid input, not a documented behaviour; no quirk option.
- `ChFfrfComponentFile.cpp:289`: RapidJSON parse without encoding validation accepts invalid UTF-8. Not checked in the
  RapidJSON source in this review.

## Claims of the author that were wrong

- "Wasm limits, each tested at the largest accepted input and one above": the OUTPUT4 limit was tested only above, and
  one call at the limit used 158 MiB (defect 1). The history writer had no limit (defect 2).
- "Mutation checks ... make the replay fail in every case": the mutations of the author changed fixture numbers, not
  code; five code mutations survived (table above).
- "`rapidjson_double` ... defect for other lanes": true, but no running lane owns the file; fixed here (defect 3).

## Defects for other lanes

None found outside the files of this lane, except defect 3, fixed here.

## Not ported (one list)

ChFfrfReduction::Build and BuildWithRotations on a ChMesh with gravity_shapes; ChFfrfBody contact node cloud and
collision models, checkpoints, timing fields, applied loads; the body inside a `physics::System` with joints (it is a
standalone `Integrable` with its own dense solve).

## What was not read or run

- Not read line by line: `rust/src/ffrf/body.rs` outside Evaluate's map, the history writer, the Integrable state
  methods and force_to_rest; `rust/src/ffrf/reduction.rs` outside lines 295-420, the damping functions and a skim of
  `reduce`; `rust/src/ffrf/surface.rs`; the bulk data and F06 parsers of `rust/src/ffrf/nastran.rs`;
  `rust/src/ffrf/component.rs`; `rust/src/ffrf/dtoa.rs` (checked only through the byte-identical compiled texts);
  `rust/src/render/plugins.rs`; most of the `rust/web/chrono.mjs` diff; the test bodies apart from the parts quoted; the
  data tables (sampled).
- Mutations: 15 lines in all. Not mutated: SurfaceBuilder::build, Reduction::reduce, set_modal_damping, recover,
  write_vtk, BeamRecovery::recover and section, the component writer, Body::initialize, set_state,
  state_solve_correction, load_residual_f, state_get_increment, read_bulk_data, read_dof_table.
- `IntStateGetIncrement` is closed on a self-inverse test (against state_increment_x) with no compiled row; its Wasm test
  covers a translation only.
- The last clippy runs after 5c9ab52b and 83c47c0d finished in under a second (cached); the earlier full clippy passed.
- No message reached the lead: the session "Mothership" was not reachable from this session (SendMessage and
  send_message both found no such session). The question stands in QUESTION.md only.
- Not run: mutations of the named tests of the 40 sampled rows; a test of the `GROUP_TOLERANCE` grouping.
- Not run: the commands of "Prepare standalone package" after `node test.mjs` (integrators, platen, chamber, impactor,
  mesh-roller, consistency, density, shifting, periodic, fluid, crm-wheel, scm, mesh-contact, hertz, mesh-pair,
  rolling-mesh, y-up, side-ruts and the rest): none of their scripts uses a module of this lane.
- Not verified: the RapidJSON encoding claim (ChFfrfComponentFile.cpp:289) and the claim that a positive roundoff pivot
  of the collinear case ends at the rigid-motion check.
- The timing fields of ChFfrfBody were not ported (5 rows stay open).

## Gates

Run on 65a20d1e after `git fetch origin main && git merge origin/main` (07e43983, main fully merged; 65a20d1e adds one
test, run separately):

- `cargo fmt --check`: pass (exit 0).
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: pass.
- `cargo clippy --locked --all-targets -- -D warnings`: pass (also on 65a20d1e).
- `cargo test --locked --no-fail-fast` (whole suite, 07e43983): 1034 test results, 0 failed, exit 0. The two tests the
  author reported failing (`driveline_locks`, `wheeled_relocate`) pass after the merge of main; the two known tests of
  the lead notes (`wheeled_sync`, `vehicle_cosim_wheeled`) pass as well.
- `cargo test --locked --test fea_ffrf_nastran` on 65a20d1e: 6 passed.
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: pass (also on 65a20d1e).
- `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: both exit 0, in an exported copy of the tree
  (`git archive`) because `dist-runtime` is not ignored by git. The boundary fuzz lines "DEFECT trap/hang/memory" in
  that log are its self-test ("selftest: the trap, the hang and the memory growth were found").
- "Prepare standalone package": `sh rust/package.sh` and `node test.mjs chrono_rs.wasm` in `dist`: exit 0.
- `bash rust/check-portable.sh`: exit 0 ("Offline native and Wasm builds passed").
- `node rust/check-parity.mjs`: pass.
- Lane replays through Wasm in the package run: fea_ffrf_body 4.55e-12, fea_ffrf_component 1.25e-15 (70 MiB),
  fea_ffrf_nastran (49 MiB at the entry cap), fea_ffrf_reduction 1.33e-13, fea_ffrf_rotation 3.49e-16,
  fea_ffrf_surface (42 MiB at the limits); utils_torque_functors 0.

LEAD.md (branch lead-notes) was read before every push; it holds no order for this lane. No question was sent to the
lead; the question went to QUESTION.md. After 65a20d1e two commits were added (5c9ab52b, 83c47c0d): for them the lane
tests (fea_ffrf_body native and Wasm, fea_ffrf_nastran), both clippy runs, rustfmt and check-parity were run, not the
whole suite.
