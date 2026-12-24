# Review of the lane rust-collision-rest

Lane head at review start: `b1490f50` (16 commits). Review commits: `f99a3010` .. last push (see `git log`).

## Corrections to the brief

- The stated base `e695e234` is not an ancestor of the lane. The lane forked from `cd98e55d`. `e695e234` is a merge commit on `rust-core-rest` ("Merge the modal-rest head into rust-core-rest") and contains `origin/main` and `origin/port-chain` of that time. The diff `e695e234...HEAD` therefore equals the diff from `cd98e55d`, which is the lane.
- WORKSPACE 1 says "do not merge another branch", YOUR LANE says "merge the newest merge-queue line, then origin/main", and item 6 says merge again before the last push. I followed the lane-specific text: I merged `e695e234` (`f99a3010`, the merge-queue line the launch named as base; it holds main), and before the suite I merged `origin/main` again (`4718ed83`, 20 new commits: io-rest, peri-rest, core-system). Conflicts were only in generated count tables, the module list of `wasm.rs` (both modules kept), the `COUNT` set of `boundary_fuzz.mjs` (union) and the PARITY rows (the lane's collision row, the base line's physics row). `node rust/check-parity.mjs --write` regenerated the counts.
- The session's own development branch was `claude/review-collision-rest-v2ykwj`; the brief asked for `rust-collision-rest`. Pushes to `rust-collision-rest` were accepted. Nothing was pushed to the session branch.

## Defects fixed (failing test first, one commit each)

| # | file:line (before) | input | wrong result | right result | commit |
| --- | --- | --- | --- | --- | --- |
| 1 | rust/src/collision/convex_decomposition.rs:87 (`compute`), vhacd.rs `split` | torus case 4 and pallet case 7 of the fixture, then a second `ComputeConvexDecomposition`, or `Reset`, the same triangles and a third call | no way to get the compiled hulls: C++ keeps the merge queue (VHACD.h:7018 `Clean` never clears `m_hullPairQueue`), pallet: 468/540 corners instead of 492 | `set_compiled_quirks(true)` replays all six compiled later calls, error 0; default unchanged | `159cf365` |
| 2 | rust/src/collision/vhacd/hull.rs (no test) | brief item 1: two hull builders | no measurement | test `differs_from_surface_hull`: same 8-point cloud, same vertex set, different vertex order (the replay compares the V-HACD order bit for bit); point 5e-5 above a face: 9 vs 8 vertices; cap 6; 4097 points: general hull refuses | `f90ee95c` |
| 3 | rust/src/bspline.rs:236-239, README:1014, geometry-any.sh:122 | NURBS surface degree 2, u=0.3, v=0.7 | docs said "the derivatives C++ documents"; the mixed term is NOT the C++ text (ChBasisToolsNurbs.h:310-313 pairs N_u'N_v with dW/du). The reference types the same formula as Rust, so it proves nothing about it | finite-difference test of all five derivative rows (error < 1e-6; the C++ pairing gives 2.89); docs corrected | `ff9531de` |
| 4 | rust/src/geometry/any.rs:324, :378 | soup with triangle (0,0,0),(1,0,0),(0,1,0); box lengths 1,2,3 at (0.2,0.4,0.9) | only the documented results; no `compiled_quirks` though C++ contradicts its docs | `bounding_box_quirks(true)`: max = -DBL_MAX ×3, radius None (C++ inf); `evaluate_quirks(true)` = CSV value without the ×2; Wasm flag `any_geometry_set_compiled_quirks`, JS `{compiledQuirks}` | `64df34a4` |
| 5 | rust/src/collision/model.rs:99 | frame x=1e308 applied to a model with a shape at x=1e308 | returns true, stores x=inf; archive then fails | false, model unchanged | `b9c574d0` |
| 6 | rust/src/wasm/collision_model.rs:218 | same, through `collision_model_add_shapes` | shape budget charged for a refused call | budget released | `b9c574d0` |
| 7 | rust/web/chrono.mjs (setFamily, allow/disallowCollisionsWith, collidesWith, setFamilyGroup, setFamilyMask, shapeInstance) | `setFamily(0.5)`, `setFamily(2**32+3)`, `setFamilyGroup(2**32+1)`, `shapeInstance(2**32)` | family 0 / 3 / group 1 / shape 0 silently | RangeError; null for the index | `b9c574d0` |
| 8 | rust/src/wasm/collision_shape.rs:169 | connected triangle with NaN in the coordinates of an absent neighbor | accepted | refused, shape kept | `79df4621` |
| 9 | rust/src/wasm/collision_shape.rs:272 | 1024 different reports, then "backend 7" again | -1 | 0 (doc: repeated report gives 0) | `79df4621` |
| 10 | rust/src/wasm/collision_pair.rs:2, :126 | doc | "16 values" | 14 values | `db38ded9` |

## Mutation checks (a scratch change of one line, then restored)

- `self.stale_pairs = stale` made a no-op: `repeated_calls_match_cpp_with_compiled_quirks` fails (convex_decomposition.rs:140).
- Mixed NURBS term with the C++ pairing (`ru*wu + rv*wv`): `surface_derivatives_match_finite_differences` fails, error 2.89.
- Old `collision_shape.rs` with the new mjs: the NaN-slot assertion fails.
- Old `model.rs` with the new rejection test: `collision_model_rejects_without_change` fails (line 161).
- The author's own mutation list (type dimension, archive field name, cam weight, basis derivative, SetSize, merge order, heap ties, shrink reach) was not repeated.

## Faults that no test catches

- Fixes #6 (budget released on a refused `add_shapes`) and #9 (repeat report after the cap) were not seen failing on their own: #9's assertion follows the NaN-slot assertion that failed first, and #6 has no observable from JavaScript.
- Per-shape branch mutations of `shape.rs` were not run (budget).
- The memory bound of the V-HACD quirk at its limit (about 1024 parts merged to 1, then calls until -1) is not measured; only the block case (59.3 MiB over four calls) is.
- Bad input to the new exports (item 4) rests on the author's tests, my additions above and `boundary_fuzz.mjs` (rc 0); I did not write a 2^20-point case of my own.
- Two README claims are known false and not corrected: the default ChLineArc archive is not field for field (rotation e0 1 vs 0), and `Cam::empty` writes an archive that `Cam::from_archive` refuses.

- The Wasm refusal path of `convex_decomposition_compute` at more than 2^18 kept pairs (compiled quirks on) is not reached by a test: the block case leaves too few pairs per call. Memory stays bounded by that cap (4 calls: 59.25 MiB in all).
- The soup branch of the Wasm geometry quirk is not reachable: `createGeometry` cannot build a non-empty soup. The native test covers it.
- Per-shape mutations of `shape.rs` branches were not run by me (budget). The replay compares 46 compiled rows with error 0 and each row has distinct values, so a changed constant would show; a changed branch for an input not in the table would not.

## Tables regenerated with my reference build (/tmp/ref, same image)

All 11 tables of the lane are byte-identical to the committed ones: collision-pair, collision-info, collision-shapes, collision-model (.csv), geometry-any.csv, collision-archive.txt, geometry-archive.txt, mesh-viper-box.csv, convex-decomposition .csv/.chulls/.obj (with the committed generator). The extended generator keeps kinds 0-2 byte-identical and adds kinds 3-4.

## Generators

All seven compile the real C++ classes and link `libChrono_core`. One exception: the surface-basis derivative rows of geometry-any.sh are typed formulas on compiled curve tables, because the compiled `BasisEvaluateDeriv` of both surface classes reads out of bounds (ChBasisToolsBSpline.h:273, :310; ChBasisToolsNurbs.h:215, :270). Only `R` there is compiled. Fix #3 adds an independent check.

## C++ defects (each read in the C++ text by me)

- VHACD.h:7018-7044 `VHACDImpl::Clean` clears hulls, trees and vertices but not `m_hullPairQueue` (declared :6929), while `m_meshId` restarts at 0 (:7426). Input: fixture case 7 (pallet, 9 hulls), a second call: 492 corners instead of 468. Default: clean queue. `compiled_quirks`: kept queue. Tested.
- ChGeometry.cpp:56 `bbox.max = Vmin(bbox.max, this_bbox.max)`: a non-empty ChTriangleMeshSoup has max = -DBL_MAX. Default: true box. Quirk: compiled. Tested.
- ChBox.cpp:33 `Evaluate` uses `hlen*(u-0.5)`, half of the box that "Evaluate position in box volume" (ChBox.h:59) documents. Default: whole box. Quirk: compiled (pre-existing in `Cuboid`, now reachable through `AnyGeometry` and Wasm). Tested against the compiled table.
- ChBasisToolsNurbs.h:310-313: the mixed derivative pairs `N_u' N_v` with `dW/du` and `N_u N_v'` with `dW/dv`. The compiled value is undefined anyway (out-of-bounds reads above), so there is no compiled number to reproduce and no quirk; the port uses the quotient rule. Tested by finite differences.
- The author's list (GJK early exit cbtGjkPairDetector.cpp:870, ChCollisionModel.cpp:186 short family fields, ChCollisionShapeSegment.cpp:39 and ConnectedTriangle.cpp:65 dropped points, ChCollisionShape.cpp:27-44 enum mapper, ChProperty.h:77 SetSize, ChConvexDecomposition.h:150 hidden overload, uninitialized fields): I checked VHACD.h:7018 and the BasisEvaluateDeriv lines. I did not re-read the others.

## Defects found in the review and fixed in the second pass

Each fix has a test that failed before it. The C++ result comes from a generator where one exists. Defects 2 and 7 share one commit, and so do 4 and 6, because each pair changes the same function.

| # | file:line (before) | input | wrong result | right result | commit |
| --- | --- | --- | --- | --- | --- |
| 1 | rust/src/collision/archive.rs:525-530, :242 | C++ model whose second use of a sphere, a trimesh and a path is `{"_reference_ID":N}` (generator: new `model-shared` document) | None | 6 shapes; the references resolve to the objects read before; a dangling reference is refused | `4d092cfd` |
| 2 | rust/src/collision/shape.rs:339-354, geometry/any.rs arc reader | Arc2D shape with radius 0 or -1, own archive | refused | reads back, writes the same text | `3d856dff` |
| 3 | rust/src/collision/shape.rs:362-422 | `sphere(None, 0.)`, `cylinder(None, 1., 0.)` and the other solids with a zero size | None | zero sizes kept (new `sized` constructors), negative refused; archives round trip | `bf60fff2` |
| 3a | rust/src/collision/model.rs `add_cylinder` | coincident end points (follows from #3) | test expected a refusal | height 0 along X, as ChCollisionModel.cpp:171 does with ChLineSegment::GetFrame | `b8596384` |
| 4 | rust/src/cam.rs:31-65, :273 | archive of `Cam::empty(kind)` for all five kinds | refused | reads back equal, same text; evaluates to None as the empty cam | `045b32ca` |
| 5 | rust/src/geometry/any.rs:180, :484, line_path.rs:125-127 | default ChLineArc and default Arc2D shape (generator: new `arc-default` and `arc2d-empty` documents) | `"e0":1`; evaluate used the identity, the test multiplied by -1 | `"e0":0` field for field; evaluate maps p to -p as C++ (sign hack removed from core_line_pieces.rs and .mjs); `createLinePath` accepts rotation [0,0,0,0] | `44052e2f`, `3fd863b3`, `5de9fe58` |
| 6 | rust/src/cam.rs:275, :140 | cam3 archive with `"Rb": 1.90981`; `complexityU` -3; `set_complexity(0)` | refused; refused; false | stored Rb kept (C++ oscillating evaluation does not read Rb); complexity is an int (Rust, Wasm, JS) | `045b32ca` |
| 7 | rust/src/geometry/any.rs:657, :693 | segment, arc and empty path archived with `"closed": true` | refused | `AnyGeometry::Piece(Piece, bool)` and `Path(Option<LinePath>, bool)` keep the flag; read back and write the same text | `3d856dff` |
| 8 | rust/src/wasm/bspline.rs:68-91 | knots for 2x2 controls, call with count_u 3, then with the right counts | first call empties mesh_values, second returns 0 | input put back on refusal; second call returns 6 | `0f850081` |
| 9 | rust/src/collision/pair.rs:96-98 | p2 = 1e39 along X with normal ±X (generator: cases 8 and 9); ±1e308 with normal Y | refused | norm_dist +inf, -inf (compiled), NaN (0·inf) | `3823393e` |

Notes:
- #8: seen failing. With the restore line removed in a scratch build (separate target directory, source restored right after), geometry_any.mjs fails at line 199: the second call returns 0, expected 6.
- #4: the compiled default cams cannot be a reference. Every subclass default keeps type `TRANSLATING_INLINE` (ChLineCam.h:115) and writes uninitialized `Rr`, `b`, `d`, `beta0` (seen in one run: `6.95e-310`). The test is analytic: round trips of the five empty cams.
- #6: two existing assertions pinned behaviour that C++ does not have, and they were inverted: `from_archive(cam3 with 1.90982)` returning None, and `set_complexity(0)` returning false. Grounds: ChLineCam.cpp:83 and ChLine.h:56.
- #9: three existing assertions refused finite far-apart points (1e300). They were turned into acceptances, and check-parity allows `inf` only in columns 12 and 24 of pair cases 8 and 9.
- JavaScript: a zero-radius sphere, an Arc2D archive of radius 0, a closed segment archive, the default arc (`"e0":0`), an empty cam archive and `set({complexity: -3})` are asserted through the JS functions too (`ea68859a`). JS refused none of them. `createLinePath` needed its own fix for CSYSNULL (`5de9fe58`).
- Audit rows corrected (`312a9482`): AddCylinder (coincident points), ChLineArc radius (the archive keeps any radius), ChLineArc() (in JS, pass rotation [0,0,0,0] for CSYSNULL; the `createLinePath` default stays the identity).
- Still refused, where C++ reads the archive (same class of defect as #2 and #7, not fixed):
  - a Segment2D or Arc2D shape whose inner line has `"closed": true` (collision/archive.rs matches `A::Piece(_, false)`);
  - a Path2D shape whose path is empty and closed (the guard `path.is_some() || !closed`);
  - a segment or arc with `"closed": true` inside a ChLinePath (geometry/any.rs matches `Self::Piece(p, false)`);
  - an arc of radius 0 or less inside a ChLinePath, and in `createLinePath`, because `LinePath::new` checks each arc.
  Fixing these needs the flag stored in `ShapeGeometry::Segment2D`/`Arc2D`/`Path2D` and in the path elements.
- Regression found by the full suite and fixed (`b8fb188d`, format `2fd9c548`): zero sizes in the AnyGeometry reader (#3) let `RoundedBox::from_archive` accept a zero length (rounded_solids.rs:98). The typed readers of Cone, Ellipsoid, RoundedBox and RoundedCylinder now refuse dimensions that their `new` refuses. AnyGeometry and the collision shapes keep zero sizes.
- While I worked, the remote branch received merges of other lanes and a HACDv2 port. My push was rejected, so I merged it (`c1e65bc7`, no conflicts), with no rebase and no force push.
- API changes: `Cam::complexity() -> i32`, `Cam::set_complexity(i32)`, `AnyGeometry::complexity() -> Option<i64>`, the extra bool in `AnyGeometry::Piece`/`Path`, and the Wasm `cam_set` complexity is now i32. `Cam::evaluate` now refuses dimensions that `Cam::new` refuses, instead of testing `base_radius == 0`.

## Defects for other lanes

Copied from the author's report and not re-verified by me:
- multicore (rust/src/collision/system.rs:243): constant effective radius 0.1. ChNarrowphase.cpp:246, :299 read the default each pass.
- track-rest (rust/src/driveline/track/contact.rs:524): `Collision` duplicates `CollisionInfo`; constant 0.1 in drive.rs:217, double_pin.rs:26, single_pin.rs:281, :339, truss/smooth.rs:144.
- io-rest (rust/src/chrono_io/utils.rs:233): a second public type named `CollisionShape`.

## Open rows

- src/chrono/collision: 288 at the base → 27 at the lane head → 29 after my reopening of the two `SetDefaultSuggested*` setter rows of ChCollisionModel.h (16 in ChCollisionSystem.h, 11 in ChConvexDecomposition.h, 2 in ChCollisionModel.h; the setters wait for a settable default in `physics::System` or `Body`). src/chrono/geometry: 159 → 2 (ChGeometry.h `enum class ChAxis`, `Update`). My commits closed and reopened no row.
- ChConvexDecomposition.h (11): ChConvexDecompositionHACDv2 and its ten calls, open (not n/a): they wait for a port of src/chrono_thirdparty/HACDv2.
- ChCollisionSystem.h (16): `Type`, `BULLET`, `MULTICORE`, `GetType`, `IsInitialized`, `UnbindItem`, `Clear`, `Remove`, the two timers and `ResetTimers`, `SetNumThreads`, `VIS_MAX_MODES`, `ArchiveOut`, `ArchiveIn`, `SetSystem`: these wait for the removal of bodies and the collision-system state in `physics::System` (rust-core-system).
- ChGeometry.h (2): `ChAxis` (needs the easy-body axis choice), `Update` (empty in C++; needs a row with a reason or a no-op item).
- bullet folder (20 open of 74) belongs to the audit lane.

## n/a rows sampled

All 56 destructor rows, 6 back-end handle rows (ChCollisionModel `SyncPosition`, `HasImplementation`, `GetImplementation`, `RemoveImplementation`, `ChCollisionModelImpl`; ChCollisionSystemBullet `GetBulletCollisionWorld`), 4 hook rows (ChCollisionSystem `Initialize`, `BindAll` → `System::add_body`; `PreProcess`, `PostProcess` → `System::step`). Each names the replacing Rust item. I reopened none. HACDv2 rows are open (not n/a), as the brief requires.

## Claims of the author that were wrong

- "The reference uses the C++ formulas with the compiled curve tables" (README, generator, `surface_basis` doc): false for the mixed NURBS derivative (fix #3).
- "replays the compiled calls within 1e-14" for AnyGeometry box `evaluate`: the test multiplied the compiled value by 2 without a way to get the compiled value (fix #4).
- "Several of my own new Wasm exports ... each has a test at its limit": `collision_model_add_shapes` and `collision_shape_new` still accepted invalid input (fixes #6, #8).
- `collision_pair_state` "writes 16 values" (fix #10).
- Shared-pointer archives "read what C++ wrote" (fixed in the second pass, #1).
- The default arc archive is "field for field" (README:1024): no default arc was in the table, and the port wrote `"e0":1` (second pass #5).
- `Cam::empty`, `initialize` and the setters "follow the C++ default constructor and members" (README:1020): C++ keeps type TRANSLATING_INLINE for every class and leaves the dimensions uninitialized; the README now says so (second pass #4).

## Not ported

- ChConvexDecompositionHACDv2 (11 rows).
- ChCollisionSystem.h: the 16 rows above.
- ChGeometry.h `ChAxis`, `Update`.
- No Wasm way to build a non-empty triangle soup through `createGeometry`.
- `ChCollisionModel::SetDefaultSuggestedEnvelope` and `SetDefaultSuggestedMargin`: the rows named the constants `Body::NSC_ENVELOPE` and `Body::SAFE_MARGIN`; a constant is not a setter, so I reopened both (`819cc8f4`). src/chrono/collision now has 29 open rows (27 + 2).
- The fields of Barrel, Segment and ConnectedTriangle have Rust fields in the audit, but a `CollisionShape` gives no mutable access to its geometry after construction.

## What I did not read or run

- I did not read every line of `vhacd/{mesh,googol}.rs`, `geometry/archive.rs` or `collision/archive.rs` myself. Two subagents with fresh contexts read `collision/{shape,model,pair,info,archive}.rs` and `geometry/{any,archive}.rs`, `cam.rs` and the Wasm files line by line against the C++. I verified the findings I fixed and the C++ lines named above, and I list the rest as unverified where the table says so.
- `mesh_viper_box.rs` and the broadphase changes (`2af6695b`, `2e8d6ce7`) were not reviewed beyond the regenerated table.
- Per-shape branch mutations were not run.
- Gate results: see the section below.

## Gate results (on the tree after the merge of origin/main, `4718ed83`, plus the fixes)

- `cargo clippy --locked --all-targets -- -D warnings`: clean (last run after `79df4621`; the later commits change one doc line and generated tables).
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: clean.
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: clean (last run after `64df34a4`).
- `CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast`: exit 0. 908 test targets, 5670 passed, 0 failed, 1 ignored.
- Release Wasm build, then `node rust/tests/<name>.mjs`: collision_pair 0; collision_info 0; collision_shapes 0; collision_model 4.44e-16; convex_decomposition 0, block 59.3 MiB; geometry_any 1.0e-15; mesh_viper_box 2.2e-16; boundary_fuzz rc 0; `web/test.mjs` rc 0.
- `bash rust/check-portable.sh`: "Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports." rc 0.
- `node rust/check-parity.mjs`: passes. 12095 open, 2451 not applicable, 15638 closed.
- "Prepare standalone package" (all 201 lines, `sh -e`): every line ran to the end with its expected output, except the last, `cmp ../target/wasm.bin ../target/replay.bin`. `target/wasm.bin` comes from the earlier CI step "Verify native and WebAssembly checkpoint exchange" (rust.yml:78-81), which I had not run first. See the next line for the rerun.
- Rerun: `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime` ran to the end (the only `DEFECT` lines in its output are the planted trap, hang and memory growth of the fuzzer self-test, which reports "selftest: ... were found"). Then the checkpoint step (`checkpoint -- save`, `checkpoint.mjs`, `checkpoint -- verify`) and the last two package lines: `node resume.mjs ../target/replay.bin` and `cmp ../target/wasm.bin ../target/replay.bin` give identical files. `resume.mjs` refuses to overwrite an existing `replay.bin`, so a second local run of the package step needs that file removed first.
- The package and runtime steps left untracked output files (`*.bin`, `*.csv`, `*.vtk`, `dist/`, `dist-runtime/`) in the clone root; none were committed.
- After `819cc8f4`: rustfmt check, both clippy gates, `cargo doc` and `check-parity` pass on the pushed tree; `origin/main` had not moved again.
- Native errors seen with `--nocapture`: pair 0, info 0, shapes 0, model 4.44e-16, decomposition 0 (later calls 0, 4 of 6 differ from the first call), geometry-any 1.0e-15, mesh-viper-box 2.2e-16.
- Not run: the GPU job and the other CI jobs outside "Prepare standalone package" and the runtime/checkpoint steps.

## Gate results of the second pass (merged head `c1e65bc7`)

- Before the merge, at `312a9482` plus the regression fix: `CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast` ran 908 targets, 5673 passed, 1 failed (rounded_solids, fixed in `b8fb188d`, then rerun: pass), 1 ignored. All 802 Wasm replays in `rust/tests/*.mjs` ran with the release module. Every one returned 0 except checkpoint, grains and runtime, which need the arguments CI passes.
- On the merged tree `c1e65bc7`:
  - rustfmt check, both clippy gates (`--all-targets` and wasm32), and `check-parity` all pass. The audit counts are now 9571 open, 3028 not applicable and 18266 closed, which includes the other lanes.
  - Native tests of the changed areas pass: geometry_any, collision_shapes, collision_archive, collision_model, collision_pair, core_line_pieces, core_path, core_cam, rounded_solids, quadric_solids.
  - Release Wasm rebuilt: geometry_any 1.0e-15 (52 archives); collision_shapes 0; collision_model 4.44e-16; collision_pair 0 (10 cases); rounded_solids 4.4e-16; quadric_solids passes; core_line_pieces, core_path and core_cam pass; boundary_fuzz "0 defects".
  - The CI steps "checkpoint save, checkpoint.mjs, checkpoint verify, grains, grains.mjs" all return 0, run with the release module in place of `dist-runtime/`.
- Regenerated with /tmp/ref:
  - geometry-any.csv is byte-identical.
  - geometry-archive.txt and collision-archive.txt each gain one document (`arc-default`, `arc2d-empty`) and keep every other line.
  - collision-pair.csv keeps its 8 rows and gains 2.
- Not run in this pass: the full `cargo test` on the merged tree, `runtime.mjs` (it needs `dist-runtime/` from the package step), `check-portable.sh`, the package step and the GPU job.
