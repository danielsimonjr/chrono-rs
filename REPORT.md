# Review of the lane fea-elements

Branch `rust-fea-elements`. Lane commits 08425b92 and earlier (author), review commits on top. The lane base
996c31b0 (port-chain) was merged in at 71a6ff98 (only the generated count tables of `rust/PARITY.md` and
`rust/audits/README.md` conflicted; recomputed with `check-parity.mjs --write`).

## Reference build

Chrono_core Release, shared, built in `/tmp/ref` with the flags of the brief (`libeigen3-dev` needed an
`apt-get update` first). All 15 committed tables of the lane regenerate byte for byte from this build:
`fea-continuum.csv`, `fea-continuum-{0,1,2}.json`, `fea-kirchhoff.csv`, `fea-shell-bst.csv`, `fea-nodes.csv`,
`fea-nodes-{0..5}.json`, `fea-node-rot.csv`, `fea-node-rot.json`. Every generator includes the real header
(`chrono/fea/ChNodeFEA*.h`, `ChMaterialShellKirchhoff.h`, `ChElementShellBST.h`, `ChContinuumMaterial.h`) and
links `-lChrono_core`; none types a formula. The only test-only C++ code is the `TestPlasticity` subclass of
fea-kirchhoff (Chrono ships no concrete ChPlasticityKirchhoff).

## Defects fixed (one commit each, failing test first)

| # | file:line (before) | Input | Wrong result | Right result | Commit |
|---|---|---|---|---|---|
| 1 | rust/src/fea/elements/shell_bst.rs:471, generic.rs:166, shell_bst.rs:733 | Wasm: three `bst_node`, `bst_element`, op 0 `[0,1,2,-1,-1,-1]`, `bst_node_op(0,2)` `[4294967295]`, op 4, op 11 `[1,0,0,0,0]` (also ops 22, 25). Native: `loadable_get_state_block_pos_level(nodes, usize::MAX - 1, ..)` | Wasm trap (`o + 3` wraps on wasm32, `md[o]` out of range); the STORE stays borrowed and every later `bst_*` call traps. Native: overflow panic in debug | Refusal (checked sums) | 3ddf24e0 |
| 2 | rust/src/wasm/shell_bst.rs:156 (op 1) | 257 or more `addLayer` calls on one element | Unbounded growth, each call clones the element | 256 layers per element, the next one refused | 3ddf24e0 |
| 3 | rust/src/wasm/shell_bst.rs ops 22, 23, 24, 25 | A residual or mass vector of 8 Mi entries | 128 MiB (ops 22, 25), 256 MiB peak (op 24: `to_vec` then `push`), 96 MiB (op 23) before the output limit refused it | Inputs above 3 · 4096 entries refused before any copy; tested at 12288 (accepted) and 12289 (refused) | 3ddf24e0 |
| 4 | rust/src/wasm/shell_bst.rs ops 15, 18, 36 | `element.layers()` on an element without layers; `injectKRMMatrices()`, `subBlocks()` without nodes | Thrown as a refusal (empty output reads as 0) | Empty lists (a leading 0 marks the result, as op 33 does) | 3ddf24e0 |
| 5 | rust/src/shell_material.rs:448-466 (`KirchhoffRayleigh::matrix`) | Rayleigh damping, `ComputeStress` on layer (-0.5, 0.5), then on layer (0, 0.6) with a curvature rate (0,0,0),(1,0,0) | n = beta K(second layer) · rate (nonzero) by default | n = 0: the matrix of the first layer, as ChMaterialShellKirchhoff.h:342 documents ("fetched just once for all") and .cpp:387 does. The author listed this as a C++ defect; it is documented behaviour. The quirk now only refuses `ComputeDampingMatrix` before the first `ComputeStress` (compiled: unset matrix) | 8784fe56 |
| 6 | rust/src/fea/elements/node.rs:290-300 | `FeaNode::xyz((1,2,3)).set_field_value(5.)`, Wasm op 45/46 on an xyz handle | `Some`, pos.x becomes 5 | Refused: the member exists only on ChNodeFEAxyzP | 9c74dfda |
| 7 | rust/audits/ChNodeFEAbase.h.tsv:6, ChNodeFEAxyz.h.tsv:10 | `SetFixed` row | Named `Mesh::set_fixed`, which also zeroes the velocity (C++ only sets the flag) | `FeaNode::set_fixed` | 4c691913 |
| 8 | rust/audits/ChElementGeneric.h.tsv:6, 11, 12; ChElementBase.h.tsv:17; ChMaterialShellKirchhoff.h.tsv:33 | Kstiffness, EleIntLoadResidual_F_gravity, ComputeGravityForces, ComputeKRMmatricesGlobal, p_strain_acc | Named the hexahedron and tetrahedron families, and a JavaScript name that does not exist | The generic hooks of `fea::elements::generic`, `createKirchhoffMaterials plasticity.createPlasticityData()[i].pStrainAcc` | 4c691913 |
| 9 | rust/check-parity.mjs pendingAudits | ChElementBase.h, ChMaterialFEA.h, ChNodeFEAxyz.h, ChNodeFEAxyzrot.h | On the pending list although the lane changed them and they have no row findings | Off the list (5c529c50 removed them from the audited-header list too by mistake; 51cb3c96 restores that list) | 5c529c50, 51cb3c96 |

## Faults that no test caught, and what was done

Measured by a scratch edit of the line, the test run, and a restore:

- `continuum.rs:681` divisor test of the Drucker-Prager flow (`> 10e-20` changed to `>= 0.`): not caught before.
  The table had no hydrostatic strain, no Drucker-Prager trial stress inside the surface and no point on either
  surface. 115c9811 adds 10 compiled rows (shear 1e-9 inside and outside of each surface, a trial strain exactly on
  the Von Mises strain yield, a small trial strain, a hydrostatic strain). The mutation is caught now.
- `node.rs:480` Relax without `force_to_rest`, and `node.rs:463` `k - 1` changed to `k` in `setup_initial`: not
  caught before (Relax ran only after ForceToRest; SetupInitial only with all gradients fixed or all free).
  9e666c0f adds 30 compiled rows. Both mutations are caught now.
- `shell_bst.rs:26` `STIFFNESS_DELTA` 1e-10 changed to 1e-9: the native tolerance divided by the same constant, so
  the check widened with the fault. 7021379b compares the step with the C++ value 1e-10 (ChElementShellBST.cpp:298)
  and tightens the bound from 1.3 · 64 ulps of max(|F|, 1 N) to 1.3 · 16 ulps of max |F| (largest force 0.17 N;
  measured error 7.22e-7, about 2 ulps). Caught now.

A second run in a scratch copy (`git archive HEAD`, own target directory) broke one coefficient per part; the
named test failed for each: the shear modulus of `KirchhoffElasticity::orthotropic_isotropic`
(shell_material.rs:272, fea_kirchhoff), a row of the orthotropic layer rotation (shell_material.rs:75,
fea_kirchhoff), the sign of the xyzrot gyroscopic torque (node_rot.rs:504, fea_node_rot), the Lamé parameter
(continuum.rs:150, fea_continuum), the sign of the BST bending moment sum (shell_bst.rs, fea_shell_bst).

Still uncaught (listed from reading, not from a run; not fixed):
- Equivalent or near-equivalent mutants: `continuum.rs:407` (`>` to `>=` in the Von Mises flow gives a zero factor
  on the surface), `continuum.rs:707` (`<= 0.` to `< 0.`: an exact zero of the Drucker-Prager yield function cannot
  be built from the fixture constants, whose moduli are not binary-exact), `node_rot.rs:72` transposed `mat_vec`
  (the inertia is symmetric in every physical input).
- `continuum.rs:724-732` axis branch of the Drucker-Prager return: reachable only inside a window of about 1e-15
  around the apex test with the fixture constants; not replayed.
- `shell_material.rs:170` `STIFFNESS_STEP` and `:172` `ELASTOPLASTIC_STEP`: the Kirchhoff laws are linear or
  piecewise linear, so the step changes only rounding noise.
- `shell_material.rs:498`: the material dispatch of the orthotropic angle is replayed only at angle 0 through
  ChMaterialShellKirchhoff (the elasticity alone is replayed at nonzero angles).
- `continuum.rs:430` and `:631` (compiled_quirks kept on read for Von Mises and Drucker-Prager), the archive
  version check `:302`, the 64-byte name limit `:269`, the `Default` constants `:69-77`.
- `generic.rs:294-296` the up-to-date flag of `load_krm_matrices` when the forces are current.

## C++ defects (checked in the C++ text)

- ChContinuumMaterial.h:100 `GetPWaveModulus` multiplies by (1 - 2ν) instead of dividing. E = 200, ν = 0.3:
  compiled 43.077, documented E(1 - ν)/((1 + ν)(1 - 2ν)) = 269.23 (= StressStrainMatrix(0,0) of .cpp:90). Default
  documented, `ContinuumElastic::set_compiled_quirks` gives the compiled value; both tested (fea_continuum.rs:326).
- ChElementShellBST.cpp:646 `EvaluateSectionVelNorm` adds to `Result` instead of setting it (Reissner4 and
  ANCF_3423 do the same). Result = (1,2,3) in: compiled Result + v. Default sets; quirk adds; both tested.
- ChNodeFEAxyzDDD.cpp:143-146 `NodeIntStateScatterAcceleration` has no `IsSlope3Fixed()` test (all other hooks
  have one), so a fixed third slope reads entries 9-11 of a 9-entry block: the next node's or past the end.
  Default skips; quirk reproduces; both tested (fea_nodes.rs:426, replays with quirks on).
- ChMaterialShellKirchhoff.cpp:407 `ComputeDampingMatrix` before any `ComputeStress` reads an unset `E_const`;
  also when the elasticity has no `section` (.cpp:386 guard). Default: matrix of the call's layer; quirk: refused.
  Tested (fea_kirchhoff.rs `rayleigh_damping_keeps_the_matrix_of_the_first_layer`, fea_kirchhoff.mjs). The
  `section` case has no Rust counterpart (the elasticity is owned).
- ChMaterialFEA.h: `ChMaterialFEA() {}` leaves `m_density` unset; Rust starts at 0. Not reproducible, not tested.
- ChNodeFEAxyzDD.cpp:96-97 and :112-114: with slope 1 fixed and slope 2 free, `m_dof_actual` is 3 but Gather,
  Scatter and Increment write `off + 6..8`, entries of the next node. The Rust copies it (node.rs:231-245) with no
  quirk switch; the replay pins it.
- ChElementShellBST.cpp:479-494: the damping term is commented out (and has the typo `this->n += m_sp`). Rust
  reproduces R = 0; there is no option for a damped BST.
- Claim of the author that is NOT a C++ defect: "ChMaterialShellKirchhoff.cpp:387 E_const from the first layer
  only" is the documented behaviour (header line 342). Fixed in the port (defect 5).

## Defects seen and not fixed (open, with input)

- rust/src/wasm/fea_node.rs (op dispatcher, 405-421 and 724-740): an accepted call with an empty result reads
  as a refusal and the input is lost. Input: `fea_node_op(h, 3)` on an xyzP handle with `mesh_values = [0, 0]`;
  result 0. Right: a nonzero count (the BST exports got a leading 0 marker in 3ddf24e0; the node exports did not).
- rust/src/fea/elements/node.rs: accepted calls can make the state infinite or NaN, after which the archive
  refuses (C++ writes it). Input (Wasm): `fea_node_create(0)` with [0,0,0]; op 11 `[0,3,1e308,0,0,3,0,0,0]`;
  op 18 `[10]`: pos.x = inf, then `fea_node_archive` returns 0. Right: refuse the increment that leaves a
  non-finite state, or write the archive.
- rust/src/fea/elements/node_rot.rs:260 `x0_ref()` and Wasm op 25 of the frame node take any inertia (asymmetric,
  singular) and a reference frame without the finite check of the other setters.
- rust/src/fea/elements/continuum.rs:405-413: a Von Mises material with a negative elastic yield (accepted by
  `set_elastic_yield`) and a zero strain publishes NaN flow (0/0). C++ gives the same NaN; the port should refuse
  the negative yield or the result.
- Limits not tested at the largest accepted size and one above: the 64-byte archive name (tested only at 65),
  `MAX_NODES` and `MAX_VECTOR` of `wasm/fea_node.rs`, the 64 accumulators of a node.
- rust/src/tire_fea.rs:38-43 (not owned by an open branch; not fixed for lack of budget): the default damps each
  Reissner layer with its own stiffness. ChMaterialShellReissner.h:400 states "its [E] stiffness matrix will be
  fetched just once for all", as the Kirchhoff header does (the port of that one was corrected in 8784fe56). The
  tire module reads h:385 ("damping is proportional to stiffness") as the documentation instead. Input: a shared
  ChDampingReissnerRayleigh on two layers of different bounds. Compiled and h:400: beta E(first layer) on both.
  The lead should decide one reading for both shell families.
- ChNodeFEAxyzDD.cpp:112-114 (slope 1 fixed, slope 2 free writes at the next node's offsets) is reproduced with no
  compiled_quirks switch. The header does not document the offsets, so it is no contradiction of the
  documentation; it is a write outside the node's block, which a caller with a dense state vector does not see.

## Differences from the C++ that stay (deliberate refusals; behaviour changes)

- Continuum: E ≤ 0, ν outside (-1, 0.5), negative density or Rayleigh coefficients, `SetShearModulus` giving such
  a ν, an archive version other than 0: refused (C++ stores them; ν = 0.5 gives an infinite Lamé parameter).
  Non-finite trial tensors (overflow at 1e307) give zero flow where the C++ projects to the vertex.
- Kirchhoff and BST: `AddLayer` with zero thickness, generic elasticity with z_sup ≤ z_inf, isotropic E = 0,
  negative beta, repeated nodes, a degenerate triangle in SetupInitial (C++ prints and continues): refused.
- Nodes: a non-finite entry in an unread slot of a scatter block refuses the call; 64 accumulators at most
  (C++ unbounded); non-finite step or factor refused; the xyzrot accumulator API covers only force at the node in
  world axes and torque in local axes (no application point, local force or world torque, ChBodyFrame.cpp:41-52).

## Duplicate work

Inside the lane (kept, named): `node.rs` repeats the active-block put loop four times (561, 602, 941, 955) and the
proxy list twice (824, 906); `get3/put3/fits` and the archive vector helpers exist in both `node.rs` and
`node_rot.rs`; `wasm/fea_node.rs` has two copies of the op dispatcher, archive and counts (405/724, 426/744,
443/761, 172/630); `createFeaNodes` repeats about 40 wrapper methods between `node()` and `frameNode()`.
`shell_material.rs:146 Layer::damping` duplicates `KirchhoffRayleigh::compute_stress` and has only its own unit test.
`shell_material.rs:35 Material::isotropic` refuses ν ≥ 0.5 where `KirchhoffElasticity::isotropic` accepts ν < 1.
The JavaScript `createKirchhoffMaterials().material` re-implements `KirchhoffMaterial` in JavaScript (no Wasm
export calls `KirchhoffMaterial`).

Across the crate (older code, named by the author too): `fea.rs:58 Node` with `Mesh::set_fixed/relax`,
`thermal.rs` nodes, `beam/ancf.rs:26`, `tire_fea/mesh.rs:13`, `ancf_core/mesh.rs`, the xyzrot increment in
`shell_reissner.rs:827` and `timestepper/state.rs:124`, `shell.rs:105-142 Triangle` (a second BST used by the
contact fixtures), `plasticity/drucker.rs:97-117` (the same Mohr-Coulomb conversion with different validation).

Other lanes: rust-fea-contact (`rust/src/fea/contact/link.rs` NodeFrameLink, NodeSlopeFrameLink, NodeNodeLink,
`mesh_surface.rs` ContactNode) carries its own node state and does not use `FeaNode`/`FeaFrameNode` (its branch
starts before this lane). After both merge, the node links should take these node types. None of the open
`rust-*` branches changes a file of this lane (checked for fea-contact, fea-step3, fea-multiphysics,
physics-items; fea-multiphysics changes only `ChNodeFEAfieldXYZ.h.tsv`).

## Audit sample (closed rows) and n/a rows

About 75 closed rows were read against the C++ member, the JavaScript item and the test: 15 of the node headers,
15 of Kirchhoff/BST/element, every row of ChContinuumMaterial.h, plus the rows that the reading of the code met.

| Folder (src/chrono/fea) | Sampled | Wrong | Pattern |
|---|---:|---:|---|
| ChNodeFEA* | 15 + 2 met | 2 | SetFixed named the mesh function (fixed) |
| ChMaterialShellKirchhoff, ChElementShellBST, ChElementBase, ChElementGeneric | 15 + 4 met | 6 | other element families named (fixed, 4); p_strain_acc JavaScript name (fixed); ChMaterialFEA::GetDensity JavaScript only echoes its input (open) |
| ChContinuumMaterial | 41 | 0 wrong, 9 partly true | the base class and its density-only archive do not exist alone (rows 31, 36, 46, 47 map them to ContinuumElastic); default arguments of the plastic constructors not in Rust (63, 180, 233); GetStressStrainMatrix returns a copy, not a mutable reference (104, 107); the version rows (301-305) while the reader refuses a version other than 0 |

`ChElasticityKirchhoff()` (abstract base) is mapped to `KirchhoffElasticity::default` (the generic identity law):
acceptable as a closed enum, but user subclasses of ChElasticityKirchhoff and ChDampingKirchhoff have no Rust
counterpart.

n/a rows: every n/a row of the lane headers was read: destructors, `Copy()` of value types, and the copy
constructors and `operator=` of the node classes (`Clone` holds their state, `dof_actual` included). One reason is
outside the brief's list: `ChElementShellBST.h.tsv:55 ComputeInternalJacobians` "declared, defined nowhere; a call
does not link". It stays n/a: the C++ has no behaviour to port (a language property: an undefined declaration).
No n/a row was reopened.

Missing audit rows (not rows of the tsv at all): `cM`, `cI`, `Jux`, `m_nodes`, `n_usednodes`,
`nodes_used_to_six` of ChElementShellBST.h; `mass` of ChElementShell.h; `m_density` and the protected
constructors of ChMaterialFEA.h. The audit generator decides which declarations get rows; not changed here.

## Open rows

Headers that the lane touched: 574 open before the lane, 0 after (author's counts, confirmed by
`check-parity.mjs --open src/chrono/fea`: none of ChNodeFEAbase, xyz, xyzD, xyzDD, xyzDDD, xyzP, curv, xyzrot,
ChMaterialShellKirchhoff, ChMaterialFEA, ChElementShellBST, ChElementBase, ChElementGeneric, ChElementShell,
ChContinuumMaterial was listed after the author's work). The review reopened 7 rows that were closed without a
Rust item (2d457619): ChContinuumMaterial.h 36, 46, 47 (the standalone base and its density-only archive), 180, 233
(default arguments), 107 (mutable matrix reference), and the JavaScript cell of ChMaterialFEA.h 33 (GetDensity).
After the review: ChContinuumMaterial.h 6 open, ChMaterialFEA.h 1 open, the other touched headers 0. Totals:
7855 open before the reopening (after the merge of port-chain), 7862 after.

Rows of the lane scope that stay open (by header, all in src/chrono/fea), and what each waits for:
- ChBeamSectionCosserat.h 75 (constructors, getters and setters of the simple, advanced and FPM elasticities,
  centroid and shear-centre getters; mostly constructors and destructors): a port of the section classes with a
  generator over ChElasticityCosserat*, ChInertiaCosserat*, ChDampingCosserat*.
- ChBeamSectionEuler.h 29, ChBeamSection.h 15, ChBeamSectionShape.h 14: the Euler section classes and the draw
  shapes.
- ChMaterialShellReissner.h 11 (the JavaScript side of the plasticity).
- ChFfrfBody.h 66, ChFfrfReduction.h 53, ChFfrfNastranLoader.h 10, ChFfrfSurface.h 7, ChFfrfHistoryWriter.h 4,
  ChFfrfTolerances.h 3: the floating frame of reference port. No comparison of a reduced body with the compiled
  ChFfrfBody over 20 steps exists in this lane.
Lane-scope total: 287 open rows. The other open rows of src/chrono/fea belong to fea-contact, fea-step3 and
fea-multiphysics.

## Not ported (one list)

ChBeamSectionCosserat (75 rows), ChBeamSectionEuler (29), ChBeamSection (15), ChBeamSectionShape (14), the
Reissner plasticity in JavaScript (11), the FFRF classes ChFfrfBody, ChFfrfReduction, ChFfrfNastranLoader,
ChFfrfSurface, ChFfrfHistoryWriter, ChFfrfTolerances (143); the standalone ChContinuumMaterial base with its
density-only archive; the default arguments of the plastic continuum constructors; user-defined Kirchhoff
elasticity and damping laws; a damped BST.

## Claims of the author that were wrong

- "ChMaterialShellKirchhoff.cpp:387 … is a C++ defect": documented in the header (see defect 5).
- "Mutation checks … were run on every fixture; all were caught": the divisor branch, Relax, SetupInitial and the
  BST step survived (see above).
- "stiffness 7.22e-7 absolute" was reported beside a tolerance of 1.85e-4 (250 times larger), justified as
  "64 ulps of the largest internal force"; the force scale was floored at 1 N.
- `node_rot.rs:6-8` says `Variables::body()` refuses a zero mass; it refuses a singular inertia.
- `fea-nodes.sh:6-7` says the op codes are listed in `node.rs` (Op and FeaNode::dump); they are in
  `rust/tests/fea_nodes.rs`.
- Audit rows listed in defects 7 and 8.

## Defects for other lanes

- rust-fea-step3 (ReissnerTire, `tire_fea`): rust/README.md:4843 states that by default "every Reissner layer is
  damped with its own stiffness where the shared ChDampingReissnerRayleigh keeps the matrix of its first layer".
  ChMaterialShellReissner.h:400 documents "its [E] stiffness matrix will be fetched just once for all", so the
  compiled behaviour is the documented one and must be the default. Input: two layers of different bounds that
  share one ChDampingReissnerRayleigh; right result: both damped with beta · E(first layer). (`shell_reissner/
  material.rs` itself caches at the first use, which is right.)
- rust-fea-contact (loads): ChLoaderUVW.cpp:69 and :71 (reported by the author, checked in the text): the prism
  branch passes `Vlroots[iw]` as the W coordinate instead of `Wlroots[iw]`. Input: a prism loadable integrated with
  order ≥ 2; right result: the integrand at (Ulroots[iu], Vlroots[iv], Wlroots[iw]). A C++ defect: needs the
  documented default and a compiled_quirks option in that lane's port.

## Corrections to the brief

- The n/a reason of `ChElementShellBST.h.tsv:55 ComputeInternalJacobians` ("declared, defined nowhere; a call
  does not link") is not in the list of valid reasons, but no port is possible. The list should name a
  declaration without a definition.
- The base 996c31b0 named by the brief is the newest port-chain; the author had merged an older port-chain
  (9d484bc4). Both are now in the branch.
- The lane scope (Cosserat and Euler sections, Reissner materials, FFRF) is larger than what the author ported;
  the review did not port these classes (see "Open rows").

## Gates (at 2d457619; port-chain 996c31b0 merged; no source change after it)

After the last review push (2d457619) the lead merged 16fa8461 (physics-items and fea-contact) into
rust-fea-elements at 0f4e8162. The gates below ran at 2d457619, not at 0f4e8162; the merged head was not run.

- `cargo clippy --locked --all-targets -- -D warnings`: exit 0. `--target wasm32-unknown-unknown`: exit 0.
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: exit 0.
- `cargo build --locked --release --target wasm32-unknown-unknown` (LTO): exit 0; the five lane replays through it:
  fea_nodes 733 rows, error 0; fea_node_rot 98 rows, 2.22e-16; fea_kirchhoff 124 rows, 3.33e-16 closed and
  3.78e-8 differences; fea_shell_bst 36 blocks, 2.84e-15, stiffness 7.22e-7; fea_continuum 36 rows, 7.48e-20.
- `cargo test --locked --no-fail-fast`: 6302 passed, 3 failed, 1 ignored. Failures, none of this lane:
  `rounded_solids` archives_retain_authored_sweep_and_reject_invalid_dimensions and `terrain_fea`
  fea_terrain_matches_the_compiled_class (both owned by rust-stack-green: "rounded_solids archive check",
  "terrain_fea step"); `vehicle_cosim_wheeled` the_node_runs_as_the_compiled_node_through_its_messages, "case 1
  before braking: error 2.23e-1 above 2.1e-1" (known, LEAD.md). `wheeled_sync` passed in this run.
- `bash rust/check-portable.sh`: "Offline native and Wasm builds passed, with no Cargo dependencies or Wasm
  imports."
- `sh rust/package.sh --runtime`: exit 0. `sh rust/check-wasm.sh dist-runtime`: "Standalone Wasm runtime passed",
  "WebAssembly simulation checks passed", then the replays until `terrain_fea.mjs:62` ("scene 2 step 2 node 13",
  the same terrain_fea defect), where it stops; the script still returned 0. The replays after terrain_fea in its
  order were not run by it (the five lane replays were run separately above).
- `node rust/web/test.mjs`: "WebAssembly simulation checks passed". `node rust/tests/boundary_fuzz.mjs`:
  "0 defects" (after all review fixes).
- `node rust/check-parity.mjs`: passes; 7862 open, 3451 not applicable, 19552 closed.
- The 222 commands of the "Prepare standalone package" step were not run one by one: no package script calls a
  lane function (`grep` of rust/web, rust/examples and the step for createFeaNodes, createKirchhoffMaterials,
  createShellBst, createContinuumMaterials and the fea::elements paths finds only rust/web/chrono.mjs itself).

## What I did not read or run

- I did not read every line of the 13 600 inserted lines myself: three read-only review passes (nodes;
  Kirchhoff, BST and element base; continuum and audits) read the source beside the C++ in parallel, and I
  checked each reported defect in the code before fixing it. The tables were sampled, not read.
- Not checked: the Reissner shell material numbers (no Reissner work in this lane), FFRF and the beam sections
  (not ported), the second BST in `shell.rs` against `ShellBst`.
- Mutation testing covered only the mutants named in this report. The "Still uncaught" list is from reading,
  not from a run.
