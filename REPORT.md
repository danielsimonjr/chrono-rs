# Report of the lane fea-elements

Branch `rust-fea-elements`, merged with the newest `origin/port-chain` for the last gate.

## Classes ported

Every fixture has a generator in `src/tests/rust/<fixture>.sh` (run as `BUILD OUT` against the shared Chrono_core
build), a headerless CSV with 17 significant digits, a native replay `rust/tests/<fixture>.rs` and a Wasm replay
`rust/tests/<fixture>.mjs` of the same file. Tolerances are declared in each test before the comparison.

| Classes | Fixture | Samples | Largest error, native | Largest error, Wasm |
| --- | --- | ---: | --- | --- |
| ChNodeFEAbase, ChNodeFEAxyz, xyzD, xyzDD, xyzDDD, xyzP, curv (Rust `fea::elements::FeaNode`) with their JSON archives | fea-nodes (+ fea-nodes-0..5.json) | 703 rows | 0 | 0 |
| ChNodeFEAxyzrot (`fea::elements::FeaFrameNode`) with its archive | fea-node-rot (+ .json) | 98 rows | 1.11e-16 | 2.22e-16 |
| ChMaterialShellKirchhoff: ChElasticityKirchhoff (isotropic, orthotropic, generic), ChPlasticityKirchhoff, ChDampingKirchhoffRayleigh, ChMaterialShellKirchhoff (`shell_material` Kirchhoff types); ChMaterialFEA density | fea-kirchhoff | 124 rows | 3.33e-16 relative (closed forms), 3.78e-8 relative (forward differences) | same |
| ChElementShellBST (`fea::elements::ShellBst`), ChElementBase and ChElementGeneric (`fea::elements::FeaElement`, `generic`), ChElementShell (`fea::elements::ShellElement`) | fea-shell-bst | 36 blocks | 2.84e-15 relative, stiffness 7.22e-7 absolute | same |
| ChContinuumElastic, ChContinuumElastoplastic, ChContinuumPlasticVonMises, ChContinuumDruckerPrager (`fea::elements::continuum`) with their archives | fea-continuum (+ fea-continuum-0..2.json) | 26 rows | 7.48e-20 of the row scale | 7.48e-20 |

Mutation checks (one sign, factor or branch changed, a test must fail) were run on every fixture; all were caught.
For the continuum materials: gradient sign, apex coordinate, dilatancy sign, the denominator of the return, Lamé
denominator, P-wave grouping, SetShearModulus offset, the half shear compliance, the J2 divisor branch and the apex
test (the last one caught only after an analytic point between the apex and cone tests was added).

## C++ defects (compiled_quirks; the documented behaviour is the default)

- ChContinuumMaterial.h:100, `GetPWaveModulus`: `m_E * ((1 - m_poisson) / (1 + m_poisson) * (1 - 2 * m_poisson))`
  multiplies by (1 - 2ν) instead of dividing. Input E = 200, ν = 0.3: compiled 43.08, P-wave modulus
  E (1 - ν) / ((1 + ν)(1 - 2ν)) = 269.23. Quirk: `ContinuumElastic::set_compiled_quirks`.
- ChMaterialShellKirchhoff.cpp:387, `ChDampingKirchhoffRayleigh::ComputeStress`: `E_const` is computed from the
  first layer only and reused for later layers. Input: two layers with different z ranges; the second layer gets the
  damping matrix of the first. A `ComputeDampingMatrix` before any `ComputeStress` reads an uninitialised `E_const`
  (refused under the quirk). Quirk: `KirchhoffRayleigh::set_compiled_quirks`.
- ChElementShellBST.cpp:646, `EvaluateSectionVelNorm` adds the velocity to `Result` instead of setting it. Input: a
  nonzero `Result` vector; the compiled call returns Result + v. Quirk on `ShellBst`.
- ChNodeFEAxyzDDD.cpp:145: the acceleration scatter of a fixed third slope (reproduced and tested).
- ChMaterialFEA.h: the default constructor leaves `m_density` uninitialised (used by the ChMaterialShellKirchhoff
  constructors); Rust starts at 0.
- ChElementShellBST: the damping term is commented out in the C++ (R = 0), reproduced.
- SetShearModulus (ChContinuumMaterial.cpp) accepts any G and gives ν ≥ 0.5 or ≤ -1 (input E = 250, G = 80 gives
  ν = 0.5625 and a negative Lamé parameter); Rust refuses it with the state unchanged.

## What remains in the lane and why

Open rows by header after the merge (from `node rust/check-parity.mjs --open src/chrono/fea`): ChBeamSectionCosserat
75, ChFfrfBody 66, ChFfrfReduction 53, ChBuilderBeam 29 (the "ChBuilderBeam rest" of lane fea-step3: left to it),
ChBeamSectionEuler 29, ChBeamSection 15, ChBeamSectionShape 14, ChElementBeam 13, ChMaterialShellReissner 11 (the
JavaScript side of the plasticity), ChFfrfNastranLoader 10, ChFfrfSurface 7, ChGaussPoint 5, ChFfrfHistoryWriter 4,
ChElementTetrahedron 4, ChElementCorotational 4, ChFfrfTolerances 3, ChElementANCF 3, ChRotUtils 3 (JavaScript of
private series helpers), ChMatrixCorotation 2 (per-block ComputeCK/ComputeKCt), ChGaussIntegrationRule 1, and the
remaining rows of the individual element headers (3 to 20 each). The budget of the lane ended at the header boundary
after ChContinuumMaterial; the Cosserat sections and the FFRF reduction are each larger than what was left.

## Reused, removed and new

- Reused: `hexa::Material` (validated E, ν, ρ, Rayleigh, and its stress-strain matrix) inside `ContinuumElastic`;
  `tensor::Tensor` for the Von Mises value, deviator, trace and invariants; `Material::layer` (the BST layer
  stiffness) for the Kirchhoff elasticities; `FeaNode` for the BST nodes; `KirchhoffMaterial` for the BST layers;
  `variables::archive_number` and `vehicle_json::Object` for every archive; `geometry::Input` and the text buffer for
  every Wasm export.
- Removed: none (the earlier audit mappings of ChContinuumMaterial.h onto `hexa::Material` and `plasticity` were
  replaced by the class port; `plasticity::VonMises` and `plasticity::DruckerPrager` stay because they implement a
  different, rate-independent backward Euler return used by their own fixtures).
- New: `fea::elements::{node, node_rot, generic, shell_bst, continuum}`, the Kirchhoff types of `shell_material`,
  `wasm::{fea_node, kirchhoff, shell_bst, continuum}`, and `createFeaNodes`, `createKirchhoffMaterials`,
  `createShellBst`, `createContinuumMaterials` in `rust/web/chrono.mjs`.
- Kept duplicates, named: the Chrono-order quaternion product in `squad.rs`, `collision/prims.rs`,
  `physics/hydraulic_implicit/linearized.rs` and the multicore contact; `rot_vec`/`from_rot_vec` in
  `rotation_spline.rs` and `shell_reissner/linalg.rs`; `FeaFrameNode::compute_nf` beside `node_load.rs`
  (it adds the point cross term and needs no State); `BodyProxy` beside `Variables::body()` (the latter refuses the
  zero inertia the C++ node starts with); `shell.rs Triangle::evaluate` beside the faithful `shell_bst` (about 40
  shell contact fixtures pin its arithmetic); the 12-dimensional `shell_reissner/plasticity.rs` tangent beside the
  6-dimensional Kirchhoff tangent helpers.

## Open rows before and after, per header

ChNodeFEAbase 9 → 0, ChNodeFEAxyz 34 → 0, ChNodeFEAxyzD 46 → 0, ChNodeFEAxyzDD 51 → 0, ChNodeFEAxyzDDD 52 → 0,
ChNodeFEAxyzP 35 → 0, ChNodeFEAcurv 47 → 0, ChNodeFEAxyzrot 57 → 0, ChMaterialShellKirchhoff 65 → 0,
ChElementShellBST 71 → 0, ChMaterialFEA 3 → 0, ChElementBase 28 → 0, ChElementGeneric 13 → 0, ChElementShell 8 → 0,
ChContinuumMaterial 55 → 0.

## Defects for other lanes

- ChLoaderUVW.cpp:69 and :71 (lane fea-contact, loads): the prism branch of the volume quadrature passes
  `Vlroots[iw]` as the W coordinate instead of `Wlroots[iw]`. Input: any prism loadable integrated with order ≥ 2;
  the right result evaluates the integrand at (u, v, w) = (Ulroots[iu], Vlroots[iv], Wlroots[iw]).

## Last gate (after merging the newest origin/port-chain, at 08425b92)

- `cargo test --locked --no-fail-fast`: 6267 passed, 3 failed, 1 ignored. The failures come with port-chain, not
  with this lane (its source changes are insertions only): `rounded_solids`
  (archives_retain_authored_sweep_and_reject_invalid_dimensions, rounded_solids.rs:98), `terrain_fea`
  (fea_terrain_matches_the_compiled_class, step 0.1996032962075583 vs 0.19955958947615884 at terrain_fea.rs:67) and
  `vehicle_cosim_wheeled` (the known Linux failure). A plain `cargo test --locked` stops at rounded_solids.
- `bash rust/check-portable.sh`: passed ("Offline native and Wasm builds passed, with no Cargo dependencies or Wasm
  imports").
- The "Prepare standalone package" step of .github/workflows/rust.yml: all 199 commands passed. They were run with
  the package directory and the root outputs under a scratch folder instead of `dist` and the workspace root, so the
  clone stays clean; the commands are otherwise those of the workflow.
- `node rust/web/test.mjs`: "WebAssembly simulation checks passed". `node rust/tests/boundary_fuzz.mjs`: 0 defects.
- Clippy (all targets and wasm32), rustdoc with `-D warnings`, rustfmt and `node rust/check-parity.mjs`: clean.
  Audit totals after the merge: 8016 open, 3378 not applicable, 19471 closed.

Last commit pushed to `rust-fea-elements`: 08425b92 (merge of port-chain over 0e9844c5 "Port the continuum
materials of ChContinuumMaterial").
