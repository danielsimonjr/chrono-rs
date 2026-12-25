# Review of rust-fea-multiphysics

Independent review with a fresh context. Base of the lane:
`f9c0df538544d52d1b695efa465fa3d34a202d3d`. The clone is shallow, so the
lane diff was read as `git diff origin/port-chain HEAD` (two dots) after the
merge of port-chain `9d484bc47`. All commits below are on
`rust-fea-multiphysics`.

## Merges

| Commit | What |
| --- | --- |
| 19277bdef | Merge of origin/port-chain (25 commits). origin/main was already in the branch. |
| 0dfd216f4 | Repair of that merge: the conflict of `rust/PARITY.md` and `rust/audits/README.md` was first resolved by taking the lane copy of the whole file, which dropped 7 reference rows that port-chain added (core-system-implicit, core-system-matrices, core-system-settings, core-update-flags, core-remove, core-remove-all, core-remove-index). A three-way `git merge-file` restored them. Now only count lines differ from port-chain. |

## Defects fixed (failing test first, one commit each)

| # | file:line | Input | Wrong result | Right result | Commit |
| --- | --- | --- | --- | --- | --- |
| 1 | rust/src/wasm/field_nodes.rs (field_array_query, old lines 1094–1180) | rank 2, dims 1024 × 1024, resize 1024 × 1024, 524,317 queries (the largest input it accepted: 2·2²⁰+64 values) | WebAssembly memory 136.8 MiB (rank 3: 124.2 MiB); above the 96 MiB bound. Each query was a separate `Vec`, the items were copied twice and the output was copied into the result buffer. | At most 2¹⁶ queries (`MAX_ARRAY_QUERIES`, also checked in `createFieldArray`); array filled from the input; flat queries; output moved. Largest call now 46.0 MiB (rank 2) and 48.1 MiB (rank 3); 2¹⁶+1 queries refused. Test in `rust/tests/field_arrays.mjs` at the largest size and one above. | 4d1760a8a |
| 2 | rust/src/field/frame_link.rs:13–15, rust/README.md (frame link section) | The claim "the rotational Jacobian of the class uses the node position, not the attachment point; both agree only where the constraint holds" | A wrong statement in the docs and in the author's C++ defect table (ChLinkFieldNode.cpp:619). | C = Aroᵀ Aowᵀ (xₙ − x_b) − Aroᵀ p, so ∂C/∂θ_body = Aroᵀ ã with a = Aowᵀ(xₙ − x_b) at every pose. The C++ line is exact. New test `jacobians_match_differences_of_the_violation_away_from_the_attachment` compares the three blocks with central differences at a pose where the constraint does not hold (largest difference below 1e-8; the test passes on the unchanged port). | "Correct the claim on the body Jacobian of the field frame link" |
| 3 | rust/tests/field_frame_link.rs | `bi_load_c` with `*b = factor * v` in place of `*b += factor * v` | No test failed: every case called ConstraintsBiReset first. | New test `bi_load_c_adds_to_the_right_hand_sides` (IntToDescriptor writes Qc, then two BiLoad_C calls add factor·C each, as ChLinkFieldNode.cpp:599–601). Fails with the mutation, passes on the port. | "Test that the frame link adds its violation to the right-hand sides" |
| 4 | rust/tests/field_models.rs | `FieldModel::num_nodes(false)` returning all model nodes in place of the distinct nodes of the elements | No test failed: every node of the replay belongs to an element. | After removing elements B and C, 12 model nodes and 4 reached by elements. Fails with the mutation, passes on the port. | "Test the node count of a field model with nodes outside its elements" |

## Rows ported in this review (ChDrawer.h)

The author left the 36 rows of ChDrawer.h open with the reason "the drawing
back-end, which the Rust port does not have". That reason is wrong for most
of them: the drawers compute index triples, normals, vertex positions and
properties, which are data. Ported in `rust/src/field/drawer.rs`:
ElementDrawer (ChDrawerTetrahedron_4, ChDrawerHexahedron_8, buffer_sizes,
update_buffers), auto_compute_normals, DrawerDispatcher (register,
increment_buffer_sizes, update_buffers), MeshModel (ChVisualModelMesh:
new, add_position_extractor, add_scalar_property, add_vector_property,
set_shrink_elements, element_dispatcher, update). Wasm export
`field_drawer_query` next to `field_visual_query`, JavaScript
`createFieldDrawer` next to `createFieldVisual`. Generator
`src/tests/rust/field-drawer.sh` compiles the real ChVisualModelMesh::Update
(a subclass makes the protected Update public); 28 rows, four cases
(tetrahedron, hexahedron, both with ExtractPos + shrink 0.75 + two
properties, a hexahedron with two coincident nodes so two triangles have no
area). Largest error 4.4e-16 native (tolerance 1e-14 absolute, declared
first). Three mutations (normalization, one hexahedron triangle, the shrink
centre) each fail the test. Limits: 4,000 nodes and 2,000 hexahedra
accepted, one element or one node more refused (also by the raw export),
memory below 96 MiB.

The generator first printed the colormap warning of the ChVisualModelMesh
constructor into the CSV; it now sets the data path (the numbers did not
change).

## Faults that no test caught

Mutation runs (one line changed, the named test run, the line restored):

| Mutation | Result | Action |
| --- | --- | --- |
| thermal stretch 1 + α(T − T₀) halved (deformation.rs:334) | caught by field_thermo_model alone | — |
| ChField::Setup counts fixed nodes | caught | — |
| DataIntLoadResidual_Mv ×2 | caught | — |
| lumped mass without c | caught | — |
| I2 with aᵢⱼ² in place of aᵢⱼaⱼᵢ | caught | — |
| Length → |x| | caught | — |
| fetch_react without factor | caught | — |
| bi_load_c writes in place of adding | **missed** | defect 3 |
| Euler-Almansi with Bᵀ | equivalent mutation (B is symmetric) | replaced by C in place of B: caught |
| Array3::resize reversing the items | caught | — |
| IsDataAtNode of a wrapper (default) | caught | — |
| GetNumNodes: all model nodes | **missed** | defect 4 |
| drawer: no normalization, one triangle, shrink centre | caught | — |

## Tables regenerated

The reference build of this review (Release, shared, Eigen 3 of the image)
regenerated field-properties, field-nodes, field-elements, field-models,
field-frame-link, field-extractors, field-arrays, field-visual and the
pre-existing field-heat twice each. Both runs are byte-identical to each
other and to the committed tables, also the ones printed in the order of an
unordered map. Every generator compiles the real C++ classes; none types a
copy of a formula.

## C++ defects (checked in the C++ text)

The author's table, checked:

| File:line | Verdict |
| --- | --- |
| ChNodeFEAfieldXYZ.h:38 copy constructor drops the reference position | confirmed in the text |
| ChFieldElement.cpp:39 surface fallback ComputeJ returns ‖J₀‖ | confirmed (the comment says "returns its determinant"). The "dNde sized with one row but read for two" part holds only for an element whose ComputedNde does not resize; the generator's element resizes, so the table does not rely on undefined behaviour. |
| ChFieldElementTetrahedron4Face.h:93 face 3 uses the directions of face 2 | confirmed |
| ChFEModel.h:326 GetNumNodes sums node counts | confirmed |
| ChFEModel.h:331–333 counts are 0 until InitialDataSetup | confirmed. The port has no InitialDataSetup step, so `compiled_quirks` gives the sum at all times, not the 0 before setup; the replay compares from stage 2 on. |
| ChFEModelThermoDeformation.h:505, :515 S and Cauchy extractors take the data type of ChFEModelDeformation | confirmed |
| ChVisualDataExtractor.h:149, :269 IsDataAtNode returns the material-point flag | confirmed |
| ChLinkFieldNode.cpp:619 | **not a defect** (defect 2 above) |
| ChVisualDataExtractor.h:232–246 PRINCIPAL_n = √ of the n-th smallest eigenvalue | The header documents nothing about these values (only the names Principal1–3), so there is no documented behaviour to set as default. Kept as compiled, listed as a property of the class, not as a defect. |

## What is not ported (open rows of src/chrono/fea/multiphysics)

Open before the review: 111 (after the first merge of port-chain). After: 86
(`node rust/check-parity.mjs --open src/chrono/fea/multiphysics`).
Whole tree: 7987 → 7962 open before the second merge; 6118 after it.

- ChDrawer.h (11): ChVisualModelGlyphs (class, constructor, three
  AddPropertyExtractor, AddPositionExtractor, two SetColormap, Update) and
  the two SetColormap of ChVisualModelMesh. They wait for a port of
  ChGlyphs and ChColormap (chrono/assets, lane core-rest). The glyph points
  are data and must be ported with ChGlyphs. MeshModel::update does not
  port the extrapolation of material-point properties to the nodes nor the
  colors.
- ChFEModel.h (31): the ChPhysicsItem state exchange of the model
  (Setup, SetupInitial, Update, IntStateGather/Scatter/Increment/
  GetIncrement, acceleration gather/scatter, IntLoadLumpedMass_Md,
  IntToDescriptor/FromDescriptor, ForceToRest, GetNumCoords*), the
  generic model templates (ChFEModelIntegrating, ChFEModelGeneric, tuple
  helpers), ChElementData/ChElementDataKRM and DataPerElement. They wait
  for a ChFEModel inside the system of rust-core-system2.
- ChLinkFieldNode.h (19): archive in/out (6), IntLoadConstraint_Ct (2),
  ConstraintsBiLoad_C/Ct of the scalar links (4), GetFrame1Abs/GetFrame2Abs
  of the scalar links (4), GetConstrainedBodyFrame and Update of the frame
  link, the forward declaration of ChIndexedNodes.
- ChVisualDataExtractor.h (8): the quaternion extractor template; no data
  type of the folder yields a quaternion.
- ChSurfaceOfModel.h (4), ChMaterial3DThermalStress.h (2),
  ChFEModelThermoDeformation.h (2), ChFieldElement.h (2),
  ChFieldElementHexahedron8.h (2), ChFieldElementTetrahedron4.h (2),
  ChMaterial3DStress*.h class ChElementData (3).
- ExtractHeatFlux as a visual extractor: `VisualExtractor::is_vector`
  accepts only the node quantities, so ExtractHeatFlux().X()/Length() and
  their IsDataAtNode quirk cannot be built (ChFEModelThermal.h:214,
  ChFEModelThermoDeformation.h:523). The heat flux itself is ported as
  `heat_flux_points`.

## n/a rows sampled

All n/a rows of the lane audits were read. Destructors, copy and move of
DataPerElement (a value type), forward declarations and solver hooks that
name the Rust item doing the work are valid. Questionable: ChLinkFieldFrame
copy constructor and Clone (ChLinkFieldNode.h:299, :302) are marked "copy of
a value type", but ChLinkFieldFrame is a physics item, not a value type;
the Rust `FieldFrameLink` derives Clone, so these rows should be closed by
a Rust item with a test (no JavaScript clone exists). Left as they are and
listed here.

## Closed rows sampled

22 closed rows of ChFEModel, ChField, ChFieldData, ChLinkFieldNode,
ChVisualDataExtractor, ChNodeFEAfieldXYZ, ChFEModelThermal and
ChFieldElement were read against the C++ member: all name an existing Rust
item and JavaScript function that do what the member does. The mutation
table above covers the named tests of 11 of them. Fewer than the 40 the
brief asks for.

## Duplicates

No second implementation found: ChLinkFieldFrame is listed for
rust-fea-step3 in the session list, but origin/rust-fea-step3 has no
ChLinkFieldFrame in rust/src; this lane holds it. `field::drawer` reuses
`field::visual`, `fe_model::FieldModel` and `math::Vec3`.

## Claims of the author that were wrong

- ChLinkFieldNode.cpp:619 is a C++ defect: wrong (defect 2).
- ChDrawer.h needs a drawing back-end: wrong for the drawers, the
  dispatcher and the mesh update (ported here).
- The limit tests of field_array_query: they tested the largest array with
  no queries, not the largest input; the largest input broke the 96 MiB
  bound (defect 1).

## Gates

Run on `713998c2e` (the lane after the second merge of origin/port-chain,
98 more commits), before the notes:

- `cargo clippy --locked --all-targets -- -D warnings`: passed.
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: passed.
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: passed (before the second merge).
- rustfmt check of lib.rs and the changed tests: passed. `node rust/check-parity.mjs`: passed.
- `cargo test --locked --lib field::`: 65 passed. Lane tests field_drawer, field_frame_link, field_models, field_arrays: passed.
- Release Wasm, then the .mjs replays field_drawer, field_arrays, field_nodes, field_elements, field_models, field_frame_link, field_extractors, field_visual, field_properties, field_thermo_model, field_memory: all passed.
- `CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast`: 6419 passed, 2 failed, 1 ignored. Failed, both outside the lane and new with the merge of port-chain (rust-wheeled-powertrain and rust-stack-green work):
  - `driveline_locks` locks_and_torques_match_cpp, driveline_locks.rs:167: "variant 0, step 0: speed 6.160849608249919e-11".
  - `wheeled_relocate` relocation_matches_the_compiled_vehicle, wheeled_relocate.rs:161: "column 15 at 340: -0.18616312918920894 vs -0.19986711878129698".
  The two known failures of LEAD.md (wheeled_sync, vehicle_cosim_wheeled) passed in this run.
- `sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime`: the runtime package passed; check-wasm failed on the WebAssembly replay of driveline_locks ("variant 0, step 0: 0.7479339603348847 0.7479339603964932"), the same defect as above. The boundary fuzz line "trap_nan(NaN)" is the self-test of the fuzzer.
- `bash rust/check-portable.sh`: passed.
- Prepare standalone package: `sh rust/package.sh` and `node test.mjs chrono_rs.wasm` passed. The example commands of the step (integrators, platen, chamber, impactor, mesh-roller and the others) were not run: none of them uses a module of this lane.


## What I did not read or run

- I read every line of node_field.rs only in part (the Setup and the
  residual paths, against ChField.h); face.rs, stress.rs, heat.rs,
  thermal_model.rs, conduction.rs and builder.rs changes were read only
  where a defect claim or a mutation pointed. The .mjs replays other than
  field_arrays and field_drawer were run, not read.
- No finite-difference tangent test was added for the three ChFEModel
  forms: their residual and tangent replays predate this lane
  (field-model, field-thermal, field-thermo-model, field-newton) and were
  not part of the diff.
- 22 closed rows sampled, not 40.
- rust/audit-rows.mjs is not on the branch; its checks were not run.

## Also fixed in passing

- `src/tests/rust/field-drawer.sh` (new) sets the Chrono data path, so the
  colormap warning of ChVisualModelMesh does not reach the CSV.

## Defects for other lanes

- `rust/tests/driveline_locks.rs:167` (lane wheeled-powertrain or
  stack-green, "driveline_locks variant 3"): variant 0, step 0 gives speed
  6.160849608249919e-11 where the test expects the compiled value; the Wasm
  replay gives 0.7479339603348847 against 0.7479339603964932.
- `rust/tests/wheeled_relocate.rs:161` (lane wheeled-powertrain): column 15
  at row 340 gives -0.18616312918920894 against the compiled
  -0.19986711878129698.
