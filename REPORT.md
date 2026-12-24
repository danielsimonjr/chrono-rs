# fea-multiphysics lane: report

Scope: the 38 headers of `src/chrono/fea/multiphysics` (937 audit entries).

| | Open entries (Rust column) | Open in any column |
| --- | ---: | ---: |
| Before | 553 | — |
| After | 105 | 113 |

Overall audit totals after the lane (check-parity): 8148 open, 3373 not applicable, 19344 closed (70.4% of the applicable closed).

## Classes ported

Each fixture comes from a compiled C++ generator (`src/tests/rust/<fixture>.sh BUILD OUT`,
headerless CSV with 17 significant digits). It is replayed natively (`rust/tests/<fixture>.rs`) and
through WebAssembly (`rust/tests/<fixture>.mjs`), with the tolerance declared before the comparison.

| Fixture | C++ classes | Samples | Largest error native / Wasm | Tolerance |
| --- | --- | ---: | --- | --- |
| field-properties | ChMaterial3DStressStVenant, NeoHookean, ViscoLinear, ViscoNewton, Parallel; ChMaterial3DThermalLinear, Nonlinear; ChMaterial3DThermalStress; the four heat loaders (getters, defaults) | 34 rows, 146 values | 0 / 0 | 1e-15 relative |
| field-nodes | ChField, ChFieldData (scalar, vector, temperature, electric potential, Pos3D, generic N), ChNodeFEAfieldXYZ: offsets, gather and scatter, residuals, lumped mass, descriptor exchange | 265 rows, 1450 values | exact / exact | exact |
| field-elements | ChFieldElement, the tetrahedron and hexahedron elements and faces, ChFieldElementLine/Surface fallbacks, ChFieldElementLoadableVolume/Surface | 24 rows, 875 values | 2.2e-16 / 2.2e-16 | 4 ulp (1e-15) |
| field-models | ChFEModel bookkeeping on ChFEModelDeformation, ChFEModelThermal, ChFEModelThermoDeformation | 26 rows, 572 values | exact / exact | exact |
| field-frame-link | ChLinkFieldFrame (a field node joined to a body) | 8 rows, 236 values | exact / 2.0e-16 | 1e-15 relative |
| field-extractors | the material-point extractors of the field models (F, C, B, E, e, S, Cauchy stress; heat flux) | 27 rows, 1188 values | 4.1e-15 / 4.1e-15 | 1e-13 of each tensor's largest entry |
| field-arrays | Ch3DArrayOfItems, Ch2DArrayOfItems (ChBuilderVolume) | 7 rows | exact / exact | exact |
| field-visual | ChVisualDataExtractor: node extractors, VectorToScalar, TensorToScalar, location flags | 9 rows, 192 values | 9.3e-18 / 9.3e-18 | 1e-14 of the row's largest entry |

Mutation checks: each of these changes fails a test:
- the face Jacobian norm;
- the loadable increment offset;
- the node-count quirk (sum changed to max);
- the removed-element filter of the thermal residual;
- the sign of the body Jacobian of the frame link;
- the clamp branch of the frame link;
- the Voigt-to-tensor map of the extractors;
- the flat index of the arrays;
- the ½ of von Mises;
- the lower triangle read by the eigen solve;
- the quirk branch of the location flags.

## C++ defects

The documented behaviour is the default; `compiled_quirks` gives the compiled result where the two differ.

| File:line | Defect | Failing input |
| --- | --- | --- |
| ChNodeFEAfieldXYZ.h:38 | The copy constructor drops the reference position | Copy a node with a non-zero reference position: the copy has the default reference |
| ChFieldElement.cpp:39 | The surface fallback ComputeJ returns \|J₀\| instead of the area scale; dNde is sized with one row but read for two | The surface triangle of field-elements: 2.1213 against 3.18198 |
| ChFieldElementTetrahedron4Face.h:93 | Face 3 takes the parametric directions of face 2 | ComputeJ of face 3 of any tetrahedron |
| ChField.h:101 | GetNodeDataPointer inserts a node that the field does not hold | Ask for a node that was never added: the field grows by one |
| ChField.h:169 | The node offsets are set only in Setup and uninitialized before it | Read an offset before Setup |
| ChMaterial3DStressStVenant.h:45, ChMaterial3DStressNeoHookean.h:44 | The constructors drop the density argument | Construct with a density other than the default: GetDensity gives the default |
| ChFEModel.h:249 | ElementData inserts an element that the model does not hold | ElementData of a foreign element: the model gains an element |
| ChFEModel.h:326 | GetNumNodes sums the node counts of the elements, so shared nodes are counted again | The mesh of field-models: 16 against 12 distinct nodes |
| ChFEModel.h:331–333 | The coordinate counts read 0 until InitialDataSetup | Ask for the counts right after adding fields |
| ChFEModelThermoDeformation.h:505 and :515 | The S and Cauchy stress extractors take the data type of ChFEModelDeformation and return nothing | Extract S at any point of a thermo-deformation model |
| ChFEModelThermal.h:193 | PointUpdateEndStep is empty, so the thermal point data is never committed | Any end-of-step update of a thermal model |
| ChLinkFieldNode.cpp:619 | The rotational Jacobian of ChLinkFieldFrame uses the node position, not the attachment point (the two agree only where the constraint holds) | A node away from its attachment point |
| ChBuilderVolume.h:54 (and :90) | at() indexes the flat list without a bounds check, so an index beyond its dimension reads another item | at(0, 0, 4) of a 2×3×4 array reads item (0, 1, 0) |
| ChVisualDataExtractor.h:149 and :269 | IsDataAtNode of VectorToScalar and TensorToScalar returns the material-point flag of the wrapped extractor | ExtractPos().X().IsDataAtNode() is false; Tensor().VonMises().IsDataAtNode() is true |
| ChVisualDataExtractor.h:232–246 (suspect) | PRINCIPAL_n returns √ of the n-th smallest eigenvalue, so a negative principal stress gives NaN. Ported as compiled because the header documents nothing else | Tensor 1 of field-visual (eigenvalues −5.79, 1.26, 3.52): Principal1 = NaN |

## What remains (113 entries open in some column)

- **ChDrawer.h (36):** the drawing back-end, which the Rust port does not have.
- **ChFEModel.h (31):** the ChSystem state exchange (IntStateGather/Scatter/Increment, IntToDescriptor, IntLoadLumpedMass_Md) and Setup/Update; the generic model template ChFEModelGeneric/ChFEModelIntegrating with its tuple helpers; the per-element data objects (ChElementData, KRM); the diagonal-scaling lumped mass.
- **ChLinkFieldNode.h (19):** archive in/out; the explicit-stepper descriptor path (ConstraintsBiLoad_C/Ct); IntLoadConstraint_Ct; the frames of the scalar links; GetConstrainedBodyFrame and Update of the frame link; the forward declaration of ChIndexedNodes.
- **ChVisualDataExtractor.h (8):** the quaternion template, because no multiphysics data type yields a quaternion.
- **ChSurfaceOfModel.h (4):** model surfaces.
- **Other headers (15):** a few entries in ChFieldElement, ChFieldElementHexahedron8, ChFieldElementTetrahedron4, ChFEModelThermoDeformation and the stress materials (point-state Int* hooks that need a material local to the generator).

## Reused, removed, new

- **Reused:**
  - `field::stress` (determinant, Voigt, materials);
  - `eigen3::symmetric_eigen` for the eigenvalues;
  - `math::Vec3`, `rotation::Matrix33::from_quaternion` and `Coordsys::inverse_transform_coordsys` for the frame link;
  - the point pass of the internal loads (`for_each_point`) for the extractors;
  - the flux pass of heat_loads (`for_each_flux`) for the heat flux;
  - the face axes of `heat` for the faces;
  - the node and cell grids of `VolumeBox`, now sharing `flat_index3` with the arrays.
- **Removed:** the duplicated index closures of VolumeBox (replaced by `flat_index3`).
- **New:**
  - `field::node_field`, `field::face`, `field::fe_model` (the FieldModel trait for the three models), `field::frame_link` and `field::visual`;
  - `builder::{Array3, Array2, MAX_ARRAY_ITEMS}`;
  - the point_tensors/heat_flux_points methods of the models;
  - the Wasm exports in `wasm/field_nodes.rs` and the JavaScript `createNodeField`, `createFieldModel`, `createFieldFrameLink`, `createFieldArray` and `createFieldVisual`.

## Last pushed commit

`aa60ce499` on `rust-fea-multiphysics` (Mark the destructors and the scalar-field declaration of the field links n/a). It merges port-chain at `9d484bc47`.

## Gates

Run on the final state, after merging port-chain at `9d484bc47`:

- **Before every push:**
  - clippy, native with all targets and wasm32 (`-D warnings`);
  - `cargo doc` with `-D warnings`;
  - rustfmt;
  - the tests of the changed modules;
  - the release Wasm build and the `.mjs` replays;
  - `node rust/check-parity.mjs`.
- **`cargo test --locked --no-fail-fast`:** 6272 passed, 3 failed, 1 ignored. The failures:
  - `vehicle_cosim_wheeled`: known.
  - `rounded_solids`, `archives_retain_authored_sweep_and_reject_invalid_dimensions`, rounded_solids.rs:98: `RoundedBox::from_archive` accepts a zero dimension.
  - `terrain_fea`, `fea_terrain_matches_the_compiled_class`, terrain_fea.rs:67: step 0.1996032962075583 against 0.19955958947615884.

  Both unknown failures reproduce the same way on a tree exported from `origin/port-chain` at `9d484bc47`. They come from port-chain, not from this lane, which does not touch either module. `wheeled_sync` passed in this run.
- **Passed:**
  - `node rust/web/test.mjs`;
  - `node rust/tests/boundary_fuzz.mjs` (0 defects, 458 distinct exports or methods);
  - the eight lane replays through WebAssembly;
  - `bash rust/check-portable.sh`;
  - `node rust/check-parity.mjs`.
- **Prepare standalone package (every command of the step):** passed. Its last command (`cmp ../target/wasm.bin ../target/replay.bin`) reads `target/wasm.bin`, which the earlier workflow step "Verify native and WebAssembly checkpoint exchange" writes. That step's three checkpoint commands were run first (with the release Wasm in place of `dist-runtime/chrono_rs.wasm`); then `resume.mjs` and `cmp` passed.

Known failing tests: `wheeled_sync` and `vehicle_cosim_wheeled`.
