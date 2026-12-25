READY: ae1bb0d27

# Report of the lane fea-multiphysics2

Branch `rust-fea-multiphysics2`, last pushed commit `ae1bb0d27`, `origin/main` merged (no commit of main is missing).
Open rows of `src/chrono/fea/multiphysics`: **86 before, 0 now** (937 entries).

## Ported

| Classes | Fixture (rows) | Largest error, native | Largest error, Wasm |
| --- | --- | --- | --- |
| ChLinkField, ChLinkFieldField outside of a system: C, Ct, right-hand sides, archive, frames, reaction | field-scalar-link (6) | 0 (exact) | 0 (174 values) |
| ChLinkFieldFrame: GetConstrainedBodyFrame, Update, archive | field-frame-link (10) | below its bound of 1e-15 | 2.0e-16 |
| ChSurfaceOfModel | field-builder (312) | within its bounds | 0.111 of the bound |
| ChFieldElement, Tetrahedron4, Hexahedron8 | field-elements (26) | below its bound of 1e-15 | 2.2e-16 |
| ChFEModelThermoDeformation with ChMaterial3DThermalStress, point data | field-thermo-plastic (15) | x 1.1e-15, dx 3.1e-14, v 5.6e-14, plastic 4.3e-14 | x 5.5e-16, dx 1.6e-14, v 5.6e-14, plastic 4.3e-14 |
| ChFEModel, ChFEModelImpl, Integrating, Generic | field-generic-model (60) | 6.2e-15 | 6.1e-15 (4,627 values) |
| ChVisualDataExtractor: quaternion template and wrappers | field-visual (14) | below its bound of 9e-17 | 9.3e-18 |
| ChVisualModelGlyphs, ChVisualModelMesh | field-glyphs (88) | values 3.4e-15, colors 0, axes 2.9e-15 | the same (2,347 values) |

Each generator of the table was run again with the same bytes, except as listed under "Not checked".
Memory at the largest inputs: glyphs and mesh 70.1 MiB, generic model 43 MiB (limit 96 MiB).
The largest mesh (2,000 hexahedra of order 10, 8 material-point properties) takes about 10 s in one release Wasm call; it is accepted without a lower limit.

Mutations: 53 changes of a sign, factor or branch, one at a time. Two leave every result unchanged: a guard whose
nonfinite input always reaches the result too, and a branch that could not be reached, which is removed. Every other one fails a test.

## C++ defects

The default follows the documentation; `compiled_quirks` repeats the class, each with a test, unless noted.

- ChLinkFieldNode.h:79: GetReactionOnNode of one node returns −react (react 0.625 gives −0.625); the pair returns +react.
- ChLinkFieldNode.cpp:130: IntLoadConstraint_C of ChLinkField ignores do_clamp (Qc 15.75 with recovery_clamp 0.125).
- ChLinkFieldNode.cpp:277: the violation of a pair adds the offset instead of subtracting it.
- ChLinkFieldNode.cpp:216, :420, :644: ArchiveOut and ArchiveIn have empty bodies. The port archives the values; no quirk.
- ChSurfaceOfModel.cpp:84: AddFacesFromBoundary keys a face by its first node only.
- ChFieldData.h:80: VisitTree does not stop at the first match (two quaternions: gives the last one).
- ChVisualDataExtractor.h:149, :269: IsDataAtNode of a wrapper returns the material-point flag; the glyphs of a wrapper of node data are missing.
- ChDrawer.h:543: a scalar at the material points stays 0 without a wrapper.
- ChDrawer.h:859: a vector at the material points stays 0 on the mesh.
- ChDrawer.h:378: a tensor has no color of its own. The default colors by the length of its eigenvalues: this is the lane's reading of "the last property", not a documented rule.
- ChFEModelThermoDeformation.h:505, :515: the stress extractors return nothing.
- ChMaterial3DStressViscoLinear.h:88, ChMaterial3DStressViscoNewton.h:88: ComputeTangentModulus writes through a null D. A compiled call with D = nullptr ends with SIGSEGV for both, so there is NO `compiled_quirks` result; the test takes the case without a damping factor.
- ChFEModel.h:305 with ChFEModelDeformation.h:142: point data are sized once, and a higher quadrature order after the first solve writes past their end. From reading the source, not from a compiled run; undefined, so NO `compiled_quirks` result. Test: `point_data_follows_the_quadrature`.
- ChFEModel.h:54: ChElementData::GetKRM is not virtual. Noted, no quirk.
- ChGlyphs.cpp:61: SetDrawMode adds a spare property "V", which the port keeps.

## Changes that other branches can meet

- `drawer::MeshModel::update` takes `compiled_quirks` as a second argument.
- The trait `FieldModel` has the new methods `node_reference`, `quadrature_order`, `point_states_at`, `auxiliary_data`.
- The export `field_drawer_query` takes three arguments and is in `rust/src/wasm/field_draw.rs`; `createFieldDrawer` keeps `build` and has `glyphs`.
- No new bit in `CompiledQuirks`; every quirk is an argument of its call.

## Reused, removed, new

- Reused: `glyphs::Glyphs`, `color::Colormap`, `TemperatureLink`, `NodeField`, the element shapes and quadratures.
- Replaced: the former `field_drawer_query` of `field_nodes.rs`.
- New: `scalar_link.rs`, `generic_model.rs`, `glyph_model.rs`, `wasm/field_draw.rs`; generators field-scalar-link, field-thermo-plastic, field-generic-model, field-glyphs.

## What remains

No row of the folder is open. No defect for another lane was found.

## Last gate on `ae1bb0d27`

1. `cargo fmt --check`: pass.
2. `cargo doc` with `-D warnings`: pass.
3. `cargo clippy --all-targets`: pass.
4. `cargo test --locked --no-fail-fast`: exit 0, 1,069 test binaries ok, none failed (with `wheeled_sync` and `vehicle_cosim_wheeled`).
5. `cargo clippy --target wasm32-unknown-unknown`: pass.
6. `package.sh --runtime` and `check-wasm.sh dist-runtime`: exit 0 (every `.mjs` replay, `web/test.mjs`, `boundary_fuzz.mjs`).
7. The checkpoint exchange and every command of "Prepare standalone package": exit 0, with its last `cmp`.
8. `check-portable.sh`: exit 0.

## Not checked

- The two field-link fixtures of the earlier lane (field-links, field-heat) were replayed, not generated again.
- The bounds of field-visual and field-drawer were tightened after the first measurement (to 9e-17 and 4e-15); no bound was raised.
