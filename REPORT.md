# Lane fea-sections: report

Branch `rust-fea-sections`. Open audit entries over the whole tree went
from 7855 at the start to 7682 before the last merge of port-chain (173
rows closed by this lane); after merging the newest port-chain the tree
counts 6412 open.

## Closed headers and fixtures

Every fixture is written by `src/tests/rust/fea-sections.sh BUILD OUT`
(17 significant digits) and replayed by `rust/tests/fea_sections.rs`
(native) and `rust/tests/fea_sections.mjs` (Wasm), with rejection tests.
The bounds below are the asserted ones; both sides pass them.

| Class or header | Fixture | Rows | Largest error (native / Wasm) |
| --- | --- | ---: | --- |
| ChBeamSectionShape, ChBeamSectionShapeCircular, -Rectangular, -Polyline; ChBeamSection drawing profile | fea-sections-shape.csv | 69 | 1e-15 / 1e-15 |
| ChBeamSectionCosserat and its laws (Simple, Generic, AdvancedGeneric, Mesh, FPM, Rayleigh damping, inertias, Massref, plasticity) | fea-sections-cosserat.csv | 70 | relative 1e-14 (plastic tangent 1e-6, forward differences) / same |
| ChBeamSectionTaperedTimoshenkoFPM, default FPM section | fea-sections-tapered.csv | 4 | exact; laws at eta 0.3 within 1e-15 / same |
| ChRotUtils tables; ChGaussPoint; ChGaussIntegrationRule::SetIntOnLine; ChMatrixCorotation (both overloads); ChElementTetrahedron; ChElementCorotational (TetraCorot_10, HexaCorot_8); ChElementSpring and ChElementBar getters | fea-sections-misc.csv | 13 | exact; corotation 1e-15; rotations 1e-14 / same |
| ChBuilderBeamTaperedTimoshenko, ChBuilderBeamTaperedTimoshenkoFPM, one-end ChBuilderBeamEuler, ChBuilderCableANCF | fea-sections-builder.csv | 7 | 1e-15 / 1e-15 |
| ChMaterialShellReissner plasticity (JavaScript side) | fea-reissner-plastic.csv (existing) | 43 | 5.1e-12 / 5.06e-12 (6093 values) |
| ChElementBeam (ANCF cable) | fea-cable-element.csv (existing) | existing | 1e-11 bound; Wasm 1.04e-15 closed form |

## C++ defects (documented behaviour is the default)

- ChBeamSectionShape.cpp:35, `ChBeamSectionShape::GetAABB`: the inner
  loop increments `++nl` instead of `++np`. Any polyline shape reads past
  its lines (undefined). The port returns the extremes of the points; no
  quirk option, since the C++ result is undefined.
- ChBeamSectionCosserat.h:1358, `ChInertiaCosseratMassref::SetInertiasPerUnitLength`
  calls the virtual `GetMainInertiasInMassReference`, which reads back its
  own cache. Input: SetMassPerUnitLength(2), SetCenterOfMass(0.01, -0.02),
  SetInertiasPerUnitLength(0.3, 0.5, -0.05) leaves the main inertias at
  (1, 1, 0). `compiled_quirks` gives the C++ result.
- ChBeamSectionTaperedTimoshenkoFPM.h:48 with .cpp:26-27: the default
  section sets a unit Klaw but leaves GAyy = GAzz = 0, so the average FPM
  of two default sections has 0 at entries 7 and 14. The port reads the
  Klaw diagonal, as SetStiffnessMatrixFPM documents (asserted).
- ChGaussPoint.cpp:20: MatrB is allocated 1 x 1 with its entry left
  uninitialised and never freed. The port stores zero.
- ChBuilderBeam.cpp:336-337, the connectivity overload of
  ChBuilderCableANCF::BuildBeam: node_nbrs grows by N + 1 entries but is
  indexed by mesh node index, so a mesh with more nodes than node_nbrs
  entries (input: three mesh nodes, empty node_nbrs) writes past the
  list. The port refuses that input with the lists unchanged.
- ChElementBar.cpp:20: the C++ default Rayleigh damping is 0.01, while the
  JavaScript `addBar` defaults to 0. Not changed (existing API of another
  lane's tests); noted here.
- A defect of the port itself, fixed: `render::fea::polyline_section`
  turned a zero chord into the X axis; it now follows the C++ arithmetic
  and refuses zero chords (commit 849612bb).

## What remains, and why

- ChBeamSectionEuler.h (29 rows): needs a redesign of SectionMass (the
  artificial inertia factor, per-class gyroscopic terms, the inertia
  switches) in beam files shared with fea-step3.
- ChBuilderBeam.h (11 rows): the extruders ChExtruderBeamEuler and
  ChExtruderBeamIGA need a linear motor on the newest node and node-cloud
  contact inside a stepping system.
- ChElementBeam.h (4 rows): SetRestLength, SetImposedRotation,
  ClearImposedRotation (no imposed rotation in the Rust beams) and
  EvaluateSectionForceTorque (empty in the cable).
- ChElementANCF.h (2 rows): the abstract base and its constructor; no
  shared interface was written.
- The Loadable and sub-block rows of the element headers (ChElementShellANCF_*,
  ChElementHexaANCF_*, ChElementBeamANCF_*, ChElementCableANCF,
  ChElementBeamEuler, ChElementShellReissner4, ChElementTetraCorot_*,
  ChElementBeamIGA): they need the mesh element interface of
  `fea::step` for these element kinds. Budget.

## Reused, removed, new

- Reused: render::fea profiles (section shapes), beam::cosserat laws and
  plasticity, beam::timoshenko, basis::Basis3 (beam frames),
  ancf_core::chrono_normalized, matrix::DenseMatrix, the element types of
  tetra10, hexa, spring, fea::Mesh and beam::ancf.
- Removed: the JavaScript copy of the Reissner test model in
  fea_reissner_plastic.mjs (now the Rust `StressCap` through Wasm), and
  the test-local `Cap` of fea_reissner_plastic.rs.
- New: fea::sections (+ cosserat), fea::corotation, fea::element_traits
  (TetrahedronElement, CorotationalElement, BeamElement), fea::builder,
  shell_reissner::StressCap, GaussPoint fields and accessors, Wasm
  exports in wasm/fea_sections.rs and next to the element exports, and the
  JavaScript functions createSectionShape, createBeamSection,
  createCosseratSimple, createCosseratBeamSection, createGaussPoint,
  createMatrixCorotation, buildBeamSegment, buildCableSegment and the
  new members of existing factories.

## Gates

Last pushed commit of the lane branch: ff06551f (merge of the newest
port-chain into rust-fea-sections; lane commits c57452a3 and cc66e695).

- Passed: both clippy runs, the doc build, rustfmt, check-parity, the
  tests of every changed module (native and Wasm), `node rust/web/test.mjs`,
  `node rust/tests/boundary_fuzz.mjs` (0 defects), `rust/check-portable.sh`
  on the merged tree, and the "Prepare standalone package" steps.
- The package steps ran in an exported copy under /tmp/lane (they write
  outputs into the source root). Their last line compares with
  `target/wasm.bin`, which an earlier workflow step writes; that step was
  run by hand there, then the comparison passed.
- Full `cargo test --locked --no-fail-fast` on the merged tree: two
  targets fail, both outside this lane and unchanged by it (no diff from
  port-chain in their sources): `driveline_locks`
  (locks_and_torques_match_cpp: variant 0, step 0, speed 6.2e-11) and
  `wheeled_relocate` (relocation_matches_the_compiled_vehicle: column
  errors up to 5.2e-4). The known failures named by the lead notes,
  `wheeled_sync` and `vehicle_cosim_wheeled`, are known and not this
  lane's.
- The merge commit ff06551f carries git's default message, without the
  co-author line (no amend allowed).
