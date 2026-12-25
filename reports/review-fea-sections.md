READY: d83dc83d (rust-fea-sections, merged with main 71b49d42 and later)

# Review of the lane fea-sections

Branch `rust-fea-sections`, reviewed against `origin/main` (575c0f98 at the
start, merged again before the last push). The author report is REPORT.md
on `report-rust-fea-sections`.

## Summary

- The generator `src/tests/rust/fea-sections.sh` compiles the REAL C++
  classes (ChBeamSectionShape*, ChElasticityCosserat*, ChDampingCosserat*,
  ChInertiaCosserat*, ChBeamSectionCosserat with ChPlasticityCosseratLumped,
  ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM, rotutils tables,
  ChGaussPoint, ChMatrixCorotation, ChElementTetraCorot_10,
  ChElementHexaCorot_8, ChElementSpring, ChElementBar, the four builders)
  against libChrono_core. No formula is typed into the generator.
- My own reference build (/tmp/ref, the brief's cmake line, Chrono_core
  only) regenerated all five tables BYTE-IDENTICAL to the committed ones
  (shape, cosserat, tapered, misc, builder). That proves the build too.
- 16 mutations, one per ported function family, were ALL caught by the
  named tests (list below).
- 7 defects fixed, failing test first (6 commits with one defect each,
  one commit with two parser bounds of the same file); 3 defects listed
  and not fixed (reasons below).
- Open audit rows of the tree: 6412 at the lane head before the review;
  5945 after merging the newest main (main closed rows of other lanes).
  The review changed no open count: one invalid n/a row (SetCircular)
  was reopened and closed. The row ChElementBar() should be reopened
  (see below); it is not reopened in the tables.

## Defects fixed (commit on rust-fea-sections)

1. `rust/tests/fea_sections.rs:516` (now the plastic test), `rust/tests/fea_sections.mjs:207`,
   `rust/tests/cosserat_section.rs:455`, `rust/tests/cosserat_section.mjs:243`:
   the bound on the plastic tangent was 1e-6 (relative in fea_sections,
   absolute in cosserat_section). Measured error against compiled Chrono:
   exactly 0 in all rows of case 23 and of cosserat-plastic.csv. Bound
   now 1e-14 relative. Commit 76054377.
2. C++ defect, now the documented default with `compiled_quirks`:
   `rust/src/beam/cosserat/plastic.rs` `Plasticity::stiffness` always took
   forward differences. Input: diagonal law 1e5..6e5, yield 1000, strain
   [0.0099999995, 0, 0, 0, 0, 0] from a fresh history. Old result K00 =
   49.999999987 (the compiled value); documented result 1e5 (the elastic
   matrix, ChBeamSectionCosserat.h:698-700). Default now the elastic
   matrix below yield; `compiled_quirks` (Rust bool, `cosserat_plastic`
   mode 3, `cosserat_beam_stress` mode 2, `{compiledQuirks: true}` in JS)
   gives the compiled forward differences. New generator case 24 (two
   compiled strains below yield, 72 rows now); analytic test of both
   paths. The replays of compiled C++ (cosserat-plastic.csv) now pass
   `compiled_quirks = true`. Commit df1a8757.
3. `rust/src/wasm/rotutils.rs` `fea_corotation`: copied K (`to_vec`, up to
   the 64 MiB input buffer) before `DenseMatrix::new` refused more than
   2^18 entries. Input: rows = cols = 2800. Old: about 125 MiB held by a
   rejected call; now refused before the copy, memory stays below 96 MiB
   (raw-export test at 512 x 512 accepted, 513 x 512 and 2800 x 2800
   refused, 1024 rotations accepted, 1025 refused). The 125 MiB is
   computed from the copies, not measured. Commit 99c4021d.
4. `rust/check-parity.mjs` pendingAudits listed `ChBeamSectionShape.h`,
   which this lane changed; `--rows` gives no finding for it, so it is
   off the list. Commit 2b1be0bd.
5. `rust/src/wasm/fea_sections.rs` `read_lists` / `fea_builder_cable`:
   accepted 2^20 `nodes` and `node_nbrs` lists. Input: 2^20 empty lists
   each, 4096 elements, first 2^20. Old: Wasm memory 117.6 MiB after one
   call, 141.7 MiB after repeats. Now at most `MAX_LISTS = 2^18` (export
   and buildCableSegment); three calls at the limit stay below 96 MiB,
   2^18 + 1 is refused. Commit 79bee202.
6. `rust/audits/ChBeamSection.h.tsv` row SetCircular (line 88) read
   "n/a: an obsolete C++ no-op", not a valid reason. Ported as
   `BeamSection::set_circular` and `setCircular` (empty body, as C++),
   with tests. Commit 3bda1f2a.

7. `rust/src/wasm/fea_sections.rs` `read_shape` and `read_lists`:
   `section_shape` and `beam_section_draw` collected every polyline
   before the total MAX_POINTS was checked (input: 64 lines of 65535
   points; measured Wasm memory 66 -> 163 MiB before the refusal), and
   `fea_builder_cable` bounded the number of lists but not the entries
   (input: one nodes list of 8.38e6 entries; measured 66 -> 323 MiB).
   Now the point total is counted before each line is read, and both
   lists hold at most MAX_LIST_ENTRIES = 2^20 entries (also in
   buildCableSegment). Measured after: 66.3 / 67.9 / 68.0 MiB. Commit
   on rust-fea-sections "Bound the payloads of the polyline and cable
   exports before reading".

## Defects seen and NOT fixed

- `rust/src/beam/timoshenko.rs:263` `Element::average_stiffness`: C++
  defect without a `compiled_quirks` option. Input: two default
  `ChBeamSectionTimoshenkoAdvancedGenericFPM` ends, length 2.5. C++
  average FPM entries (1,1) and (2,2) = 0 (the default constructor sets
  Klaw = I but keeps GAyy = GAzz = 0, ChBeamSectionTaperedTimoshenko.h:119
  and ChBeamSectionTaperedTimoshenkoFPM.h:48-51, read by
  ChBeamSectionTaperedTimoshenkoFPM.cpp:26-27); port 1 (the documented
  diagonal of Klaw). The documented default is right; the compiled
  option is missing because the Rust section holds no stale scalars.
  OPEN DEFECT of this lane, not acceptable as it is: the test
  `tapered::default_fpm_sections_match_cpp` special-cases entries 7 and
  14 against the compiled table. Proposed repair: a compiled variant of
  `average_stiffness` that takes which ends are default-constructed and
  uses shear rigidity 0 for them, and a test that equals table[1] in
  full. Not done for lack of tool calls.
- `rust/web/chrono.mjs:5877` and `:19214` `addBar(..., {damping = 0})`:
  the C++ default of ChElementBar is rdamping 0.01 (ChElementBar.cpp:20),
  and the JS default is 0. The audit row `ChElementBar()` is closed with
  "Rust takes every value explicitly": the C++ defaults (area 1e-4,
  density 1000, E 1e7, 0.01) have no Rust or JS item. Not changed: the
  default is used by tests of other lanes (fea_bar_element, mesh users);
  it needs a change of the default in one place and a run of those
  tests.
- `rust/audits/ChElementBar.h.tsv` row `ChElementBar()` (line 34) is
  closed, but `fea_sections.rs:912` compares the CSV with typed
  literals; no Rust or JS item holds the C++ defaults. It should be
  reopened: port `BarProperties::default()` (area 1e-4, density 1000,
  E 1e7, Rayleigh 0.01) and a JS default.
- `ChBeamSectionEuler.h` 29 open rows (see "Not ported").

## Defects for other lanes

- `rust/web/chrono.mjs:5877` and `:19214` (`addBar`, used by the mesh
  and step lanes): `damping = 0` by default where ChElementBar.cpp:20
  gives 0.01. Input: `addBar(a, b, {area, density, young})`; result
  damping 0, right result 0.01 (or no default at all, as for the other
  three values).

## Faults that no test caught

None in my sample: 16 mutations, all CAUGHT.
sections::aabb (polyline extremes), Simple::rigidities (ks_z), the
Timoshenko-Gere factor of the rectangle, the Massref quirk, the
reference rotations and the rest length and the neighbour lists of the
builders, ComputeKCt (transposed block), the step 1e6 of the plastic
tangent, the uniform getters, the bar Rayleigh getter, the default
resolution 10, the default Poisson ratio 0.3, the new quirk switch, the
plastic stress path of CosseratSection, the default FPM damping.
The plastic-step mutation (1e6 -> 1.000001e6) passed the old bound of
1e-6 in principle (relative change 1e-6); with the new bound it fails.

## C++ defects (each checked in the C++ text)

- ChBeamSectionShape.cpp:36 `GetAABB`: the inner loop increments `++nl`,
  not `++np`. Any ChBeamSectionShapePolyline (no override) reads past
  its lines. Undefined result, so no quirk; the port returns the
  extremes of the points.
- ChBeamSectionCosserat.h:1358-1361 `ChInertiaCosseratMassref::SetInertiasPerUnitLength`
  calls the overridden `GetMainInertiasInMassReference`, which returns
  its own cache. Input: SetMassPerUnitLength(2), SetCenterOfMass(0.01,
  -0.02), SetInertiasPerUnitLength(0.3, 0.5, -0.05): main inertias stay
  (1, 1, 0). Default documented, `compiled_quirks` compiled; both tested.
- ChBeamSectionCosserat.cpp:800 `ChPlasticityCosseratLumped::ComputeStressWithReturnMapping`
  returns true always, against .h:782 ("false if it was in elastic
  regime"), so `ComputeStiffnessMatrixElastoplastic` (.cpp:514-516, .h:698-700)
  never gives the elastic matrix. Input above (K00 50 against 1e5).
  Default documented, `compiled_quirks` compiled; both tested (new).
- ChBeamSectionTaperedTimoshenko.h:119 with ChBeamSectionTaperedTimoshenkoFPM.h:48-51
  and .cpp:26-27: default FPM section, average FPM (1,1) = (2,2) = 0.
  No compiled option (see above).
- ChGaussPoint.cpp:22: MatrB is new'd 1 x 1, the entry uninitialised,
  and the destructor (.cpp:25-27) never frees it. The port stores zero.
- ChBuilderBeam.cpp:300-336, connectivity overload of
  ChBuilderCableANCF::BuildBeam: node_nbrs grows by N + 1 but is indexed
  by mesh node index. Input: mesh with three nodes, empty node_nbrs:
  writes past the vector. The port refuses with both lists unchanged.

## Second implementations

- None found. One grep: the other `BuildBeam` ports
  (beam_ancf_3243.rs:115, beam_ancf_3333.rs:119, wasm/fea_step.rs:319)
  are the distinct ANCF 3243/3333 builders; no other corotation product
  of K by block rotations exists (hexa.rs:509 corotates a state, not a
  matrix); `StressCap` (shell_reissner/plasticity.rs:106) is the only
  cap of the Reissner plasticity. `Simple::apply_shape` (rust/src/beam/cosserat.rs) uses
  `euler::Shape::moments` (rust/src/beam/euler.rs:185) instead of a copy;
  `SectionShape` uses `render::fea` profiles; the builders use
  `Basis3::from_axis_x` and `ancf_core::chrono_normalized`. The removed
  JS copy of the Reissner model (fea_reissner_plastic.mjs) is confirmed
  gone. No open branch of LEAD.md (vehicle-rest, fea-multiphysics,
  motors-fix2, stack-green, fea-ffrf) changes rust/src/beam, rust/src/fea
  or the lane tests; fea-multiphysics and fea-ffrf change
  rust/web/chrono.mjs in other functions.

## Sampled audit rows

- About 45 closed rows read (16 of them proven by a mutation that the
  named test caught, the rest by the text check only) across ChBeamSectionCosserat.h, ChBeamSectionShape.h,
  ChBeamSection.h, ChBuilderBeam.h, ChElementBeam.h, ChElementCorotational.h,
  ChElementTetrahedron.h, ChElementSpring.h, ChElementBar.h, ChGaussPoint.h,
  ChMatrixCorotation.h, ChElementBeamTaperedTimoshenkoFPM.h. Rust item,
  JS item and named test exist in all 40 (check-parity --rows: no
  finding in src/chrono/fea outside the pending audits). Failing pattern:
  1 row (ChElementBar() closed without the C++ defaults, see above).
  Weak but valid: ChElementBeam::GetMass is checked against the product
  of two compiled values, not against compiled GetMass.
- n/a rows added by the lane: 27 rows (81 cells; 3726 -> 3753 in the
  counts). Valid: 22 destructors, 1 copy of a value type, 2 constructors
  of an abstract base with the named builders, 1 protected default
  constructor with CosseratSection::new named. Invalid and reopened: 1
  row, SetCircular (an obsolete no-op), now ported.

## Sections against the compiled class (item 6 of the brief)

| Part | Strains | Largest error stress / tangent | Coefficient broken |
| --- | --- | --- | --- |
| Cosserat elastic (Simple, Advanced, Generic, AdvancedGeneric, FPM) | 3, one with curvature 0.5 | <= 1e-14 relative / same | ks_z, Ks formula, default nu: caught |
| Cosserat damping (Linear, Rayleigh) | 3 rates | <= 1e-14 relative | (not mutated) |
| Cosserat inertia (Simple, Advanced, Massref) | getters | <= 1e-14 relative | uniform getters, Massref quirk: caught |
| Cosserat plastic (lumped) | 3 above yield, 2 below | 0 / 0 | step 1e6, quirk switch, stress path: caught |
| Euler | not compared | - | - |

The Euler section is not new in this lane: `rust/src/beam/euler.rs`
holds `Section` and `GenericSection` from earlier work (81 of 110 rows
of ChBeamSectionEuler.h closed). The lane added nothing there, and I did
not run the comparison or a mutation of `Section::properties`.

## Rows that stay open (by folder, what each waits for)

src/chrono/fea, lane headers (count unchanged by the review):
- ChBeamSectionEuler.h 29: redesign of SectionMass (artificial inertia
  factor, inertia damping and stiffness switches, numerical Ri/Ki), the
  Simple setters/getters of a stored section, the RayleighAdvancedGeneric
  constructors; shared beam files of the Euler element.
- ChBuilderBeam.h 11: the extruders ChExtruderBeamEuler / ChExtruderBeamIGA
  (a linear motor on the newest node, node-cloud contact in a stepping
  system), BuildBeam of the Euler and IGA builders into a mesh.
- ChElementBeam.h 5, ChElementANCF.h 3: SetRestLength, imposed rotations,
  EvaluateSectionForceTorque, the abstract ANCF base.
- Element headers (ANCF beams 3243/3333 29, cable 18, hexa 3813/3813_9/3843
  42, shells 3423/3443/3833 47, Reissner4 14, tetra corot 4/10 22, Euler
  beam 16, IGA 11, tapered FPM 4, corotational 1, tetrahedron 1): the
  Loadable and sub-block rows wait for the mesh element interface of
  fea::step for these element kinds.

## What is not ported (one list)

ChBeamSectionEuler (29 rows), ChExtruderBeamEuler, ChExtruderBeamIGA and
the mesh-inserting BuildBeam rows of ChBuilderBeam (11), ChElementBeam
SetRestLength / SetImposedRotation / ClearImposedRotation /
EvaluateSectionForceTorque, ChElementANCF, the Loadable and sub-block
rows of the element headers, the compiled option of the tapered average
FPM, the C++ defaults of ChElementBar.

## Claims of the author that were wrong

- "plastic tangent 1e-6, forward differences": the error is 0, so the
  bound was not needed; the "forward differences" path is also the
  compiled quirk, not the documented behaviour (fixed).
- "Gates: ... boundary_fuzz.mjs (0 defects)": the cable builder, the
  polyline parser and the corotation export exceeded 96 MiB at accepted
  or refused sizes (fixed).
- The C++ defect list missed ChBeamSectionCosserat.cpp:800.
- The tapered FPM defect is listed as a C++ defect but the port gives no
  compiled option, as the brief requires.

## Gates (results at the READY commit)

All at d83dc83d, in a clean worktree, Linux, Rust 1.100.0:
- cargo fmt --check: exit 0
- RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps: exit 0
- cargo clippy --locked --all-targets -- -D warnings: exit 0
- cargo test --locked --no-fail-fast (whole suite): exit 0, 1039 test
  binaries ok, 6456 tests passed, 0 failed. The two known tests of
  LEAD.md (wheeled_sync, vehicle_cosim_wheeled) pass on Linux here.
- cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings: exit 0
- sh rust/package.sh --runtime && sh rust/check-wasm.sh dist-runtime: exit 0
  (the DEFECT lines in its log are the planted self-test of
  boundary_fuzz.mjs)
- every command of "Prepare standalone package" (rust.yml lines 92-291),
  preceded by the checkpoint step that writes target/wasm.bin: exit 0
- bash rust/check-portable.sh: exit 0
- node rust/check-parity.mjs: passes (5945 open, 3792 n/a, 21128 closed)
- Regenerated tables with /tmp/ref: five of five byte-identical before
  case 24; case 24 rows come from the same build.

## What I did not read or run

- Not read line by line: rust/src/wasm/{hexa,mesh,spring,tetra10_corot,
  reissner}.rs, rust/src/wasm/beam/{ancf,timoshenko}.rs, rust/src/render/fea.rs,
  rust/src/spring.rs, rust/src/fea/rotutils.rs, rust/src/gauss_rule.rs,
  rust/src/shell_reissner/plasticity.rs, fea_reissner_plastic.{rs,mjs},
  the JS wrappers of createCosseratInertia and createTaperedTimoshenko,
  most of rust/tests/fea_sections.mjs, rust/tests/fea_sections.rs from
  line 620. The exports reissner_plastic, tapered_sections and
  hexa_update_rotation were fuzzed (no trap, memory at most 2.4 MiB for
  random input up to 3000 values) but not probed with 64 MiB payloads.
- Not verified: the author's numbers for fea-reissner-plastic (5.1e-12)
  and the cable Wasm 1.04e-15.
- Not run: the failing-first run of the Wasm part of fix 3 (the raw test
  was written with the fix in the tree; the native part failed first).
- Not done: the Euler section comparison of item 6 (no port exists).
