READY: 2a4c6eb2bc

# Lane fea-rest3: element and section headers of src/chrono/fea

Branch `rust-fea-rest3`, last pushed commit `2a4c6eb2bc`, with main `b7f73f4b` merged in.

## Open rows

`src/chrono/fea` without `multiphysics`: 357 open rows before the lane, 77 now. 65 of them are ChMesh.h (lane system-mesh). 12 are in the headers of this lane:

| Header | Rows | What they wait for |
| --- | --- | --- |
| ChFfrfBody.h | 142 AddContactNodeCloud; 165, 167, 169 checkpoint; 173 to 176 AABB and collision models | The body with contact surfaces in a system (lane system-mesh) |
| ChBuilderBeam.h | 319, 322, 371, 374: both extruder classes and their constructors | A step of Euler and IGA beams with a ChLinkMotorLinearSpeed on a node |

Seven extruder rows (334, 339, 342, 345, 387, 396, 399) are closed with a layout: the replay gets the node positions of the compiled runs. As the lead asked, each of the seven has a planted fault that makes a test fail. The fault in SetContact of the Euler extruder was not found at first; commit `2a4c6eb2` changes the fixture so that it is.

## Ported

Errors are the largest measured ones. They are the same natively and in Wasm unless both are given.

| Classes | Fixture | Rows | Largest error |
| --- | --- | ---: | --- |
| Loadable, state and node queries of 19 element classes | fea-element-nodes | 315 | state 1.1e-16, increment 1.1e-16 |
| Section queries of the ANCF shells, beams, bricks and cable | fea-ancf-queries | 95 | frames 2.2e-16, masses 7.2e-15, EAS state 1.0e-12, brick 1.8e-13 |
| ChElementBeam, Euler, IGA, tapered FPM | fea-beam-queries | 65 | forces 2.0e-11 N of up to 535 N, wrench 2.6e-11, matrix 1.2e-12, matrix by differences 1.7e-8 |
| ChElementShellReissner4, ChElementTetraCorot_4 and _10 | fea-element-queries | 36 | points 9.7e-16 native, 1.1e-15 Wasm; forces 1.2e-10 N of up to 7.0e4 N; strain matrix at the documented points 1.8e-8 |
| ChContinuumMaterial.h, ChMaterialFEA and the electrostatic, Poisson and thermal continua | fea-continuum | 40 | 7.5e-20 of the row scale |
| ChBeamSectionEuler.h, all sections, inertia switches and artificial inertia | euler-section | 121 | closed forms 1.1e-15, forward differences 1.2e-8, values 2.1e-16; spinning beams 6.1e-16 m, 4.7e-14 rad, 3.1e-11 N native; 5.0e-16 m, 3.0e-14 rad, 2.9e-11 N Wasm |
| ChFfrfReduction.h, Build and BuildWithRotations from a mesh | fea-ffrf-mesh | 255 | operators 1.5e-15, reduction 5.3e-12, exact against compiled quadratic rule 1.2e-8 |
| ChFfrfBody.h, timing and loads | fea-ffrf-body | 96 | loads 1.6e-13, evaluation 1.8e-13, 40 steps 4.5e-12 native, 4.55e-12 Wasm |
| ChContactSurfaceMesh::AddFacesFromBoundary | fea-boundary-faces | 508 | 395 faces equal |
| ChMeshFileLoader (ANCF and BST shells), ChMeshExporter | fea-mesh-files | 2003 | nodes 4.3e-16, BST forces 6.5e-16, residual 3.7e-16, KRM by differences 2.5e-7 (all relative), VTK texts equal |
| ChExtruderBeamEuler, ChExtruderBeamIGA (layout) | fea-extruder | 897 | 49 nodes 3.2e-17 m, 452 knots equal |

Memory after the largest accepted input: boundary faces 76 MiB, frame export 89 MiB, Medit shells 30 MiB, extruder 26 MiB, FFRF mesh 31 MiB.

## C++ defects

The documented result is the default and `compiled_quirks` gives the compiled one, unless the line says otherwise.

1. ChElementHexaANCF_3813.cpp:1830: LoadableStateIncrement uses `off_x + 3 * 1` for every node. Any increment of nodes B to H.
2. ChElementTetraCorot_4.h:306, 309: the scalar element returns 12 coordinates for four field values.
3. GetNumCoordsPosLevelActive of the ANCF elements counts fixed slopes; 3813 and 3813_9 return 0.
4. ChElementHexaANCF_3813_9.h:198: IsSubBlockActive(8) reads past the nodes.
5. ChElementShellANCF_3423.cpp:1564, ChElementShellReissner4.cpp:1173 and the BST shell: EvaluateSectionVelNorm adds to its result argument. Call it twice with one vector.
6. Empty bodies: EvaluateSectionDisplacement of ANCF 3243.h:223, 3333.h:226, 3443.h:257, 3833.h:281, 3843.h:243; ChElementBeamIGA.h:163, 222, 226; ChElementBeamEuler.h:193; ChElementBeamTaperedTimoshenkoFPM.h:129; ChElementCableANCF.cpp:712.
7. ChElementShellANCF_3423.cpp:1469 and ChElementShellReissner4.cpp:1106: the section displacement is the absolute position. ChElementShellReissner4.cpp:1116: EvaluateSectionFrame gives the identity rotation.
8. ChElementBeamTaperedTimoshenkoFPM.cpp:428-452: ComputeNF ignores U and assigns 12 values to segments of 6. F = (3, -2, 5, 0.7, -1.1, 0.4), U = 0.3.
9. ChElementBeam.h:65: SetRestLength after SetupInitial changes only `length` of an Euler or tapered beam (ChElementBeamEuler.cpp:463).
10. ChElementShellReissner4.cpp:404, 422: SetAsNeutral has no effect on an element in use.
11. ChBeamSectionEuler.cpp: the quadratic torque of EulerAdvancedGeneric leaves out moments that its Ri contains, and EulerSimple has Ri without the torque. The port matches this and the README says so.
12. ChMeshFileLoader.cpp:628-650: the corner areas of the third and fourth node are exchanged. Quadrilateral (0,0,0), (4,0,0), (3,2,0), (0,1,0): areas 0.75 and 1.75 in place of 1.75 and 0.75. Line 677: a vertex without a quadrilateral gives 0/0 (the port refuses it). Line 479: the material is never used.
13. ChMeshFileLoader.cpp:761-794: an edge of one triangle reads `v_indices[-1]`. Undefined, so there is no compiled mode; the port gives no neighbour. Any open surface.
14. ChMeshExporter.cpp:47, 121: elements of other types are counted without a line. Lines 155-163: CELL_DATA leaves out the bricks. Lines 167-187: a brick repeats the numbers of the element before, a cable its third strain.
15. ChBuilderBeam.cpp:749, 863: a new node counts the outlet position twice. Outlet at (0.004, -0.002, 0.003). Line 955: IGA nodes before the first element get no contact node. Order 2 with SetContact at the start.

AddFacesFromBoundary ignores `sphere_swept` for ANCF beams and cables, takes the box diagonal for a circular cable and skips the middle node of ANCF 3333. The port matches this.

## Rust defects

Fixed: `ContactSurface::add_face` gave a free edge the opposite vertex as wing node (ChContactSurfaceMesh.cpp:897-899 gives the first vertex of the edge). `ShellBst::set_nodes` refused one far vertex on two edges, which a tetrahedron has. `writeFeaFrame` took a cell text of 16 MiB and reached 122 MiB; the text now ends at 5400040 bytes.

## Defects for other lanes

- rust/web/chrono.mjs:6234 and :20265 (the mesh wrappers, lanes system-mesh and fea-step3): `addBar` without `damping` gives 0; ChElementBar.cpp:20 gives 0.01. Input: `addBar(0, 1, { area: 1, density: 2, young: 64 })`. The right default is 0.01. About 20 calls in the Wasm tests leave it out and need `damping: 0` in the same commit.

Not fixed in this lane: `average_stiffness` (rust/src/beam/timoshenko.rs:270) of two default FPM sections gives 1 for the two shear terms where compiled C++ gives 0. The C++ default object has GAyy = GAzz = 0 beside a unit matrix. The port keeps the documented law and rust/tests/fea_sections.rs asserts the difference, but there is no `compiled_quirks` mode for it.

## Reused, removed, new

- Reused: the loadable and generic element traits, `Reduction::build_from_matrices`, `crate::timer::Timer`, the Cosserat inertia for the principal moments, the Medit and Wavefront parsers, `surface::edge_faces`, `cxx_text::general`, the face tables of the elements, and `unshared`, taken out of the field builder.
- Removed: the gyroscopic flag of the Euler element, now a field of `SectionMass`; the Cosserat forward differences moved to `SectionMass::inertia_with`.
- New: `fea/elements/loadable.rs`, `ancf_core/solid/section.rs`, `beam/euler/member.rs`, `beam/euler/simple.rs`, `beam/cosserat/iga/section.rs`, `shell_reissner/section.rs`, `ffrf/reduction/mesh.rs`, `fea/contact/boundary.rs`, `fea/export.rs`, `fea/builder/extruder.rs`, `mesh_io/shells.rs`. No new system bit of CompiledQuirks.

## Last gate

| Step | Result |
| --- | --- |
| 1 `cargo fmt --check` | passes |
| 2 `cargo doc` with `-D warnings` | passes |
| 3 clippy, all targets | passes |
| 4 whole test suite | 1078 of 1078 test binaries and the doc tests pass, `wheeled_sync` and `vehicle_cosim_wheeled` included |
| 5 clippy, wasm32 | passes |
| 6 runtime package and `check-wasm.sh` | passes |
| 7 "Prepare standalone package" | every command passes, in two parts (see below) |
| 8 `check-portable.sh` | passes |

How it ran:
- Step 4 was built with `cargo test --no-run`; its binaries then ran three at a time, and the doc tests by themselves. A restart of the machine stopped the first run of the binaries, so all of them ran again.
- Steps 6 and 7 ran in exported copies of the branch.
- Step 7 stopped twice with EEXIST, because the copy still held output files of an earlier run. In a fresh copy of the last commit all commands up to `node heating.mjs` passed. The last two, `node resume.mjs` and `cmp`, then passed with a new output name.
- Steps 1 to 3 and the test build are from `77de4b75`. The two commits after it change one line of boundary_fuzz.mjs and the fixture, generator and audit of the extruder, and no Rust source. The extruder replays ran again on the last commit.
- An extra Wasm build outside of the gate was killed for lack of memory; the build of step 6 passed.

One command broke the rule against `rm`: `rm -f /dev/null`, typed by mistake, replaced the device of the container by an empty file. It was restored at once with `mknod` (character device 1:3, mode 666). No file of the repository was touched.
