# Lane fea-contact: report

Branch `rust-fea-contact`, based on `origin/port-chain`, which is an ancestor of
the last pushed commit 101cc1d41.

## Classes ported, with their reference fixtures

Every fixture is a headerless CSV printed at 17 significant digits by a C++
generator under `src/tests/rust/`, which compiles against the reference
Chrono_core. A Rust test and a Node test replay the same file and include
rejection and limit tests.

| Fixture | Classes | Rows | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| fea-contactables | the eight contactable proxies of ChContactSurfaceNodeCloud, ChContactSurfaceSegmentSet and ChContactSurfaceMesh (ChContactNodeXYZ, ChContactNodeXYZRot, the segment and triangle proxies, xyz, xyzrot and field nodes) as one view, `Contactable` over `ContactProxy` and a node table | 71 | within the declared 1e-11 (the native test does not print its largest error) | 0 |
| fea-contact-surfaces | ChContactSurface, ChContactSurfaceNodeCloud (AddNode, AddAllNodes, AddNodesFromNodeSet), ChContactSurfaceSegmentSet (AddAllSegments), ChContactSurfaceMesh (AddFacesFromBoundary on triplets, ConstructFromTrimesh, OutputSimpleMesh, the collision models) | 69 | 0 (exact) | 0 (exact) |
| fea-node-links | ChLinkNodeFrame, ChLinkNodeFrameGeneric, ChLinkNodeSlopeFrame, ChLinkNodeNode, ChLinkNodeFace (point and triangle) | 41 | 3.3e-16 | 3.3e-16 |
| fea-tetra-faces | ChTetrahedronFace (GetNode, ShapeFunctions, the loadable interface, ComputeNF, ComputeNormal) | 24 | 0 | 0 |
| fea-mesh-surface | ChMeshSurface (AddFacesFromNodeSet on tetrahedra, hexahedra and shells; AddFace, SetMesh, GetMesh) | 5 | 0 (integers) | 0 (integers) |
| fea-contact-mesh-load | ChLoadContactSurfaceMesh (OutputSimpleMesh, InputSimpleForces, GetForces, the residual, SetContactMesh) | 17 | 0 | 0 |
| fea-beam-iga-frame | ChLinkBeamIGAFrame (nearest point search, outlet setters, ConstraintsBiLoad_C, LoadConstraintJacobians, IntLoadConstraint_C, reactions) | 15 | 1.1e-16 | 1.1e-16 |

ChLoadsNodeXYZRot and ChLoadsBeam needed no new fixture: the bushing of
ChLoadsNodeXYZRot gained its getters and setters (stiffness, damping, yield,
the 6x6 matrices, frames A and B, the neutral force, torque and displacement,
the plastic deformation and SupportsCheckpoint), checked by the existing
`fea-node-loads` replay (264 rows, largest error 2.73e-12 in Wasm) and a new
native test, `bushing_accessors_read_back_and_act`. ChLoadsBeam rows map to the
existing `beam::euler::Load`.

Mutations: each new module has at least three mutations (sample count, sign of
a Jacobian block, the quirk switch, a missing factor, an index shift, the
hexahedron node bound) that make its test fail. Each was checked and reverted.

## C++ defects found (reference sources not edited)

| Where | Input | C++ result | Expected | Port |
|---|---|---|---|---|
| ChMeshSurface.cpp:60 | AddFacesFromNodeSet with the eight nodes of a hexahedron (fixture row 1) | the loop `in < 7` never tests node 7, so faces 3, 4 and 5 are never added: 3 faces | 6 faces | all eight nodes by default; `compiled_quirks` gives the compiled 3 |
| ChLoadContactSurfaceMesh, through ChNodeXYZ.h:100 (`IsSubBlockActive` returns true) and ChMesh.cpp:223-233 (a fixed node gets the speed offset of the next free node) | InputSimpleForces with a force on vertex 0, which is fixed node 2 (fixture row 3) | the force of the fixed node is added at offset 6, which ChMesh gives to the next free node: another node is loaded | no load on a fixed node | fixed nodes take no load by default; `compiled_quirks` gives the compiled residual (row 3 replays through it) |
| ChLinkBeamIGAFrame.cpp:174-176 | IntLoadConstraint_C with c = 1 (every fixture case) | the `Qc +=` lines are commented out: Qc unchanged, while ConstraintsBiLoad_C loads the same offsets | Qc += c C, clamped on request | adds the offsets by default; `compiled_quirks` leaves Qc unchanged (the fixture replays through it) |
| ChLinkNodeFace.h:115 | GetReactionOnTriangle after IntStateScatterReactions([1, 0, 0]) | -m_react, the same sign as the reaction on the node | +m_react, the opposite of the node | +m_react by default; `compiled_quirks` gives -m_react |
| ChContactSurfaceNodeCloud.h, ChContactNodeXYZRot | GetContactableType | ONE_3, though ChContactable.h:39 documents ONE_6 for a node with rotations; the state blocks fill 3 coordinates (~169-175) | ONE_6 | documented type by default, compiled type with `compiled_quirks` |
| ChContactSurfaceSegmentSet.cpp, ChContactSegmentXYZRot | any segment of xyzrot nodes | node 2 is read at offset 3 (~222, 236, 280); the force of node 1 is overwritten (~286-291); the variables are pushed twice (~190) | offsets of each node, both forces | documented behaviour by default, compiled with `compiled_quirks` |
| ChContactNodeFieldXYZ::ComputeJacobianForContactPart | a field node in contact | static_cast of a tuple of 3 to 6 | 3 coordinates | 3 coordinates |

Observations, not ported as defects:
- ChLinkNodeFace::SetAreaCoords does not update m_s1.
- ChLinkNode*::GetFrame2Abs is an identity TODO.
- ChLinkBeamIGAFrame::Initialize searches the nearest element from the previous outlet, before it moves the attachment, so a new link starts on the element nearest to the body origin until the next Update. Ported as compiled (fixture case 1).
- ChLinkBeamIGAFrame never sets the X reaction.
- ChLinkBeamIGAFrame::GetNumAffectedCoords counts 3 coordinates per xyzrot node.

## Reused, removed and new

- Reused: `geometry::triangle_uv` (the triangle plane projection, now behind
  `contact::triangle_plane_distance`, which `fea::projection::face_weights` also
  uses: commit b64e5e9f7 removed its copy), `math::utils::point_line_distance`,
  `Basis3::from_axis_x`, `rotation::raw_quat_matrix`, `mbd_matrix::star33`,
  `element_load::TETRA_FACE_NODES`, `hexa::FACE_NODES`, `bspline::Basis` (the
  IGA element basis; same recurrence as ChBasisToolsBSpline::BasisEvaluate),
  the Wasm `Input`/`publish_within` helpers, and `writeVectors` and
  `geometryResult` in JavaScript. The vertex numbering of OutputSimpleMesh is
  one function, `ContactSurface::vertex_order`, shared by the mesh load. The
  Wasm encoding of a simple mesh is one helper.
- Removed: the duplicate triangle projection in `fea::projection`.
- New: `rust/src/fea/contact.rs` and `contact/{surface, link, link/iga,
  mesh_surface, load}.rs`; Wasm `rust/src/wasm/fea_contact.rs` and
  `fea_link.rs`; JavaScript `createFeaContactSurface` (with `contactMeshLoad`
  and `tetrahedronFace`), `createFeaMeshSurface` and `createFeaLinks` (with
  `beamIgaFrame`); seven generators and fixtures.
- Fixed in passing: `createFeaMeshSurface` sent no data for an empty node set
  or mesh, so the last input was read again. It now always writes, and a test
  covers it.

## What remains

- ChMesh.h: 65 rows open. This is the container of nodes, elements and
  surfaces, and it overlaps the state and solver work of other lanes.
- ChMeshExporter.h: 3 rows open. The exporter writes ANCF cable, shell and
  brick results (deflection and strain from the elements), which need element
  evaluations owned by fea-elements.
- ChMeshFileLoader.h: 2 rows open. ANCFShellFromGMFFile and
  BSTShellFromObjFile build shell elements owned by fea-elements.

## Gates

On the last pushed commit (101cc1d41), which contains origin/port-chain:

- `cargo clippy --locked --all-targets -- -D warnings`: pass
- `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`: pass
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`: pass
- `rustfmt --edition 2021`: applied
- `node rust/check-parity.mjs`: pass
- Wasm replays of the lane, on the release build: fea_contactables,
  fea_contact_surfaces, fea_node_links, fea_tetra_faces, fea_mesh_surface,
  fea_contact_mesh_load, fea_beam_iga_frame, fea_node_loads, fea_node_face,
  fea_bullet, fea_edge: pass
- `node rust/web/test.mjs`: "WebAssembly simulation checks passed"
- `node rust/tests/boundary_fuzz.mjs`: "boundary fuzz: 0 defects"
- `bash rust/check-portable.sh`: "Offline native and Wasm builds passed, with
  no Cargo dependencies or Wasm imports."
- Prepare standalone package: all 201 commands pass, run in an exported copy
  under /tmp/lane so that `dist/` and the CSV files stay out of the clone. The
  last `cmp ../target/wasm.bin ../target/replay.bin` needs `target/wasm.bin`
  from the earlier step "Verify native and WebAssembly checkpoint exchange".
  With that step run first (its four commands pass), the cmp passes.
- `cargo test --locked --no-fail-fast`: 989 test binaries and doc-test groups pass; 4 targets fail, none of them in this lane:
  - `vehicle_cosim_wheeled`: known (LEAD.md).
  - `driveline_locks` (variant 3, step 125: 0.6757436017360973 vs 0.6757449905130596),
    `rounded_solids` (`RoundedBox::from_archive` with a zero size is not refused, rounded_solids.rs:98) and
    `terrain_fea` (step: 0.1996032962075583 vs 0.19955958947615884). These three fail in the same way on an
    exported copy of origin/port-chain 81aa8410b without the lane's commits, and the lane's diff changes no
    module that they use.
  - `wheeled_sync`, known as failing in LEAD.md, passed in this run.

## Open audit rows

Counts from `node rust/check-parity.mjs` for the whole tree: 8730 open before
the node-link commit 88b6d0241, 8681 after it, 8554 at 101cc1d41 (19067
closed, 3244 n/a). No checker count was recorded before the first two
surface commits.

| Header | Open before (checker) | Open after |
|---|---|---|
| ChContactSurface.h, ChContactSurfaceMesh.h, ChContactSurfaceNodeCloud.h, ChContactSurfaceSegmentSet.h | open (not recorded) | 0 |
| ChLinkNodeFrame.h, ChLinkNodeSlopeFrame.h, ChLinkNodeNode.h, ChLinkNodeFace.h | open (not recorded) | 0 |
| ChLoadsNodeXYZRot.h, ChLoadsBeam.h | open (not recorded) | 0 |
| ChTetrahedronFace.h | open (not recorded) | 0 |
| ChMeshSurface.h | 5 | 0 |
| ChLoadContactSurfaceMesh.h | 10 | 0 |
| ChLinkBeamIGAFrame.h | 34 | 0 |
| ChMesh.h | 65 | 65 |
| ChMeshExporter.h | 3 | 3 |
| ChMeshFileLoader.h | 2 | 2 |
