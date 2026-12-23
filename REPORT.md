# Report: collision-rest

Branch `rust-collision-rest`, last commit `b1490f50`, 16 commits on top of `cd98e55d`. The tree is clean and nothing was merged or tagged.

## Result

`src/chrono/geometry` went from 159 open rows to 2. `src/chrono/collision` went from 288 to 27. The lane is not complete: 11 of the 27 rows need the HACDv2 library, and 16 need work on `physics::System`.

| Folder | Open before | Open now |
| --- | ---: | ---: |
| src/chrono/collision | 288 | 27 |
| src/chrono/geometry | 159 | 2 |
| src/chrono/collision/bullet | 31 | 29 |
| src/chrono/collision/multicore (multicore-step3) | 68 | 62 |

Counts are from `node rust/check-parity.mjs --open FOLDER` on both commits. The six multicore rows and three of the ChConvexDecomposition rows were closed only as `n/a: destructor`.

## The three defects to do first

1. **Wrong contact point, triangle 88.** The port equals compiled Bullet: 7500 queries over the wheel mesh, largest difference 2.2e-16. The value 0.0020539946854114532 needs an envelope of 0.01. The probe set the default envelope and margin before it built ChSystemNSC, whose constructor resets them to 0.03 and 0.01 (ChSystemNSC.cpp:41-42), so Bullet and the port ran with different values. At 0.03 Bullet itself returns the inner point, 0.0093291988596320152: its GJK stops early (see the C++ defects). `MeshContactMode::Scalar` reproduces that, `Auto` gives the analytic distance.
2. **210 missing contacts.** Same cause. With the settings of Viper.cpp:372-373 made after the system, both sides give 266 contacts. The comparison did find a real defect: meshes with a single face got contacts for which Bullet makes no pair. Fixed with and without the tree.
3. **Trap in mesh_step_rigid_stack_resistance.** Not reproduced: 30,000 raw calls on the release module and a debug module, first argument 0 included, gave no trap. No change made.

## Ported

Errors are absolute or relative to max(1, value) as each test states.

| Classes | Fixture | Samples | Native | Wasm |
| --- | --- | ---: | ---: | ---: |
| ChCollisionPair | collision-pair | 8 | 0 | 0 |
| ChCollisionInfo, default curvature radius | collision-info | 10 | 0 | 0 |
| ChCollisionShape and its subclasses | collision-shapes | 46 | 0 | 0 |
| ChCollisionModel, ChCollisionShapeInstance | collision-model | 11 | 4.4e-16 | 4.4e-16 |
| Archives of all shapes and the model, ReportUnsupported | collision-archive.txt | 24 documents | field for field | field for field |
| ChConvexDecomposition, ChConvexDecompositionVHACD | convex-decomposition | 9 cases, 7198 triangles | 0 | 0 |
| ChGeometry, ChVolume, ChSurface, ChLine calls of 24 classes; ChLineCam; ChPropertyT::SetSize; surface bases | geometry-any | 77 rows | 1.0e-15 | 1.0e-15 |
| Archives of the solids, lines, mesh, bounding boxes and cams | geometry-archive.txt | 25 documents | field for field | field for field |

Mutation checks (one change each in type dimension, archive field name, cam weight, basis derivative, SetSize, merge order, heap ties, shrink reach) all made a replay fail.

## Defects fixed here

- `HullPoints::read` refused the `hull_0` separators that Chrono writes.
- Several of my own new Wasm exports copied unbounded input or ran out of memory. Each has a test at its limit; the largest measured is 47 to 53 MiB for the decomposition.

## C++ defects

- cbtGjkPairDetector.cpp:870 with cbtVoronoiSimplexSolver.h:29: the early exit compares a squared distance with 1e-4. Triangle 88 gives the point (0.036449746719549828, -0.11830615048875898) at 0.00933 instead of the vertex (0.039649, -0.140816) at 0.00205.
- ChBasisToolsBSpline.h:273 and :310, ChBasisToolsNurbs.h:215 and :270: both surface `BasisEvaluateDeriv` overloads fill one-row vectors and read rows 1 and 2. Degrees (2, 1) at u = 0.25 give the same du value for every control. The reference uses the C++ formulas with the compiled curve tables.
- VHACD.h:7018: `Clean` keeps the merge queue, so a second `ComputeConvexDecomposition` on one object gives other hulls (torus of the fixture, at most 12 hulls).
- ChCollisionModel.cpp:186: the family group and mask are `short`, for which ChArchive has no overload. They are written as `{}` and lost.
- ChCollisionShapeSegment.cpp:39 and ChCollisionShapeConnectedTriangle.cpp:65: the archives drop the points.
- ChCollisionShape.cpp:27-44: the enum mapper lacks SEGMENT and CONNECTEDTRIANGLE, which are archived as "11" and "13".
- ChProperty.h:77: `SetSize` keeps the old items although the header says that they are reset.
- ChConvexDecomposition.h:150: `AddTriangle(ChTriangle)` is hidden in the derived class.
- ChCollisionPair, barrel, segment, connected triangle and the 2D shapes leave fields uninitialized in a default constructor.

Where C++ loses data, the default keeps it and `compiled_quirks` gives the C++ result. A model that C++ must read has to be written with `compiled_quirks`.

## What remains

- ChConvexDecompositionHACDv2 (11 rows): about 21,000 lines of third-party code, not started.
- ChCollisionSystem.h (16) and ChCollisionSystemBullet.h (9): UnbindItem, Remove and Clear need the removal of bodies (core-system); the timers, threads, type, archive and breaking threshold live in `physics::System`, which is under review.
- ChGeometry.h (2): ChAxis needs a ChBodyEasyCylinder along X and Y; `Update` is an empty function in C++.
- bullet folder audit (20): belongs to audit-status.

## Reused, removed, new

- Reused: the solids, line types, contact materials, `FunctionLibrary` and the JSON object of the archives.
- Removed: `geometry/solid_archive.rs` and the four archive functions built on it; the second tensor basis in `NurbsSurface`, which now shares `surface_basis`.
- New: `collision/{pair,info,shape,model,archive,convex_decomposition,vhacd}`, `geometry/{any,archive}`.
- `vhacd/hull.rs` is a second hull builder beside `surface::ConvexHull`. The split and merge decisions depend on V-HACD's own tolerances, face order and exact side test.
- Files changed outside the listed paths: `cam.rs`, `bspline.rs`, `nurbs.rs`, `nurbs_surface.rs`, `surface/hull.rs`, `surface/channels.rs`, `broadphase.rs`, `broadphase/mesh_tree.rs` and their Wasm files. `rust/src/physics` was not changed.

## Defects for other lanes

- multicore-step3, rust/src/collision/system.rs:243: the effective radius is the constant 0.1. ChNarrowphase.cpp:246 and :299 read the default at each pass, so after setting it to 0.25 the contacts must carry 0.25.
- track-rest, rust/src/driveline/track/contact.rs:524: `Collision` duplicates `CollisionInfo`. The same constant 0.1 stands in driveline/track/drive.rs:217, double_pin.rs:26, single_pin.rs:281 and :339 and truss/smooth.rs:144.
- io-rest, rust/src/chrono_io/utils.rs:233: a second public type named `CollisionShape`.

## Gates

Run on the last code commit and passed: clippy for all targets and for Wasm, doc, rustfmt, the release Wasm build, the native and Wasm tests of the changed modules, `check-parity.mjs`, `web/test.mjs`, `boundary_fuzz.mjs` (0 defects), `check-portable.sh`. The complete native test suite was not run. Commit `9e644331` was pushed with one Wasm clippy error, fixed in `ce917fca`.
