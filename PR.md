# Port the collision shapes, model, records, convex decomposition and geometry calls

This lane adds the ChCollisionShape classes, ChCollisionModel, ChCollisionPair, ChCollisionInfo and their archives to the Rust port. It also adds ChConvexDecompositionVHACD (a port of the bundled V-HACD 4.1) and the base calls of the ChGeometry classes with their archives. Each part has a Rust module, a Wasm export, a JavaScript function, a C++ generator that compiles the real class, and a native and a Wasm replay of the same table.

## Parts

| Classes | Table | Rows | Largest error, native | Largest error, Wasm |
| --- | --- | ---: | ---: | ---: |
| ChCollisionPair | collision-pair.csv | 10 | 0 | 0 |
| ChCollisionInfo, default curvature radius | collision-info.csv | 10 | 0 | 0 |
| ChCollisionShape and its subclasses | collision-shapes.csv | 46 | 0 | 0 |
| ChCollisionModel, ChCollisionShapeInstance | collision-model.csv | 11 | 4.4e-16 | 4.4e-16 |
| Archives of the shapes and the model | collision-archive.txt | 26 documents | field for field; shared references resolved | field for field; shared references resolved |
| ChConvexDecompositionVHACD | convex-decomposition.csv, .chulls, .obj | 25405 | 0 | 0 |
| ChGeometry, ChVolume, ChSurface, ChLine calls; ChLineCam; ChPropertyT::SetSize; surface bases | geometry-any.csv | 77 | 1.0e-15 | 1.0e-15 |
| Archives of the solids, lines, mesh, boxes and cams | geometry-archive.txt | 26 documents | field for field | field for field |
| Mesh triangle against box, Viper wheel | mesh-viper-box.csv | 8538 | 2.2e-16 | 2.2e-16 |

A reference build of the same image gives every table byte for byte.

## Where the port differs from the C++ code

- `ConvexDecomposition::compute` starts each call with an empty merge queue, so one mesh and one set of parameters always give the same hulls. `set_compiled_quirks(true)` keeps the queue between calls and across `reset`, as the compiled library does. The table holds a second call and a call after `Reset` for three cases; with the quirk all six match, and two of them differ from the first call.
- `AnyGeometry::bounding_box` of a triangle soup is the box of its corners. `bounding_box_quirks(true)` gives the compiled box, whose maximum stays at -DBL_MAX.
- `AnyGeometry::evaluate` of a box covers the whole box. `evaluate_quirks(true)` gives the compiled point, which covers half of it.
- The surface basis derivatives use the quotient rule. The compiled derivative calls read out of bounds, so only `R` has a compiled reference. A finite-difference test checks the derivatives.
- Where a C++ archive loses data (the family group and mask, the segment and connected-triangle points), the default keeps it and `compiled_quirks` writes what C++ writes.
- The V-HACD hull builder stays next to `surface::ConvexHull`. On the same cloud both give the same vertex set but another vertex order, and the replay compares the V-HACD order bit for bit. V-HACD also drops points within 1e-4 of the diagonal outside a face, caps the vertex count and takes more than 4096 points. The test `differs_from_surface_hull` shows each case.
- The archive readers take shared `_reference_ID` objects, zero sizes, the `closed` flag of a standalone segment, arc or empty path, any radius of a standalone arc or Arc2D shape, the stored base radius and any complexity of a cam, and the CSYSNULL origin of the default arc, which maps p to -p as in C++. They still refuse a closed line inside a 2D shape or a path, an empty closed path in a Path2D shape, and an arc of radius 0 or less inside a path. A collision pair of finite points far apart stores the infinite or NaN float distance.
- Invalid input is refused with the state unchanged. This includes non-finite values in any input slot, frame products that overflow, and family numbers that an i32 would round or wrap. The Wasm exports bound each call below 96 MiB. The decomposition stops at 110 cells, 131072 triangles, 1024 parts before merging and 2^18 kept merge pairs.

## C++ defects

- VHACD.h:7018: `VHACDImpl::Clean` does not clear `m_hullPairQueue`, so a second `ComputeConvexDecomposition` can merge other hulls.
- ChGeometry.cpp:56: `InflateBoundingBox` takes the smaller maximum, so a non-empty ChTriangleMeshSoup has a maximum of -DBL_MAX.
- ChBox.cpp:33: `Evaluate` scales by the half lengths, which covers half of the documented volume.
- ChBasisToolsNurbs.h:310-313: the mixed NURBS derivative pairs each first derivative with the wrong weight derivative.
- ChBasisToolsBSpline.h:273 and :310, ChBasisToolsNurbs.h:215 and :270: the surface `BasisEvaluateDeriv` calls read rows 1 and 2 of one-row vectors.
- cbtGjkPairDetector.cpp:870: the early exit compares a squared distance with 1e-4 and stops at an inner point.
- ChCollisionModel.cpp:186: the family group and mask are `short` and are archived as `{}`.
- ChCollisionShapeSegment.cpp:39 and ChCollisionShapeConnectedTriangle.cpp:65: the archives drop the points.
- ChCollisionShape.cpp:27-44: the enum mapper has no SEGMENT and CONNECTEDTRIANGLE.
- ChProperty.h:77: `SetSize` keeps the old items, although the header says that it resets them.
- ChConvexDecomposition.h:150: `AddTriangle(ChTriangle)` is hidden in the derived class.

## Not ported

- ChConvexDecompositionHACDv2 (11 audit rows). It needs a port of the HACDv2 library.
- ChCollisionSystem.h: the system type, `IsInitialized`, `UnbindItem`, `Clear`, `Remove`, the timers, `SetNumThreads`, `VIS_MAX_MODES`, the archive and `SetSystem` (16 rows). They need the removal of bodies and the collision-system state in `physics::System`.
- ChGeometry.h: `ChAxis` and `Update` (2 rows).
- `SetDefaultSuggestedEnvelope` and `SetDefaultSuggestedMargin` of ChCollisionModel (2 rows): the defaults are constants. The geometry of a shape cannot change after construction.
- These archive cases are known and not yet handled: shared shapes written as references, an Arc2D with a radius that is not positive, a default cam, a closed segment or arc, and a 6-digit oscillating cam archive. A zero-size sphere or cylinder is also refused.

junior chain run: no. Independent review with a fresh context instead.
