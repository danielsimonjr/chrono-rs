# Lane core-rest: report

Branch `rust-core-rest`, based on `origin/port-chain`.

## Classes ported, with their reference fixtures

Every fixture is a headerless CSV printed by a C++ generator under
`src/tests/rust/` against the compiled Chrono_core, replayed by a Rust test
and a Node test on the same file.

| Fixture | Classes | Rows | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| core-function-law | getters, setters, defaults, GetType of ChFunctionConst, Ramp, Sine, Poly, Poly23, Poly345, Cycloidal, ConstAcc, Fillet3, SineStep, Interp (with the C++ lookup cursor), ConstJerk, operators (Mirror, Repeat, Derivative, Integral), Sequence, BSpline; SQUAD and rotation spline accessors | 304 (301 in Wasm: lambda rows have no Wasm form) | 3.4e-16 (scaled) | 3.4e-16; POW derivatives use a bound derived from the last-bit difference of the Wasm `pow` |
| assets-shapes | GetBoundingBox, size getters, GetTypeAsString of the primitive visual shapes, ReportUnsupported | 29 | 0 | 0 |
| assets-material | ChVisualMaterial defaults, setters, ignored values, clamps, texture names, BSDF label, Hapke parameters | 7 | 0 (bitwise) | 0 (bitwise) |
| assets-color | ChColor RGB2HSV, HSV2RGB, Interp, Mix; ChColormap Get of the 12 maps, type and file names | 210 | 0 (bitwise) | 0 (bitwise) |
| assets-data-shapes | ChVisualShape flags and materials, ChVisualShapeModelFile, Line, Path, TriangleMesh, ChCamera | 26 | 0 (bitwise) | 0 (bitwise) |
| core-utils | ChConstants, ChUtils (clamp, signum, wrap angle, case), PointLineDistance of ChUtilsGeometry | 55 | 0 (bitwise) | 0 (bitwise) |
| utils-torque-functors | the six rotational torque functors of ChForceFunctors and their exportJSON, plus two spring-dampers with very large and very small coefficients | 168 (160 torques, 8 JSON texts) | 0 (bitwise; 7 JSON texts byte for byte, the 8th by value: rapidjson's Grisu2 writes 1.2499999999999999e22 where the shortest form is 1.25e22) | 0 |

Also, without a new fixture: the ChAnalogueFilter and ChMotionFilter
interfaces as traits (`filters::AnalogueFilter`, `filters::MotionFilter`);
the existing `control-filters` replay now runs the five analogue filters
through `Box<dyn AnalogueFilter>` and reads a motion filter through
`&dyn MotionFilter`.

## C++ defects found (reference sources not edited)

| Where | Input | C++ result | Expected | Port |
|---|---|---|---|---|
| ChFunctionFillet3.cpp:82 | width 2, ends 1 and 3, end slopes 0.5 and -1, Setup, GetVal(0.25) | 7 of 16 entries of the matrix are never set; the interior is indeterminate (1.1406 in the reference build) | 1.2090 from the documented end conditions | solves the full system |
| ChFunctionRotationSQUAD.h:117 | GetOrder() | `p` is never set, value indeterminate | 3 | returns 3 |
| ChFunctionConstAcc.cpp:108 | SetDuration(0) | accepted although the message says it must be greater than 0 | refused | refused, state kept |
| ChFunctionSineStep (ChFunctionSineStep.cpp:24, :36) | equal abscissas | only an assert, division by zero in release | refused | refused |
| ChFunctionInterp (ChFunctionInterp.h:60, :63; GetMax/GetMin in ChFunctionInterp.cpp) | GetStart/GetEnd/GetMax/GetMin on an empty table | undefined behaviour (dereferences begin of an empty map) | no value | None |
| ChColor.cpp:113 | Interp(c1, c2, -0.5) | the result of ChClamp is discarded, so the colour extrapolates | clamped to c1 as documented ("f must be in [0,1]") | `interp` clamps; `interp_compiled` and JS `{ compiled: true }` extrapolate |
| ChColormap.cpp:57 | ChColormap(BLUE).Get(0) | the first line of each table is skipped as a header, but the blue, brown and red-blue tables have none, so their entry at 0 is lost (0.039219… instead of 0.039216…) | the full table | `sample` uses the full table; `sample_compiled` and `{ compiled: true }` match the C++ |
| ChConstants.h:20 | CH_PI_3 | the literal leaves the digits of π/3 after 1.0471975511965976, one unit in the last place below π/3 | π/3 | keeps the C++ literal (the constant is the reference) |
| ChTriangleMeshConnected::LoadSTLMesh (ChTriangleMeshConnected.cpp:333; the header, :134-140, does not say binary only) | ChVisualShapeModelFile with an ASCII STL file, GetBoundingBox | the ASCII file is read as binary ("vertex hash full"), empty box | the box of the facets | reads ASCII STL by default; `ModelFileShape::bounding_box_compiled` (JS `getBoundingBox(text, { compiled: true })`) gives the empty box, and fixture row 2,6 is replayed through it |
| ChUtilsGeometry.h:58-111 | CalcBiSphereVolume, CalcTorusVolume, CalcBiSphereGyration, CalcTorusGyration | commented out, not compiled | — | rows marked n/a |

## Defects and rows for other lanes

- core-system: `src/chrono/geometry/ChGeometry.cpp:56`, InflateBoundingBox takes `Vmin` for the maximum: a box 0..1 inflated by a box 2..3 keeps max 1, expected 3.
- core-motors2 (chrono_archive): the ArchiveIn/ArchiveOut rows of the function classes (Interp, SineStep, ConstJerk, operators, rotations) and of the visual assets (ChVisualMaterial, ChColor, ChColormap, ChCamera, ChTexture, ChGlyphs, the visual shapes, ChVisualModel) need `chrono_archive`; its private `Law` enum in `rust/src/chrono_archive/functions.rs` duplicates the parameter types of `rust/src/function_law.rs`, which could replace it.
- New public fields on `rays::Material` (ambient, specular exponent, illumination, Fresnel terms, anisotropy, texture names): an exhaustive struct literal in another branch needs `..Material::default()`.

## Proposed n/a reasons (for the audit-status lane to rule)

- ChUtils.h `__FILENAME__`, `ChDebugLog`, `ChAssertAlways`: marked "preprocessor macro, like the header guards"; `ChAssertAlways` is a runtime check, so this reason may be rejected.
- ChUtilsGeometry.h: the four functions inside the block comment ("not compiled").
- ChChrono.h namespaces: marked as namespace declarations, like header guards.
- ChSocket.h and ChSocketCommunication.h: handles of the raw socket back-end, replaced by `rust/src/net` (Link over LocalHub, WebSocket relay or WebRTC, and Node).

## Behaviour changed in existing code

These changes were made inside the feature commits, not as separate defect
commits with a failing test first:

- `color::Color::from_hsv` now follows the C++ remainder (a negative hue gives black plus the offset); `Color::interp` blends in double precision; the colormap blend follows ChColormap::Get in single precision.
- `rays::Material` default specular and ambient are 0.2 rounded to single precision, as ChVisualMaterial stores them.
- `functions::Interpolator` keeps the C++ lookup cursor (segment choice at an interior knot) and gained `get_val`.
- `motion_profile` Fillet3 coefficients use the x-form of the C++.
- The cursor of `functions::Interpolator` (commit f86ea651) indexed before the first point for a NaN abscissa and panicked; found by the full native suite (control_drivers) and fixed in 7ae2f528 with a failing test first, so lookups at NaN return NaN.

## What remains, and why

Open rows (any column starting "missing" without "n/a"), before → after:

| Folder | Before | After |
|---|---|---|
| functions | 247 | 64 |
| assets | 322 | 140 |
| utils | 366 | 208 |
| input_output | 133 | 131 |
| particlefactory | 65 | 58 |
| core | 133 | 34 |
| total | 1266 | 635 |

- functions: archive rows (core-motors2's chrono_archive), JavaScript forms of ChFunctionLambda, rotation-function accessors (GetSpaceFunction, GetLine, GetFunctionAngle, GetRotationRepresentation).
- assets: ChVisualSystem (42 rows; the interface of the renderers in `rust/web` and `rust/src/render` is spread over several back-ends and was not unified), ChVisualModel FEA shapes and Clear/Erase, ChVisualShapePointPoint, ChVisualShapeFEA, ChVisualShapeSurface, ChGlyphs, GetUseHapke of ChVisualMaterial (the C++ never sets the flag, so it always reads false), the geometry constructors of the primitive shapes, the JavaScript form of the path of ChVisualShapePath, and archives.
- utils: ChBodyGeometry (69), ChUtilsGenerators (34), ChUtilsSamplers (25), ChUtilsCreators (23), ChBenchmark (23, Google benchmark harness and per-phase system timers), force exportJSON of the translational functors (the `tsda::ForceLaw` model does not record which C++ class it came from), ChValidation constructor.
- Not attempted, for lack of budget: input_output (checkpoints, JSON, YAML, ChOutput, ChWriterCSV), particlefactory, ChClassFactory, and the utils generators, creators, samplers and ChBodyGeometry. I read only their audit rows, so I give no blocker for them. The particlefactory random creators look portable: `distribution::Random` already replays ChRandom::Get against libstdc++ (fixture core-random). ChClassFactory maps onto `chrono_archive`, which belongs to core-motors2, so it needs that lane or a shared decision.

## Reused, removed, new

- Reused: `functions::Interpolator`, `geometry` bounding boxes, `surface::ConnectedAsset` (OBJ and STL), `line_bezier::LineBezier`, `line_path`, `json::Value`, `rays::Material`, `color`.
- Removed: nothing.
- `torque_functors::TorqueFunctor` is standalone: it is not wired into `System::add_torsion` or the RSDA links (physics and links lanes).
- `rays::Material` gained `bsdf` and `hapke_parameters`. The SetBSDF and GetBSDF audit rows used to point at `reflectance`; they now point at this label, which the renderer ignores. The renderer still follows `reflectance`.
- New modules: `function_law`, `math::utils`, `assets::shape` (with `Camera`), `torque_functors`, the traits `filters::AnalogueFilter` and `filters::MotionFilter`, `rays::BsdfType`; Wasm modules `function_law`, `visual_shape`, `visual_material`, `color`, `math_utils`, `asset_shape`, `torque_functors`; JS `createFunctionLaw`, `createVisualShape`, `createVisualMaterial`, `createColor`, `createMathUtils`, `createAssetShapes`, `createTorqueFunctors`.

## Gates

Run at the last commit, all passed:

- `cargo clippy --locked --all-targets -- -D warnings` and `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`
- `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`
- `rustfmt --edition 2021` on `rust/src/lib.rs` and the changed tests
- `cargo test --locked --no-fail-fast` (the whole native suite: 836 test binaries, no failure)
- `cargo build --locked --release --target wasm32-unknown-unknown`, then the Node replays of every fixture above
- `node rust/check-parity.mjs` (and `node rust/audit-rows.mjs` with no finding on the rows changed here)
- `node rust/web/test.mjs`, `node rust/tests/boundary_fuzz.mjs` (0 defects; `function_law_sine_step` and `math_change_case` added to its COUNT set), `bash rust/check-portable.sh`

Not run: nothing from the brief's list.

Mutation testing, each mutation caught by the named test: the sign of the linear spring in `TorqueFunctor::evaluate` (utils_torque_functors); a clamp bound of `Material::set_fresnel_max` (assets_material); the binary-only branch of `ModelFileShape::bounding_box_compiled` and its OBJ extension match (assets_data_shapes); the symmetric branch of `wrap_angle` (core_utils); the blend factor of `Color::interp_compiled` (assets_color); and earlier, the function-law and primitive-shape getters. The NaN fix of the Interpolator was shown failing before the fix.

The second report commit replaces the first, whose last commit, gates and torque-JSON claim went stale after a67420b8 and 73801de4.

Last pushed commit on `rust-core-rest`: 7ae2f528 (Return NaN from ChFunctionInterp lookups at a NaN abscissa)
