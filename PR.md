# Port the floating frame of reference classes of Chrono FEA to Rust and WebAssembly

## What the lane adds

This change ports the floating frame of reference (FFRF) classes of `src/chrono/fea` to `rust/src/ffrf`, with
WebAssembly exports in `rust/src/wasm/ffrf` and functions in `rust/web/chrono.mjs`:

- `ChFfrfTolerances` and `ChFfrfSurface`: `measured_limit`, `scale_operator`, `SurfaceBuilder`.
- `ChFfrfReduction` from matrices: Craig-Bampton with mean axes, the inertia invariants M0, C and H, Rayleigh and
  modal damping, gravity shapes, recovery of nodes, solids and Euler beams, and the VTK output
  (`createFfrfReduction`).
- `ChFfrfReductionResult::WriteFile` and `ReadFile`: the component JSON document with the digits of RapidJSON
  (`readFfrfComponent`).
- `ChFfrfNastranLoader`: bulk data, OUTPUT4 and F06 files (`loadFfrfNastran`).
- `ChFfrfBody`: `Initialize`, `SetState`, `Evaluate` with its cache, counters and tangent, `ForceToRest`,
  `IntStateGetIncrement`, and the state of the body as an `Integrable` of the implicit timesteppers
  (`createFfrfBody`).
- `ChFfrfHistoryWriter`: the CSV text of the history (`historyWriter()`).

The `rapidjson_double` printer of `torque_functors` now uses the same Grisu2 port as the component writer. Its
compiled JSON texts now match byte for byte.

## Parts

| Part | Fixture (rows) | Largest error, native / Wasm | Bound |
|---|---|---|---|
| Surface and tolerances | fea-ffrf-surface (13) | exact triangles; 1e-15 | 1e-15 |
| Reduction from matrices | fea-ffrf-reduction (106) and its refusals | 1.33e-13 relative / same | 1e-12 |
| Nastran loader | fea-ffrf-nastran (7) with .bdf, .op4, .f06 and 10 refusals | exact / exact | exact |
| Component file, beam recovery, VTK | fea-ffrf-component (8), .json, .vtk, 33 outcomes | 1.25e-15 relative; texts byte for byte | 1e-13 |
| Body in a system, 20 restarted steps for two models | fea-ffrf-body (78) and 19 refusals | evaluation 1.8e-13, steps 4.55e-12 / same | 1e-12, 1e-11 |
| History writer | fea-ffrf-body-history.txt | byte for byte | exact |

Every table comes from a generator in `src/tests/rust/fea-ffrf-*.sh` that compiles the C++ classes. A second reference
build gives the same 17 files byte for byte.

Limits, each tested at the largest accepted input and one above: component document 4 MiB; surface 2^18 nodes and
faces; bulk data and F06 8 MiB; OUTPUT4 32 MiB and 2^19 stored nonzero entries; history text 16 MiB. The OUTPUT4 byte
limit and the F06 limit are tested natively; the others also through WebAssembly. One load at all three Nastran
limits uses 88 MiB of WebAssembly memory.

## Where the port differs from the C++ code

- The body step uses a dense saddle-point solve of the body in place of `ChSolverSparseLU` of the system. The body is
  a standalone `Integrable`; it does not join the joints and loads of a `physics::System`.
- The OUTPUT4 reader stores at most 2^19 nonzero entries, and the history text stops at 16 MiB. The C++ has no limit;
  it reads from and writes to files.
- The fixed-interface factor refuses a singular stiffness by a relative pivot test. The C++ refuses only a nonpositive
  pivot of a sparse LDLT, so its outcome on a singular matrix depends on roundoff.
- `BeamRecovery::recover` refuses a nonfinite elastic rotation. The C++ returns NaN loads.
- The component reader refuses invalid UTF-8 inside a string. The C++ reader accepts it.
- The history writer returns a text. WebAssembly has no file system.
- The body step refuses a NaN recovery speed.

## C++ defects

- `src/chrono/fea/ChFfrfReduction.cpp:103-106` and `:767`: `SimplicialLDLT` with a test that all pivots are positive.
  Input: three collinear xyz boundary nodes. A roundoff pivot decides the outcome.
- `src/chrono/fea/ChFfrfNastranLoader.cpp:164`: the order of evaluation of three constructor arguments is
  unspecified. Input: a GRID card with bad reals in fields 3 and 5. GCC names field 5.
- `src/chrono/fea/ChFfrfReduction.cpp:167`: `theta.norm() > CH_PI - 1e-6` is false for NaN. Input: a NaN elastic
  rotation. The result is NaN loads.
- `src/chrono/fea/ChFfrfComponentFile.cpp:289`: the parse does not validate the encoding. Input: invalid UTF-8 in a
  string.

## Not ported

- `ChFfrfReduction::Build` and `BuildWithRotations` on a `ChMesh`, with their gravity shapes (6 audit rows).
- `ChFfrfBody`: the contact node cloud and its collision models (5 rows), checkpoints (3 rows), the timing fields
  (5 rows), applied loads (1 row).

junior chain run: no. Independent review with a fresh context instead.
