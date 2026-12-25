READY: 2b0a65796c8babc4e1184a5424c02fd941efba45

# core-archive

Open audit rows, before and after: `src/chrono/functions` 64 to 0, `src/chrono/serialization`
43 to 0, `src/chrono/core` 34 to 0 (ChClassFactory.h 33, ChMatrix33.h 1). No header is left.
The area "core, functions" of PARITY.md is now Complete, as its check demands.

`main` was merged into the branch at `2b0a6579` before the last gate. It has moved by 38
commits since. The next merge meets conflicts in the generated counts of `rust/PARITY.md`
and `rust/audits/README.md`: keep the `core, functions` row of this branch, then run
`node rust/check-parity.mjs --write`.

## Last gate, on 2b0a6579

| Gate | Result |
| --- | --- |
| 1 `cargo fmt --check` | pass |
| 2 `cargo doc`, warnings denied | pass |
| 3 `cargo clippy --all-targets` | pass |
| 4 `cargo test --no-fail-fast`, whole suite | pass: 1058 result lines ok, none failed |
| 5 `cargo clippy`, wasm32 | pass |
| 6 `package.sh --runtime`, `check-wasm.sh` | pass |
| 7 "Prepare standalone package" | pass |
| 8 `check-portable.sh` | pass |

Also on the Wasm of gate 6: `web/test.mjs` pass, `boundary_fuzz.mjs` 0 defects,
`check-parity.mjs` pass.

- A container restart stopped the run in gate 4. Gates 1 to 3 are from before it; gate 4
  was run again from its start.
- Gate 7 needs `target/wasm.bin`, which an earlier step of the workflow writes ("Verify
  native and WebAssembly checkpoint exchange"). Its three commands `checkpoint save`,
  `checkpoint.mjs` and `checkpoint verify` were run first. A run on `1f493136` without
  them ended in the last `cmp` of the step.

## Ported

| C++ | Fixture | Rows | Result, native and Wasm |
| --- | --- | ---: | --- |
| ChArchiveOutJSON, ChArchiveOutBinary | archive-heads | 1473 | text and streams equal byte for byte |
| ChArchiveInBinary | archive-in-binary | 1093 | 10 reads, 11 rejections, equal |
| ChArchiveInJSON through the new factory | archive-in | 6352 | 59 reads, 61 rejections, equal |
| 27 function classes: 19 scalar, 3 of positions, 5 of rotations | archive-laws, archive-graphs, archive-position-laws, archive-rotation-laws | 3326 | 78 archives, bytes equal; samples below |
| ChClassFactory, ChClassRegistration, ChCastingMap | class-factory | 367 | 21 archives in 3 formats, 16 reads, 27 refusals, 44 conversions, equal |

Largest errors of the function samples (852 native, 844 Wasm):

| Columns | Largest error | Bound |
| --- | ---: | ---: |
| closed form | 4.7e-15 | 1e-12 |
| rotation curves, first difference | 1.2e-12 | 5e-10 |
| rotation curves, second difference | 1.8e-8 | 5e-6 |
| function of functions, derivative 1 (Wasm) | 3.6e-11 | 2e-9 |
| function of functions, derivative 2 (Wasm) | 6.7e-6 | 2e-3 |
| function of functions, derivative 3 (Wasm) | 2.6 | 2e3 |

The last three are differences of differences with the step 4e-6 of `ChFunction::GetDer`. Each
one multiplies the last bit of `sin` and `pow` by about 1e6, and Wasm has another math
library than the C++ reference. The third derivative therefore checks little.

Largest Wasm memory of a call: 83.5 MiB (archive-in, a document of 1 MiB).
Mutations: all 14 of the factory and all 8 of the functions make a test fail. One of each
first passed; a case was added for it.

## C++ defects

- `ChArchiveJSON.cpp:108,117`: strings and names are not escaped (`a"b\c`); `:62,77`: `inf`, `nan`.
- `ChArchiveBinary.cpp:107`: a string is cut at NUL.
- `ChArchiveBinary.cpp:311`: a damaged string size gives `bad_alloc`; `:262`: an unknown pointer
  tag, signal 11. A short stream and a bool of 2 are read without an error.
- `ChFunctionPositionLine.cpp:79`, `ChFunctionPositionXYZFunctions.cpp:52`: the class version is
  not written, so neither class reads its own archive.
- `ChFunctionSineStep`, `ChFunctionBSpline`: no default constructor, cannot be read.
- `ChFunctionRotationSQUAD()` throws for its own two rotations; `ChFunctionRotationSQUAD.h:117`:
  `p` is archived but never set.
- `ChFunctionRotationBSpline`, `ChFunctionRotationSQUAD`: knots are not archived; the reader reads
  past the end of the default ones.
- `ChFunctionPositionSetpoint.cpp:112`, `ChFunctionRotationSetpoint.cpp:110`: two classes named
  `eChSetpointMode_mapper`; the rotation mode OVERRIDE is written as `SOH`.
- `ChFunctionIntegral()`: the table is not initialized. `ChFunctionDerivative()`: null operand,
  signal 11 in `GetVal`. `ChFunctionFillet3.cpp:84`: seven matrix entries are not set.
- `ChClassFactory.h:305`: `ClassUnregister("NoSuchClass")` reads through null (AddressSanitizer).
- `ChClassFactory.cpp:29`: the factory is used after it was freed with its last class
  (AddressSanitizer).
- `ChClassFactory.h:300,305`: a name registered again for another type leaves the first type
  registered; unregistering one of two names of a type takes the type from the other.
- `ChClassFactory.h:377`: the error of `archive_out_constructor` names `archive_out()`;
  `:471`: `_create` throws a `std::string`, not a `std::exception`.
- `ChClassFactory.cpp:61`: a conversion between unrelated classes returns the pointer with no
  error; `:53`: each unknown type adds an empty entry.

The default follows the documented behaviour; `compiled_quirks` gives the compiled result where
one exists that can be reproduced.

## Reused, removed, new

- Reused: the archive model, `Sink`, `ArchiveIn`, the number printer, the function and rotation
  evaluators, `CastingMap`.
- Removed: the public list `ArchiveIn::templates` (users moved to `ArchiveIn::factory` and
  `set_templates`); the stand-in base objects and the second "not registered" message of the
  function archives.
- New: `ClassFactory`, `ClassRegistration`, `FunctionLaw` with one table `FUNCTION_CLASSES`,
  `json_out`, `binary_out`; JavaScript `createClassFactory`, `loadFunctionArchive`,
  `createArchivedFunction`, `archiveJson`, `archiveBinary`, `readArchiveBinary`.
- Changed outside the files of the lane: `rust/src/chrono_serialization/*`, `rust/src/json.rs`,
  `rust/src/constant_jerk.rs`, `rust/src/position_law.rs`, `rust/src/setpoint.rs`,
  `rust/check-parity.mjs` (row checks of the new fixtures).

## What remains

- The older typed reader (`payload`, `rust/src/chrono_archive/functions/library.rs:368`) still has the
  member names of nine function classes that `FUNCTION_CLASSES` has too. It was not routed
  through the table.
- Whole systems are still read by the typed readers of `chrono_archive`, not by the factory.
- The source map of PARITY.md has no row for class-factory: its check takes only fixture names
  that start with `core-` or `robot-`. The fixture is in the reference table.
