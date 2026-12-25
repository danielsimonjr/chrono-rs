READY: 75e0989975

# Independent review of the lane rust-core-archive

The port is right. Every table that I made again from the C++ classes is equal to the committed one, byte for byte. I found one defect in the behaviour, one wrong audit row, and gaps in the tests and in the documentation. All are repaired. I raised no bound of the lane. The first of my commits set a native bound of 1e-12 that held on one machine only; cc09f96a04 replaces it.

## Defects

| Where | Input | Wrong | Right | Commit |
|---|---|---|---|---|
| `rust/src/chrono_archive/functions/law.rs:468` (at 543aacca9a) | One archive (JSON or stream) with 200 integrals of 1000 values that share one integrand of 12 doubled sums | Each table is below the limit, all together are not: one call of `function_archive_run` ran 38 s and the time grew with the number of integrals | All integrals of an archive share one limit of 2^24 evaluations; the same input is refused in 0.2 s | faf9f1fafa |
| `rust/audits/ChFunctionSetpoint.h.tsv`, `Update(double x)` line 61 | - | Not applicable, because other code "does the work for the motors": not a reason of the platform. The C++ body is empty | Closed with `Setpoint::sample` | 324bd1ed00 |

## Faults that no test noticed

- The bounds of differenced functions were 2e-9, 2e-3 and 2e3 for the three derivatives. The largest errors are 3.6e-11, 6.7e-6 and 2.6 in WebAssembly, and 0 natively on the checking machine. Now: 4e-10, 7e-5 and 30 in WebAssembly and natively with the GNU C library (cc09f96a04): another version or processor can differ from the table as the library in the module does. Other native targets keep the old bounds, because I could not measure them; the native suite of the workflow runs on `ubuntu-latest` only. Rotation curves: 5e-10 and 5e-6 became 4e-11 and 2e-7. (9cb1836399)
- An integral that lost `m_integration_order` when it was read passed every test. New assertion. (9cb1836399)
- `ClassFactory::archive_out_constructor` without the check of the trait passed every test. `class_of_type` without its filter (a type that was replaced, with `compiled_quirks`) also passed. New tests. (d25d6de8df)
- The WebAssembly tests did not test the limits of depth, of evaluations in a sample and of evaluations in a call. Each has now the largest accepted input and one above. (9cb1836399)
- The depth limit of the archive reader (64) was tested only far above the limit. The new test finds the deepest accepted chain of pointers and refuses one more. (75e0989975)
- The rows `ChMatrix33()` (closed with `Matrix33::scale`) and `ChFunctionSetpoint::Update` (closed with `Setpoint::sample`) name a stand-in and no test showed that it stands for the declaration. Both have an assertion now, native and in JavaScript. (75e0989975)
- `functions/library.rs` repeats the member names of nine classes of `FUNCTION_CLASSES`. A unit test now compares the two lists. The duplicate itself stays: the older typed reader and writer has another output format. (d25d6de8df)
- The documents did not say that another class version is refused, that only a ChLineSegment is a trajectory, and that a sequence is not an operand. `PARITY.md` said that archive support was open. (324bd1ed00)

## Sample of closed rows

`random.seed(20413)`, `random.sample` of 40 of the 126 rows that the lane closed. Failing by folder:

| Folder | Sampled | Failing |
|---|---:|---:|
| functions | 18 | 0 |
| serialization | 11 | 0 |
| core | 11 | 1 (`ChMatrix33()`: the test did not show the stand-in; repaired, not opened again) |

I broke the Rust items of 17 sampled rows in a scratch copy: 14 were noticed. The three others are above; I broke them again after the new tests, and the tests failed for all three. I renamed nine JavaScript methods of the sample in a copy: the tests failed for all nine.

The functions share one table, so I also broke all 27 classes one at a time, first in the reader (one member changed, or two operands swapped) and then in the writer: 54 of 54 were noticed, and the control without a break passes.

Not applicable: I read all reasons of the three folders (206 rows, 32 different reasons after the change): destructors, copies of value types, allocators and detection idioms of C++, export macros, a header guard. All are properties of the language, but the row above.

## C++ defects that I checked in the source

- `ChFunctionPositionLine.cpp:79`, `ChFunctionPositionXYZFunctions.cpp:52`: any instance; the version of the base is written twice and the class cannot read its own archive. Default and quirk tested.
- `ChFunctionPositionSetpoint.cpp:112`, `ChFunctionRotationSetpoint.cpp:110`: two classes `eChSetpointMode_mapper`; a rotation setpoint in the mode OVERRIDE is archived as SOH. Both tested.
- `ChFunctionRotationSQUAD`: the default constructor throws for its own two rotations, so that no archive is read; the order `p` (`.h:117`) is never set. The port reads the archive.
- `ChFunctionRotationSQUAD`, `ChFunctionRotationBSpline`: a curve with knots 0, 0.2, 0.3, 0.7, 1 loses them. Refused by default, written with the quirk, both tested.
- `ChFunctionSineStep`, `ChFunctionBSpline`: no default constructor, no archive can be read. The port reads them.
- `ChFunctionDerivative`: the default operand is null; `GetVal` stops with signal 11. Refused. No quirk: a crash has no result.
- `ChFunctionFillet3::Setup` leaves seven entries of its matrix unset; `ChFunctionIntegral` has an uninitialized table before `ComputeIntegral`.
- `ChArchiveJSON.cpp:62`, `:77`, `:108`, `:117`: a name or string with a quote, a backslash or a control character, and infinity or NaN, give a text that is not JSON. Error or escape by default, compiled text with the quirk, both tested.
- `ChArchiveBinary.cpp:107`: a string with a NUL is cut. Both tested.
- `ChArchiveBinary.cpp:185`, `:262`, `:311`: a short stream, an unknown tag, a damaged size. Refused with the model unchanged. No quirk: the compiled result is a crash or data that was never read.
- `ChClassFactory.h:305`: `ClassUnregister` of an unknown name reads a null pointer. `ChClassFactory.cpp:29`: the deleted global factory is used again.

I verified these in the C++ text. The compiled result is also in the tables for the archives that cannot be read back, the null operand and the quoted strings. I did not run the two defects of the factory.

## Bad input to the exports

- 28,369 damaged streams for `function_archive_run` (NaN, both infinities, 1e308 and the smallest number at each position): no trap. A number that is not finite never enters a law.
- 24,000 damaged requests for `class_factory_run`, `archive_model_run` and `archive_cast`: no trap, memory constant.
- 5000 nested objects in a stream: refused; 64 are accepted and 65 refused. JSON nests up to the limit of the parser.
- Largest requests, repeated: at most 28 MiB for the factory, 24 MiB for the functions, 83.5 MiB in the test of `archive_in` (limit 96 MiB).
- The largest call of `samples` (2^26 evaluations of a polynomial with 250,000 terms) takes about 10 s. It has a limit, so I left it.

- `-0` in a JSON text: I ran the compiled reader. It gives 0 for `-0` and keeps the sign of `-0.0` and `-0e0`; the port does the same.

## Not ported

- An archived trajectory other than ChLineSegment. ChFunctionSequence as an operand in `FunctionLaw`.

## Wrong claims of the author

- That the limits of `FunctionLaw` hold for a whole archive: the evaluations of the tables did not.
- That the bounds of the differenced columns follow from the error: they were 50 to 750 times larger than the measured error in WebAssembly.
- "Nothing without the function" in the rows of `archive_out_constructor`: true, but not tested.

## Rows

Open rows before and after the lane: functions 64 and 0 (and one row changed from not applicable to closed), serialization 43 and 0, core 34 and 0 (the numbers before are the author's; the number of changed rows agrees). No row stays open in the three folders.

Files without an audit: none of the headers. The audits are by header, so the 47 `.cpp` files of the three folders have none of their own; `PARITY.md` maps them.

## Duplicates and defects for other lanes

- No open branch that I looked at changes a source file of this lane. Shared files only: `PARITY.md`, `README.md`, `audits/README.md`, `wasm.rs`, `chrono.mjs`, `regen-map.tsv`, `check-parity.mjs`.
- `rust/src/ffrf/dtoa.rs` and `rust/src/cxx_text.rs` both print a short number. They are two C++ printers (RapidJSON and the standard library), not a duplicate.
- Defects for other lanes: none in the code. `rust/PARITY.md` still says under the path tests that insertion and duration edits of a path are open; `LinePath::insert` (`rust/src/line_path.rs:402`) exists. I did not check the rest of that sentence and did not change it.

## Not read or not run

- The audit changes: read as a list and by the sample, not each row against its C++ line. `rust/tests/archive_in.rs`: read in part.
- The C# project, the browser test and the relay of the workflow; macOS and Windows.
- The generators ran on Linux with a build of my own. All ten tables were equal.
- The generators, the 28,369 and the 24,000 damaged requests ran before the last merge and on the WebAssembly module of the first fix or before it; the sources of the lane did not change after that.

## Last gate at 75e0989975

All commands gave exit code 0. `origin/main` had no commit that the branch lacks when the gate ended.

| Step | Result line |
|---|---|
| `cargo fmt --check` | no output |
| `cargo doc --locked --no-deps`, warnings are errors | Generated target/doc/chrono_rs/index.html |
| `cargo clippy --locked --all-targets -- -D warnings` | Finished |
| `cargo test --locked --no-fail-fast` | 1073 binaries, 6681 passed, 0 failed, 1 ignored (2924 s) |
| `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings` | Finished |
| `package.sh --runtime && check-wasm.sh dist-runtime` | wheeled wheel spin: largest stepped errors ... 2.1e-13 (last line, 1622 s) |
| checkpoint exchange (needed by the next step) | verify target/wasm.bin passed |
| "Prepare standalone package", every command | `cmp ../target/wasm.bin ../target/replay.bin` equal |
| `check-portable.sh` | Offline native and Wasm builds passed, with no Cargo dependencies or Wasm imports. |

The ignored test is a sample of `README.md` that is marked `ignore`; it is not a file of this lane. To save time, `package.sh --runtime` and `check-wasm.sh` ran beside `cargo test` and not after it. The two tests that LEAD.md names as known failures (`wheeled_sync`, `vehicle_cosim_wheeled`) pass. The whole native suite and clippy also passed at 118c9dc52b, before the last two commits. `node rust/check-parity.mjs` passes: 4512 open, 4259 not applicable, 22094 closed.
