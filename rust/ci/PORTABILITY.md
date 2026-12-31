# Comparing Windows and Linux replays

[Issue #364](https://github.com/danielsimonjr/chrono-rs/issues/364) recorded 38 failures in 26 native programs at `71b49d42d3`. The [historical table](windows-reports.tsv) maps these tests, the later [vehicle reports](https://github.com/danielsimonjr/chrono-rs/issues/364#issuecomment-8090549763), [granular rig](https://github.com/danielsimonjr/chrono-rs/issues/364#issuecomment-8096898882) and [YAML cases](https://github.com/danielsimonjr/chrono-rs/issues/364#issuecomment-8109345102) to today's names. It includes both differential-lock replays and all five partitions of the converged sync replay. The earlier steering run is now bounded by the onset of steering. Historical observations identify where to look. Only the two logs from the same run establish current differences.

The [portability workflow](../../.github/workflows/native-portability.yml) runs the library tests and the [affected integration programs](windows-reports.tsv) on both hosts. Dispatch with `full` enabled to run `cargo test --locked --no-fail-fast` on both and build the truck wrapper's Wasm module on each host. Each module is replayed on both runners, separating effects of the build host and the execution host. The Wasm jobs report separately from the native table.

To reproduce the focused run locally, execute these commands on each host using the checked-in toolchain. Use different output directories for the two machines.

```sh
python -B rust/ci/test_portability.py
python -B rust/ci/portability.py run results
```

Add `--full` to the second command to collect the entire native suite. Set `GITHUB_SHA` to the checkout commit when collecting outside Actions. After downloading the two artifacts, compare them with the following command.

```sh
python -B rust/ci/portability.py compare native-ubuntu-latest/native.json native-windows-latest/native.json
```

The runner preserves Cargo's exit code. The comparison fails for missing targets or tests, differing outcomes, a failed executable or a historical regression that was skipped. The isolated self-test exercises a deliberately failing Cargo project and confirms the next executable still runs. A failure on either host or in the comparison fails the workflow. Both runners still attempt to upload their reports after failure. See the [per-test history and cross-host truck results](WINDOWS-REPLAYS.md).

## Reading the evidence

- The `native.log` and `native.json` artifacts contain the host toolchain, target-qualified outcomes and diagnostics. Compare the same test and revision before attributing a failure to a platform.
- The Blender exporter uses forward slashes and escapes Python quotes. The test now checks that representation even when the input has Windows separators.
- The cylinder rotation in `parser_mbs_yaml` uses a quarter turn. The binary64 value of π/4 gives distinct rounded sine and cosine. Constant and runtime unit tests cover both signs and neighboring inputs. In a separate Linux experiment, rounding the sine up to match the cosine reproduced both Windows braking discrepancies in `wheeled_sync::the_braking_window_needs_the_brake_lag` bit for bit. This experiment isolates the quarter-turn case. It makes no claim about other sine inputs.
- Tire 10 link 128 has a fit gap of approximately 3.13 × 10⁻¹⁶ on Linux. A broad epsilon tie would change other compiled link choices. Shell and lug nodes now use the same circular sampling arithmetic, retaining the first triangle in element order for exact ties. All 400 link assignments still compare exactly to C++. The sampler covers the last-copy seam even when its rounded angle exceeds one turn. Offsets beyond one revolution are reduced by whole copy counts before scaling. This preserves the base angle for extreme offsets and can differ from evaluating an unbounded C++ trigonometric argument.
- HDF5 comparisons remain byte-exact. A mismatch reports the byte offset, dataset and differing numeric element where available. The [Windows run](https://github.com/danielsimonjr/chrono-rs/actions/runs/52217041616/job/161473981767) first diverged at SERIES byte 5544, `/Bodies/pendulum/rot[2]`. The yaw calculation uses `atan2(0.29552020666133955, 0.9553364891256059)`. Windows returned 0.3, the nearest binary64 value to the true angle, while Linux and the C++ fixture returned 0.30000000000000004. The XYZ outer angles now use the same grid reduction on all hosts to preserve the fixture. The [next Windows run](https://github.com/danielsimonjr/chrono-rs/actions/runs/52229896938/job/161515101241) agreed through byte 25511. At byte 25512 the beam node 9 pitch differed by one binary64 step. XYZ pitch now evaluates arcsine on a reduced interval with compensated arithmetic. Both examples have bit-level regression tests.
- The two open-loop granular tests record the body state and contact pairs after initialization and each exchange. State columns are step, body index, position, quaternion, velocity and quaternion derivative. Pair columns are step, contact index, body IDs and shape IDs. The comparison reports the first differing row independently for SMC and NSC. The historical force difference of 22,099 does not establish when the trajectories diverged.
- The `math-candidates.tsv` artifact lists possible host math calls in `rust/src/**/*.rs`, including inline unit tests under that tree. It omits integration tests in `rust/tests`, examples and other crates. The scan records source locations and operation names without resolving numeric types or measuring runtime inputs and outputs. Establish reachability from the failing replay and measure a bit difference before changing an implementation.

## Small rigid-body increments

The [first Windows steering job](https://github.com/danielsimonjr/chrono-rs/actions/runs/52222724981/job/161492211242) and the [relocation follow-up](https://github.com/danielsimonjr/chrono-rs/actions/runs/52225260129/job/161500291216) reported the same four failures. One is a 300-step comparison of a loaded HMMWV with a copy turned by two radians. The velocity spread reached 0.000220438 m/s on Windows against a 0.000183 m/s limit.

A Linux control isolated sensitivity to rounding in [ChBody's rotation increment](../../src/chrono/physics/ChBody.cpp#L142). The unmodified Rust 1.100.0 debug replay on x86-64 produced a loaded velocity spread of 0.000061762 m/s. Replacing just the paired sine and cosine calls for positive half-angles through 1/64 rad with extended-precision evaluations rounded to binary64 raised this to 0.000220098 m/s. The original replay had 45,544 such calls. Of those, 24 disagreed with the extended-precision control in at least one component. This experiment reproduces the failed bound on Linux. It does not identify the Windows math library's first differing call.

The rotation increment now evaluates a fixed polynomial over this interval. To check the two observed half-angles directly, compile [ChQuaternion::SetFromRotVec](../../src/chrono/core/ChQuaternion.h#L1009) with a vector of `(2*x, 0, 0)` and inspect `e1()` and `e0()` before normalization. The regression includes these binary64 values from GCC on x86-64. Larger increments retain the existing library call.

```sh
cargo test --locked --lib small_spin_increments_match_chrono
cargo test --locked --test wheeled_chassis_loads external_loads_turn_with_the_chassis -- --nocapture
```

### Scalar cohesion control

The [Windows replay](https://github.com/danielsimonjr/chrono-rs/actions/runs/52222724803/job/161492211531) also failed the `slip` row of [scalar-cohesion.csv](../tests/scalar-cohesion.csv) with a 0.01 s step, friction 0.5, cohesion impulse 0.25 N s, speed 0.125 m/s and slip speed 0.01 m/s. The solved local angular speed gives a half-angle of 3.3333333047230955e-5 rad.

At this angle, evaluating `1 - x²/2` gives the binary64 cosine `0x3fefffffffb3a520`. Compiled `ChQuaternion<double>::SetFromRotVec` gives `0x3fefffffffb3a521`. In a Linux control the shorter approximation reproduced the exact Windows angular velocity of 0.00666666660944619 rad/s. The fixed polynomial retained the C++ result of 0.006666666609446191 rad/s. The test compares this value exactly after one step and checks checkpoint replay. Run it with `cargo test --locked --test scalar_cohesion`.

### Axis-angle updates outside direct contact

The [Windows steering run](https://github.com/danielsimonjr/chrono-rs/actions/runs/52250792749/job/161581356600) still exceeded the chassis velocity bound after only the contact update used the polynomial. The joint solver also advances bodies outside direct contact via `Quat::from_axis_angle`. The Linux chassis control still executed 46,784 paired sine and cosine calls. Both paths now share the same small-angle evaluation. The quarter-turn special case and large-angle fallback are unchanged.

The Linux loaded spread remained 0.000061762 m/s after this change. The wrapper, chassis, relocation and reverse controls passed with their existing tolerances. Run `cargo test --locked --lib joint_steps_use_the_compiled_small_half_angles` to check the non-contact path against the signed C++ samples.

## OP4 stiffness and imposed rotation rates

The [full Windows run at f47827c2c](https://github.com/danielsimonjr/chrono-rs/actions/runs/52523897227/job/162499966240) differed from the [Linux run](https://github.com/danielsimonjr/chrono-rs/actions/runs/52523897227/job/162499965748) in seven tests. Two of the failures involve trigonometric inputs.

- The [Nastran generator](../tests/fea_ffrf_nastran.rs) rebuilt 4,920 bytes. Only offsets 936 and 1680 (zero-based) differed from the compiled OP4 file. They store the low bytes of the stiffness entries at indices (9, 12) and (12, 9). Both evaluate the cosine of 32.4 radians. The compiled value ends in 0x13 and the Windows value ended in 0x12. The largest matrix argument is 0.3 × 14 × 14 radians. The fixed-order calculation now covers ten turns. The correction for the nearest quarter turn keeps the rounding error of the product. This matters near 29 quarter turns, where the remaining angle is only 6.2e−19 radians. The smaller tire and lug samples retain their existing tests.
- In [link_mate](../tests/link_mate.rs), case 11 at step 3 evaluates the ZYX Cardan sequence at 0.39 s and again 0.0001 s later. In a single-component rounding experiment, lowering only the sine of the third angle at the forward sample (0.57307 rad) by one binary64 increment changed column 138 from −0.4897347298179911 to −0.48973472981688815, exactly the reported value. The forward difference amplifies the input error. Rotation laws now sample all three angles with the shared routine. Direct conversions still use their previous evaluation.

Run `cargo test --locked --test fea_ffrf_nastran --test link_mate` to compare the complete files and mate rows. The `math::turn::tests::imposed_motion_and_op4_angles` unit test checks both results and the extended range against binary64 values rounded from 100-digit evaluations.
