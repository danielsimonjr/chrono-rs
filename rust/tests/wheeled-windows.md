# HMMWV relocation and steering windows

The compiled vehicle uses a 1 ms step, the NSC solver, four TMeasy tires on a flat patch and the shaft-based powertrain. All comparisons use one thread, lagged tires, brakes and powertrain and the compiled revolute-spherical Jacobian. The [historical mixed-sweep test](wheeled-relocate.csv) still checks the table recorded before the C++ change. Keep that table with its original limits. Regenerate the historical result at [71a31e9f5b](https://github.com/danielsimonjr/chrono-rs/tree/71a31e9f5b) if needed.

## Relocation and the first integrated step

[#567](https://github.com/danielsimonjr/chrono-rs/issues/567) explains the 0.0022 m/s speed discrepancy seen in [#361](https://github.com/danielsimonjr/chrono-rs/issues/361).
[ChVehicle::Relocate](../../src/chrono_vehicle/ChVehicle.cpp#L177) transforms the bodies, then marks the system stale with
[ForceUpdate](../../src/chrono/physics/ChSystem.cpp#L787). A completed step normally [sets the flag](../../src/chrono/physics/ChSystem.cpp#L1714).
[AdvanceDynamics](../../src/chrono/physics/ChSystem.cpp#L1660) can skip the pre-solve refresh in the absence of collision contacts.
That left link forces and frames in the pre-move orientation. The fix schedules one normal update before solving and works for both the vehicle-owned and caller-owned systems.

The [tire report](../../src/chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.cpp#L50) immediately after relocation still uses the old contact frame.
[ChWheeledVehicle::Synchronize](../../src/chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.cpp#L83) synchronizes the tires before
[the wheel takes the wrench](../../src/chrono_vehicle/wheeled_vehicle/ChWheel.cpp#L103). Each replay from step 800 compares both the world and chassis components of the applied wrench with C++.
The center difference must be below 1e-11 m, force below 1e-8 N and moment below 1e-8 N m by Euclidean norm.
Replacing the synchronized force by the stale report changes every wheel force by more than 10 N.

Starting from the exact C++ state at step 800, moving once and integrating to 820 gives the following absolute errors against WebAssembly at 4096 sweeps. Each row used a separate compiled run. The first four are diagnostic changes before synchronization. The fix follows the ordinary update order.

| C++ treatment | Speed, m/s | Largest spindle difference, rad/s |
| --- | ---: | ---: |
| Original code | 0.00219955 | 0.0277862 |
| Refresh [TSDA links](../../src/chrono/physics/ChLinkTSDA.cpp#L163) only | 0.00219923 | 0.0278399 |
| Refresh every link | 1.50e-9 | 1.12e-7 |
| Refresh system before synchronization | 5.09e-10 | 8.44e-8 |
| Invalidate once after transforming all bodies | 2.31e-9 | 2.24e-7 |

The table above holds the powertrain lag fixed to isolate the frame change. The normal pre-solve update also recalculates the engine and converter torques. Leaving [the compatibility lag](../src/wheeled/sync.rs#L937) enabled at step 800 gives 2.56e-4 rad/s engine-speed error at 801. Both test harnesses disable it for that integration step and restore it immediately afterward. The engine and transmission errors through the event are below 1e-9 rad/s. A stale-torque control must exceed 2e-4 rad/s. Braking stays zero throughout this maneuver.

The CI control explicitly updates **after** synchronization, matching the normal pre-solve point. Both C++ runs produced byte-identical summary, restart, reaction and tire tables. Reverting the invalidation triggered the generator check that the system must be stale. A scratch yaw change from +1 to −1 failed the WebAssembly event check.

The driver applies throttle 0.5 throughout and steps steering from 0 to 0.3 at 0.3 s. Step 800 precedes relocation. Step −1 is the sample at the same time immediately after the move. The target is (10, −5) m and yaw 1 rad. The checks preserve height, speed, all spindle speeds and chassis-frame COM velocity within 1e-9. A counter verifies that each crossing executes the move once. The ordinary 800–820 window begins from the saved **pre-move** state. The separate event comparison covers 780–820 and 800–801.

A fresh installation starts the first window. The time-zero row has no previous powertrain update, whereas [restart_from](../src/wheeled/restart.rs#L249) restores the history of a completed step. Priming that history at zero changed the WebAssembly engine-speed error at step 20 from 9.87e-11 to 0.00126 rad/s under immediate throttle. Every later window restores a full compiled state.

## Solver sensitivity near the steering commands

In the default relocation replay the command agrees at step 300. C++ records a projected residual of 14.5235 after the first step with steering and 1.25605 after the next. With 4096 sweeps the corresponding values are 3.84e-5 and 2.04e-4.
The one-step restarts agree in speed to 1.40e-9 m/s at 301, then diverge at 302. The disagreement appears in the solved motion and steering impulse even when the input pose, rate and steering setpoint agree.
The [149](relocate-149.csv) and [151](relocate-151.csv) C++ runs differ from [150](relocate-150.csv) by as much as 0.00623 m/s and 0.456 rad/s at a spindle during the steering jump. Going to [4096](relocate-4096.csv) changes the C++ speed by up to 0.0298 m/s at 301, a spindle by 2.67 rad/s at 320 and torque by 315 N m at 303. A second C++ check using every budget from 145 through 155 changes peak speed by at most 0.00630 m/s against the 150-sweep trajectory during steps 300–400. The direct 150-sweep single steps reach 0.00608 m/s at step 304, within the neighboring C++ spread. Twenty-step restarts reach 0.00683 m/s at 340. Letting the full trajectory run without resets raises the native error to 0.08191 m/s versus 0.00967 m/s on WebAssembly. The native free-run difference exceeds the measured C++ spread. Its complete explanation remains open under #361.
The all-150 free run is a smoke test only. Its 0.09 m/s limit allows three times the C++ budget effect. The 4096-sweep test uses independent targets of 1e-6 m and 1e-4 rad/s, with tighter limits for the move.

In [#362](https://github.com/danielsimonjr/chrono-rs/issues/362), window 82 is the sole exception to the ordinary limits across 130 windows. Both languages keep the existing 150-sweep restart smoke test and the [brake and powertrain timing controls](wheeled-jacobian.md#follow-up-measurements).
The new C++ steering runs use an identical 4096-sweep prefix until step 1640 and change only the next 20 steps. In
[ChPitmanArm::Synchronize](../../src/chrono_vehicle/wheeled_vehicle/steering/ChPitmanArm.cpp#L178) the steering setpoint is a function of accumulated time. At step 1650 the clock reads 1.6499999999999291 s and the angle is still 0.3141592654 rad. At 1651 the angle drops to zero and the command rate is −314.1592654 rad/s. The port prescribes the inverse rotation. It matches the signed angle within 2e-15 rad and the rate within 2e-12 rad/s after sign reversal.

[ChSolverBB.cpp](../../src/chrono/solver/ChSolverBB.cpp#L240) retains the candidate with the smallest projected gradient and [restores it](../../src/chrono/solver/ChSolverBB.cpp#L276) at the iteration limit. The returned C++ residual is an absolute norm, while [Rust](../src/solver/bb/chrono.rs#L280) reports a relative residual. Comparing the two reported numbers directly would conflate their scales.
At step 1660 the two compiled results alone differ by 2.23e-9 m in y, 2.17e-5 and 3.65e-5 rad/s on the front spindles, 6.50e-6 rad/s on the rear left and 1.66e-6 and 2.19e-6 rad/s on the engine and transmission. Each exceeds the corresponding ordinary bound. This is why the [existing window 82 limits](wheeled_sync.rs#L985) remain in use.

| Input step | 4096 projected norm | 16384 projected norm | 4096 steering impulse, N m s | 16384 steering impulse, N m s |
| ---: | ---: | ---: | ---: | ---: |
| 1650 | 5.56e-9 | 0 | −0.148069 | −0.148069 |
| 1651 | 5.91e-5 | 0 | 3164.27748 | 3164.28315 |
| 1652 | 0.00148488 | 0 | −3212.17901 | −3212.24716 |
| 1653 | 3.31e-5 | 0 | −81.85043 | −81.73554 |
| 1654 | 2.46e-6 | 0 | 2.47694 | 2.42687 |

The new 4096 and 16384 tables share the exact step 1640 state. The historical [4096 table](wheeled-sync-converged.csv) was compiled separately. Its initial state is identical to the new one, but at step 1640 its y coordinate differs by 1.15e-10 m. By 1660 the two C++ 4096 runs differ by 4.89e-4 rad/s at the front right. The original table stays in the main replay. In the Linux native replay all 130 windows passed. At 1660, y peaked at 1.104e-6 m, the front-right spindle at 4.87e-4 rad/s, and torque at 0.0261 N m. WebAssembly peaked at 1.0e-6 m in y, 3.4e-4 rad/s on the front-left spindle and 0.012 N m in torque, also at 1660. The earlier [Windows report](https://github.com/danielsimonjr/chrono-rs/issues/364) concerns the default 150-sweep speed check. It must be rechecked with the portable rotation changes from [#543](https://github.com/danielsimonjr/chrono-rs/pull/543) on the Windows runner.

The regular native and Wasm tests now read the [16384-sweep C++ summary](steering-16384.csv), [restart states](steering-16384-state.csv) and [reaction trace](steering-16384-reactions.csv) without changing the production 4096-sweep cap. They require identical start states at 1640, identical C++ clocks and commands at inputs 1650–1654, and smaller projected norms at the higher budget. The continuous restart checks the 22 output columns at 1650 and 1651 against that high-budget summary with the ordinary limits. These are the last two recorded states before the steering discontinuity affects integration. On Linux and Wasm, the largest y error at those samples was 6.12e-11 m and the largest engine speed error was 1.39e-8 rad/s. In a Wasm diagnostic at 1652 the y error rose to 3.24 times the ordinary limit and the quaternion z error to 3.61 times its limit. The endpoint exception therefore remains.

On the same uninterrupted restart, both tests check all five setpoints, rates, solver iteration counts and steering impulses. For each input the extra impulse check uses the existing one-step tolerance of 0.002 N m s plus 0.001 times the absolute high-budget impulse, plus the absolute difference between the two C++ impulses at that input. The last term accounts for comparing different budgets. At input 1654 the C++ impulses differ by 0.05007 N m s and the ports differ from the high-budget result by 0.02205 N m s. The original single-step and endpoint limits are unchanged.

The 16384-sweep control passed the ordinary limits on Linux and WebAssembly. At 1660, the largest y and front-right errors fell to 4.681e-10 m and 6.501e-7 rad/s. For these two measurements a local test harness linked the steering case against a temporary copy of the private BB dispatch with only the 4096 budget changed. The portable reproduction script below builds the same control from source. Native tests used an optimized Rust library. The Wasm diagnostic used a debug library. The release Wasm measurements below cover the standard 150 and 4096 cases. All four one-step restarts on each target reported the expected iteration count.

The manifest's steering rotation (0.98699637, 0, 0.16074256, 0) has norm 1 + 2.494e-9.
[The C++ template](../../src/chrono_vehicle/wheeled_vehicle/steering/ChPitmanArm.cpp#L60) uses the supplied frame directly. The port retains unit rotations. Relative to a normalized copy of that manifest the compiled steering link initially shifts by (1.254e-9, 0, −2.04e-10) m and the arm by (6.22e-10, 2.484e-9, −1.01e-10) m. Restarting the supplied state on the port's joints leaves a 5.22e-6 m/s steering-link velocity difference after one step. The normalized control lowers this to 2.09e-10 m/s on WebAssembly.

## Steering diagnostics

The following maxima use the four restarts at 300–303 or 1650–1653. Before synchronization the steering link, arm and all shaft speeds agree with the loaded C++ row to 1e-11. The printed steps below are **after** integration. The position, quaternion, linear and angular velocity errors use the largest component for each body. Shaft speed takes the maximum over all 15 shafts. Both ports gave the same values to the precision shown.

| Scenario | Step | Relative residual | Link p | Link q | Link v | Link ω | Arm p | Arm q | Arm v | Arm ω | Shaft speed | Impulse error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| relocate-150 | 301 | 0.0928 | 5.52e-10 | 2.2e-08 | 5.52e-07 | 4.37e-05 | 1.73e-09 | 7.53e-09 | 1.73e-06 | 1.49e-05 | 1.74e-07 | 9.47e-08 |
| relocate-150 | 302 | 0.014 | 4.8e-05 | 0.000142 | 0.048 | 0.287 | 6.52e-05 | 0.000111 | 0.0652 | 0.239 | 0.624 | 17 |
| relocate-150 | 303 | 0.225 | 5.61e-09 | 2.99e-07 | 5.61e-06 | 0.000604 | 1.66e-08 | 2.8e-06 | 1.66e-05 | 0.00536 | 3.03e-06 | 3.66e-06 |
| relocate-150 | 304 | 0.461 | 0.00053 | 5.09e-05 | 0.53 | 0.113 | 0.000275 | 0.00132 | 0.275 | 2.54 | 0.182 | 45.8 |
| relocate-4096 | 301 | 1.44e-05 | 1.86e-06 | 3.23e-07 | 0.00186 | 0.000655 | 9.42e-07 | 9.48e-07 | 0.000942 | 0.00184 | 3.37e-05 | 0.159 |
| relocate-4096 | 302 | 2.07e-05 | 9.86e-07 | 3.68e-07 | 0.000986 | 0.000746 | 5.13e-07 | 1.36e-06 | 0.000513 | 0.00261 | 4.12e-05 | 0.0903 |
| relocate-4096 | 303 | 2.54e-06 | 1.41e-08 | 1.01e-08 | 1.41e-05 | 1.97e-05 | 4.93e-09 | 1.45e-08 | 4.93e-06 | 2.59e-05 | 2.65e-07 | 0.00119 |
| relocate-4096 | 304 | 1.03e-07 | 1.87e-09 | 1.51e-08 | 1.87e-06 | 2.97e-05 | 3.97e-09 | 6.66e-09 | 3.97e-06 | 1.32e-05 | 1.92e-08 | 2.77e-05 |
| steering-16384 | 1651 | 0 | 6.03e-09 | 1.39e-08 | 6.03e-06 | 2.75e-05 | 1.89e-09 | 2.41e-09 | 1.89e-06 | 1.17e-07 | 8.12e-08 | 0.00035 |
| steering-16384 | 1652 | 0 | 7.68e-09 | 1.41e-08 | 7.68e-06 | 2.79e-05 | 2.11e-09 | 7.63e-09 | 2.11e-06 | 1.3e-05 | 2.23e-07 | 0.000632 |
| steering-16384 | 1653 | 0 | 1.1e-10 | 1.27e-08 | 1.1e-07 | 2.5e-05 | 7.83e-11 | 2.46e-09 | 7.83e-08 | 8.65e-08 | 8.04e-08 | 0.000116 |
| steering-16384 | 1654 | 0 | 5.21e-09 | 1.27e-08 | 5.21e-06 | 2.49e-05 | 2.3e-09 | 2.47e-09 | 2.3e-06 | 1.98e-07 | 1.82e-07 | 0.000417 |
| steering-4096 | 1651 | 7.47e-09 | 6.04e-09 | 1.39e-08 | 6.04e-06 | 2.75e-05 | 1.89e-09 | 2.41e-09 | 1.89e-06 | 1.28e-07 | 8.15e-08 | 0.000351 |
| steering-4096 | 1652 | 1.39e-06 | 8.78e-08 | 8.74e-08 | 8.78e-05 | 0.000177 | 5.02e-08 | 2.04e-07 | 5.02e-05 | 0.000384 | 2e-06 | 0.00882 |
| steering-4096 | 1653 | 8.46e-07 | 5.35e-07 | 7.02e-08 | 0.000535 | 0.000143 | 2.82e-07 | 1.47e-06 | 0.000282 | 0.00283 | 1.65e-05 | 0.0483 |
| steering-4096 | 1654 | 4.05e-06 | 5.64e-09 | 6.05e-09 | 5.64e-06 | 1.14e-05 | 8.79e-09 | 8.43e-09 | 8.79e-06 | 1.61e-05 | 1.8e-07 | 0.000484 |

## Peak absolute differences

The tables give the largest absolute difference and step in parentheses. Exact columns show 0. The step labels are matched by index and all clocks have a 1e-13 s limit. The [same limits](support/wheeled-windows.tsv) run on both targets. Positions use m, speeds m/s, engine, motor, driveshaft and spindle speeds rad/s, torque N m and mass kg. Shift is the last shift step. A jump compares four independent single steps. A restart compares the 20-step endpoints. Initial compares the first step of the supplied and normalized steering frames.

### relocate-150-free and relocate-150-restart

| Column | free Rust | free Wasm | free limit | restart Rust | restart Wasm | restart limit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| x | 0.0004964 (740) | 0.0002411 (580) | 0.002 | 4.801e-05 (320) | 4.801e-05 (320) | 0.00015 |
| y | 0.0002074 (1500) | 9.046e-05 (320) | 0.003 | 5.572e-05 (320) | 5.572e-05 (320) | 0.00015 |
| z | 0.0005129 (580) | 0.0001833 (580) | 0.003 | 8.432e-05 (340) | 8.432e-05 (340) | 0.00015 |
| e0 | 6.42e-06 (1500) | 3.188e-06 (1500) | 0.0002 | 1.2e-07 (880) | 1.2e-07 (880) | 1e-6 |
| e1 | 8.361e-05 (340) | 0.0001106 (420) | 0.0005 | 1.588e-05 (320) | 1.588e-05 (320) | 5e-5 |
| e2 | 6.954e-05 (560) | 5.734e-05 (500) | 0.0005 | 3.171e-05 (340) | 3.171e-05 (340) | 6e-5 |
| e3 | 0.000185 (340) | 0.0001909 (320) | 0.0008 | 0.0001294 (320) | 0.0001294 (320) | 0.0002 |
| speed | 0.08191 (340) | 0.009668 (340) | 0.09 | 0.006829 (340) | 0.006829 (340) | 0.015 |
| FL | 1.685 (340) | 1.536 (340) | 3 | 0.5463 (320) | 0.5463 (320) | 0.8 |
| FR | 1.63 (340) | 1.372 (340) | 3 | 0.4866 (320) | 0.4866 (320) | 0.8 |
| RL | 0.1982 (360) | 0.09988 (340) | 0.4 | 0.02457 (320) | 0.02457 (320) | 0.12 |
| RR | 0.1135 (360) | 0.05442 (304) | 0.4 | 0.01904 (320) | 0.01904 (320) | 0.12 |
| gear | 0 | 0 | 0 | 0 | 0 | 0 |
| engine | 0.006024 (1460) | 0.001241 (1480) | 0.12 | 0.001062 (1420) | 0.001062 (1420) | 0.005 |
| motor | 0.006024 (1460) | 0.001275 (1440) | 0.12 | 0.001142 (1420) | 0.001142 (1420) | 0.005 |
| drive | 0.7912 (360) | 0.2929 (304) | 1 | 0.07974 (340) | 0.07974 (340) | 0.35 |
| torque | 381.1 (360) | 248.7 (340) | 500 | 30.5 (340) | 30.5 (340) | 160 |
| mass | 0 | 0 | 1e-8 | 0 | 0 | 1e-8 |
| shift | 0 | 0 | 0 | 0 | 0 | 0 |
| vx | 0.07263 (340) | 0.009317 (340) | 0.09 | 0.005858 (340) | 0.005858 (340) | 0.02 |
| vy | 0.00488 (340) | 0.009275 (340) | 0.09 | 0.006695 (340) | 0.006695 (340) | 0.02 |
| vz | 0.02961 (340) | 0.01361 (340) | 0.09 | 0.008076 (340) | 0.008076 (340) | 0.02 |

### relocate-150-jump and relocate-150-event

| Column | jump Rust | jump Wasm | jump limit | event Rust | event Wasm | event limit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| x | 6.077e-06 (304) | 6.077e-06 (304) | 2e-5 | 4.559e-07 (800) | 5.424e-07 (820) | 0.00015 |
| y | 7.718e-06 (304) | 7.718e-06 (304) | 2e-5 | 2.844e-07 (820) | 7.984e-07 (820) | 0.00015 |
| z | 1.047e-05 (302) | 1.047e-05 (302) | 2e-5 | 5.234e-08 (820) | 2.066e-07 (800) | 0.00015 |
| e0 | 1.221e-09 (302) | 1.221e-09 (302) | 1e-7 | 3.492e-08 (820) | 1.26e-07 (820) | 1e-6 |
| e1 | 4.19e-06 (304) | 4.19e-06 (304) | 1e-5 | 4.977e-08 (820) | 1.741e-07 (-1) | 5e-5 |
| e2 | 2.617e-06 (302) | 2.617e-06 (302) | 1e-5 | 2.155e-07 (820) | 1.28e-07 (820) | 6e-5 |
| e3 | 1.249e-05 (304) | 1.249e-05 (304) | 2e-5 | 6.015e-08 (820) | 2.328e-07 (820) | 0.0002 |
| speed | 0.006079 (304) | 0.006079 (304) | 0.012 | 0.0009545 (820) | 0.0006788 (820) | 0.015 |
| FL | 0.08038 (302) | 0.08038 (302) | 0.15 | 0.002192 (820) | 0.007988 (800) | 0.1 |
| FR | 0.08048 (302) | 0.08048 (302) | 0.15 | 0.003655 (820) | 0.005755 (800) | 0.1 |
| RL | 0.07977 (302) | 0.07977 (302) | 0.15 | 0.005978 (820) | 0.005747 (800) | 0.12 |
| RR | 0.0798 (302) | 0.0798 (302) | 0.15 | 0.006149 (820) | 0.006004 (800) | 0.12 |
| gear | 0 | 0 | 0 | 0 | 0 | 0 |
| engine | 1.421e-14 (301) | 1.421e-14 (301) | 1e-10 | 2.114e-06 (820) | 2.716e-06 (820) | 0.005 |
| motor | 0 | 0 | 1e-10 | 2.255e-06 (820) | 2.561e-06 (820) | 0.005 |
| drive | 0.6237 (302) | 0.6237 (302) | 1 | 0.01141 (820) | 0.03902 (800) | 0.35 |
| torque | 49.34 (302) | 49.34 (302) | 160 | 0.817 (820) | 14.06 (820) | 160 |
| mass | 0 | 0 | 1e-8 | 0 | 0 | 1e-8 |
| shift | 0 | 0 | 0 | 0 | 0 | 0 |
| vx | 0.0066 (304) | 0.0066 (304) | 0.02 | 0.0005703 (820) | 0.0004575 (820) | 0.02 |
| vy | 0.004538 (304) | 0.004538 (304) | 0.02 | 0.0007339 (820) | 0.0005597 (820) | 0.02 |
| vz | 0.01018 (302) | 0.01018 (302) | 0.02 | 0.0002734 (-1) | 0.0002395 (820) | 0.02 |

### relocate-4096-restart and relocate-4096-jump

| Column | restart Rust | restart Wasm | restart limit | jump Rust | jump Wasm | jump limit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| x | 4.25e-08 (320) | 4.25e-08 (320) | 1e-6 | 9.573e-09 (301) | 9.573e-09 (301) | 1e-7 |
| y | 5.745e-09 (320) | 5.745e-09 (320) | 1e-6 | 2.615e-08 (301) | 2.615e-08 (301) | 1e-7 |
| z | 1.362e-07 (320) | 1.362e-07 (320) | 1e-6 | 4.719e-09 (302) | 4.719e-09 (302) | 1e-7 |
| e0 | 8.769e-10 (320) | 8.769e-10 (320) | 3e-8 | 2.164e-11 (301) | 2.164e-11 (301) | 1e-9 |
| e1 | 1.538e-07 (320) | 1.538e-07 (320) | 8e-7 | 1.288e-08 (301) | 1.288e-08 (301) | 1e-7 |
| e2 | 8.849e-08 (320) | 8.849e-08 (320) | 8e-7 | 1.02e-08 (301) | 1.02e-08 (301) | 1e-7 |
| e3 | 2.392e-07 (320) | 2.392e-07 (320) | 8e-7 | 4.447e-08 (301) | 4.447e-08 (301) | 1e-7 |
| speed | 1.992e-06 (320) | 1.992e-06 (320) | 3e-5 | 9.529e-06 (301) | 9.529e-06 (301) | 3e-5 |
| FL | 7.967e-06 (320) | 7.97e-06 (320) | 1e-4 | 3.001e-05 (302) | 3.001e-05 (302) | 1e-4 |
| FR | 9.986e-05 (320) | 9.986e-05 (320) | 1e-4 | 2.012e-05 (302) | 2.012e-05 (302) | 1e-4 |
| RL | 6.019e-05 (320) | 6.019e-05 (320) | 1e-4 | 2.873e-05 (302) | 2.873e-05 (302) | 1e-4 |
| RR | 3.267e-05 (320) | 3.267e-05 (320) | 1e-4 | 2.873e-05 (302) | 2.873e-05 (302) | 1e-4 |
| gear | 0 | 0 | 0 | 0 | 0 | 0 |
| engine | 2.684e-07 (1440) | 2.684e-07 (1440) | 1e-6 | 1.421e-14 (302) | 1.421e-14 (302) | 1e-10 |
| motor | 2.731e-07 (1440) | 2.731e-07 (1440) | 1e-6 | 0 | 0 | 1e-10 |
| drive | 3.147e-05 (320) | 3.147e-05 (320) | 1e-4 | 3.368e-05 (301) | 3.368e-05 (301) | 1e-4 |
| torque | 0.002826 (320) | 0.002825 (320) | 0.03 | 0.009653 (301) | 0.009653 (301) | 0.03 |
| mass | 0 | 0 | 1e-8 | 0 | 0 | 1e-8 |
| shift | 0 | 0 | 0 | 0 | 0 | 0 |
| vx | 5.737e-07 (320) | 5.738e-07 (320) | 3e-5 | 7.037e-06 (302) | 7.037e-06 (302) | 3e-5 |
| vy | 1.559e-06 (320) | 1.559e-06 (320) | 3e-5 | 1.57e-05 (301) | 1.57e-05 (301) | 3e-5 |
| vz | 6.089e-06 (320) | 6.089e-06 (320) | 3e-5 | 4.36e-06 (302) | 4.36e-06 (302) | 3e-5 |

### relocate-4096-event

| Column | event Rust | event Wasm | event limit |
| --- | ---: | ---: | ---: |
| x | 1.297e-10 (820) | 1.273e-10 (820) | 3e-9 |
| y | 1.911e-10 (820) | 1.875e-10 (820) | 3e-9 |
| z | 1.24e-11 (801) | 1.24e-11 (801) | 1e-9 |
| e0 | 4.184e-11 (820) | 4.262e-11 (820) | 1e-10 |
| e1 | 1.539e-10 (820) | 1.5e-10 (820) | 4e-9 |
| e2 | 5.226e-11 (820) | 5.185e-11 (820) | 4e-9 |
| e3 | 7.852e-11 (820) | 7.992e-11 (820) | 1e-9 |
| speed | 8.826e-08 (801) | 8.826e-08 (801) | 4e-7 |
| FL | 5.658e-07 (800) | 2.139e-07 (800) | 2e-6 |
| FR | 3.794e-07 (800) | 1.891e-07 (800) | 2e-6 |
| RL | 3.023e-08 (800) | 1.943e-08 (820) | 1e-6 |
| RR | 1.442e-08 (801) | 1.923e-08 (820) | 1e-6 |
| gear | 0 | 0 | 0 |
| engine | 7.983e-10 (820) | 9.171e-10 (820) | 2e-8 |
| motor | 8.143e-10 (820) | 9.415e-10 (820) | 2e-8 |
| drive | 1.89e-07 (800) | 6.175e-08 (801) | 2e-6 |
| torque | 8.789e-05 (800) | 3.247e-05 (801) | 0.001 |
| mass | 0 | 0 | 1e-8 |
| shift | 0 | 0 | 0 |
| vx | 1.136e-08 (820) | 9.09e-09 (820) | 5e-7 |
| vy | 9.231e-08 (801) | 9.231e-08 (801) | 5e-7 |
| vz | 9.717e-09 (801) | 9.717e-09 (801) | 5e-7 |

### steering-raw-initial and steering-normalized-initial

| Column | raw Rust | raw Wasm | raw limit | normalized Rust | normalized Wasm | normalized limit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| x | 3.145e-11 (1) | 3.145e-11 (1) | 1e-9 | 2.498e-16 (1) | 2.498e-16 (1) | 1e-12 |
| y | 2.351e-11 (1) | 2.351e-11 (1) | 1e-9 | 1.365e-15 (1) | 1.365e-15 (1) | 1e-12 |
| z | 2.854e-12 (1) | 2.854e-12 (1) | 1e-9 | 0 | 0 | 1e-12 |
| e0 | 0 | 0 | 1e-10 | 0 | 0 | 1e-12 |
| e1 | 1.967e-11 (1) | 1.967e-11 (1) | 1e-9 | 8.722e-16 (1) | 8.722e-16 (1) | 1e-12 |
| e2 | 3.975e-12 (1) | 3.975e-12 (1) | 1e-9 | 3.396e-16 (1) | 3.396e-16 (1) | 1e-12 |
| e3 | 9.417e-11 (1) | 9.417e-11 (1) | 1e-9 | 4.04e-15 (1) | 4.04e-15 (1) | 1e-12 |
| speed | 3.144e-08 (1) | 3.144e-08 (1) | 1e-6 | 2.54e-13 (1) | 2.54e-13 (1) | 1e-10 |
| FL | 4.111e-11 (1) | 4.111e-11 (1) | 1e-5 | 3.302e-13 (1) | 3.302e-13 (1) | 1e-10 |
| FR | 4.141e-11 (1) | 4.141e-11 (1) | 1e-5 | 3.384e-13 (1) | 3.384e-13 (1) | 1e-10 |
| RL | 4.166e-11 (1) | 4.166e-11 (1) | 1e-5 | 2.006e-13 (1) | 2.006e-13 (1) | 1e-10 |
| RR | 4.07e-11 (1) | 4.07e-11 (1) | 1e-5 | 2.009e-13 (1) | 2.009e-13 (1) | 1e-10 |
| gear | 0 | 0 | 0 | 0 | 0 | 0 |
| engine | 0 | 0 | 1e-10 | 0 | 0 | 1e-10 |
| motor | 0 | 0 | 1e-10 | 0 | 0 | 1e-10 |
| drive | 1.863e-10 (1) | 1.863e-10 (1) | 1e-6 | 7.245e-13 (1) | 7.245e-13 (1) | 1e-10 |
| torque | 1.476e-05 (1) | 1.476e-05 (1) | 0.001 | 6.576e-10 (1) | 6.576e-10 (1) | 1e-8 |
| mass | 0 | 0 | 1e-8 | 0 | 0 | 1e-8 |
| shift | 0 | 0 | 0 | 0 | 0 | 0 |
| vx | 3.314e-08 (1) | 3.314e-08 (1) | 1e-6 | 1.093e-13 (1) | 1.093e-13 (1) | 1e-10 |
| vy | 4.581e-09 (1) | 4.581e-09 (1) | 1e-6 | 5.408e-13 (1) | 5.408e-13 (1) | 1e-10 |
| vz | 2.409e-09 (1) | 2.409e-09 (1) | 1e-6 | 1.48e-14 (1) | 1.48e-14 (1) | 1e-10 |

### steering-4096-restart and steering-4096-jump

| Column | restart Rust | restart Wasm | restart limit | jump Rust | jump Wasm | jump limit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| x | 2.675e-09 (1660) | 2.675e-09 (1660) | 1.2e-7 | 3.596e-09 (1653) | 3.596e-09 (1653) | 1e-8 |
| y | 5.496e-08 (1660) | 5.496e-08 (1660) | 1.3e-6 | 1.197e-08 (1653) | 1.197e-08 (1653) | 4e-8 |
| z | 4.284e-08 (1660) | 4.284e-08 (1660) | 8.8e-7 | 1.061e-09 (1652) | 1.061e-09 (1652) | 1e-8 |
| e0 | 7.158e-10 (1660) | 7.158e-10 (1660) | 1.8e-8 | 3.105e-10 (1653) | 3.105e-10 (1653) | 1e-9 |
| e1 | 1.746e-08 (1660) | 1.746e-08 (1660) | 3.5e-7 | 6.295e-09 (1653) | 6.295e-09 (1653) | 2e-8 |
| e2 | 2.239e-08 (1660) | 2.239e-08 (1660) | 4.7e-7 | 3.173e-09 (1653) | 3.173e-09 (1653) | 2e-8 |
| e3 | 2.254e-08 (1660) | 2.254e-08 (1660) | 6.3e-7 | 1.175e-08 (1653) | 1.175e-08 (1653) | 4e-8 |
| speed | 1.208e-06 (1660) | 1.208e-06 (1660) | 3.3e-5 | 3.07e-06 (1653) | 3.07e-06 (1653) | 1e-5 |
| FL | 1.436e-05 (1660) | 1.436e-05 (1660) | 0.0005 | 8.801e-06 (1653) | 8.801e-06 (1653) | 3e-5 |
| FR | 4.817e-06 (1660) | 4.817e-06 (1660) | 0.00057 | 1.072e-05 (1653) | 1.072e-05 (1653) | 3e-5 |
| RL | 5.143e-06 (1660) | 5.143e-06 (1660) | 0.00011 | 2.365e-06 (1653) | 2.365e-06 (1653) | 1e-5 |
| RR | 1.967e-06 (1660) | 1.967e-06 (1660) | 0.0001 | 2.365e-06 (1653) | 2.365e-06 (1653) | 1e-5 |
| gear | 0 | 0 | 0 | 0 | 0 | 0 |
| engine | 3.377e-06 (1660) | 3.377e-06 (1660) | 8.8e-5 | 0 | 0 | 1e-10 |
| motor | 3.342e-06 (1660) | 3.342e-06 (1660) | 9.2e-5 | 0 | 0 | 1e-10 |
| drive | 5.376e-07 (1660) | 5.376e-07 (1660) | 5.8e-5 | 1.306e-05 (1653) | 1.306e-05 (1653) | 4e-5 |
| torque | 0.002823 (1660) | 0.002823 (1660) | 0.05 | 0.004727 (1653) | 0.004727 (1653) | 0.015 |
| mass | 0 | 0 | 1e-8 | 0 | 0 | 1e-8 |
| shift | 0 | 0 | 0 | 0 | 0 | 0 |
| vx | 1.387e-06 (1660) | 1.387e-06 (1660) | 1e-4 | 2.091e-06 (1653) | 2.091e-06 (1653) | 2e-5 |
| vy | 3.903e-06 (1660) | 3.903e-06 (1660) | 1e-4 | 8.017e-06 (1653) | 8.017e-06 (1653) | 2e-5 |
| vz | 2.139e-06 (1660) | 2.139e-06 (1660) | 1e-4 | 1.067e-06 (1652) | 1.067e-06 (1652) | 2e-5 |

### steering-16384-restart and steering-16384-jump

| Column | restart Rust | restart Wasm | restart limit | jump Rust | jump Wasm | jump limit |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| x | 4.338e-11 (1660) | 4.338e-11 (1660) | 3.6e-9 | 4.86e-11 (1651) | 4.86e-11 (1651) | 3.6e-9 |
| y | 4.681e-10 (1660) | 4.681e-10 (1660) | 1.8e-9 | 1.825e-10 (1652) | 1.825e-10 (1652) | 1.8e-9 |
| z | 2.513e-10 (1660) | 2.513e-10 (1660) | 5.1e-9 | 4.012e-11 (1651) | 4.012e-11 (1651) | 5.1e-9 |
| e0 | 9.068e-13 (1660) | 9.068e-13 (1660) | 1.1e-10 | 2.966e-12 (1652) | 2.966e-12 (1652) | 1.1e-10 |
| e1 | 6.061e-10 (1660) | 6.061e-10 (1660) | 3.8e-9 | 1.115e-10 (1652) | 1.115e-10 (1652) | 3.8e-9 |
| e2 | 1.05e-10 (1660) | 1.05e-10 (1660) | 3.7e-9 | 3.678e-11 (1654) | 3.678e-11 (1654) | 3.7e-9 |
| e3 | 2.496e-10 (1660) | 2.496e-10 (1660) | 1.6e-9 | 1.059e-10 (1654) | 1.059e-10 (1654) | 1.6e-9 |
| speed | 1.084e-08 (1660) | 1.084e-08 (1660) | 3.5e-6 | 4.554e-08 (1651) | 4.554e-08 (1651) | 3.5e-6 |
| FL | 1.715e-07 (1660) | 1.715e-07 (1660) | 1.22e-5 | 5.911e-08 (1654) | 5.911e-08 (1654) | 1.22e-5 |
| FR | 6.501e-07 (1660) | 6.501e-07 (1660) | 3.3e-5 | 8.834e-08 (1654) | 8.834e-08 (1654) | 3.3e-5 |
| RL | 1.776e-07 (1660) | 1.776e-07 (1660) | 4.1e-6 | 2.87e-08 (1654) | 2.87e-08 (1654) | 4.1e-6 |
| RR | 1.698e-08 (1660) | 1.698e-08 (1660) | 4.1e-6 | 2.87e-08 (1654) | 2.87e-08 (1654) | 4.1e-6 |
| gear | 0 | 0 | 0 | 0 | 0 | 0 |
| engine | 4.396e-08 (1660) | 4.396e-08 (1660) | 1.16e-7 | 5.684e-14 (1651) | 5.684e-14 (1651) | 1.16e-7 |
| motor | 5.044e-08 (1660) | 5.044e-08 (1660) | 2e-7 | 0 | 0 | 2e-7 |
| drive | 2.14e-07 (1660) | 2.14e-07 (1660) | 2.2e-5 | 1.473e-07 (1654) | 1.473e-07 (1654) | 2.2e-5 |
| torque | 6.526e-05 (1660) | 6.526e-05 (1660) | 0.0037 | 8.364e-05 (1652) | 8.364e-05 (1652) | 0.0037 |
| mass | 0 | 0 | 1e-8 | 0 | 0 | 1e-8 |
| shift | 0 | 0 | 0 | 0 | 0 | 0 |
| vx | 6.761e-09 (1660) | 6.761e-09 (1660) | 3e-6 | 4.705e-08 (1651) | 4.705e-08 (1651) | 3e-6 |
| vy | 3.788e-08 (1660) | 3.788e-08 (1660) | 3e-6 | 1.245e-07 (1652) | 1.245e-07 (1652) | 3e-6 |
| vz | 9.332e-09 (1660) | 9.332e-09 (1660) | 3e-6 | 4.038e-08 (1651) | 4.038e-08 (1651) | 3e-6 |

## Linux, Windows and WebAssembly on the same revision

The [steering workflow](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301)
uses [f47827c2c](https://github.com/danielsimonjr/chrono-rs/tree/f47827c2c1d3440f08e2bba00b9b19547dcb22ec).
The native jobs run one test thread per host. The WebAssembly job runs the release
module in Node. The tables give absolute differences with the step of the maximum
in parentheses. The WebAssembly sync log prints two significant digits. The tests
check the unrounded values.

The [Linux](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301/job/162567872557),
[Windows](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301/job/162567872722)
and [WebAssembly](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301/job/162567871993)
jobs passed. The [C++ relocation comparison](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301/job/162567872477)
found identical output with and without an explicit refresh before the
first solve. Each produced 82 summary rows, 83 states, 16 force rows and
five reaction rows.

Both 16384-sweep controls passed the ordinary limits.
[Linux](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301/job/162567872505)
and [WebAssembly](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301/job/162567872471)
agree on the steps and all 44 maxima to the four significant digits printed
by WebAssembly. These cover the steering change and the 20-step restart.
At step 1660, the restart errors were 4.681e-10 m in y and 6.501e-7 rad/s
at the front right spindle.

### Synchronization through 2.6 seconds

The [Rust](wheeled_sync.rs) and [JavaScript](wheeled_sync.mjs) replays start
from the same saved C++ state every 20 steps for 130 windows at 4096 sweeps.
They compare against the historical trajectory. Only the restart from 1640 to
1660 uses `STEERING_STEP`. All 129 other windows use `CONVERGED`.
The [setpoint transition and solver budget](#solver-sensitivity-near-the-steering-commands)
explain why window 82 needs separate limits. Gear selection and shift timing
must match exactly. Positions are in m, speed in m/s, spin rates in rad/s and
torque in N m.

The [Windows report](../ci/windows-reports.tsv) at `71b49d42d3` gives
2.6800188506021376 and 2.6800187738548678 m for column 2 at step 1660.
That 7.675e-8 m difference exceeds the ordinary x limit of 3.6e-9 m. It falls
inside the 1.2e-7 m steering limit, as does the Windows result below. The same
transition dominates both native hosts. The [matched 4096-sweep restart](#steering-4096-restart-and-steering-4096-jump)
uses the later C++ trajectory. Its x error at 1660 is 2.68e-9 m on Windows.
Keeping the two references separate avoids treating the spread between C++
runs as a platform difference.

| Field | Linux | Windows | Wasm | Ordinary limit | Window 82 limit |
| --- | ---: | ---: | ---: | ---: | ---: |
| x | 9.189e-08 (1660) | 9.189e-08 (1660) | 6.8e-08 (1660) | 3.6e-09 | 1.2e-07 |
| y | 1.104e-06 (1660) | 1.104e-06 (1660) | 1e-06 (1660) | 1.8e-09 | 1.3e-06 |
| z | 7.463e-07 (1660) | 7.463e-07 (1660) | 7.2e-07 (1660) | 5.1e-09 | 8.8e-07 |
| e0 | 1.501e-08 (1660) | 1.501e-08 (1660) | 1.5e-08 (1660) | 1.1e-10 | 1.8e-08 |
| e1 | 3.274e-07 (1660) | 3.274e-07 (1660) | 3e-07 (1660) | 3.8e-09 | 3.5e-07 |
| e2 | 3.504e-07 (1660) | 3.504e-07 (1660) | 3.4e-07 (1660) | 3.7e-09 | 4.7e-07 |
| e3 | 5.091e-07 (1660) | 5.091e-07 (1660) | 5.1e-07 (1660) | 1.6e-09 | 6.3e-07 |
| speed | 3.005e-05 (1660) | 3.005e-05 (1660) | 2.7e-05 (1660) | 3.5e-06 | 3.3e-05 |
| FL | 0.0004783 (1660) | 0.0004783 (1660) | 0.00034 (1660) | 1.22e-05 | 0.0005 |
| FR | 0.0004866 (1660) | 0.0004866 (1660) | 0.00028 (1660) | 3.3e-05 | 0.00057 |
| RL | 7.632e-05 (1660) | 7.632e-05 (1660) | 0.00011 (1660) | 4.1e-06 | 0.00011 |
| RR | 8.113e-05 (1660) | 8.113e-05 (1660) | 6.7e-05 (1660) | 4.1e-06 | 0.0001 |
| gear | 0 | 0 | 0 | 0 | 0 |
| engine | 7.652e-05 (1660) | 7.652e-05 (1660) | 6.4e-05 (1660) | 1.16e-07 | 8.8e-05 |
| motor | 8.086e-05 (1660) | 8.086e-05 (1660) | 6.6e-05 (1660) | 2e-07 | 9.2e-05 |
| drive | 2.645e-05 (1660) | 2.645e-05 (1660) | 1.3e-05 (2520) | 2.2e-05 | 5.8e-05 |
| torque | 0.02613 (1660) | 0.02613 (1660) | 0.012 (1660) | 0.0037 | 0.05 |

The [Windows job](https://github.com/danielsimonjr/chrono-rs/actions/runs/52543721301/job/162567872722)
measured 1.523e-9 m/s in speed and 2.974e-7 rad/s in driveshaft speed for
the restart at 2.3 s. Removing the brake lag raised the two errors to
0.004987 m/s and 0.3272 rad/s. The two shaft errors at full throttle starting
at 0.76 s rose from 9.786e-10 and 1.068e-9 rad/s to 0.002113 and 0.01032
rad/s without the powertrain lag. Both controls are required by the native
and WebAssembly suites.

### Relocation on Windows

The [shared limits](support/wheeled-windows.tsv) and the
[Linux and WebAssembly tables](#peak-absolute-differences) apply to the
same columns and windows. At 4096 sweeps the largest position error
on Windows was 1.362e-7 m in z. The largest spindle error was 9.986e-5 rad/s
at the front right. Both occurred at step 320, well before the move at 800.
The 150-sweep free run is a smoke test. Its peak speed error at 340 was
0.08191 m/s against the independently established 0.09 m/s limit.

A separate scratch replay used the release module from matching sources
and ran just the two 4096-sweep event windows (780–820 and 800–801).
The ordinary event passed. Reversing the commanded yaw from +1 to −1 rad
failed the heading assertion in `checkMove` at step −1 before the first
post-move solve. The height, speed, spindle and chassis-frame velocity
checks retain their 1e-9 limits.

### 150 sweeps on Windows

| Field | free | restart | jump | event |
| --- | ---: | ---: | ---: | ---: |
| x | 0.0004945 (760) | 4.801e-05 (320) | 6.077e-06 (304) | 4.559e-07 (800) |
| y | 0.0002035 (1500) | 5.572e-05 (320) | 7.718e-06 (304) | 2.844e-07 (820) |
| z | 0.0005132 (580) | 8.432e-05 (340) | 1.047e-05 (302) | 5.234e-08 (820) |
| e0 | 6.596e-06 (1500) | 1.2e-07 (880) | 1.221e-09 (302) | 3.492e-08 (820) |
| e1 | 8.361e-05 (340) | 1.588e-05 (320) | 4.19e-06 (304) | 4.977e-08 (820) |
| e2 | 6.989e-05 (560) | 3.171e-05 (340) | 2.617e-06 (302) | 2.155e-07 (820) |
| e3 | 0.000185 (340) | 0.0001294 (320) | 1.249e-05 (304) | 6.015e-08 (820) |
| speed | 0.08191 (340) | 0.006829 (340) | 0.006079 (304) | 0.0009545 (820) |
| FL | 1.685 (340) | 0.5463 (320) | 0.08038 (302) | 0.002192 (820) |
| FR | 1.63 (340) | 0.4866 (320) | 0.08048 (302) | 0.003655 (820) |
| RL | 0.1982 (360) | 0.02457 (320) | 0.07977 (302) | 0.005978 (820) |
| RR | 0.1135 (360) | 0.01904 (320) | 0.0798 (302) | 0.006149 (820) |
| gear | 0 | 0 | 0 | 0 |
| engine | 0.006597 (1460) | 0.001062 (1420) | 1.421e-14 (301) | 2.114e-06 (820) |
| motor | 0.006643 (1460) | 0.001142 (1420) | 0 | 2.255e-06 (820) |
| drive | 0.7912 (360) | 0.07974 (340) | 0.6237 (302) | 0.01141 (820) |
| torque | 381.1 (360) | 30.5 (340) | 49.34 (302) | 0.817 (820) |
| mass | 0 | 0 | 0 | 0 |
| shift | 0 | 0 | 0 | 0 |
| vx | 0.07263 (340) | 0.005858 (340) | 0.0066 (304) | 0.0005703 (820) |
| vy | 0.00488 (340) | 0.006695 (340) | 0.004538 (304) | 0.0007339 (820) |
| vz | 0.02961 (340) | 0.008076 (340) | 0.01018 (302) | 0.0002734 (-1) |

### 4096 sweeps on Windows

| Field | restart | jump | event |
| --- | ---: | ---: | ---: |
| x | 4.25e-08 (320) | 9.573e-09 (301) | 1.297e-10 (820) |
| y | 5.745e-09 (320) | 2.615e-08 (301) | 1.911e-10 (820) |
| z | 1.362e-07 (320) | 4.719e-09 (302) | 1.24e-11 (801) |
| e0 | 8.769e-10 (320) | 2.164e-11 (301) | 4.184e-11 (820) |
| e1 | 1.538e-07 (320) | 1.288e-08 (301) | 1.539e-10 (820) |
| e2 | 8.849e-08 (320) | 1.02e-08 (301) | 5.226e-11 (820) |
| e3 | 2.392e-07 (320) | 4.447e-08 (301) | 7.852e-11 (820) |
| speed | 1.992e-06 (320) | 9.529e-06 (301) | 8.826e-08 (801) |
| FL | 7.967e-06 (320) | 3.001e-05 (302) | 5.658e-07 (800) |
| FR | 9.986e-05 (320) | 2.012e-05 (302) | 3.794e-07 (800) |
| RL | 6.019e-05 (320) | 2.873e-05 (302) | 3.023e-08 (800) |
| RR | 3.267e-05 (320) | 2.873e-05 (302) | 1.442e-08 (801) |
| gear | 0 | 0 | 0 |
| engine | 2.684e-07 (1440) | 1.421e-14 (302) | 7.983e-10 (820) |
| motor | 2.731e-07 (1440) | 0 | 8.143e-10 (820) |
| drive | 3.147e-05 (320) | 3.368e-05 (301) | 1.89e-07 (800) |
| torque | 0.002826 (320) | 0.009653 (301) | 8.789e-05 (800) |
| mass | 0 | 0 | 0 |
| shift | 0 | 0 | 0 |
| vx | 5.737e-07 (320) | 7.037e-06 (302) | 1.136e-08 (820) |
| vy | 1.559e-06 (320) | 1.57e-05 (301) | 9.231e-08 (801) |
| vz | 6.089e-06 (320) | 4.36e-06 (302) | 9.717e-09 (801) |


## Reference columns and reproduction

Use the shared Linux build of Chrono_core and Chrono_vehicle, one thread, the same Eigen and target flags in the libraries and generator, and no fast math. The generator reads the compiler and Eigen path from the CMake cache. Pass `GEN_ARCH_FLAGS` if the library needs explicit architecture flags.

- A 28-column summary contains the variant, signed step, time in s, 22 comparison columns in table order, the budget for the next step, the last solver iteration count and the last projected norm. The variant identifies the selected run. For steering, both runs start at 4096 sweeps.
- A state file starts with the variant, −1, body, shaft and tire counts (19, 15, 4), body masses and shaft inertias. Each subsequent 324-column row follows [the sync schema](../../src/tests/rust/wheeled-sync.sh) and carries its own step and time. The first eleven entries cover variant, step, clock, last synchronization time, steering angle and rate, gear, last shift time, output torque, throttle and engine torque. Body motions, shaft states, Dahl bristles and lagged tire forces and moments precede the last four brake torques.
- The 16 force rows contain the variant, phase, wheel and six xyz vectors. They give application point, force and moment in world coordinates, then the same three in chassis coordinates. Phases 0–3 mean before the move, after the move, after synchronization and after integration.
- Each of the five reaction rows contains the variant, input step, time, setpoint, rate, solver iterations, projected norm and 115 constraint multipliers in descriptor order. The first six multipliers belong to the [angle motor](../../src/chrono_vehicle/wheeled_vehicle/steering/ChPitmanArm.cpp#L137). The sixth is signed and scaled by −0.5 for the [half-angle row](../../src/chrono/physics/ChLinkMotorRotationAngle.cpp#L60). The corresponding Rust drive impulse is [effort times step duration](../src/joints.rs#L1554). This comparison uses the row impulse. The full joint torque also includes the [force moment arm](../../src/chrono/physics/ChLinkMate.cpp#L471). At 4096 sweeps and above the absolute impulse difference must be at most 0.002 N m s plus 0.1% of the reference magnitude.

```sh
export OMP_NUM_THREADS=1
bash src/tests/rust/wheeled-relocate.sh BUILD OUT/default --windows {145..155}
bash src/tests/rust/wheeled-relocate.sh BUILD OUT/ordinary --windows 4096
bash src/tests/rust/wheeled-relocate.sh BUILD OUT/refresh --refresh 4096
diff -r OUT/ordinary OUT/refresh
bash src/tests/rust/wheeled-sync.sh BUILD OUT/steer --steering 4096 16384
CARGO_PROFILE_DEV_OPT_LEVEL=1 cargo test --locked --test wheeled_sync -- --nocapture --test-threads=1
cargo build --locked --release --target wasm32-unknown-unknown
node rust/tests/wheeled_sync.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm
```

The optional test-only 16384-sweep control runs in a temporary source tree generated by [wheeled-high-sweep.sh](../../src/tests/rust/wheeled-high-sweep.sh). It changes the private BB dispatch for the single test vehicle, verifies the actual iteration count and leaves the public 4096 limit, parser, FMUs, checkpoints and trace format unchanged. Only the 20-step steering window and its four single-step restarts use the additional work.

```sh
bash src/tests/rust/wheeled-high-sweep.sh native
bash src/tests/rust/wheeled-high-sweep.sh wasm
```
