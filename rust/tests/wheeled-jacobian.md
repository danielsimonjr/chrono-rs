# Pitman arm replay measurements

The HMMWV steering idler uses a revolute-spherical link. The C++ code
in `src/chrono/physics/ChLinkRevoluteSpherical.cpp:225` uses
`dir1 × pos1 − unit12 × pos1` for the first body's rotation in the plane
constraint. Differentiating the constraint gives `dir1 × (d12 + pos1)`,
with all vectors in body 1 axes. The ordinary Rust and Wasm solvers use
the derivative. The compiled-table tests explicitly select the C++ row.
`rev_sph_jacobian.rs` checks both the C++ entries and the derivative.
See [#365](https://github.com/danielsimonjr/chrono-rs/issues/365)
and [#370](https://github.com/danielsimonjr/chrono-rs/issues/370).

## Measurement method

The tables give maximum absolute differences from the checked-in C++ CSV
files. Parentheses give the first step attaining the maximum. Each step is
1 ms. Positions use m, velocities use m/s, angular speeds use rad/s, torque
uses N·m, and quaternion entries are dimensionless. The relocation table
includes step −1 immediately after the pose change. The reverse table
covers both drive-mode changes. The chassis tables each cover 86 samples,
relocation 77, and reverse 101.

To print paired controls and per-column maxima for the chassis, relocation,
reverse and wrapper tests, set `CHRONO_PITMAN_PAIRS=1`. The normal test
always checks the compiled row against its limits. The additional controls
check finite values, sample order and exact gears where present. They
measure the ordinary row with the same command schedule and solver settings.
The wrapper additionally varies update timing. The steering CI workflow
archives the native measurements for Linux and Windows. Its manual dispatch
also records paired WebAssembly runs.

```sh
export CHRONO_PITMAN_PAIRS=1
cargo test --locked --test wheeled_chassis_loads --test wheeled_relocate --test wheeled_reverse --test models_wrapper -- --nocapture --test-threads=1
cargo build --locked --release --target wasm32-unknown-unknown
for scene in wheeled_chassis_loads wheeled_relocate wheeled_reverse models_wrapper; do
    node "rust/tests/$scene.mjs" target/wasm32-unknown-unknown/release/chrono_rs.wasm
done
```

Each JSON scene uses lagged tire forces, brakes and powertrain as in
`wheeled_sync`. Chassis loads use the previous synchronization's load
as verified by `wheeled_input_lag`. There are no such loads in the
other two scenes. Steering lag is inapplicable to the Pitman arm.
The solver runs 150 sweeps except for the existing 4096-sweep interval
at 0.3–0.4 s in the relocation test.

Rust 1.100.0 on Linux (debug library) and Rust 1.101.0 (optimization
level 1) gave identical rows on both settings for these three comparisons.
The additional lag and steering checks below used the optimized build.
Wasm ran on Node 24 with the 1.100.0 release build. The limits take the
larger of the native and Wasm maxima across variants, multiplied by 1.25
and rounded up to three significant digits, capped at each existing limit.
Reverse output torque keeps its previous limit because its native error
increased when selecting the C++ row. Gears and brake states remain exact.

### Chassis loads with drag

| Quantity | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: |
| x | 0.0006152 (1700) | 1.126e-05 (1380) | 0.0006432 (1700) | 1.854e-05 (1700) |
| y | 0.004189 (1700) | 1.724e-06 (1700) | 0.004191 (1700) | 1.338e-06 (480) |
| z | 3.638e-05 (840) | 2.235e-06 (840) | 3.613e-05 (840) | 7.209e-07 (980) |
| speed | 0.002506 (820) | 0.001956 (780) | 0.00303 (820) | 0.001314 (900) |
| yaw rate | 0.002567 (780) | 0.0001695 (820) | 0.002498 (760) | 0.0001901 (1260) |
| FL | 0.01096 (1080) | 0.01497 (960) | 0.01194 (1200) | 0.01246 (920) |
| FR | 0.06655 (820) | 0.00921 (1160) | 0.06651 (820) | 0.008808 (920) |
| RL | 0.01214 (920) | 0.01307 (1080) | 0.01406 (1080) | 0.01331 (1080) |
| RR | 0.01165 (840) | 0.01074 (1080) | 0.01103 (840) | 0.01247 (1080) |
| gear | exact | exact | exact | exact |

### Chassis loads with drag and applied load

| Quantity | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: |
| x | 0.001835 (1700) | 2.597e-05 (1700) | 0.001846 (1700) | 1.374e-05 (1660) |
| y | 0.00474 (1700) | 3.475e-05 (1700) | 0.004793 (1700) | 6.427e-05 (1700) |
| z | 0.000167 (1460) | 4.615e-06 (1100) | 0.0001652 (1460) | 5.141e-06 (1080) |
| speed | 0.006571 (1000) | 0.001131 (940) | 0.006341 (1000) | 0.002029 (880) |
| yaw rate | 0.003211 (1180) | 0.000509 (900) | 0.003097 (1180) | 0.001273 (920) |
| FL | 0.1305 (1000) | 0.01265 (1100) | 0.1271 (1000) | 0.03095 (1000) |
| FR | 0.03842 (1160) | 0.01199 (940) | 0.0474 (1160) | 0.0344 (960) |
| RL | 0.01183 (900) | 0.009461 (1000) | 0.0158 (880) | 0.02105 (880) |
| RR | 0.01489 (700) | 0.007765 (1080) | 0.01981 (880) | 0.01789 (880) |
| gear | exact | exact | exact | exact |

### Unloaded chassis

| Quantity | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: |
| x | 0.0005439 (1700) | 4.467e-06 (1600) | 0.0005746 (1700) | 1.682e-05 (1620) |
| y | 0.003936 (1700) | 3.118e-06 (1700) | 0.003937 (1700) | 1.515e-06 (1700) |
| z | 3.548e-05 (860) | 1.729e-06 (900) | 3.514e-05 (860) | 1.022e-06 (1340) |
| speed | 0.001732 (800) | 0.0009861 (920) | 0.002307 (800) | 0.0008023 (760) |
| yaw rate | 0.002484 (760) | 0.0001687 (740) | 0.002475 (780) | 0.0001249 (920) |
| FL | 0.01642 (1020) | 0.01154 (980) | 0.0143 (880) | 0.01306 (880) |
| FR | 0.05538 (820) | 0.008118 (920) | 0.057 (820) | 0.008189 (1160) |
| RL | 0.009212 (740) | 0.004783 (1000) | 0.006768 (820) | 0.00616 (1340) |
| RR | 0.009996 (800) | 0.003686 (700) | 0.01227 (820) | 0.006249 (1060) |
| gear | exact | exact | exact | exact |

### Relocation

| Quantity | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: |
| x | 0.003991 (800) | 0.0005652 (1500) | 0.003991 (800) | 0.0005706 (1500) |
| y | 0.003771 (1500) | 0.0009136 (1500) | 0.003784 (1500) | 0.0009021 (1500) |
| z | 0.001187 (680) | 9.289e-05 (960) | 0.001187 (680) | 9.276e-05 (960) |
| qw | 0.000218 (880) | 0.0001313 (900) | 0.0002181 (880) | 0.0001313 (900) |
| qx | 0.004278 (400) | 3.583e-05 (1020) | 0.004275 (400) | 3.586e-05 (1020) |
| qy | 0.000411 (1080) | 7.473e-05 (920) | 0.0004105 (1080) | 7.598e-05 (900) |
| qz | 0.004175 (400) | 0.0002372 (880) | 0.004175 (400) | 0.0002368 (880) |
| speed | 0.01262 (400) | 0.002188 (920) | 0.01261 (400) | 0.002048 (820) |
| FL | 0.2133 (320) | 0.01374 (920) | 0.2133 (320) | 0.009836 (980) |
| FR | 0.3244 (320) | 0.01271 (900) | 0.3243 (320) | 0.01812 (860) |
| RL | 0.29 (320) | 0.02615 (820) | 0.29 (320) | 0.02707 (820) |
| RR | 0.3109 (320) | 0.01293 (860) | 0.3109 (320) | 0.01194 (820) |
| vx | 0.01143 (420) | 0.001808 (880) | 0.01136 (400) | 0.001892 (880) |
| vy | 0.01107 (520) | 0.002419 (920) | 0.01108 (520) | 0.002244 (860) |
| vz | 0.006716 (400) | 0.001023 (1060) | 0.006727 (400) | 0.001051 (1080) |

### Reverse

| Quantity | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: |
| x | 0.007423 (2000) | 0.0006758 (2000) | 0.006784 (2000) | 0.0004982 (2000) |
| y | 0.0009747 (2000) | 5.931e-05 (1480) | 0.0009897 (2000) | 3.312e-05 (1480) |
| z | 5.596e-05 (1840) | 2.873e-05 (1520) | 5.349e-05 (1860) | 9.432e-06 (1500) |
| speed | 0.02374 (2000) | 0.004903 (1400) | 0.02274 (2000) | 0.002832 (1440) |
| FL | 0.0578 (1900) | 0.04153 (1360) | 0.05441 (1900) | 0.02653 (2000) |
| FR | 0.3506 (2000) | 0.05342 (1380) | 0.3429 (2000) | 0.02757 (1580) |
| RL | 0.06049 (1920) | 0.01692 (1360) | 0.05312 (1920) | 0.01329 (1280) |
| RR | 0.06215 (2000) | 0.01726 (1360) | 0.05828 (2000) | 0.01398 (1280) |
| gear | exact | exact | exact | exact |
| motor shaft | 0.2067 (2000) | 0.007438 (1460) | 0.2036 (2000) | 0.006081 (1680) |
| drive shaft | 0.2353 (1780) | 0.1013 (1360) | 0.2402 (1720) | 0.08327 (1300) |
| torque | 32.02 (1420) | 34.94 (1280) | 36.27 (1680) | 38.15 (1300) |

### Samples around each event

These values are the largest absolute error among x, y and z (m) on
each indicated row. The drive-mode rows include the gear recorded by
C++, Rust and Wasm. The recorded gear matched on all 101 samples in
both configurations.

| Event | Step | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: | ---: |
| Relocation | 800 | 0.003991 | 4.448e-06 | 0.003991 | 3.19e-06 |
| Relocation | -1 | 0.001008 | 5.01e-07 | 0.001007 | 2.948e-07 |
| Relocation | 820 | 0.0009338 | 3.1e-05 | 0.0009338 | 3.054e-05 |
| Drive mode (gear 1) | 300 | 1.563e-05 | 2.804e-07 | 1.561e-05 | 1.894e-07 |
| Drive mode (gear -1) | 320 | 1.935e-05 | 3.273e-07 | 1.932e-05 | 2.008e-07 |
| Drive mode (gear -1) | 1200 | 0.000196 | 6.965e-06 | 0.0001881 | 4.286e-06 |
| Drive mode (gear 1) | 1220 | 0.0001993 | 8.526e-06 | 0.0001934 | 5.533e-06 |

## Native checks on lag settings

Each row gives the worst position component (m), speed (m/s) and spindle speed (rad/s) across the scene. Each omission changes one setting with the C++ plane row enabled. The final two rows for chassis loads reproduce the previous settings and isolate the plane row with those settings.

| Scene | Configuration | Position | Speed | Spindle speed |
| --- | --- | ---: | ---: | ---: |
| chassis loads | All applicable lags | 3.475e-05 | 0.001956 | 0.01497 |
| chassis loads | Omit brake lag | 3.475e-05 | 0.001956 | 0.01497 |
| chassis loads | Omit powertrain lag | 5.608e-05 | 0.0016 | 0.0334 |
| chassis loads | Omit tire lag | 0.001822 | 0.005673 | 0.1282 |
| chassis loads | Omit load lag | 0.0004713 | 0.002304 | 0.06077 |
| chassis loads | Previous test, ordinary row | 0.004613 | 0.005671 | 0.08483 |
| chassis loads | Previous test, C++ row | 0.0004525 | 0.001628 | 0.05409 |
| relocate | All applicable lags | 0.0009136 | 0.002188 | 0.02615 |
| relocate | Omit brake lag | 0.0009136 | 0.002188 | 0.02615 |
| relocate | Omit powertrain lag | 0.0009326 | 0.002072 | 0.02819 |
| relocate | Omit tire lag | 0.0009212 | 0.00272 | 0.02532 |
| reverse | All applicable lags | 0.0006758 | 0.004903 | 0.05342 |
| reverse | Omit brake lag | 0.0006758 | 0.004903 | 0.05342 |
| reverse | Omit powertrain lag | 0.0005231 | 0.002749 | 0.04061 |
| reverse | Omit tire lag | 0.00638 | 0.01835 | 0.2864 |

With the same lags, the C++ row reduces peak position error in all three
scenes. Some columns worsen, including reverse output torque. The driver
never commands the brakes, so changing brake lag leaves the rows unchanged.
The powertrain lag reflects the C++ update order even where disabling it
gives a smaller low-sweep error, notably the reverse run. The separate
converged tests in `wheeled_sync.rs` exercise powertrain and brake timing.

## Scope

These free runs measure the existing tables at their recorded sweep counts.
The measurements do not establish convergence. See
[#361](https://github.com/danielsimonjr/chrono-rs/issues/361) for relocation
drift and [#364](https://github.com/danielsimonjr/chrono-rs/issues/364)
for native Windows differences. No Windows run was used for these bounds.
The differential-lock replay already selects the compiled row with
4096 sweeps. The checkpoint fixture checks restored Rust state and uses the
ordinary row because compiled quirks preclude checkpoints.

## Other Pitman arm comparisons

The following tables give maximum absolute errors for two additional
comparisons using the same steering topology. These runs change only
the plane row and retain each fixture's lagged tire forces. The query
test measures maxima across all spindles for each group of columns.
The parking test covers both variants, checks brake state exactly and
checks rear spindle angles in Rust.

### Queries

| Quantity | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: |
| position | 0.001377 | 9.34e-07 | 0.001377 | 1.745e-07 |
| axis | 0.0007744 | 5.097e-07 | 0.0007744 | 2.871e-07 |
| spin angle | 0.001616 | 1.352e-06 | 0.001615 | 2.906e-06 |
| velocity | 0.005471 | 0.000195 | 0.005471 | 0.0001849 |
| angular velocity | 0.04834 | 0.00147 | 0.04834 | 0.001382 |
| spindle speed | 0.04848 | 0.0003155 | 0.04848 | 0.0003056 |
| steering angle | 0.0001291 | 3.187e-07 | 0.0001291 | 2.927e-07 |

### Parking

| Quantity | Rust default row | Rust compiled row | Wasm default row | Wasm compiled row |
| --- | ---: | ---: | ---: | ---: |
| x | 0.004567 | 0.0002123 | 0.004854 | 8.781e-05 |
| y | 0.008342 | 1.549e-05 | 0.008354 | 2.015e-05 |
| z | 0.00141 | 7.652e-06 | 0.001412 | 1.54e-05 |
| speed | 0.01437 | 0.001755 | 0.01458 | 0.001568 |
| FL | 0.04644 | 0.03412 | 0.04554 | 0.05001 |
| FR | 0.1259 | 0.01392 | 0.1299 | 0.01372 |
| RL | 0.1553 | 0.03118 | 0.1614 | 0.01688 |
| RR | 0.328 | 0.02716 | 0.3215 | 0.02062 |
| rear angle L | 0.01614 | 0.0003333 | native only | native only |
| rear angle R | 0.009837 | 0.0003581 | native only | native only |


## HMMWV_Full wrapper

The compiled class in `src/tests/rust/models-wrapper.sh` uses a Pitman arm.
The reduced wrapper uses a rack and pinion with no revolute-spherical link,
so its settings and bounds are unchanged. For the Full model, the two
switches are the plane row and `VehicleModel::set_compiled_quirks`
(`compiledQuirks` on `addVehicleModel`). The latter selects the previous
powertrain update, as described in `rust/src/vehicle_models/wrapper.rs`
at lines 616–627 and 911–916. Its other choices have no independent input
here. Initial translation and wheel spin are zero, braking and chassis
loads are absent, the tire step already equals 1 ms, and steering lag
applies to a rack. Tire forces remain lagged in all four comparisons.

Each table covers variant 0 at 150 BB iterations on Rust 1.100.0
(Linux debug library and release WebAssembly on Node 24). The first 21
samples cover settling and throttle onset. All 76 cover the steering run.
All sampled gears agree exactly and mass agrees to 1e-12 relative.
The position improvement comes with larger errors in both rear spindle
speeds. For example, the largest native rear-left error with both switches
is 0.4882 rad/s at step 1120. The two C++ references with 150 and 2000
iterations also disagree by up to 0.28 rad/s at the spindles. The
150-iteration comparison remains a smoke test.

For each column where the larger of the Linux and WebAssembly maxima
decreased, the limit is 1.25 times that new maximum rounded upward to
three significant digits and capped at the previous limit. The startup
speed, front-left and rear-right maxima increased, as did the whole-run
rear maxima. Those five checks retain their previous bounds.

### Through step 400

| Linux Rust | Ordinary | Plane only | Timing only | Plane and timing | Limit |
| --- | ---: | ---: | ---: | ---: | ---: |
| x | 3.49e-06 (180) | 4.721e-07 (320) | 3.839e-06 (180) | 5.519e-07 (280) | 6.9e-07 |
| y | 1.296e-05 (240) | 7.356e-07 (400) | 1.316e-05 (300) | 1.492e-07 (340) | 1.94e-07 |
| z | 3.437e-06 (240) | 5.384e-07 (340) | 3.446e-06 (220) | 2.806e-07 (180) | 3.51e-07 |
| e0 | 1.979e-08 (120) | 1.232e-09 (400) | 1.977e-08 (120) | 2.491e-10 (400) | 3.12e-10 |
| e1 | 1.761e-05 (120) | 2.555e-06 (400) | 1.761e-05 (120) | 1.259e-07 (400) | 2.26e-07 |
| e2 | 6.81e-06 (120) | 1.975e-07 (360) | 6.803e-06 (120) | 3.43e-07 (360) | 4.29e-07 |
| e3 | 1.658e-05 (160) | 6.618e-08 (300) | 1.658e-05 (160) | 2.098e-07 (400) | 2.63e-07 |
| speed | 0.0002831 (280) | 0.0001637 (380) | 0.0002617 (240) | 0.0002884 (280) | 0.0005 |
| FL | 0.000616 (100) | 0.0006428 (180) | 0.0006702 (100) | 0.0005792 (240) | 0.0025 |
| FR | 0.001119 (80) | 0.0006899 (180) | 0.0008745 (180) | 0.0006132 (240) | 0.00126 |
| RL | 0.0009085 (80) | 0.0004392 (40) | 0.0008132 (180) | 0.0009411 (240) | 0.00118 |
| RR | 0.000703 (180) | 0.0004429 (40) | 0.001019 (80) | 0.0009443 (240) | 0.0025 |
| engine | 0.0008892 (220) | 0.0006859 (220) | 0.0002454 (100) | 1.149e-06 (360) | 1.44e-06 |

| WebAssembly | Ordinary | Plane only | Timing only | Plane and timing | Limit |
| --- | ---: | ---: | ---: | ---: | ---: |
| x | 3.886e-06 (180) | 6.967e-07 (280) | 3.655e-06 (180) | 4.195e-07 (240) | 6.9e-07 |
| y | 1.289e-05 (240) | 1.115e-06 (400) | 1.313e-05 (280) | 1.547e-07 (340) | 1.94e-07 |
| z | 3.469e-06 (240) | 6.721e-07 (400) | 3.449e-06 (220) | 2.052e-07 (400) | 3.51e-07 |
| e0 | 1.965e-08 (120) | 1.452e-09 (400) | 1.966e-08 (120) | 1.499e-10 (400) | 3.12e-10 |
| e1 | 1.759e-05 (120) | 2.899e-06 (400) | 1.759e-05 (120) | 1.805e-07 (380) | 2.26e-07 |
| e2 | 6.763e-06 (120) | 3.448e-07 (340) | 6.769e-06 (120) | 2.06e-07 (360) | 4.29e-07 |
| e3 | 1.658e-05 (160) | 1.129e-07 (400) | 1.658e-05 (160) | 1.212e-07 (400) | 2.63e-07 |
| speed | 0.0001809 (120) | 0.0003283 (280) | 0.0003281 (280) | 0.0001844 (380) | 0.0005 |
| FL | 0.000743 (100) | 0.0005457 (60) | 0.0007971 (340) | 0.001023 (180) | 0.0025 |
| FR | 0.0009461 (80) | 0.0005352 (60) | 0.0009983 (80) | 0.001006 (180) | 0.00126 |
| RL | 0.001073 (240) | 0.0004978 (340) | 0.001172 (280) | 0.0006711 (180) | 0.00118 |
| RR | 0.000777 (80) | 0.0005062 (340) | 0.001141 (60) | 0.0006692 (180) | 0.0025 |
| engine | 0.0008891 (220) | 0.0006858 (220) | 0.0002453 (100) | 9.102e-07 (300) | 1.44e-06 |

### Through step 1500

| Linux Rust | Ordinary | Plane only | Timing only | Plane and timing | Limit |
| --- | ---: | ---: | ---: | ---: | ---: |
| x | 0.009573 (1500) | 0.0006446 (1500) | 0.009019 (1500) | 3.826e-05 (1500) | 4.79e-05 |
| y | 0.005015 (1500) | 2.932e-05 (1420) | 0.005086 (1500) | 9.429e-06 (1340) | 1.24e-05 |
| z | 0.0003982 (1340) | 1.249e-05 (1160) | 0.0003849 (1340) | 1.223e-05 (1180) | 1.53e-05 |
| e0 | 4.769e-05 (1500) | 1.98e-07 (1500) | 4.821e-05 (1500) | 7.363e-08 (1500) | 2.22e-07 |
| e1 | 0.0005099 (1480) | 2.362e-05 (880) | 0.0004859 (1480) | 6.994e-06 (1480) | 8.75e-06 |
| e2 | 0.000103 (1300) | 6.214e-06 (1440) | 9.59e-05 (1300) | 4.166e-06 (1280) | 5.21e-06 |
| e3 | 0.00133 (1500) | 5.385e-06 (1180) | 0.00134 (1500) | 2.694e-06 (1500) | 5.44e-06 |
| speed | 0.01631 (1400) | 0.00329 (1140) | 0.01552 (1420) | 0.002851 (1060) | 0.00357 |
| FL | 0.0668 (1220) | 0.04338 (1260) | 0.05361 (1440) | 0.03649 (1260) | 0.0457 |
| FR | 0.2352 (1000) | 0.02468 (1400) | 0.2226 (1000) | 0.022 (1440) | 0.0328 |
| RL | 0.1796 (1160) | 0.463 (1120) | 0.1993 (1080) | 0.4882 (1120) | 0.55 |
| RR | 0.1338 (1200) | 0.271 (1120) | 0.1588 (1080) | 0.2938 (1120) | 0.55 |
| engine | 0.09488 (1220) | 0.005761 (720) | 0.08989 (1220) | 0.004149 (1480) | 0.00519 |

| WebAssembly | Ordinary | Plane only | Timing only | Plane and timing | Limit |
| --- | ---: | ---: | ---: | ---: | ---: |
| x | 0.009569 (1500) | 0.0006526 (1500) | 0.009027 (1500) | 7.74e-06 (1500) | 4.79e-05 |
| y | 0.004992 (1500) | 7.616e-05 (1500) | 0.005088 (1500) | 9.854e-06 (1140) | 1.24e-05 |
| z | 0.0003918 (1340) | 1.122e-05 (1500) | 0.0003866 (1340) | 5.413e-06 (1200) | 1.53e-05 |
| e0 | 4.759e-05 (1500) | 3.763e-07 (1480) | 4.823e-05 (1500) | 1.772e-07 (1500) | 2.22e-07 |
| e1 | 0.0005078 (1480) | 2.295e-05 (880) | 0.0004856 (1460) | 3.316e-06 (1200) | 8.75e-06 |
| e2 | 0.0001021 (1300) | 7.094e-06 (1320) | 9.629e-05 (1300) | 2.159e-06 (1200) | 5.21e-06 |
| e3 | 0.001327 (1500) | 8.237e-06 (1400) | 0.001341 (1500) | 4.345e-06 (1500) | 5.44e-06 |
| speed | 0.01742 (1420) | 0.002387 (1340) | 0.01629 (1420) | 0.001603 (1080) | 0.00357 |
| FL | 0.06356 (1220) | 0.05335 (1260) | 0.05775 (1240) | 0.03291 (1240) | 0.0457 |
| FR | 0.234 (1020) | 0.04229 (420) | 0.2253 (1000) | 0.02622 (420) | 0.0328 |
| RL | 0.1019 (1080) | 0.3055 (1140) | 0.4265 (1120) | 0.2916 (1140) | 0.55 |
| RR | 0.08711 (1100) | 0.1951 (1140) | 0.2494 (1100) | 0.1801 (1140) | 0.55 |
| engine | 0.09566 (1220) | 0.005746 (720) | 0.09176 (1220) | 0.002927 (1480) | 0.00519 |

## Outstanding measurements

- [#361](https://github.com/danielsimonjr/chrono-rs/issues/361) remains open.
  The mixed-sweep relocation run checks the target position, yaw, height,
  spindle speeds, vehicle speed and chassis-frame COM velocity across step
  −1. A scratch change of the yaw from +1 to −1 failed the WebAssembly
  event comparison at quaternion component e1. The fixture lacks complete
  state for all-150 and all-4096 restarts through the move. Tracking the
  tire wrench and its point in both frames still requires those tables.
- [#362](https://github.com/danielsimonjr/chrono-rs/issues/362) remains open.
  In the 4096-sweep WebAssembly run, window 82 ended at step 1660 with peak
  y error 1.0e-6 m and front-left spindle error 3.4e-4 rad/s. It still
  uses the existing `STEERING_STEP` limits. The current public BB settings
  cap iterations at 4096 (`rust/src/physics.rs:2376`). A matched 16384-sweep
  run, setpoint and reaction traces for steps 1650–1654, and a normalized
  quaternion control are pending. None of the 150-sweep limits changed.
- The native brake control already restarts window 115 at 2.30 s from the
  converged fixture, as in [a70de69e98](https://github.com/danielsimonjr/chrono-rs/commit/a70de69e98ae19b55e13dd418c21564c12fe1300).
  Using the current fixture, both ports give speed and driveshaft errors
  of 1.53e-9 m/s and 2.98e-7 rad/s with lag, versus 0.00499 m/s and
  0.327 rad/s without it. At full throttle in window 38, motor speed
  errors stay below 1.3e-9 rad/s with lag and exceed 0.002 rad/s without
  it. Both controls now run on WebAssembly as well. The existing native
  limits are used on both targets.
