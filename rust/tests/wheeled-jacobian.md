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

To repeat, run the tests below, then change only
`revolute_spherical_jacobian` and `revoluteSphericalJacobian` to false
in the three test pairs and rerun them. For the diagnostic run collect
absolute errors on **all** rows before enforcing tolerances. Several
columns exceed the compiled-row limits with the ordinary row. Keep the
gear checks exact. Keep the hub order, initial pose, time accumulation,
steering schedule, driver input and solver sweeps unchanged.

```sh
cargo test --locked --test wheeled_chassis_loads --test wheeled_relocate --test wheeled_reverse -- --nocapture
cargo build --locked --release --target wasm32-unknown-unknown
for scene in chassis_loads relocate reverse; do
    node "rust/tests/wheeled_${scene}.mjs" target/wasm32-unknown-unknown/release/chrono_rs.wasm
done
```

Each run uses lagged tire forces, brakes and powertrain as in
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
