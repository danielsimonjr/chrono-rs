# Repeated rear axle in Duro and U401

[#552](https://github.com/danielsimonjr/chrono-rs/issues/552) covers two distinct checks from item 8 of [#371](https://github.com/danielsimonjr/chrono-rs/issues/371).

1. The JSON reader installs the supplied suspension indexes directly. The regular description drives [0, 1]. The compiled description drives [1, 1] for these two-axle 4WD shaft models. A repeated front axle, reversed order, fractional, out-of-range or wrong-width indexes are invalid. The other driveline readers retain strict ordering. The fixtures check the two rear shaft IDs and the left/right order in both planetaries. The UAZBUS 4WD reader has the same behavior.
2. The model wrappers step each vehicle from rest at (0, 0, 0.5) m. Both use shaft brakes and TMeasy tires, a horizontal rigid patch with friction 0.9f, full throttle from step 50 and steering 0.5 from step 120. Duro uses the shaft engine and transmission. U401 uses simple maps. Each replay compares 201 rows for each vehicle. The fleet replay retains its separate windows.

## What the torque columns measure

[Duro_Vehicle.cpp](../../src/chrono_models/vehicle/duro/Duro_Vehicle.cpp#L255) and
[U401_Vehicle.cpp](../../src/chrono_models/vehicle/unimog/U401_Vehicle.cpp#L125) both pass rear index 1 twice.
[ChShaftsDriveline4WD.cpp](../../src/chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline4WD.cpp#L234)
returns the torque of the first matching differential with the locking clutch contribution.
These runs leave the clutches open. The two boxes run at equal speed and their left reaction torques agree.
The front spindles receive exactly zero driveline torque throughout. The rear spindles receive the negated reactions.
Substituting the ordinary [0, 1] layout in a scratch Wasm run changed the first front-left torque at step 1 to
−0.507136 N m for Duro and 6.68006 N m for U401. The zero-torque check rejects both substitutions.

The installed mass includes Duro’s 90 kg roll stabilizer and U401’s two 15 kg Panhard rods.
The compiled vehicle mass omits them. The replay applies these two known offsets only to the published mass column.
The separate body inventory checks their masses.

## Measurements

The historical [150-sweep reference](models-vehicles-run.csv) is a smoke test. A fresh C++ run with the same options and neighboring budgets
of 149 and 151 sweeps varied from that reference by up to 1.71 rad/s on a front spindle, 0.0876 m/s in speed, and 1.97 kN m
in differential torque. The [4096-sweep control](models-vehicles-run-converged.csv) uses 4096 sweeps on both sides.
On Duro, increasing the C++ budget from 4096 to 16384 still changes the left-front wheel speed by 0.000943 rad/s
and the differential reaction by 0.822 N m near the steering step. On U401 the corresponding changes are below
7e−8 rad/s and 8e−6 N m. The U401 port first departs appreciably at step 122, after steering begins.
Its residual at 4096 is larger than this C++ budget effect, so this comparison establishes bounded agreement only.

The [shared absolute limits](support/models-vehicles-run.tsv) retain exact gearing topology and zero front torque.
The 150-sweep limits allow for the sensitivity of the default solver. At 4096 the position target is 4 µm, wheel speeds
are within 0.002 rad/s front and 0.0005 rad/s rear, and differential reactions are within 2 N m.
Each cell gives the maximum absolute difference followed by its step in parentheses. Position is in m, speed in m/s,
angular speeds in rad/s, torques in N m, time in s, and mass in kg. Each budget covers both 402-row sets.

### 150 sweeps

| Column | Duro Rust | Duro Wasm | U401 Rust | U401 Wasm |
| --- | ---: | ---: | ---: | ---: |
| step | 0 | 0 | 0 | 0 |
| time | 1.388e-16 (176) | 1.388e-16 (176) | 1.388e-16 (176) | 1.388e-16 (176) |
| x | 0.0001083 (200) | 5.863e-05 (131) | 9.535e-05 (148) | 9.535e-05 (148) |
| y | 0.0003018 (135) | 0.0002369 (135) | 0.0004039 (124) | 0.0004039 (124) |
| z | 0.0004241 (200) | 0.0002043 (200) | 0.0004304 (200) | 0.0004304 (200) |
| e0 | 8.411e-08 (200) | 3.54e-08 (200) | 1.885e-06 (200) | 1.885e-06 (200) |
| e1 | 3.714e-05 (200) | 4.073e-05 (134) | 0.0007562 (200) | 0.0007562 (200) |
| e2 | 4.987e-05 (200) | 2.403e-05 (200) | 0.0001071 (200) | 0.0001071 (200) |
| e3 | 6.723e-05 (135) | 4.51e-05 (134) | 0.0001114 (124) | 0.0001114 (124) |
| speed | 0.0127 (132) | 0.01806 (122) | 0.03246 (121) | 0.03246 (121) |
| FL | 1.872 (133) | 1.319 (135) | 1.35 (136) | 1.35 (136) |
| FR | 1.851 (135) | 1.114 (136) | 0.9992 (136) | 0.9992 (136) |
| RL | 0.1557 (121) | 0.2361 (134) | 0.2647 (130) | 0.2647 (130) |
| RR | 0.1546 (121) | 0.2161 (134) | 0.2708 (130) | 0.2708 (130) |
| driveshaft | 0.4342 (127) | 0.5988 (134) | 0.4257 (130) | 0.4257 (130) |
| front-carrier | 0.1002 (121) | 0.112 (122) | 0.07588 (130) | 0.07588 (130) |
| rear-carrier | 0.1002 (121) | 0.112 (122) | 0.07588 (130) | 0.07588 (130) |
| front-differential-torque | 526.4 (122) | 1759 (135) | 1747 (131) | 1747 (131) |
| rear-differential-torque | 526.4 (122) | 1759 (135) | 1747 (131) | 1747 (131) |
| FL-torque | 0 | 0 | 0 | 0 |
| FR-torque | 0 | 0 | 0 | 0 |
| RL-torque | 526.4 (122) | 1759 (135) | 1747 (131) | 1747 (131) |
| RR-torque | 526.4 (122) | 1759 (135) | 1747 (131) | 1747 (131) |
| engine | 0.003992 (200) | 0.001147 (200) | 3.547 (132) | 3.547 (132) |
| mass | 0 | 0 | 0 | 0 |

### 4096 sweeps

| Column | Duro Rust | Duro Wasm | U401 Rust | U401 Wasm |
| --- | ---: | ---: | ---: | ---: |
| step | 0 | 0 | 0 | 0 |
| time | 1.388e-16 (176) | 1.388e-16 (176) | 1.388e-16 (176) | 1.388e-16 (176) |
| x | 1.027e-07 (200) | 1.761e-07 (200) | 2.922e-07 (152) | 2.922e-07 (152) |
| y | 2.359e-07 (121) | 8.021e-07 (122) | 2.981e-07 (192) | 2.98e-07 (192) |
| z | 1.055e-07 (200) | 2.604e-07 (200) | 2.087e-06 (200) | 2.087e-06 (200) |
| e0 | 1.712e-10 (200) | 2.674e-10 (200) | 5.238e-09 (200) | 5.237e-09 (200) |
| e1 | 1.698e-07 (121) | 5.766e-07 (122) | 5.919e-07 (200) | 5.917e-07 (200) |
| e2 | 8.308e-08 (200) | 1.449e-07 (200) | 5.259e-07 (200) | 5.26e-07 (200) |
| e3 | 1.299e-08 (200) | 1.789e-08 (122) | 2.512e-08 (200) | 2.514e-08 (200) |
| speed | 6.51e-06 (123) | 9.48e-06 (124) | 1.961e-05 (122) | 1.962e-05 (122) |
| FL | 0.0006616 (123) | 0.0009098 (124) | 0.0001424 (141) | 0.0001425 (141) |
| FR | 0.000239 (123) | 0.0003049 (124) | 0.0002715 (131) | 0.0002715 (131) |
| RL | 5.06e-05 (122) | 0.0001856 (123) | 3.686e-05 (122) | 3.686e-05 (122) |
| RR | 6.251e-05 (123) | 0.0001738 (124) | 3.686e-05 (122) | 3.686e-05 (122) |
| driveshaft | 0.0001968 (122) | 0.0005466 (123) | 0.0001335 (200) | 0.0001335 (200) |
| front-carrier | 5.059e-05 (122) | 0.0001161 (123) | 3.686e-05 (122) | 3.686e-05 (122) |
| rear-carrier | 5.059e-05 (122) | 0.0001161 (123) | 3.686e-05 (122) | 3.686e-05 (122) |
| front-differential-torque | 0.4035 (122) | 0.8835 (123) | 0.108 (122) | 0.108 (122) |
| rear-differential-torque | 0.4035 (122) | 0.8835 (123) | 0.108 (122) | 0.108 (122) |
| FL-torque | 0 | 0 | 0 | 0 |
| FR-torque | 0 | 0 | 0 | 0 |
| RL-torque | 0.4035 (122) | 0.8835 (123) | 0.108 (122) | 0.108 (122) |
| RR-torque | 0.4035 (122) | 0.8835 (123) | 0.108 (122) | 0.108 (122) |
| engine | 1.094e-06 (200) | 1.545e-06 (200) | 0.001104 (200) | 0.001104 (200) |
| mass | 0 | 0 | 0 | 0 |

## Reproduction

Use a shared C++ build with Chrono_vehicle and a Rust toolchain with wasm32-unknown-unknown.
The optional fourth argument sets the BB budget. The generator compiles the two model families directly.

```sh
bash src/tests/rust/models-vehicles-run.sh BUILD OUT/default
for n in 149 151 4096 16384; do
  bash src/tests/rust/models-vehicles-run.sh BUILD "OUT/$n" "$n"
done
cargo test --locked --test models_vehicles -- --nocapture
cargo build --locked --release --target wasm32-unknown-unknown
node rust/tests/models_vehicles.mjs target/wasm32-unknown-unknown/release/chrono_rs.wasm
```
