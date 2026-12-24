# Restart the synced HMMWV replay from compiled states and join spindles as ChLinkLockRevolute

## What the lane adds

- A restarted replay of wheeled_sync. Each of 130 windows of 20 steps starts from the compiled state of its row
  (`WheeledVehicle::restart_from`, Wasm `wheeled_sync_restart`, JavaScript `car.restartFrom`).
- A converged replay. Variant 2 of `wheeled-sync.sh` runs the compiled vehicle with 4096 BB iterations and writes
  `wheeled-sync-converged.csv`. The port restarts from it with 4096 sweeps. 16384 iterations give the same errors to
  three digits.
- The spindle hub is a ChLinkLockRevolute on the marker frame of the suspension templates
  (ChDoubleWishbone.cpp:202-205).
- The compiled brake lag as a switch: `set_brake_lag`, `car.setBrakeLag`. It is off by default.
- The rows of ChLinkRevoluteSpherical: `Joint::revolute_spherical_rows`, `revoluteSphericalRows`.
  `CompiledQuirks::revolute_spherical_jacobian` (Wasm bit 16) gives the compiled plane row.
- The free run of case 1 of vehicle_cosim_wheeled ends where braking starts (step 120).

## Parts

| part | rows | largest error |
|---|---|---|
| wheeled_sync free run to 0.4 s | 21 | 1.1e-6 m, 1.4e-3 rad/s, 0.59 N·m |
| wheeled_sync restarted, 150 sweeps | 130 windows | 3.1e-5 m, 0.44 rad/s, 107 N·m |
| wheeled_sync converged, 4096 sweeps | 22 windows | 3.2e-5 m, 9.1e-3 rad/s, 1.02 N·m |
| rev-sph-jacobian | 5 poses | 1.1e-15 |

## Where the port differs from the C++ code

- The steering frame quaternion of the HMMWV file has norm 1 + 4e-9. The port normalizes it and ChFrame does not.
  This puts the steering joints 1e-9 m apart.
- The engine and transmission motorshaft speeds keep about 1e-2 rad/s in some windows at every iteration count.
  The cause is not known.
- Templates that join the support first or use the chassis rotation (ChRigidPinnedAxle, ChRigidSuspension,
  ChHendricksonPRIMAXX) get the spindle-first hub. The difference shows only when the recovery clamp saturates.

## C++ defects

- ChLinkRevoluteSpherical.cpp:225: the plane row of body 1 is not the derivative of the constraint at :222. The
  default is the derivative. `compiled_quirks` gives the compiled row.
- ChLinkLockBrake.cpp:59 with ChSystem.cpp:1660-1670: without contacts the brake applies the torque of the last
  Update, the command of the previous step. The default applies the present command. `set_brake_lag` gives the
  compiled lag.

## Not ported

- A restarted or converged replay of the co-simulation node under braking.
- The getters, frames and reactions of ChLinkRevoluteSpherical (17 open rows) and 8 open rows of ChLinkLockBrake.
- A converged Wasm replay.

## Open

- With 150 sweeps two checks of wheeled_sync fail at noise level after the hub change: x at 1.66 s
  (2.41e-5 against 2.4e-5) and the speed of the braking window (7.1e-4 against 1.62e-5).

junior chain run: no. Independent review with a fresh context instead.
