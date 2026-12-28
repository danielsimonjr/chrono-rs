# One shaft train per WebAssembly world

A coupled system now assigns shaft and link IDs across both JavaScript views.
The front suspension and a new input shaft take part in one solve.

```js
const system = await createShaftCoupledSystem(module, [0, 0, -9.81]);
system.world.setJointSolver("bb");
const car = system.addHmmwvReduced({ position: [0, 0, 2] });
const shaft = system.world.addShaft({ inertia: 0.7, torque: 21 });
const gear = system.world.addShaftGear(car.front.shafts[0], shaft, -2);
system.step(1 / 1024);
const torque = system.world.shaftReaction(gear);
```

## Compatibility window

All existing WebAssembly export names remain available for this release. Keep both spellings through a published release before deciding which duplicates to retire. Use the following equivalents on the same coupled instance.

| Existing call | System view | Result |
| --- | --- | --- |
| `train.addShaft(values)` | `world.addShaft(values)` | Next shaft slot |
| `train.addGear(a, b, ratio)` | `world.addShaftGear(a, b, ratio)` | Next link slot |
| `train.state(i)` | `world.systemShaft(i)` | Angle and speed, plus inertia, torque and fixed flag in the system view |
| `train.setTorque(i, t)` | `world.setSystemShaft(i, { torque: t })` | Applied torque in N m |
| `train.reaction(link)` | `world.shaftReaction(link)` | Last solved link torque in N m |
| `system.coupleRotation(i, body, axis)` | `world.addShaftBodyRotation(i, body, axis)` | Coupling ID |
| `system.coupleTranslation(i, body, axis, point)` | `world.addShaftBodyTranslation(i, body, axis, point)` | Coupling ID |

The system adders keep their 4,096-item bound. The legacy train adders can grow a train to 65,536 items. Removed shaft slots stay reserved and disappear from `world.shaftIds()`. The count returned by raw `shaft_count` includes reserved slots. Removing all shafts drops links, constraints and active vehicle synchronization. Replacing the rigid world drops the former vehicle and its train. The standalone factory's uncoupled train survives raw rigid resets.

## Restart and migration

The active `System` owns the only `Train` and `Couplings`. Vehicle operations detach these items during a single scoped borrow and reattach them before returning. The nested rigid step sees no train to step again. Each restored world keeps names, removed indices, transmission state, last reactions and the original ID order. Body and shaft references are validated before the active world changes.

Checkpoint kinds 0 (system), 3 (standalone) and 4 (coupled) now write a world record. Kind 3 still returns the shaft slot count on load. Kinds 0 and 4 return the body count. A synchronized wheeled vehicle retains the `WVCP` wrapper and requires the matching installed vehicle. Tracked synchronization data and rig handles retain their existing lifetime and must be reinstalled after restore. Legacy standalone and coupled archives are read through their original kinds. A legacy coupled file that contains two trains is ambiguous and is rejected without replacing either live view. Older runtimes need an upgrade before reading the new bytes through kinds 3 and 4.

[The Wasm replay](vehicle_train.mjs) exercises both views, a second instance, a malformed shaft reference with valid checksums, an interrupted save and twelve resumed steps. [The native example](../examples/vehicle_train.rs) generates old archives, independently builds and steps the HMMWV and reloads the Wasm save for a second step. The exchange uses a tolerance of `1e-10 * max(1, abs(reference))` and runs in the Rust and WebAssembly package job. The C++ shaft reference remains [core-system-shafts.csv](core-system-shafts.csv). The mixed vehicle exchange measures native Rust and Wasm consistency.

## Export inventory

These 21 modules in `rust/src/wasm` referenced `TRAIN` or `COUPLINGS` at `1877b8c3cd`. The table lists entry points that reach those stores directly or through their local installation, control and query helpers. The two model constructors `vehicle_model_add` and `vehicle_model_add_geometry` in `vehicle_models.rs` also dispatch to `wheeled_sync::install`.

| Module | JavaScript factory | Exports |
| --- | --- | --- |
| [`axle.rs`](../src/wasm/axle.rs) | `createShaftCoupledSystem` | `generic_axle_add`, `guided_axle_add`, `leaf_axle_add`, `reduced_axle_add`, `reduced_axle_add_with_hubs`, `rigid_axle_add`, `sae_axle_add`, `solid_axle_add`, `truck_axle_add` |
| [`brake.rs`](../src/wasm/brake.rs) | `createShaftCoupledSystem` | `brake_add`, `brake_json`, `brake_limit` |
| [`checkpoint.rs`](../src/wasm/checkpoint.rs) | `createSystem`, `createShaftSystem`, `createShaftCoupledSystem` | `checkpoint_load`, `checkpoint_save` |
| [`coupled.rs`](../src/wasm/coupled.rs) | `createShaftCoupledSystem` | `coupling_add`, `coupling_read`, `driveline_direction`, `driveline_motor`, `gearbox_add`, `gearbox_read`, `gearbox_set_axis`, `gearbox_set_ratio`, `gearbox_state`, `shaft_body_edit`, `shaft_body_state`, `shaft_count`, `shaft_coupled_step`, `shaft_coupled_step_warm` |
| [`double.rs`](../src/wasm/double.rs) | `createShaftCoupledSystem` | `double_axle_add` |
| [`driveline.rs`](../src/wasm/driveline.rs) | `createShaftCoupledSystem` | `differential_power`, `driveline_add`, `driveline_attach`, `driveline_compiled_quirks`, `driveline_disconnect`, `driveline_info`, `driveline_json`, `driveline_lock`, `driveline_spindle_torques`, `driveline_synchronize`, `simple_line_add`, `simple_line_band`, `simple_line_disconnect`, `simple_line_info`, `simple_line_synchronize`, `track_add`, `track_torque` |
| [`hmmwv.rs`](../src/wasm/hmmwv.rs) | `createShaftCoupledSystem` | `hmmwv_full_add`, `hmmwv_reduced_add` |
| [`independent.rs`](../src/wasm/independent.rs) | `createShaftCoupledSystem` | `multi_axle_add`, `single_axle_add`, `strut_axle_add` |
| [`model_cars.rs`](../src/wasm/model_cars.rs) | `createShaftCoupledSystem` | `model_car_add` |
| [`semi.rs`](../src/wasm/semi.rs) | `createShaftCoupledSystem` | `semi_axle_add` |
| [`shaft_powertrain.rs`](../src/wasm/shaft_powertrain.rs) | `createShaftCoupledSystem` | `shaft_assembly_advance`, `shaft_assembly_install`, `shaft_assembly_query`, `shaft_assembly_sync`, `shaft_power_control`, `shaft_power_install` |
| [`shafts.rs`](../src/wasm/shafts.rs) | `createShaftSystem`, `createShaftCoupledSystem` | `shaft_add`, `shaft_automatic_add`, `shaft_automatic_read`, `shaft_clamp_speed`, `shaft_clutch_add`, `shaft_clutch_disabled`, `shaft_clutch_limit`, `shaft_clutch_limits`, `shaft_clutch_modulation`, `shaft_clutch_state`, `shaft_compliant`, `shaft_converter_add`, `shaft_converter_read`, `shaft_curve_set`, `shaft_curves`, `shaft_elastic_gear_settings`, `shaft_engine_add`, `shaft_engine_read`, `shaft_freewheel`, `shaft_freewheel_query`, `shaft_freewheel_read`, `shaft_linear_clutch`, `shaft_linear_clutch_state`, `shaft_link`, `shaft_link_count`, `shaft_modulation`, `shaft_motion`, `shaft_motion_set`, `shaft_motor_add`, `shaft_motor_read`, `shaft_motor_target`, `shaft_planetary`, `shaft_planetary_torque`, `shaft_read`, `shaft_select`, `shaft_step`, `shaft_step_sweep`, `shaft_throttle`, `shaft_to_rest`, `shaft_torque`, `shaft_torque_state`, `shaft_torsion_add`, `shaft_torsion_coefficients`, `shaft_torsion_load_add`, `shaft_torsion_read`, `shaft_torsion_settings`, `shaft_try_sleeping` |
| [`shafts/drive.rs`](../src/wasm/shafts/drive.rs) | `createShaftSystem`, `createShaftCoupledSystem` | `shaft_drive_add`, `shaft_drive_drift`, `shaft_drive_function`, `shaft_drive_offset`, `shaft_drive_reference`, `shaft_drive_reference_set`, `shaft_drive_setpoint`, `shaft_drive_state` |
| [`shafts/gear_pair.rs`](../src/wasm/shafts/gear_pair.rs) | `createShaftSystem`, `createShaftCoupledSystem` | `shaft_compliant_state`, `shaft_elastic_gear`, `shaft_elastic_gear_state`, `shaft_torsion_compiled_add` |
| [`shafts/phase.rs`](../src/wasm/shafts/phase.rs) | `createShaftSystem`, `createShaftCoupledSystem` | `phased_gear_add`, `phased_gear_force`, `phased_gear_mode`, `phased_gear_ratio`, `phased_gear_state`, `phased_planetary_add`, `phased_planetary_disabled`, `phased_planetary_ratios`, `phased_planetary_state`, `shaft_phase_correction` |
| [`suspension.rs`](../src/wasm/suspension.rs) | `createShaftCoupledSystem` | `suspension_add`, `suspension_add_compiled`, `suspension_add_on`, `suspension_inertia` |
| [`three.rs`](../src/wasm/three.rs) | `createShaftCoupledSystem` | `three_axle_add` |
| [`tracked_sync.rs`](../src/wasm/tracked_sync.rs) | `createShaftCoupledSystem` | `tracked_sync_add`, `tracked_sync_advance`, `tracked_sync_bending`, `tracked_sync_direct_solver`, `tracked_sync_disconnect`, `tracked_sync_drive_mode`, `tracked_sync_lag`, `tracked_sync_lock_differential`, `tracked_sync_state`, `tracked_sync_suspensions`, `tracked_sync_synchronize` |
| [`trucks.rs`](../src/wasm/trucks.rs) | `createShaftCoupledSystem` | `truck_vehicle_add` |
| [`wheeled.rs`](../src/wasm/wheeled.rs) | `createShaftCoupledSystem` | `multi_axle_vehicle_add`, `simple_drive_apply`, `simple_drive_release`, `simple_vehicle_add`, `trailer_add`, `walking_beam_vehicle_add`, `wheeled_add`, `wheeled_with_brakes_add`, `xwd_drive_apply`, `xwd_drive_release`, `xwd_vehicle_add` |
| [`wheeled_sync.rs`](../src/wasm/wheeled_sync.rs) | `createShaftCoupledSystem` | `wheeled_sync_add`, `wheeled_sync_advance`, `wheeled_sync_brake_torques`, `wheeled_sync_disconnect`, `wheeled_sync_drive_mode`, `wheeled_sync_lock_differential`, `wheeled_sync_restart`, `wheeled_sync_rig_add`, `wheeled_sync_rig_advance`, `wheeled_sync_spindle`, `wheeled_sync_state`, `wheeled_sync_synchronize` |
