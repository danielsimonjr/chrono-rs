# Port external dynamics items, particle clouds, conveyors and load hooks of chrono/physics

## What the lane adds

- `physics::ExternalOde` and `physics::ExternalDae` (ChExternalDynamicsODE, ChExternalDynamicsDAE). The items step inside `physics::System` with EULER_IMPLICIT_LINEARIZED, EULER_EXPLICIT_II, RUNGE_KUTTA, HEUN and LEAPFROG. A step commits the items only when the step of the bodies succeeds.
- `physics::ParticleCloud` (ChParticleCloud, ChIndexedParticles). Each particle is a body of the system, so the particles use the collision, the contacts and the steppers of the bodies.
- `physics::Conveyor` (ChConveyor) with a fixed truss.
- `loads::LoadCustom`, `loads::LoadContainer`, `loads::BodyInertiaLoad` and `loads::BodyLoadable` (the hooks of ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia, ChLoadContainer and the ChLoadable of ChBody).
- WebAssembly exports and the JavaScript functions `addExternalOde`, `addExternalDae`, `externalState`, `externalTerms`, `addParticleCloud`, `addParticle`, `resizeParticleCloud`, `setParticlePositions`, `configureParticleCloud`, `particleCloudState`, `particleCloudColors`, `addConveyor`, `configureConveyor`, `conveyorState`, `loadCustomHooks` and `loadContainerHooks`.
- Four generators in `src/tests/rust/` compile the C++ classes against Chrono_core and write the reference tables.

## Parts

| Part | Table | Rows | Largest error, native | Largest error, Wasm |
|---|---|---|---|---|
| ChExternalDynamicsODE, ChExternalDynamicsDAE | `external-dynamics.csv` | 3261 | 1.8e-13; model 5 (finite differences, implicit stepper) 1.2e-8 | 1.8e-13; model 1 2.8e-9; model 5 1.2e-8 (implicit), 1.09e-5 (explicit) |
| ChParticleCloud, ChIndexedParticles | `particle-cloud.csv` | 3008 | 1.2e-12 | 1.2e-12 |
| ChConveyor | `conveyor.csv` | 2402 | 8.9e-12 | 8.9e-12 |
| ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia, ChLoadContainer, ChLoadable of ChBody | `load-hooks.csv` | 59 | 4.4e-16 | 4.4e-16 |

All errors are relative to max(1, |value|). The bound is 1e-11, except for the finite-difference runs of external dynamics. Forward differences with δ = 1e-8 multiply a change in the last bit by 1e8. The bounds of these runs are at least five times the spread that one ulp of the time function gives in the port: native model 5 with the implicit stepper 1e-7; Wasm model 1 3e-8, model 5 3e-6 (implicit) and 1e-4 (explicit). The compiled fixture gives the same table at -O0 and -O2.

## Where the port differs from the C++ code

- A conveyor with a free truss is refused. It needs the moving lock of ChLinkLockLock.
- `ParticleCloud::resize` keeps the bodies of the system and parks the extra bodies as fixed bodies without collision. The system does not remove bodies.
- The particles of a fixed cloud are fixed bodies. A contact with them pushes the other object only.
- `ExternalDae` refuses a finite-difference Jacobian when the counts of states and state derivatives differ.
- Limits: 256 states for each external item, 64 items and 1024 state derivatives for each system; 2^14 bodies for each particle cloud and for all the clouds of one Wasm instance; 2^20 Jacobian entries for each matrix of a load container.
- The hydraulic steps refuse a system with external items, because only the steps of the bodies advance the items.
- Options `compiled_quirks` (JavaScript: `compiledQuirks`) give the compiled values of three C++ defects. The defaults give the documented behaviour.

## C++ defects

- `ChConveyor.cpp:281`: the plate velocity is `(speed, 0, 0) >> truss`, a point transform that adds the truss position. Truss at (0.1, −0.2, −0.05), yaw 0.3, speed 0.5: the C++ gives (0.5777, −0.0522, −0.05) m/s; the comment asks for (0.4777, 0.1478, 0). Option: `Conveyor::set_compiled_quirks`.
- `ChLoad.cpp:238-277`: `ChLoadCustom::ComputeJacobian` leaves `load_Q` at Q(x, w + δ e_n). Option: `LoadCustom::set_compiled_quirks`.
- `ChLoad.cpp:338`: `ChLoadCustom::LoadIntLoadLumpedMass_Md` assigns `err` in place of adding to it, so `ChLoadContainer` reports the error of its last load. Option: `LoadContainer::set_compiled_quirks`.
- `ChParticleCloud.h:59`: `IsContactActive` is true for a fixed cloud whose particles have no state offset. The contact force goes to the slot of another item.
- `ChConveyor` never sets the state offsets of the truss and the plate. `ChBody::ContactForceLoadResidual_F` (`ChBody.cpp:750`) then loads the reaction into offset 0.
- `ChParticleCloud.cpp:125-126`: `ChParticle::ContactForceLoadResidual_F` uses the descriptor offset in place of the state offset.
- `ChConveyor.h:69`: `SetMaterialSurface` does not reach the collision shape of the plate. In a ChSystemSMC the shape keeps an NSC material and each contact returns early.

The last four defects are errors of the system state offsets. The port has a correct state vector and has no option for them.

## Not ported

- ChFeeder: needs a tangential Ct for each NSC contact row.
- ChLoadsBody (rest), ChLoadsNodeXYZ, ChLoadBodyMesh, ChLoadHydrodynamics, ChShaftsLoads, ChNodeBase, ChNodeXYZ: the rigid step has no block for load Jacobians, and the node rows need a node loadable.
- The loader rows of ChLoad.
- The archive rows of ChParticleCloud, ChIndexedParticles, ChConveyor, ChLoad and ChLoadContainer.
- The copy constructors and `Clone` of ChConveyor and ChParticleCloud, which make new bodies.
- External items with the steppers that the rigid world does not have yet: HHT, EULER_IMPLICIT, EULER_IMPLICIT_PROJECTED, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED, NEWMARK.
- `ChExternalFmu` and the hydraulic actuator still integrate their states without `ExternalOde`.

junior chain run: no. Independent review with a fresh context instead.
