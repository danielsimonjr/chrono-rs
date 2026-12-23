# Keep the stored motion of inactive bodies and compare NSC restitution with ChSystemNSC

## What the lane adds

- The physical SMC law (ChContactForcePhysicalSMC, Hooke and Hertz) in the rigid SMC step, with the checkpoint section SP01.
- The ChObj identity of bodies: identifier, name `_obj_<identifier>`, tag, copy, search by name and identifier, and the checkpoint section OB01.
- Fixed and sleeping bodies (ChBody::SetFixed, SetSleeping, TrySleeping, ChSystem::ManageSleepingBodies). An inactive body keeps its pose, its velocities and its accelerations. Springs and SMC contacts read the stored velocities.
- One composite record (ChContactMaterialCompositeSMC) for the pair values of rigid SMC contacts, and the flags of ChConstraint on descriptor rows.
- A comparison of NSC restitution (ChContactNSC::ContIntLoadConstraint_C) with a compiled ChSystemNSC.
- The SMC damping ratio in the order of operations of ChContactSMC.

## Parts

| Part | Reference table | Rows | Largest error, native and Wasm |
| --- | --- | ---: | --- |
| Physical SMC law in the rigid step | smc-physical-step | 2000 | 2.6e-12 |
| ChObj identity of bodies | core-body-identity | 38 | exact |
| Fixed and sleeping bodies, with accelerations | core-inactive-body | 4490 | 3.6e-12 (accelerations compared as velocity changes over one step) |
| NSC restitution | core-nsc-restitution | 1500 | 2.3e-13 |

The tolerance is 1e-11 in each replay.

## Where the port differs from the C++ code

- The minimum bounce speed of NSC contacts is 0.15 m/s by default, the value that ChSystemNSC.h documents. Set `bounce_threshold` to 0 to replay a C++ scene that does not call SetMinBounceSpeed.
- In the step where ManageSleepingBodies puts two touching bodies to sleep, the port removes their contact. The C++ code keeps the contact in the container for that step. The motion is the same.
- Loads, bushings, hydraulics, wheels, SCM and torsion links see an inactive body at rest. The C++ code reads its stored velocity (ChLoadsBody.cpp:328-329, ChLinkRSDA.cpp:170).
- With sleeping allowed, a step that has joints or torsion links fails with `Error::InvalidEnvironment`. The joints do not give their body pair to the sleep pass yet.
- The rigid SMC step has no MultiStep tangential displacement.

## C++ defects

- ChContactContainerNSC.h:149: `min_bounce_speed` is never initialized (ChContactContainerNSC.cpp:23-26). In the reference build it reads 0, so a resting sphere with the default restitution bounces again and again.
- ChSystemNSC.h:50 says that the threshold applies to the colliding speed. ChContactNSC.cpp:131-132 compares the rebound speed `e * vn`. The port follows the code.

## Not ported

- Waking through joints and torsion links.
- The stored velocities of inactive bodies in loads, bushings, hydraulics, wheels, SCM and torsion links.
- Reference tables for a bushing on a moving fixed body, for waking through a contact and for the order of the Update calls.
- MultiStep tangential displacement in the rigid SMC step.
- One contact material record in Body.
- The recovery clamp of ChLinkUniversal and ChLinkRevoluteSpherical.

junior chain run: no. Independent review with a fresh context instead.
