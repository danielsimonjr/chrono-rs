ANSWERED: May the lane change existing functions in rust/src/physics.rs, physics/applied.rs, physics/checkpoint.rs and physics/remove.rs, and the traits of rust/src/links/tsda.rs, to step the ODE shocks of the FEDA?

The answer: NO. The five files belong to core-system-rest, which adds the ODE springs of a System. The FEDA rows stay open and name "ODE springs in System".

Facts
- FEDA_DoubleWishbone builds its default shocks (damper mode 1) as ChLinkTSDA with a force functor and an ODE of two states. The wrapper FEDA uses them by default, so its replay needs them in the steps of `System`.
- The answer to models-feda of 2026-12-25 09:35 allows one field in `SpringLink` and one call in the step, in one commit with its test. The rule for all lanes asks for a question before an existing function changes.
- A first version of the change needs more than that. It is not committed and not pushed; the working tree of the lane no longer holds it.

What the first version changes
1. physics.rs, additions: the field `ode: Option<LinkTsda>` in `SpringLink`; new methods `set_spring_ode`, `spring_states`, `set_spring_states`.
2. physics.rs, existing private functions: `SpringLink::evaluate` and `SpringLink::apply` get the time as an argument and take the force from the functor if the field is set; `spring_state` passes the time; the step computes `y + dt * rhs` before the solve and stores it after the step succeeds.
3. physics/checkpoint.rs: `checkpoint` returns None for a system with such a spring, since the file has no place for the states. physics/applied.rs: the applied loads refuse such a system. physics/remove.rs: `remove_spring` clears the field.
4. links/tsda.rs: `TsdaForce` and `TsdaOde` get the bounds `Send + Sync`, and `LinkTsda` holds them in `Arc` instead of `Rc`, because `native::Registry` keeps `System` in a static. This changes the signatures of `register_force_functor`, `force_functor` and `register_ode`; rust/tests/link_tsda.rs changes `Rc` to `Arc`.
A system without such a spring takes the same branches as before.

Present decision
- No change of these files until an answer. The lane goes on with the other rows; the FEDA rows that need the default shocks stay open if no answer comes before the last gate.

What an answer changes
- YES: one commit with these files, the fixture spring-ode.csv (compiled ChLinkTSDA with a functor and an ODE in ChSystemNSC, 400 steps) and its test, pushed before the FEDA commits.
- Only the one field and the one call: the lane then needs to know who adds the refusals of item 3. Without them a checkpoint drops the states without an error.

---

ANSWERED: May the wheeled wrappers close SetChassisCollisionType with the collision model of the chassis body, as the tracked wrappers do, without a change of rust/src/physics.rs?

Facts
- `SetChassisCollisionType` of each wrapper and the `chassis_collision_type` argument of each `*_Chassis` constructor need one body with: one box at an offset from the reference frame (`Kraz_trailer_Chassis` for every type; two boxes, one of them turned, for `mrole_Chassis`), or the convex hulls of a Wavefront file, or a triangle mesh with a sweep radius of 5 mm; one material; family CHASSIS.
- `physics::Body` holds one shape of each kind, at the reference frame, and no hull.
- `vehicle_models::tracked_model::TrackedModel::chassis_collision_model` (in main) returns a `collision::CollisionModel` with offset boxes or hulls, family, mask and material, compared with the compiled M113 and Marder. The rows of M113.h and Marder.h are closed with it, and "the caller gives the contacts".
- `mrole_Chassis.cpp:97` and `Duro_Chassis.cpp:74` add the boxes for `NONE` too. The documented `NONE` is the default of the port.

Present decision
- `VehicleModel` gets the same item: the collision model of the chassis with the shapes of the compiled class, its family, mask and material, in Rust and JavaScript, compared with every compiled wrapper. `physics.rs` does not change, and the bodies of `System` take no contact from it.

What an answer changes
- If the lead wants contacts of the chassis in the steps of `System`, the lane needs in `physics.rs`: a list of shapes for each body (box, hull or mesh, each with its frame), and their narrow phase against the terrain and the other bodies. That is work for the owner of physics.
