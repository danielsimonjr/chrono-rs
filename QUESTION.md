OPEN: May the wheeled wrappers close SetChassisCollisionType with the collision model of the chassis body, as the tracked wrappers do, without a change of rust/src/physics.rs?

Facts
- `SetChassisCollisionType` of each wrapper and the `chassis_collision_type` argument of each `*_Chassis` constructor need one body with: one box at an offset from the reference frame (`Kraz_trailer_Chassis` for every type; two boxes, one of them turned, for `mrole_Chassis`), or the convex hulls of a Wavefront file, or a triangle mesh with a sweep radius of 5 mm; one material; family CHASSIS.
- `physics::Body` holds one shape of each kind, at the reference frame, and no hull.
- `vehicle_models::tracked_model::TrackedModel::chassis_collision_model` (in main) returns a `collision::CollisionModel` with offset boxes or hulls, family, mask and material, compared with the compiled M113 and Marder. The rows of M113.h and Marder.h are closed with it, and "the caller gives the contacts".
- `mrole_Chassis.cpp:97` and `Duro_Chassis.cpp:74` add the boxes for `NONE` too. The documented `NONE` is the default of the port.

Present decision
- `VehicleModel` gets the same item: the collision model of the chassis with the shapes of the compiled class, its family, mask and material, in Rust and JavaScript, compared with every compiled wrapper. `physics.rs` does not change, and the bodies of `System` take no contact from it.

What an answer changes
- If the lead wants contacts of the chassis in the steps of `System`, the lane needs in `physics.rs`: a list of shapes for each body (box, hull or mesh, each with its frame), and their narrow phase against the terrain and the other bodies. That is work for the owner of physics.
