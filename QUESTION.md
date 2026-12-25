ANSWERED: May collision-rest2 make one small commit in rust/src/physics.rs (a mod line and one field) for the Bullet-side rows of ChCollisionSystem.h and ChCollisionSystemBullet.h?

Facts
- The rows Clear, SetContactBreakingThreshold, GetTimerCollisionBroad, GetTimerCollisionNarrow and ResetTimers belong to the rigid system `physics::System`.
- They need one field in `System` (the breaking threshold and the collision clock) and one `mod` line. The code goes in a new file, rust/src/physics/collision_system.rs.
- rust/src/physics.rs belongs to the lane physics-system.

Present decision
- The multicore rows come first; they need no file of another lane.
- Then one small commit in rust/src/physics.rs, as the lead approved for physics-contact.
- The timers of ChSystem.h (GetTimerCollisionBroad and the others) stay with physics-system.

What an answer changes
- NO: the Bullet-side rows stay open and go in the report for physics-system.

Answer (LEAD.md): yes; the commit in rust/src/physics.rs comes first and alone.
