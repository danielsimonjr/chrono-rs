QUESTION (vehicle-cosim): may this lane change `rust/src/physics/contact.rs` for a framed shape?

The rigid terrain node differs from the compiled C++ by 5e-5 (relative) because of two rules of Bullet that
`detect` in `rust/src/physics/contact.rs:520-560` and `scalar_direct` in `rust/src/geometry/mesh/scalar_query.rs:145` do
not apply. README names the second one under `bullet-compound` ("The physics step does not apply either rule yet").

A shape with a frame (here the container box of ChVehicleCosimTerrainNodeRigid.cpp `Construct`, at (dimX / 2, 0, -0.1))
is the child of a compound:

1. cbtCompoundCollisionAlgorithm passes the child as shape A of the narrow phase, whatever the proxy order. The port
   takes the proxy order (`candidates.proxy_precedes`).
2. The manifold keeps and refreshes the points with the transform of the body, not of the child.

Proof: with a local edit of the two places, the largest relative error of the vertex forces over scenes 0 to 4 of
`vehicle-cosim-terrain-nodes.csv` (sphere proxies on the container, 40 steps each, Hertz, Hooke, Flores, Plain Coulomb,
welded container) goes from 7.3e-5 to 1.4e-15. The edit is reverted.

Proposal: one field on `Body` (the shape is the child of a compound; false by default, so that every other replay keeps
its bits), and the two rules under it. The lane physics-contact2 reported READY.

The lane does not wait. Without a yes, the replay keeps a bound with this cause beside it, and the defect is in REPORT.md
under "Defects for other lanes".
