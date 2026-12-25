ANSWERED: May rust-vehicle-cosim merge origin/rust-robot-rest2 and origin/rust-assets-io2 before they are in main?

Facts:
- `ChVehicleCosimTerrainNodeSCM` with the MESH interface casts rays at contact triangles with a radius. `Mesh::rounded` of `rust/src/scm/mesh.rs` on rust-robot-rest2 does that; main does not have it.
- `OutputVisualizationData` of the rigid and granular OMP nodes writes `utils::WriteVisualizationAssets`. `write_visualization_assets` of `rust/src/chrono_io/utils.rs` on rust-assets-io2 does that; main does not have it.

Present decision: no merge. The other rows come first. If the two branches are still not in main at the end, the lane takes the needed files unchanged from them, so that a later merge has no conflict.

What an answer changes: with a yes, the lane merges the two branches and calls their items.
