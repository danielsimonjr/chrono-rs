ANSWERED: May System own the shaft train (ChSystem::AddShaft) in Rust and Wasm while the Wasm TRAIN/COUPLINGS globals stay for the vehicle lanes?

Facts
- The coupled solve of bodies and shafts exists: `Couplings::step(world, train, dt)` in rust/src/coupled.rs.
- The Wasm shaft train is the global `TRAIN` of rust/src/wasm/shafts.rs (with `COUPLINGS` of rust/src/wasm/coupled.rs). 18 Wasm files use it, most owned by vehicle lanes (suspension, brake, hmmwv, trucks, wheeled, driveline, axle, three, double, independent, semi, wheeled_sync, checkpoint, shaft_powertrain).
- Making that global a view of the world's train edits all of those files.
- FEA meshes inside System (ChSystem::AddMesh): `ancf_core::Mesh` carries its own rigid bodies; one solve with `physics::System` bodies needs the world's rows inside the mesh solve, which edits files of the fea lanes.

Present decision
- `System` owns an optional shaft train with its couplings and steps them through the same `Couplings` code (one algorithm). New Wasm exports act on the world's own train. The global TRAIN stays as a separate standalone train of the vehicle code.
- AddMesh, RemoveMesh, RemoveAllMeshes, GetMeshes, SearchMesh, GetNumMeshes stay open and are listed in the report.

What an answer changes
- If the global must become a view of the world's train, the 18 Wasm files move in a later commit (with the consent of their lanes).
