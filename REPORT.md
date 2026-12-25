IN PROGRESS (no READY mark yet)

# Lane system-mesh: design of the joined step

Start commit: 8c40914b0e (main). Branch: rust-system-mesh.

## C++ call order (there is no ChSystem::Integrate_Y in this tree)

`ChSystem::AdvanceDynamics` (src/chrono/physics/ChSystem.cpp:1640) does ComputeCollisions, Setup, Update (when out of
date), ManageSleepingBodies, DescriptorPrepareInject, `timestepper->Advance(step)`, CustomEndOfStep and
ComputeContactForces.

- `ChAssembly::Setup` (ChAssembly.cpp:670-790) gives the offsets in the order bodies, shafts, links, meshes, other items.
- `ChTimestepperEulerImplicitLinearized::Advance` (ChTimestepperImplicit.cpp:540-597): StateGather;
  `R = dt f + M v0` (LoadResidual_F, LoadResidual_Mv); `Qc = clamp(C / dt) + Ct`; StateSolveCorrection with the factors
  1, -dt, -dt^2 for M, dF/dv, dF/dx; `x += dt v`; StateScatter; StateScatterAcceleration `(v - v0) / dt`;
  StateScatterReactions; StateOnEndStep.
- `ChMesh::IntLoadResidual_F` (src/chrono/fea/ChMesh.cpp): node loads, element internal forces, element gravity, node
  gravity; the gravity is that of the system, not of the mesh.

## 1. Which side owns the rows

`physics::System` owns the unknowns and the rows. The rows of joints, limits, shafts and contacts exist only there, and
its solve already takes `dt R + dt^2 K` of a bushing (`joints::implicit::Stiffness`) and extra unknowns of a shaft train.

- Order of the unknowns: bodies (6 each), shafts, mesh nodes in the order of the meshes, as ChAssembly.
- A mesh gives its block `M + dt R + dt^2 K`, its momentum `M v0 + dt f` and nothing else. The assembly code is that of
  `ancf_core::Mesh` (one implementation, also for the mesh that steps alone).
- A link between a node and a body of the system (ChLinkNodeFrame, ChLinkNodeSlopeFrame, ChLinkMateFix) belongs to the
  system. The row formula is one function, which the mesh and the system call.
- With a mesh, all bilateral rows go with the matrix into one sparse system, factored by the sparse LU after a minimum
  degree order, as ChSolverSparseLU does. Only limits and contacts stay for the solver of the world. If that matrix is
  singular (redundant rows), the converged projected solve of the same equations decides; the 50 sweeps of
  ChSolverPSOR never decide a mesh scene. Chrono refuses K and R with ChSolverPSOR.
- A scene without a mesh takes none of this code. Proof: bit hashes of 100 scenes on the start commit and on the head.

## 2. Timesteppers

- Euler implicit linearized: the joined step above.
- HHT, Newmark, Euler implicit, trapezoidal: `RigidWorld` (rust/src/physics/implicit.rs) is the ChIntegrableIIorder
  view; it gets the mesh coordinates, the residuals and the K, R and M blocks.
- Static analysis: the linear step `K dx = f` with the rows `Cq dx = -C` on the same unknowns.
- Modal analysis: K, M and Cq of the joined system.
- Explicit types: refused with the state unchanged; a consistent mass matrix is not diagonal.
A type that is not finished when the lane stops is refused with the state unchanged and is listed under "What remains".

## 3. Handles in WebAssembly

The mesh is built with the present `fea_step_*` functions (`createMixedMesh`), one per instance. A call moves it into the
world of that instance and returns its mesh id. Links and queries name `(mesh id, node)` and a body id of the world.
An id is not used again after a removal, as for bodies, joints and shafts.

## Damping

ChTimestepperEulerImplicitLinearized takes the damping force twice (`f` holds `-R v0`, the matrix holds `dt R`).
`ancf_core::Mesh::set_compiled_quirks` selects that per mesh already; the joined step reads the same switch. No new bit
of `CompiledQuirks`.
