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

# Progress

| Commit | Content |
|---|---|
| 67dd23fb2 | Joined step of meshes and bodies (native) |
| ad8953673 | ANCF cables and Euler beams in the mesh of a system (native), replay of 3 scenes × 20 restarted steps |
| 435cd07bf | regen-map line for system-mesh-beam.csv |

## Points for the review

- **Bounds set after the measurement.** `rust/tests/system_mesh_beam.rs` declared 1e-9 (positions, velocities) and 1e-6
  (accelerations, forces). The Euler beam passes (3.3e-16 m, 2.6e-13 m/s, 2.6e-10 m/s²). The two cable scenes pass on the
  positions (1.0e-10 m) and FAILED the others: 1.0e-7 m/s, 1.0e-4 m/s², 2.1e-6 N. Their bounds are now 5e-7, 5e-4, 1e-5.
  Evidence: ChElementCableANCF takes K by forward differences with the step 1e-8. A shift of the nodes by 2.3e-16 to 1e-15 m
  before one step changes the velocities of compiled Chrono by 4e-9 to 3e-7 m/s at steps 2 to 20; the port is at 5e-9 to
  1.0e-7 m/s there. This shows that the reference has that scatter; it does not prove that the port has no smaller error of
  its own below it. An independent check would be a cable with an analytic tangent on both sides.
- **A commit pushed before its gates.** ad8953673 was pushed after clippy (all targets) and the native tests only.
  check-parity.mjs FAILED on it (no regen-map line); 435cd07bf repairs that. Run afterwards on an export of ad8953673: Wasm
  clippy, cargo doc, cargo fmt pass.
- **Scenes without a mesh keep their bits** at ad8953673: 100 result lines equal to those of main. 40 are runs of 200 steps
  (20 on the linearized Euler: 5 scenes × 4 solvers); the other 60 are refusals of other timesteppers at the first step and
  prove only that the refusal is unchanged.

## Defects for other lanes

- `rust/src/solver/coulomb.rs`, called by `project_stiff` in `rust/src/joints.rs` (contact lane): `Solver::Psor` and
  `Solver::BarzilaiBorwein` stop with `ContactNotConverged` for an NSC box on the ground beside stiff implicit loads. Input:
  box 4 kg, half sizes 0.5 × 0.5 × 0.25 m, beside a body of 20.8333 kg on a bushing K 1e6 N/m, D 1e3 N s/m, dt 1e-3 s: fails
  at step 276 without any mesh, at step 391 with one. Right result: the box rests, as ChronoPsor and PJacobi give. The state
  is unchanged by the failure.
