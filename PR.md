# Port the FEA nodes, Kirchhoff shell materials, ChElementShellBST and continuum materials

## What the lane adds

- `fea::elements::FeaNode`: ChNodeFEAbase, ChNodeFEAxyz, xyzD, xyzDD, xyzDDD, xyzP and ChNodeFEAcurv, with
  their solver hooks and JSON archives. `fea::elements::FeaFrameNode`: ChNodeFEAxyzrot with its archive.
- The Kirchhoff types of `shell_material`: ChElasticityKirchhoff (isotropic, orthotropic, generic),
  ChPlasticityKirchhoff, ChDampingKirchhoffRayleigh and ChMaterialShellKirchhoff; the density of ChMaterialFEA.
- `fea::elements::ShellBst` (ChElementShellBST) on FEA nodes and Kirchhoff layers; `FeaElement` and the
  `generic` hooks (ChElementBase, ChElementGeneric); `ShellElement` (ChElementShell).
- `fea::elements::continuum`: ChContinuumElastic, ChContinuumElastoplastic, ChContinuumPlasticVonMises and
  ChContinuumDruckerPrager with their archives.
- Wasm exports in `rust/src/wasm/{fea_node, kirchhoff, shell_bst, continuum}.rs` and `createFeaNodes`,
  `createKirchhoffMaterials`, `createShellBst`, `createContinuumMaterials` in `rust/web/chrono.mjs`.
- Five generators in `src/tests/rust/` that compile the Chrono classes, their tables, and a native and a Wasm
  replay of each table.

## Parts

| Classes | Fixture | Rows | Largest error, native | Largest error, Wasm |
|---|---|---:|---|---|
| ChNodeFEAbase, xyz, xyzD, xyzDD, xyzDDD, xyzP, curv, with archives | fea-nodes (+ 6 JSON) | 733 | 0 | 0 |
| ChNodeFEAxyzrot, with archive | fea-node-rot (+ JSON) | 98 | 1.11e-16 | 2.22e-16 |
| ChMaterialShellKirchhoff classes, ChMaterialFEA density | fea-kirchhoff | 124 | 3.33e-16 relative (closed forms); 3.78e-8 relative (forward differences) | same |
| ChElementShellBST, ChElementBase, ChElementGeneric, ChElementShell | fea-shell-bst | 36 blocks | 2.84e-15 relative; stiffness 7.22e-7 absolute (bound 1.3 · 16 ulps of the largest force over the step 1e-10) | same |
| ChContinuumElastic, Elastoplastic, PlasticVonMises, DruckerPrager, with archives | fea-continuum (+ 3 JSON) | 36 | 7.48e-20 of the row scale | 7.48e-20 |

The continuum table compares the return mappings at a trial state inside, on and outside of each yield surface,
and at a hydrostatic strain.

## Where the port differs from the C++ code

- Invalid input is refused with the state unchanged where the C++ stores it: continuum E ≤ 0, ν outside
  (-1, 0.5), negative density or damping, a shear modulus that gives such a ν, an archive version other than 0;
  Kirchhoff layers of zero thickness, generic elasticity with z_sup ≤ z_inf, negative beta; repeated BST nodes and
  degenerate triangles; non-finite steps and factors of the node hooks.
- A node holds at most 64 accumulators. A Wasm instance holds at most 4096 nodes, materials and elements of each
  kind, 256 layers per BST element and 12288 entries per state, residual or mass vector of one call.
- The field setters of ChNodeFEAxyzP are refused on the other node kinds.
- The xyzrot accumulators take a force at the node in world axes and a torque in local axes only.
- Before the first `ComputeStress`, ChDampingKirchhoffRayleigh `ComputeDampingMatrix` uses the matrix of the
  layer of the call (the compiled class reads an unset matrix). After it, every layer uses the matrix of the first
  layer, as the header documents.

## C++ defects

The documented behaviour is the default; `compiled_quirks` gives the compiled result. A test shows both.

- ChContinuumMaterial.h:100: `GetPWaveModulus` multiplies by (1 - 2ν) instead of dividing. E = 200, ν = 0.3 gives
  43.077; the P-wave modulus is 269.23.
- ChElementShellBST.cpp:646: `EvaluateSectionVelNorm` adds the velocity to its output vector instead of setting it.
- ChNodeFEAxyzDDD.cpp:145: `NodeIntStateScatterAcceleration` writes the third slope acceleration also when that
  slope is fixed, from entries that belong to the next node.
- ChMaterialShellKirchhoff.cpp:407: `ComputeDampingMatrix` before the first `ComputeStress` reads an unset matrix.
  The quirk refuses the call.

Reproduced without a switch: the damping term of ChElementShellBST is commented out (R = 0); with slope 1 fixed and
slope 2 free, ChNodeFEAxyzDD writes slope 2 at the offsets of the next node (ChNodeFEAxyzDD.cpp:112). Not
reproduced: the unset density of the ChMaterialFEA default constructor (the port starts at 0).

## Not ported

- ChBeamSectionCosserat (75 open rows), ChBeamSectionEuler (29), ChBeamSection (15), ChBeamSectionShape (14).
- The JavaScript side of the ChMaterialShellReissner plasticity (11).
- ChFfrfBody (66), ChFfrfReduction (53), ChFfrfNastranLoader (10), ChFfrfSurface (7), ChFfrfHistoryWriter (4),
  ChFfrfTolerances (3).
- The ChContinuumMaterial base alone with its density-only archive, and the default arguments of the plastic
  continuum constructors.
- User-defined Kirchhoff elasticity and damping laws, and a damped BST element.

The lane closes 567 audit rows. Seven rows stay open in the ported headers: the standalone ChContinuumMaterial
base with its archive (3), the default arguments of the plastic continuum constructors (2), the mutable
stress-strain matrix reference (1) and the JavaScript density of ChMaterialFEA (1).

junior chain run: no. Independent review with a fresh context instead.
