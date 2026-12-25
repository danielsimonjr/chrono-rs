OPEN: Keep the second Craig-Bampton core in rust/src/ffrf/reduction.rs, or merge it into rust/src/cms?

Facts: `Reduction::reduce` in rust/src/ffrf/reduction.rs (about lines 760-860) computes static modes from a K_ii
factor, fixed-interface eigenmodes and the projection. `CmsAssembly::reduce_with_modes` in rust/src/cms/reduction.rs
(lines 508-770) does the same steps for ChCmsAssembly. They follow two C++ classes with different solvers
(SimplicialLDLT and dense modes, against SparseQR/LU and Krylov-Schur). Each matches its own compiled class to 1e-13.
The FFRF code reuses crate::modal::modes and crate::dense::Cholesky and has no eigen solver of its own.

Present decision: keep both and list it as a finding in REPORT.md.

What an answer changes: if one core is wanted, a later lane moves the shared static-mode and eigenmode steps into
rust/src/cms, and both replays must still match their compiled tables.
