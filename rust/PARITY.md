# Chrono migration inventory

This is a developer checklist for the C++ tree in this repository. For application code, see the [Rust and JavaScript examples](README.md) and [current limits](README.md#coverage). Retain the C++ build when a required feature is missing. The standalone source archive omits the original C++ sources.

**Partial** means there is a usable implementation of some behavior. **Complete** requires reviewed coverage of the entire named area. **External** identifies vendored dependencies outside the port. **Missing** means there is no corresponding implementation of the named feature or backend. A related algorithm, data reader or visualization can still be available. These labels describe scope. They do not certify numerical agreement or API compatibility. A passing native Rust versus Wasm replay checks two builds of the same solver.

Priorities are proposed for a portable simulation library. **P0** establishes trustworthy reference results and usable builds. **P1** extends computations or data interchange on both targets. **P2** covers specialized workflows, external runtimes and hardware. For P2, first decide whether to expose an optional native adapter, supply a browser alternative or keep the C++ integration. Record that decision separately from test results.

Paths below are relative to the repository root. Rust module names refer to `rust/src`, test filenames to `rust/tests`, and demo filenames to `rust/web` or `rust/examples`. The last column describes **proposed acceptance checks**, including work still to implement. Passing one check closes that case only.

## Port progress

The native library and WebAssembly module share the Rust implementation.
The standalone build requires neither CUDA nor C++ libraries. Full C++
feature parity is still open. Rows vary in scope, so the counts below
measure inventory status and cannot be converted to a completion percentage.

### Measured parity

<!-- progress:start -->
**Declaration coverage is 99.95%** (28,112 of 28,127 applicable entries).
Rust covers **99.97%** of its applicable items and JavaScript covers **99.97%**.
The audit has 15 open and 5,611 inapplicable entries.
[Rust references](audits/README.md#rust-references) include 2 module-only and 0 mixed entries. Each declaration counts once.
<!-- progress:end -->

**C++ reference replay pass rate** counts each CSV in [Reference replays](#reference-replays)
once. A paired pass requires both linked suites to pass at the same revision.
A missing, failed, ignored or filtered native test target receives no credit.
The regression tests use their stated tolerances and compatibility modes.
Several CSVs can share one suite. This measures passing replay suites for
recorded inputs. It cannot establish exact equality of every scalar or
coverage of untested C++ behavior.

| CI revision | Fixture tables | Native Rust | Wasm | Both |
| --- | ---: | ---: | ---: | ---: |
| [#407](https://github.com/danielsimonjr/chrono-rs/actions/runs/52150225766) · `a35697ea80` | 1,157 | [1,157 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52150225766/job/161259187238) | [1,157 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52150225766/job/161262328150) | **1,157 (100.00%)** |
| [#439](https://github.com/danielsimonjr/chrono-rs/actions/runs/52160121144) · `e3952b0bdd` | 1,161 | [1,161 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52160121144/job/161290851277) | [1,161 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52160121144/job/161298521217) | **1,161 (100.00%)** |
| [#534](https://github.com/danielsimonjr/chrono-rs/actions/runs/52261567156) · `9aaec9a69b` | 1,165 | [1,165 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52261567156/job/161616643583) | [1,165 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52261567156/job/161680713564) | **1,165 (100.00%)** |
| [#560](https://github.com/danielsimonjr/chrono-rs/actions/runs/52269140323) · `082301224e` | 1,170 | [1,170 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52269140323/job/161641479755) | [1,170 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52269140323/job/161694157275) | **1,170 (100.00%)** |
| [#588](https://github.com/danielsimonjr/chrono-rs/actions/runs/52274514613) · `89fd4c8510` | 1,171 | [1,171 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52274514613/job/161659378060) | [1,171 (100.00%)](https://github.com/danielsimonjr/chrono-rs/actions/runs/52274514613/job/161699151189) | **1,171 (100.00%)** |

Each row uses the fixture inventory from the commit checked out by both
jobs. The PRs cover different branches, so the rows do not represent a
single combined build. For #534, #560 and #588, the report pairs Cargo
target names and test summaries in order within each output stream.
GitHub Actions can display the next target name before the preceding
summary. The report rejects logs with unequal counts or duplicate test
targets.

At the #588 revision the 1,171 tables contained 946,727 recorded rows
and mapped to 925 native and 925 Wasm test files. Suite counts include
additional checks outside this table. For example, #588 ran 1,115 Wasm
suites overall.

For a new measurement, save the complete native and Wasm Actions job logs
and the inventory from the **same checkout**. Run
`node rust/reference-results.mjs native.log wasm.log rust/PARITY.md` from
the repository root. The script checks the checkout IDs, reports both rates
and lists unverified tables. Add the revision, job links and counts to the
table above. Mark unfinished jobs as pending.

### Beam section verification

The [native tests](../src/tests/unit_tests/fea/utest_FEA_beam_sections.cpp)
cover Euler bending and preload (#489, #505), tapered Timoshenko strain
overloads (#492) and IGA displacement, strain and force queries (#495, #498,
#500). The nine original cases reproduced failures in the historical C++
implementation. The current 14 C++ tests include mesh relaxation, geometric
interpolation with an explicit rest length, all 12 tangent columns for
centered and eccentric sections with and without corotation, equivalent
quaternion signs, and plastic section coloring.

The [Rust](tests/fea_beam_queries.rs) and [WebAssembly](tests/fea_beam_queries.mjs)
suites use [65 shared reference rows](tests/fea-beam-queries.csv). The
updated C++ probe changes the three Euler override rows. A focused native
Rust replay passed all nine cases with a maximum analytical KRM difference
of 1.17 × 10⁻¹². These checks add no declarations to the coverage denominator.

Euler preload matches the beam built with the longer chord at −149.60097376 N.
All three implementations now interpolate motion from the nodal reference
chord. The explicit rest length controls elasticity, mass and load integration.
IGA forces exclude damping. Plastic stresses are available at the stored
integration points only. C++ visualization uses the base color for plastic
sections when force or moment coloring is requested. The compatibility
options retain the old empty query behavior.

### Verification record for the expanded source audit

[Lock joint regressions](../src/tests/unit_tests/physics/utest_CH_link_limits.cpp)
cover pulley geometry with visual assets disabled, phase correction, both
stop multipliers after a unilateral mask row, centered pins, axial contact
position and archive loading (#430, #507, #508, #509, #522). The C++ tests
also check reaction refresh, the effective-mass friction cap and a wall
crossing from a 0.1 mm gap at 1 m/s in both linearized and iterative implicit
Euler. Restitution 0.9 gives a rebound of 0.9 m/s for a 1 ms step.

The standalone Rust and Wasm laws check the same crossing in the velocity
right-hand side, the axial contact plane and physics-only pulley updates.
The standalone body states carry no masses, inertias or integration step.
The friction impulse cap and Newton iteration are tested in C++ only.
The system-level Rust and Wasm clearance replay uses zero friction and
zero restitution. The three limited prismatic rows in [system-constraint-rows](tests/system-constraint-rows.csv)
were regenerated with the corrected C++ gather and fetch paths. The historical `compiled_quirks` replay retains the older solver
behavior. These checks add no declarations to the coverage denominator.

The following results refer to the linked changes. The generated tables below
describe the files in this checkout. Run `node rust/check-parity.mjs --open`
to list remaining declarations and `node rust/check-parity.mjs --rows` to check
the cited Rust items, browser bindings and tests.

| Area | Evidence | Remaining work |
| --- | --- | --- |
| Rust references | [#553](https://github.com/danielsimonjr/chrono-rs/issues/553) identified 77 module-only and 56 mixed cells at `1877b8c3cd`. Of those 133 declarations, 131 now cite named Rust items, including all 17 affected [Bullet classes](audits/bullet.folder.tsv). The FSI export macro and parser namespace have [module-wide rationales](audits/README.md#rust-references). | Keep each declaration in the applicable denominator once, including declarations whose Rust, JavaScript or test evidence is incomplete. Only wholly inapplicable declarations are excluded. |
| Source coverage | [#408](https://github.com/danielsimonjr/chrono-rs/pull/408) added 596 entries from 19 previously omitted files. The expanded review found 201 open entries across 33,734 declarations. | Review numerical behavior even for entries with named tests. |
| Multicore math | [#417](https://github.com/danielsimonjr/chrono-rs/pull/417) reduced that count to 104. Focused Rust and Wasm tests replay 20 vector, 28 helper and 12 compact-operation samples. | Keep scalar and SIMD differences explicit. The C++ AVX padding defect in [#422](https://github.com/danielsimonjr/chrono-rs/issues/422) has no stable numerical result to reproduce. |
| Shell tires | [#411](https://github.com/danielsimonjr/chrono-rs/pull/411) covered eight material coefficients. [Moving tire mounts](#moving-tire-mounts-and-solid-tires) covers the signed offsets in #406 and the node rates in #533. | Five of 400 lug connections choose the other triangle at a distance tie. |
| Checkpoints | [#415](https://github.com/danielsimonjr/chrono-rs/pull/415) passed five focused Wasm component round trips, including rejected reads. | [Five ASCII exchanges passed](https://github.com/danielsimonjr/chrono-rs/actions/runs/52166881310/job/161312579956). The vehicle restores its spindle separately. |
| FEDA configuration | [C++ probes](../src/tests/rust/feda-settings.sh) check 96 installed tire modes and 20 spring and damper configurations per revision. [Rust](tests/models_feda_wrapper.rs) and [Wasm](tests/models_feda_wrapper.mjs) check collision forwarding. [Native](tests/models_two_axle.rs) and [Wasm](tests/models_two_axle.mjs) tests compare front and rear suspensions at three damper settings. | The archived `47d2a9b0d1` behavior remains selectable with `compiled_quirks`. These configuration checks do not measure full vehicle trajectory parity. |
| FEDA | [#421](https://github.com/danielsimonjr/chrono-rs/pull/421) adds the wrapper and a 25-sample C++ shock reference. | The [rolling start](tests/models-feda-rolling.csv) checks initialization, synchronization and advance through four shifts over 100 ms. Longer drives and other starting conditions remain unmeasured. Track collision selection in [#419](https://github.com/danielsimonjr/chrono-rs/issues/419) and ride height in [#420](https://github.com/danielsimonjr/chrono-rs/issues/420). |

The five component files from the focused Wasm run also loaded in native
Rust. Both ANCF files reserialized byte for byte. Reissner state values
changed by at most 2.28 × 10⁻¹³ in absolute terms. This cross-target run
enabled pressure for all five inputs. The [compiled exchange harness](https://github.com/danielsimonjr/chrono-rs/pull/426)
also exercises the pressure-disabled variant.

The [solid-tire import](https://github.com/danielsimonjr/chrono-rs/pull/427)
uses the existing Abaqus and co-rotational tetrahedron code. The HMMWV
coarse mesh yielded 11,171 elements, 548 pressure faces and 6,184 contact
triangles in focused native tests. Compiled compatibility retains 951
additional midside nodes ([#423](https://github.com/danielsimonjr/chrono-rs/issues/423)).
Rolling dynamics still need an independent comparison.

### Pac02 tire verification

At C++ revision `7eb39c2b5a`, **704 of 704 (100%)** prescribed samples
produced finite results and **16 of 16 (100%)** pressure inputs selected
the expected FEDA tire. The four tire descriptions round-tripped with
zero sweep error. The last 12 rows also compared a pressure-sensitive
TIR file and its direct JSON equivalent, including first contact, signed
camber, lift-off and recontact. Additional checks cover the rolling
moment at zero gravity with the wheel stationary and moving at 4 m/s.
With no reference speed, only the speed-dependent correction is omitted.
Both the native Rust and WebAssembly replays matched **704 of 704 rows
(100%)** within the 10⁻¹² tolerance. The largest normalized errors were
1.19 × 10⁻¹⁴ and 2.74 × 10⁻¹⁴ respectively.

The generator used GCC 14.2.0 on Linux x86-64, C++17, `-O0 -DNDEBUG
-DEIGEN_DONT_PARALLELIZE`, and the selected Vehicle sources linked to
Chrono_core. Run `PAC02_CORE_ONLY=1 bash src/tests/rust/models-feda-tire.sh
BUILD OUT` with a Vehicle-enabled CMake configuration and built core.
The generator and C++ sources at `47d2a9b0d1` reproduced both historical
CSVs byte for byte. On the 519 shared inputs the largest change in
previously finite values was 2.21 × 10⁻¹⁴ relative to the replay scale,
excluding the wrench of 42 tilted samples that now use measured camber.
The original fixtures remain available for `compiled_quirks`.

### Integrated verification

The [review of 28 historical findings](reviews/371.md) traces 108 claims
to tests, source revisions and follow-up issues. Its 441 historical audit
records overlap this inventory and do not change its percentages.

After combining the changes below with the source audit, 24 declarations
remain open across 13 files. This includes implemented calls still awaiting
C++ reference tests. The generated inventory is the current count.

| Change | Verified scope | Outstanding comparison |
| --- | --- | --- |
| [YAML solver replay](https://github.com/danielsimonjr/chrono-rs/pull/425) | Three native tests cover 2,295 reference rows, including 765 warm-start rows. The six-iteration APGD motor reached 6.37 × 10⁻¹³ position error and 1.91 × 10⁻⁹ velocity error. | Only that warm motor case uses limits of 2 × 10⁻¹² and 6 × 10⁻⁹. Other limits are unchanged. |
| [DEM](https://github.com/danielsimonjr/chrono-rs/pull/428) | CPU probes matched extracted C++ speed calculations. The Wasm system test passed. | GPU contact and raycast kernels require hardware comparisons. |
| [System output](https://github.com/danielsimonjr/chrono-rs/pull/431) | Wasm output checks passed. | Compact joint markers and unavailable shaft acceleration still limit output fidelity. |
| [HMMWV geometry](https://github.com/danielsimonjr/chrono-rs/pull/432) | Both HMMWV wrappers use per-shape materials. Two simultaneous NSC and SMC contacts match friction, restitution and SMC stiffness from the [C++ Bullet probe](../src/tests/rust/hmmwv-chassis-materials.sh) in [native tests](tests/models_wrapper_shapes.rs). The [Wasm test](tests/models_wrapper_shapes.mjs) checks the same values. | Compare complete vehicle trajectories under mixed-material chassis impacts against the C++ wrappers. |
| [Joint solvers](https://github.com/danielsimonjr/chrono-rs/pull/436) | Focused Rust and Wasm probes cover bilateral constraints and rejected systems. | The integrated Pitman tests passed using the C++ MINRES reference. Separate GMRES and BiCGSTAB traces are still needed. |
| [Wheel rig](https://github.com/danielsimonjr/chrono-rs/pull/438) | Isolated tests check local shapes and the two rack placements in [#437](https://github.com/danielsimonjr/chrono-rs/issues/437). | Compare complete suspension and tire visual assets. |

### Follow-up comparisons

- The [shared thermal comparison](tests/field_thermal_shared.rs) exercises
  consistent and lumped storage at the same material values and geometry.
  The coupled field applies Newton corrections to both fields. The mesh
  adapter solves heat first, then checks force balance using the converged
  temperature. The older scalar mesh keeps its prescribed-temperature
  updates and cached lumped solver. Run `cargo test -p chrono_rs --test field_thermal_shared`
  and `node rust/tests/field_thermal_shared.mjs PATH_TO_WASM`.
- [SynChrono GPS](tests/synchrono_gps.rs) uses the corrected C++ projection
  and periodic spline as the default. The [generator](../src/tests/rust/synchrono-gps.sh)
  checks malformed routes and terminal newlines in debug and release builds.
  The 67-row replay adds antimeridian crossings and explicit controls.
  The legacy option retains the unwrapped longitude and open spline for
  archived data. See [#491](https://github.com/danielsimonjr/chrono-rs/issues/491),
  [#494](https://github.com/danielsimonjr/chrono-rs/issues/494),
  [#497](https://github.com/danielsimonjr/chrono-rs/issues/497),
  [#499](https://github.com/danielsimonjr/chrono-rs/issues/499),
  [#501](https://github.com/danielsimonjr/chrono-rs/issues/501) and
  [#503](https://github.com/danielsimonjr/chrono-rs/issues/503).

- The [installed FEDA transmission](tests/models_feda_wrapper.rs) and its
  [Wasm replay](tests/models_feda_wrapper.mjs) use 356 C++ powertrain rows
  and 48 shift rows with prescribed shaft speeds. The separate
  [rolling replay](tests/models-feda-rolling.csv) advances the whole vehicle
  for 100 ms with throttle input and compares all four shifts to C++.
- The [compound MBS model](tests/mbs-build-compound-model.yaml) combines
  a box, an offset sphere and a transverse cylinder. The native and Wasm
  tests build and step the model and reject mixed materials. A C++ contact
  trajectory is still needed.
- [The tire exchange workflow](https://github.com/danielsimonjr/chrono-rs/pull/441)
  checks the empty joint block in component files and sends five Wasm
  checkpoints through a separate C++ build. All five cases passed at
  `a193d8d686`, including the pressure-disabled fifth tire. This closes
  both ASCII checkpoint entries.
- [HMMWV replay measurements](https://github.com/danielsimonjr/chrono-rs/pull/440)
  compare the default and compiled steering Jacobians across five scenarios.
  The compiled row improves chassis position errors. Reverse torque remains
  less accurate in that configuration.

The SPH YAML wrapper now sets prescribed frame acceleration after fluid
initialization. The paired parser tests use the 20 gravity samples in scene 6
of [fsi-coupling.csv](tests/fsi-coupling.csv) to check the native system
and a free body's Wasm velocity. This comparison covers the prescribed
acceleration. It leaves the FEA mesh and controller cases open.

[Full-size rigid SPH wrappers](https://github.com/danielsimonjr/chrono-rs/issues/566)
use the shipped grids for baffle flow (25,515 fluid, 68,103 wall, 8,910 rigid)
and cylinder drop (53,361 fluid, 38,100 wall, 759 rigid), with the 26,480-marker
dam break as a smaller 0.05 ms control. The [native](tests/sph_problem.rs)
and [WebAssembly](tests/sph_yaml.mjs) controls compare the first 0.1 ms step,
initial pressure and placement, loads and solid velocity. The first baffle
search uses 4,908,192 entries, above the standalone limit. The smaller
[sph-run](tests/sph-run.csv) and [sph-fea-run](tests/sph-fea-run.csv) cases use
compiled Chrono kernels on the host. Full-size CUDA trajectories remain open.

The [combined Wasm run](https://github.com/danielsimonjr/chrono-rs/actions/runs/52160121144/job/161298521217)
at `e3952b0bdd` passed 1,110 suites, including the YAML warm starts,
Pitman solver comparisons, HMMWV shapes and wheel rig. That run predates
the checkpoint format correction, installed transmission replays, compound
contact geometry and SPH frame tests.

<!-- inventory:start -->
| Priority | Partial | Missing | Complete |
| --- | ---: | ---: | ---: |
| P0 | 2 | 0 | 5 |
| P1 | 4 | 0 | 12 |
| P2 | 1 | 0 | 15 |
| All | 7 | 0 | 32 |

The inventory has 40 rows, including 1 external dependency group outside these totals.
<!-- inventory:end -->

The [declaration audits](audits/README.md) measure the end of the port:
an entry closes with a Rust item, a JavaScript item and a test that names
the item, or reads `missing — n/a: REASON` where it has no meaning outside
C++. An area reads Complete only when every header it routes has an audit
without an open entry.

<!-- audits:start -->
| Declaration audits | Open | Not applicable | Closed | Closed of applicable |
| --- | ---: | ---: | ---: | ---: |
| Entries | 15 | 5611 | 28112 | 99.95% |
| Rust items | 9 | 5616 | 28113 | 99.97% |
| JavaScript items | 9 | 5647 | 28082 | 99.97% |
| Tests | 15 | 5643 | 28080 | 99.95% |

The 1607 audits have 33738 entries.
Individual audits cover 1505 headers and 100 CUDA files. Other source audits: 1. Embedded library folder audits: 1.
<!-- audits:end -->

The inventory below names the Rust evidence and the next gap of each area.
Export it from the repository root with
`node rust/check-parity.mjs --csv > parity.csv`. For a file-by-file list,
run `node rust/check-parity.mjs --files > files.csv` in a full Git checkout.
The [declaration audits](audits/README.md) identify
specific operations and gaps, including overloads and constants.

### Scope of the source audit

[Issue #379](https://github.com/danielsimonjr/chrono-rs/issues/379) identified
52 CUDA paths to reconcile. All 52 have individual audits by full path
(26 sensor, 22 FSI, two DEM and two vehicle). They are part of the 100
CUDA files in the table above. Of the 19 files added in #408, twelve
multicore headers contributed 524 rows, the three model, ROS test and
solid tire headers contributed 25, and four DEM and SCM kernels contributed
47. These 596 added rows increased the open count from 124 to 201 before
subsequent fixes. Registering a file gives it no automatic test credit.

The full checkout requires an audit for every first-party header, inline
implementation and CUDA file under `src/chrono*`. The exception for embedded
Bullet headers uses its [folder review](audits/bullet.folder.tsv).
`src/chrono_thirdparty` is external. Missing files, duplicate registrations
and stale source paths fail the check. The standalone package verifies the
same audit files without scanning an absent source tree.

The file export also lists implementation files, generated-header templates,
language bindings and shader sources. The other individual audit above is
[ChSystem.i](audits/ChSystem.i.tsv), a SWIG extension. The remaining SWIG
interfaces belong to the bindings inventory and do not contribute C++
header counts. The [Adams tokenizer](audits/ChParserAdams.h.tsv),
[SynChrono schemas](audits/SynMessage.h.tsv) and [DDS IDL](audits/SynDDSMessage.h.tsv)
route to their parser and message APIs. The five Vulkan ray-tracing shaders
belong to the [Vulkan engine](audits/ChVulkanRTEngine.h.tsv) and the Metal
implementations to their corresponding headers. These routes identify
ownership. Per-shader numerical equivalence is unverified.

**What runs today.** The [core source map](#core-source-map) links tested operations in all 31 C++ function implementations. The [core numerics tests](#core-numerics) cover scalar motion laws, curve geometry, quadrature and rotations. The [mesh-pair comparison](#mesh-pair-reference-check)
covers 31,782 ordered placements. The [smooth contact comparison](#sliding-and-separation-of-two-free-xyz-triangles-under-smooth-contact)
checks sliding, the friction cap and separation. The [implicit two-body test](#two-moving-bodies-connected-through-a-bar)
covers full local inertia tensors and load transfer through a bar.
[Industrial robot tests](#industrial-robot-comparisons) use the core
motion functions, frame transforms and sparse solver for two arm designs.
These checks cover specific setups. They leave other collision, solver
and finite element configurations open.

**Next checks.** [Linked smooth contact](#smooth-contact-with-attached-point-masses)
covers node and face constraints. [Rigid mesh loads](#rigid-mesh-slide-and-release)
cover sliding and separation against a fixed support. Direct couples at
a [three-face seam](#impact-at-a-shared-vertex) now have separate traces.
Rotating time of impact has [separate geometric traces](#rotating-triangle-pairs).
The [isolated pair](#response-of-an-isolated-pair) now has a dynamics comparison.
The [three-body schedules](#secondary-impacts) include a second strike.
Extending the response to anisotropic inertias remains open. Outside mesh contact,
priority gaps include general C++ archive interchange, joint drift in
rotated scenes and full vehicle maneuvers. The [core](#core-library),
[simulation](#simulation-modules-and-models) and [integration](#backends-tools-and-external-integrations)
tables give the next acceptance check for each area.

### Moving tire mounts and solid tires

The original C++ revision `47d2a9b0d1` failed six of the original seven [vehicle tests](../src/tests/unit_tests/vehicle/utest_VEH_fea_tires.cpp).
Its generic Abaqus importer passed the named-set control. At `b4c80bdf11`,
both toroidal families use the signed moving wheel frame and transport
their directors. The initial velocity error at zero offset fell from
4.528 m/s to less than 2 × 10⁻¹⁵ m/s. The explicit port compatibility
option preserves the historical zero rates and spindle-centered mounts.

The current C++ suite also checks mass aggregation and moments at the
wheel center. The two additional tests passed with a translated, rotated
spindle. `ChMesh` reports inertia about the world origin. The tire removes
the parallel-axis contribution and rotates the centroidal tensor into
wheel axes before `ChPart` aggregates it. Five fresh rows compare the
local centers and tensors with Rust and Wasm using C++ element lumping.
Reissner lumping still gives zero mass in that mode. The signed wheel
offset enters the moment about the spindle once, through the reported
application point. The historical fixture retains its spindle moments.

| C++ maximum absolute residual | ANCF | Reissner |
| --- | ---: | ---: |
| Signed offset position (m) | 1.66e-16 | 1.66e-16 |
| Signed offset velocity (m/s) | 5.36e-16 | 5.36e-16 |
| Initial rim constraint | 5.53e-16 | 1.74e-16 |
| Rigid motion velocity (m/s) | 1.81e-15 | 1.81e-15 |
| Director rate (1/s) | 1.28e-15 | 3.57e-15 |
| Rim constraint after a 1e-7 s step | 8.54e-14 | 8.21e-14 |

The HMMWV tire (#423) retains 11,171 tetrahedra and 548 pressure faces.
Filtering 839 unsupported internal nodes and 112 unsupported rim nodes
leaves 3,548 supported nodes, 291 internal members and 39 rim links. Both
the one-cell and HMMWV tires passed a constrained C++ pressure step of
1e-6 s with relative MINRES errors below 1e-9. The paired solid tire
tests check import counts and pressure faces in both behaviors.

The [CI recipe](../.github/workflows/fea-tires.yml) builds the shared
vehicle and FEA modules and runs the native tests. Local checks used
GCC 14.2, C++17, `-O0 -DNDEBUG -march=native -fopenmp` with one thread,
the shared C++ core and the wheel and tire translation units. Recreate
the [1,658 mount rows](tests/tire-fea-mounts.csv) with
`bash src/tests/rust/tire-fea-links.sh BUILD OUT`. Run
`cargo test --test tire_fea --test solid_tire` and the two corresponding
`.mjs` tests with the Wasm binary path as their first argument.

### Work by dependency

The **Track** column groups every inventory row for parallel development.
Start each track with reusable Rust types and numerical routines. Verify
them before using them in the downstream systems in the last column.
A track names the work queue. Its rows keep their own status and tests.

| Track | Shared library work | Downstream checks |
| --- | --- | --- |
| Core | Numeric types, time laws, interpolation and transforms | Controls, emitters and actuator loads |
| Geometry | Curve bases, intersections, collision shapes and contact laws | Surfaces, sensors and rendering |
| Solvers | Quadrature, sparse algebra, constraint solvers and time integration | Modal reduction, multicore and accelerated paths |
| Continuum | Element assembly, fields and interface load transfer | Deformable solids, fluid coupling and particle systems |
| Dynamics | Frames, rotations, body state and joint reactions | Vehicles, terrain, robots and co-simulation |
| Exchange | Validated records, object identity, units and checkpoints | Model readers, language bindings and external protocols |

Run `node rust/check-parity.mjs --list` for the outstanding work by track
and priority. For external dependencies, review the consuming library
and its licensing before introducing a replacement.

### Reference replays

Each row links the C++ output and both regressions. Sizes count samples
and numeric fields per row. Slashes separate the different row widths in a variable-length table. Use the linked
generator or `src/tests/rust/<fixture-name>.sh` in a full checkout.
Some generators and test pairs cover several traces. The Rust workflow
replays stored outputs, checks standalone builds, exercises the browser
and exchanges selected checkpoints. It does not regenerate C++ data,
verify hardware GPU results or establish convergence across all systems.

| Reference CSV | Rows × fields | Behavior checked | Replays | Change |
| --- | ---: | --- | --- | --- |
| [fea-dynamic-body](tests/fea-dynamic-body.csv) | 32 × 51 | Rigid body on three deformable supports | [Rust](tests/fea_dynamic_body.rs) · [Wasm](tests/fea_dynamic_body.mjs) | [#149](https://github.com/danielsimonjr/chrono_rs/pull/149) |
| [fea-dynamic-bodies](tests/fea-dynamic-bodies.csv) | 32 × 100 | Two bodies and a full inertia tensor | [Rust](tests/fea_dynamic_bodies.rs) · [Wasm](tests/fea_dynamic_bodies.mjs) | [#150](https://github.com/danielsimonjr/chrono_rs/pull/150) |
| [fea-gravity](tests/fea-gravity.csv) | 64 × 39 | Enabled and disabled mesh gravity | [Rust](tests/fea_gravity.rs) · [Wasm](tests/fea_gravity.mjs) | [#151](https://github.com/danielsimonjr/chrono_rs/pull/151) |
| [fea-dynamic-links](tests/fea-dynamic-links.csv) | 32 × 23 | Coincident nodes in both endpoint orders | [Rust](tests/fea_dynamic_links.rs) · [Wasm](tests/fea_dynamic_links.mjs) | [#152](https://github.com/danielsimonjr/chrono_rs/pull/152) |
| [fea-dynamic-face](tests/fea-dynamic-face.csv) | 32 × 26 | Offset attachment and rotating face normal | [Rust](tests/fea_dynamic_face.rs) · [Wasm](tests/fea_dynamic_face.mjs) | [#153](https://github.com/danielsimonjr/chrono_rs/pull/153) |
| [fea-element-load](tests/fea-element-load.csv) | 119 × 7/20/25 | ChLoaderGravity on a ChElementTetraCorot_4 (orders 1 to 5, densities -1, 0 and 2.5, two accelerations) and ChLoaderPressure on the four ChTetrahedronFace faces of a right-handed and a left-handed element after a deformation (orders 1 to 5, two pressures) and of the element scaled by 1e-80 and 1e-100, with the constructor defaults | [Generator](../src/tests/rust/fea-element-load.sh) · [Rust](tests/fea_element_load.rs) · [Wasm](tests/fea_element_load.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea2) |
| [fea-node-loads](tests/fea-node-loads.csv) | 264 × 64 | ChLoadsNodeXYZRot.h on ChNodeFEAxyzrot nodes: ChLoadNodeXYZRotForceAbs with a ramp and a sine modulation, a ChLoadNodeXYZRot force law, and the spherical, plastic, mate and generic bushings between two nodes and between a node and a ChBody, one ComputeQ per row, with relative rotations across pi, negated quaternions, yield on both signs of each axis, and all four combinations of live and explicit C++ state blocks for node pairs (#547) | [Generator](../src/tests/rust/fea-node-loads.sh) · [Rust](tests/fea_node_loads.rs) · [Wasm](tests/fea_node_loads.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-surface) |
| [fea-node-bushing-step](tests/fea-node-bushing-step.csv) | 204 × 61 | A cantilever of three ChElementBeamEuler with a ChLoadNodeXYZRotNodeXYZRotBushingSpherical and a BushingMate between nodes 1 and 3 in a ChLoadContainer, with and without damping, 50 steps of ChTimestepperEulerImplicitLinearized with the finite-difference Jacobian of ChLoadCustomMultiple | [Generator](../src/tests/rust/fea-node-bushing-step.sh) · [Rust](tests/fea_node_bushing_step.rs) · [Wasm](tests/fea_node_bushing_step.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-surface) |
| [fea-rotutils](tests/fea-rotutils.csv) | 125 × 106 | chrono::fea::rotutils (ChRotUtils.h): RotCo with each count, CoeffCStar, CoeffEStar, Rot, DRot, RotAndDRot, DRot_IT, DRot_I, VecRot and Elle at rotation vectors of 25 lengths in 5 directions (zero, both sides of each series threshold, pi/2, pi, beyond 2 pi), and VecRot of quaternion matrices | [Generator](../src/tests/rust/fea-rotutils.sh) · [Rust](tests/fea_rotutils.rs) · [Wasm](tests/fea_rotutils.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-surface) |
| [fea-lu](tests/fea-lu.csv) | 26 × 4/14/22/32/58 | LU_factor and LU_solve of ChUtilsFEA.h at orders 2, 3, 4 and 6: pivoting, a zero column (pivot 1e-20), a zero row (false), no pivoting, mixed scales, right-hand sides with leading zeros, a pivot that cancels to exactly zero, an almost singular matrix, rows scaled by 1e10 and 1e-10 | [Generator](../src/tests/rust/fea-lu.sh) · [Rust](tests/fea_lu.rs) · [Wasm](tests/fea_lu.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-surface) |
| [fea-nodes](tests/fea-nodes.csv) | 733 × 4/5/6/7/8/9/10/11/12/13/14/15/16/17/18/19/20/21/22/24/25/26/27/28/29/30/31/32/33/34/35/36/38/39/42/45/46/47/48/49/50/51/57/59/60/61/62/63/66/67/68/69/70/71/72/79/81/85/86/87/88/89/96/101/113/121 | ChNodeFEAxyz, ChNodeFEAxyzD, ChNodeFEAxyzDD, ChNodeFEAxyzDDD, ChNodeFEAxyzP and ChNodeFEAcurv: setters, counts, every NodeInt and Variables hook, the loadable hooks, ComputeNF and the accumulators at nonzero offsets and factors, with each gradient fixed in turn, the whole node fixed and freed, SetupInitial, Relax and ForceToRest | [Rust](tests/fea_nodes.rs) · [Wasm](tests/fea_nodes.mjs) | [Generator](../src/tests/rust/fea-nodes.sh) |
| [fea-node-rot](tests/fea-node-rot.csv) | 98 × 3/4/10/11/12/13/14/15/16/19/21/26/33/69/70/71/72/73/76/77/78/79/85/93 | ChNodeFEAxyzrot: position, rotation and their rates, mass and inertia, X0, force and torque, counts, every NodeInt and Variables hook (gyroscopic torque, lumped inertia error, rotation increments), loadable blocks, ComputeNF, force and torque accumulators, checkpoint state and the JSON archive | [Rust](tests/fea_node_rot.rs) · [Wasm](tests/fea_node_rot.mjs) | [Generator](../src/tests/rust/fea-node-rot.sh) |
| [fea-element-nodes](tests/fea-element-nodes.csv) | 315 × 7/10/11/13/15/19/21/23/27/29/32/33/35/43/44/51/55/56/57/63/67/68/69/99/104/116/123/128/147/195/248 | The node bookkeeping and the ChLoadable interface of the 19 element classes of src/chrono/fea with free nodes, a fixed node and a fixed slope: node and coordinate counts (all and active), loadable counts, sub blocks, position and velocity blocks, state increments at offsets and solver proxies | [Rust](tests/fea_element_nodes.rs) · [Wasm](tests/fea_element_nodes.mjs) | [Generator](../src/tests/rust/fea-element-nodes.sh) |
| [fea-ancf-queries](tests/fea-ancf-queries.csv) | 95 × 3/4/5/6/7/9/10/11/12/14/26/27/29/35/50/71/74/98 | The queries of ChElementBeamANCF_3243 and 3333, ChElementShellANCF_3423, 3443 and 3833, ChElementHexaANCF_3813, 3813_9 and 3843 and ChElementCableANCF that the element replays leave out: dimensions, nodal masses, section frames and displacements, section force and strain, checkpoint block, deflection and the NUMERICAL branch of the brick 3813 | [Rust](tests/fea_ancf_queries.rs) · [Wasm](tests/fea_ancf_queries.mjs) | [Generator](../src/tests/rust/fea-ancf-queries.sh) |
| [fea-beam-queries](tests/fea-beam-queries.csv) | 65 × 5/11/14/15/16/17/18/24/25/26/30/35/55/263 | ChElementBeamEuler, ChElementBeamTaperedTimoshenkoFPM, ChElementBeamIGA and ChElementCableANCF. Imposed rotations, rest length overrides, section getters, direct strains, forces, displacements and ComputeNF loads | [Rust](tests/fea_beam_queries.rs) · [Wasm](tests/fea_beam_queries.mjs) | [Generator](../src/tests/rust/fea-beam-queries.sh) |
| [fea-element-queries](tests/fea-element-queries.csv) | 36 × 4/15/24/30/79/251/755 | ChElementShellReissner4 (average rotation, Gauss and node points, section point, frame, displacement and velocity, SetAsNeutral), ChElementTetraCorot_10 (GetMaterial, GetMatrB, ShapeFunctions) and the volume loadable flags of ChElementTetraCorot_4, _10 and _4_P | [Rust](tests/fea_element_queries.rs) · [Wasm](tests/fea_element_queries.mjs) | [Generator](../src/tests/rust/fea-element-queries.sh) |
| [fea-kirchhoff](tests/fea-kirchhoff.csv) | 124 × 5/8/18/39/48/102/108 | ChMaterialShellKirchhoff: stress, stiffness and the base forward difference stiffness of the isotropic, orthotropic and generic elasticities at four layers, their getters, ChDampingKirchhoffRayleigh over two layers with its base forward difference damping matrix, and a plasticity law derived from ChPlasticityKirchhoff in the generator through the material | [Rust](tests/fea_kirchhoff.rs) · [Wasm](tests/fea_kirchhoff.mjs) | [Generator](../src/tests/rust/fea-kirchhoff.sh) |
| [fea-shell-bst](tests/fea-shell-bst.csv) | 36 × 13/17/18/20/21/24/32/34/35/39/40/42/47/56/57/60/84/227/326/455/653 | ChElementShellBST with three and with two neighbours and two Kirchhoff layers: set-up coefficients, counts, state blocks, internal forces with strains, curvatures, resultants and edge angles, the forward difference K, R and M, lumped mass, section queries, both ComputeNF, state increment, sub blocks, shape functions and the ChElementGeneric hooks (residual F, Mv and gravity scatters, generic and own lumped mass, M matrix, LoadKRMMatrices) | [Rust](tests/fea_shell_bst.rs) · [Wasm](tests/fea_shell_bst.mjs) | [Generator](../src/tests/rust/fea-shell-bst.sh) |
| [fea-continuum](tests/fea-continuum.csv) | 40 × 4/9/12/19/21/40/48/116/123 | ChContinuumElastic, ChContinuumPlasticVonMises and ChContinuumDruckerPrager: moduli, damping and stress-strain matrices, the setters including SetShearModulus, the elastic stress and strain laws at four strains, the yield functions, plastic strain flows and return mappings (both Drucker-Prager branches; a shear 1e-9 inside and outside of each yield surface, a trial strain on the Von Mises surface, a small trial strain inside and a hydrostatic strain), the plastic getters and setters, SetFromMohrCoulomb on both cones, and the ArchiveOutJSON of each class; the default constructors, a stress-strain matrix written over through GetStressStrainMatrix, and ChContinuumMaterial alone with its archive | [Rust](tests/fea_continuum.rs) · [Wasm](tests/fea_continuum.mjs) | [Generator](../src/tests/rust/fea-continuum.sh) |
| [fea-ffrf-body](tests/fea-ffrf-body.csv) | 96 × 5/7/8/9/11/14/18/20/24/26/27/29/55/61/136/148/488/580 | ChFfrfBody and ChFfrfHistoryWriter (ChFfrfBody.h, ChFfrfHistoryWriter.h) in a compiled ChSystemSMC with the sparse LU solver and EULER_IMPLICIT_LINEARIZED: a tetrahedron body with xyz boundary nodes ([model](tests/fea-ffrf-body-xyz.json)) and an Euler-beam body with xyzrot boundary nodes ([model](tests/fea-ffrf-body-rot.json)); Evaluate(true) after Initialize, 20 steps of 1 ms each restarted from the compiled state of the row before, the residuals and five steps with loads on the boundary nodes, the [history file](tests/fea-ffrf-body-history.txt) and 19 compiled refusals in [fea-ffrf-body.txt](tests/fea-ffrf-body.txt); 1.8e-13 relative for the evaluation, 4.5e-12 for the steps | [Generator](../src/tests/rust/fea-ffrf-body.sh) · [Rust](tests/fea_ffrf_body.rs) · [Wasm](tests/fea_ffrf_body.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-ffrf) |
| [fea-ffrf-contact](tests/fea-ffrf-contact.csv) | 1394 × 3/8/14/15/21/25/27/28/31/38/49/69/75 | ChFfrfBody::AddContactNodeCloud on the two bodies of fea-ffrf-body in a ChSystemSMC with Bullet, on a fixed floor and under a free box, for the default law and the Hooke and Hertz laws of ChContactForcePhysicalSMC: 60 steps of the state, 596 contacts, GetTotalAABB, the collision model frames and the internal state | [Generator](../src/tests/rust/fea-ffrf-contact.sh) · [Rust](tests/fea_ffrf_contact.rs) · [Wasm](tests/fea_ffrf_contact.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-core-system-rest) |
| [fea-ffrf-component](tests/fea-ffrf-component.csv) | 8 × 7/8/13/16/21/33/43/56 | ChFfrfReductionResult::ReadFile, WriteFile, Recover and WriteVTK, ChFfrfBeamRecovery::Recover and ChFfrfRecoveredBeam::Section and SectionRotation (ChFfrfReduction.h, ChFfrfComponentFile.cpp) on a result with an Euler beam between two xyzrot nodes and a tetrahedron: the compiled [document](tests/fea-ffrf-component.json) read and written byte for byte, the [VTK file](tests/fea-ffrf-component.vtk), 33 compiled outcomes of refused calls and edited documents in [fea-ffrf-component.txt](tests/fea-ffrf-component.txt); 1.3e-15 relative | [Generator](../src/tests/rust/fea-ffrf-component.sh) · [Rust](tests/fea_ffrf_component.rs) · [Wasm](tests/fea_ffrf_component.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-ffrf) |
| [fea-ffrf-nastran](tests/fea-ffrf-nastran.csv) | 7 × 4/5/7/14/17/47/677 | ChFfrfNastranLoader::Load and ChFfrfNastranModel::GetNodeIndex (ChFfrfNastranLoader.h) on a five-grid export written by the generator ([bdf](tests/fea-ffrf-nastran.bdf), [f06](tests/fea-ffrf-nastran.f06), [op4](tests/fea-ffrf-nastran.op4)): small, free and continued fields, reals without E, two MAT1 forms, a permuted G-set; 28 compiled outcomes of malformed files in [fea-ffrf-nastran.txt](tests/fea-ffrf-nastran.txt); exact | [Generator](../src/tests/rust/fea-ffrf-nastran.sh) · [Rust](tests/fea_ffrf_nastran.rs) · [Wasm](tests/fea_ffrf_nastran.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-ffrf) |
| [fea-ffrf-mesh](tests/fea-ffrf-mesh.csv) | 255 × 2/3/4/5/6/7/8/10/11/14/15/17/18/20/22/23/27/38/44/47/50/56/58/62/74/77/79/82/83/86/92/98/104/110/116/128/134/146/153/182/198/212/218/227/254/258/291/326/362/363/402/410/482/486/531/578/593/627/650/686/758/1022/1082/1298/1427/1622/2000/3026/3251/4430/10802 | ChFfrfReduction::Build and BuildWithRotations (ChFfrfReduction.h) on nine meshes: linear and quadratic tetrahedra, hexahedra with 8 and 20 nodes, bars given by their matrices, an Euler frame with rotated nodes, offset axes and nodal inertias (once with translations, once with all six coordinates retained) and a straight chain of Euler beams: the assembled mass and stiffness, the reduced model, the surface and the recovery data; 25 compiled outcomes in [fea-ffrf-mesh.txt](tests/fea-ffrf-mesh.txt); 1.5e-15 relative for the assembled operators, 5.3e-12 for the reduced ones | [Generator](../src/tests/rust/fea-ffrf-mesh.sh) · [Rust](tests/fea_ffrf_mesh.rs) · [Wasm](tests/fea_ffrf_mesh.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-rest3) |
| [fea-ffrf-reduction](tests/fea-ffrf-reduction.csv) | 106 × 4/6/7/8/9/10/11/13/16/20/40/58/64/76/85/88/100/112/124/166/229/247/260/328/364/404/409/436/488/580/680/724/733/976/1060/1300/1462/1564/2056/2164/2308/2920/3604/4324/4432/7537/8914 | ChFfrfReduction::BuildFromMatrices, SetRayleighDamping, SetModalDamping and ChFfrfReductionResult::Recover (ChFfrfReduction.h) on two compiled tetrahedron blocks (27 and 96 internal coordinates: the dense and the Lanczos path of the C++), one without modes and gravity shapes, and two spring lattices whose cutoff falls in a repeated pair (compared by basis-invariant quantities); 23 compiled rejection texts in [fea-ffrf-reduction.txt](tests/fea-ffrf-reduction.txt); 1.3e-13 relative | [Generator](../src/tests/rust/fea-ffrf-reduction.sh) · [Rust](tests/fea_ffrf_reduction.rs) · [Wasm](tests/fea_ffrf_reduction.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-ffrf) |
| [fea-ffrf-rotation](tests/fea-ffrf-rotation.csv) | 42 × 24 | ffrf_rotation::Skew, LeftCoefficients and InverseLeft (ChFfrfRotation.h) at 14 lengths in 3 directions, across the series switch at 0.1 rad, at pi and near 2 pi; ffrf_tolerances::MeasuredLimit texts in [fea-ffrf-rotation.txt](tests/fea-ffrf-rotation.txt) | [Generator](../src/tests/rust/fea-ffrf-rotation.sh) · [Rust](tests/fea_ffrf_rotation.rs) · [Wasm](tests/fea_ffrf_rotation.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-surface) |
| [fea-ffrf-surface](tests/fea-ffrf-surface.csv) | 13 × 41/57/62/73/97/119/197/209 | ffrf_surface::SurfaceBuilder (ChFfrfSurface.h): AddSolidFace and AddTetrahedron on ten builders (both node orders and turns, faces shared by two and three elements, empty), Build triangles exact; ffrf_tolerances::ScaleOperator (ChFfrfTolerances.h) on three 7 x 7 operators | [Generator](../src/tests/rust/fea-ffrf-surface.sh) · [Rust](tests/fea_ffrf_surface.rs) · [Wasm](tests/fea_ffrf_surface.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-ffrf) |
| [fea-hexa8](tests/fea-hexa8.csv) | 73 × 4/17/21/26/29/32/109/190/583/584 | ChElementHexaCorot_8: shape data, stiffness, corotated forces, KRM matrices, loads and faces | [Generator](../src/tests/rust/fea-hexa-corot.sh) · [Rust](tests/fea_hexa.rs) · [Wasm](tests/fea_hexa.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-solids) |
| [fea-hexa20](tests/fea-hexa20.csv) | 73 × 4/17/21/62/65/68/253/454/3607/3608 | ChElementHexaCorot_20 with the same records | [Generator](../src/tests/rust/fea-hexa-corot.sh) · [Rust](tests/fea_hexa.rs) · [Wasm](tests/fea_hexa.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-solids) |
| [fea-hexa8-mesh](tests/fea-hexa8-mesh.csv) | 45 × 5/7/10/99 | Static and implicit transient beam of eight-node hexahedra | [Generator](../src/tests/rust/fea-hexa-corot.sh) · [Rust](tests/fea_hexa.rs) · [Wasm](tests/fea_hexa.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-solids) |
| [fea-hexa20-mesh](tests/fea-hexa20-mesh.csv) | 76 × 5/7/22/195 | Static and implicit transient beam of twenty-node hexahedra under gravity | [Generator](../src/tests/rust/fea-hexa-corot.sh) · [Rust](tests/fea_hexa.rs) · [Wasm](tests/fea_hexa.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-solids) |
| [fea-hexa-pressure](tests/fea-hexa-pressure.csv) | 41 × 195 | ChLoaderPressure on ChHexahedronFace of two skewed ChElementHexaCorot_8 and a curved ChElementHexaCorot_20 in a ChLoadContainer: DoStaticLinear and 20 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU, the loaders plain and stiff (the compiled face ignores the differenced state, so both runs agree); the default exact load equals a quarter of the compiled one on rectangular faces | [Generator](../src/tests/rust/fea-hexa-pressure.sh) · [Rust](tests/fea_hexa_pressure.rs) · [Wasm](tests/fea_hexa_pressure.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step3) |
| [fea-hexa-ancf-material](tests/fea-hexa-ancf-material.csv) | 4 × 47 | ChMaterialHexaANCF isotropic and orthotropic matrices | [Generator](../src/tests/rust/fea-hexa-corot.sh) · [Rust](tests/fea_hexa.rs) · [Wasm](tests/fea_hexa.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-solids) |
| [fea-reissner-material](tests/fea-reissner-material.csv) | 24 × 351 | ChMaterialShellReissner stress, tangent and damping matrices for isotropic, orthotropic and generic elasticity at four layer bounds | [Generator](../src/tests/rust/fea-reissner-shell.sh) · [Rust](tests/fea_reissner.rs) · [Wasm](tests/fea_reissner.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells) |
| [fea-reissner-element](tests/fea-reissner-element.csv) | 66 × 16/19/35/61/1807 | ChElementShellReissner4: layer set-up, mass, internal forces, K, R and M at six states of four layered elements, shape data and nodal loads | [Generator](../src/tests/rust/fea-reissner-shell.sh) · [Rust](tests/fea_reissner.rs) · [Wasm](tests/fea_reissner.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells) |
| [fea-reissner-plastic](tests/fea-reissner-plastic.csv) | 43 × 3/6/16/329 | ChMaterialShellReissner with a plasticity model derived from ChPlasticityReissner in the generator: dispatch of ComputeStress and ComputeStiffnessMatrix, the finite-difference elastoplastic tangent, CreatePlasticityData and the defaults, for symmetric, general and rotated orthotropic layers; the Wasm replay checks only the elastic layer law, because no plasticity model crosses the boundary and the model and its tangent run in JavaScript there | [Generator](../src/tests/rust/fea-reissner-plastic.sh) · [Rust](tests/fea_reissner_plastic.rs) · [Wasm](tests/fea_reissner_plastic.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells4) |
| [fea-reissner-mesh](tests/fea-reissner-mesh.csv) | 24 × 6/15/16/81 | Static linear step and ten linearized implicit Euler steps of a two-shell plate | [Generator](../src/tests/rust/fea-reissner-shell.sh) · [Rust](tests/fea_reissner.rs) · [Wasm](tests/fea_reissner.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells) |
| [fea-mixed-step](tests/fea-mixed-step.csv) | 61 × 10/16/17/22/302 | One ChMesh with xyz, xyzD, xyzDD and xyzrot nodes (ChElementTetraCorot_4, ChElementShellANCF_3423, ChElementShellANCF_3833, ChElementShellReissner4) and a ChBody joined by ChLinkNodeFrame and ChLinkNodeSlopeFrame, 40 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU in a ChSystemSMC | [Generator](../src/tests/rust/fea-mixed-step.sh) · [Rust](tests/fea_mixed_step.rs) · [Wasm](tests/fea_mixed_step.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step) |
| [fea-builder-ancf-3333](tests/fea-builder-ancf-3333.csv) | 40 × 8/12/129 | ChBuilderBeamANCF_3333::BuildBeam of three ChElementBeamANCF_3333 with middle nodes between two points, first node fixed, 30 steps under gravity of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU | [Generator](../src/tests/rust/fea-builder-ancf.sh) · [Rust](tests/fea_builder_ancf.rs) · [Wasm](tests/fea_builder_ancf.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-builder-ancf](tests/fea-builder-ancf.csv) | 39 × 7/15/123 | ChBuilderBeamANCF_3243::BuildBeam of four ChElementBeamANCF_3243 between two points with three nodal directions, first node fixed, 30 steps under gravity of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU | [Generator](../src/tests/rust/fea-builder-ancf.sh) · [Rust](tests/fea_builder_ancf.rs) · [Wasm](tests/fea_builder_ancf.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-mesh-contact](tests/fea-mesh-contact.csv) | 702 × 14/17/118 | A ChMesh of 2 × 2 ChElementShellANCF_3423 with a ChContactSurfaceNodeCloud falling on the box of a fixed ChBody, 100 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU in a ChSystemSMC with Bullet collision: node states, every contact (points, normal, distance, force) and the contact force and torque of the body | [Generator](../src/tests/rust/fea-mesh-contact.sh) · [Rust](tests/fea_mesh_contact.rs) · [Wasm](tests/fea_mesh_contact.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-mesh-contact-free](tests/fea-mesh-contact-free.csv) | 256 × 14/17/131 | The ChContactSurfaceNodeCloud of fea-mesh-contact on the box of a free ChBody that rises at 0.3 m/s and turns: node states, every contact, the contact force and torque of the body and its state | [Generator](../src/tests/rust/fea-mesh-contact.sh) `--free` · [Rust](tests/fea_mesh_contact.rs) · [Wasm](tests/fea_mesh_contact.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-contactables](tests/fea-contactables.csv) | 71 × 6/9/10/12/17/24/26/30/31/36/44/57/80/170 | The contactable proxies ChContactNodeXYZ, ChContactNodeXYZRot, ChContactNodeFieldXYZ, ChContactSegmentXYZ, ChContactSegmentXYZRot, ChContactTriangleXYZ, ChContactTriangleXYZRot, ChContactTriangleFieldXYZ and a collinear triangle on nodes with offsets, rotations and one fixed node: type, coordinates, state blocks and increments, four points (on, off and outside the face) with weights, contact point and speeds, residual and Q with and without torque, the Jacobian rows for both contact sides, and the ChLoadableUV blocks, ComputeNF and normals of the triangles. Four rotational segment queries use the corrected C++ offsets. Constructor and node replacement tests check solver registration (#516 and #517) | [Generator](../src/tests/rust/fea-contactables.sh) · [Rust](tests/fea_contactables.rs) · [Wasm](tests/fea_contactables.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-contact) |
| [fea-contact-surfaces](tests/fea-contact-surfaces.csv) | 69 × 7/8/9/10/11/16 | ChContactSurfaceSegmentSet::AddAllSegments over cable, ANCF 3243, ANCF 3333 and Euler beams (ownership of shared end nodes), ChContactSurfaceNodeCloud::AddNode, AddAllNodes and AddNodesFromNodeSet before and after DisableSelfCollisions (radii and collision families), and ChContactSurfaceMesh::ConstructFromTrimesh of two meshes with a non-manifold edge (node and edge ownership, wing nodes, families), with the counts, AABBs and OutputSimpleMesh | [Generator](../src/tests/rust/fea-contact-surfaces.sh) · [Rust](tests/fea_contact_surfaces.rs) · [Wasm](tests/fea_contact_surfaces.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-contact) |
| [fea-boundary-faces](tests/fea-boundary-faces.csv) | 508 × 6/9/16 | ChContactSurfaceMesh::AddFacesFromBoundary of a ChMesh with every element type that it reads (four-node and ten-node tetrahedra, hexahedra, ANCF 3423, 3443 and 3833, Reissner and BST shells, Euler beams, ANCF 3243 and 3333 beams and cables, with and without a draw shape) for both windings, with and without a sweep radius, beams and cables, twice on one surface, and of a ChFEModel with a ChFieldDisplacement3D of hexahedra and tetrahedra: nodes, node and edge ownership, wing nodes and radius of each face | [Generator](../src/tests/rust/fea-boundary-faces.sh) · [Rust](tests/fea_boundary_faces.rs) · [Wasm](tests/fea_boundary_faces.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-rest3) |
| [fea-mesh-files](tests/fea-mesh-files.csv) | 2003 × 6/10/12/15/16/18/21/27/77/147/228/327 | ChMeshFileLoader::ANCFShellFromGMFFile of Plate.mesh, Torus.mesh and a skew mesh with a scale, a position and a stretched rotation: nodes with director, average area and boundary mark, elements with dimensions; BSTShellFromObjFile of a cube, a tetrahedron, an edge of four triangles and an open surface: nodes, main and neighbour nodes, layer, and after a displacement the internal forces, the KRM matrices and the residual of all elements; ChMeshExporter::WriteMesh and WriteFrame of two meshes of cables, ANCF 3423 shells, ANCF 3813 bricks and a tetrahedron, with the [texts](tests/fea-mesh-files.txt) | [Generator](../src/tests/rust/fea-mesh-files.sh) · [Rust](tests/fea_mesh_files.rs) · [Wasm](tests/fea_mesh_files.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-rest3) |
| [fea-extruder-motion](tests/fea-extruder-motion.csv) | 720 × 30/43/56/69/82/95/108/121/134 | The same seven extruders between their Updates: each step of the ChSystemSMC with the ChLinkMotorLinearSpeed on the newest node, the Euler or IGA elements and gravity (position, rotation and velocities of the first and the newest three nodes, of all nodes for Euler beams and order 3) | [Generator](../src/tests/rust/fea-extruder.sh) · [Rust](tests/fea_extruder.rs) · [Wasm](tests/fea_extruder.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-core-system-rest) |
| [fea-extruder](tests/fea-extruder.csv) | 897 × 6/7/10/13/14/16/19/21 | ChExtruderBeamEuler and ChExtruderBeamIGA of order 1, 2 and 3 in a stepped ChSystemSMC, at an outlet at the origin, tilted and away from it, with the contact at the start, later and never: each Update with its new node, element, knots of the last elements, first row, motor frame and offset, and contact cloud | [Generator](../src/tests/rust/fea-extruder.sh) · [Rust](tests/fea_extruder.rs) · [Wasm](tests/fea_extruder.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-rest3) |
| [fea-node-links](tests/fea-node-links.csv) | 41 × 8/9/35/42/43/44/45 | ChLinkNodeFrame, ChLinkNodeFrameGeneric, ChLinkNodeSlopeFrame, ChLinkNodeNode and ChLinkNodeFace without a solver: Initialize (the four ChLinkNodeFace overloads), the attachment and direction setters in body and absolute coordinates, SetConstrainedCoords, SetAreaCoords and SetOffset, then the constraint counts, violations, link frames, reactions from the multipliers of IntStateScatterReactions, GetReaction1 and GetReaction2 | [Generator](../src/tests/rust/fea-node-links.sh) · [Rust](tests/fea_node_links.rs) · [Wasm](tests/fea_node_links.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-contact) |
| [fea-beam-iga-frame](tests/fea-beam-iga-frame.csv) | 15 × 5/10/80 | ChLinkBeamIGAFrame on three cubic ChElementBeamIGA (six ChNodeFEAxyzrot, open uniform knots) and a ChBody: Initialize at the body origin and at a position, SetAttachReferenceInAbsoluteCoords, Update after moving the body and the outlet; the active element, GetFrameBodyAbs, ConstraintsBiLoad_C, LoadConstraintJacobians, IntLoadConstraint_C and the reactions after ConstraintsFetch_react, read through the constraints in a ChSystemDescriptor | [Generator](../src/tests/rust/fea-beam-iga-frame.sh) · [Rust](tests/fea_beam_iga_frame.rs) · [Wasm](tests/fea_beam_iga_frame.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-contact) |
| [fea-tetra-faces](tests/fea-tetra-faces.csv) | 24 × 8/11/16/79 | ChTetrahedronFace on the four faces of a ChElementTetraCorot_4 of xyz nodes with state offsets and a fixed node: GetNode, ShapeFunctions, the loadable coordinates, sub-blocks and variables, the state blocks and increment, ComputeNF, ComputeNormal and IsTriangleIntegrationNeeded | [Generator](../src/tests/rust/fea-tetra-faces.sh) · [Rust](tests/fea_tetra_faces.rs) · [Wasm](tests/fea_tetra_faces.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-contact) |
| [fea-mesh-surface](tests/fea-mesh-surface.csv) | 5 × 8/26/38/56 | ChMeshSurface::AddFacesFromNodeSet on a ChMesh of two ChElementTetraCorot_4, a ChElementHexaCorot_8 and a ChElementShellANCF_3423 for five node sets: the ChTetrahedronFace, ChHexahedronFace and shell faces in element order with their corner nodes | [Generator](../src/tests/rust/fea-mesh-surface.sh) · [Rust](tests/fea_mesh_surface.rs) · [Wasm](tests/fea_mesh_surface.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-contact) |
| [fea-contact-mesh-load](tests/fea-contact-mesh-load.csv) | 17 × 6/11/38/58/69 | ChLoadContactSurfaceMesh on the ChContactSurfaceMesh that AddFacesFromBoundary builds from a ChElementTetraCorot_4 (one node fixed) and a ChElementShellReissner4: OutputSimpleMesh, InputSimpleForces with repeated and unknown vertices, GetForces and LoadIntLoadResidual_F, then SetContactMesh | [Generator](../src/tests/rust/fea-contact-mesh-load.sh) · [Rust](tests/fea_contact_mesh_load.rs) · [Wasm](tests/fea_contact_mesh_load.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-contact) |
| [fea-mixed-surface](tests/fea-mixed-surface.csv) | 48 × 15/16/103 | Three ChLoad<ChLoaderForceOnSurface> (ChLoaderUVatomic) on a ChElementShellANCF_3423 and a ChElementShellReissner4 with two fixed nodes each, in a ChLoadContainer without gravity, 40 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU | [Generator](../src/tests/rust/fea-mixed-surface.sh) · [Rust](tests/fea_mixed_surface.rs) · [Wasm](tests/fea_mixed_surface.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-mixed-face](tests/fea-mixed-face.csv) | 55 × 8/33 | Two ChElementTetraCorot_4 with a stiff and a plain ChLoad<ChLoaderPressure> on ChTetrahedronFace faces in a ChLoadContainer, 50 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU | [Generator](../src/tests/rust/fea-mixed-face.sh) · [Rust](tests/fea_mixed_face.rs) · [Wasm](tests/fea_mixed_face.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-mixed-gradient](tests/fea-mixed-gradient.csv) | 45 × 15/16/70 | Two ChLoadNodeXYZBodySpring between the ChNodeFEAxyzD nodes of a ChElementShellANCF_3423 and a free ChBody, 40 steps of ChTimestepperEulerImplicitLinearized: the compiled rows of ChLoadNodeXYZBody (ChLoadsNodeXYZ.cpp:192-193, 220-224), whose body turns free of the spring torque; the port gives the body its force and torque | [Generator](../src/tests/rust/fea-mixed-gradient.sh) · [Rust](tests/fea_mixed_gradient.rs) · [Wasm](tests/fea_mixed_gradient.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-mixed-loads](tests/fea-mixed-loads.csv) | 67 × 9/16/87 | Three ChLoadNodeXYZBodySpring (two stiff) between a ChElementTetraCorot_4 and a free ChBody, a ChLoadNodeXYZRotBodyBushingMate and a ChLoadNodeXYZRotBodyBushingGeneric between two ChNodeFEAxyzrot and the body, in a ChLoadContainer, 60 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU | [Generator](../src/tests/rust/fea-mixed-loads.sh) · [Rust](tests/fea_mixed_loads.rs) · [Wasm](tests/fea_mixed_loads.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step2) |
| [fea-xyz-body-bushing](tests/fea-xyz-body-bushing.csv) | 102 × 46 | ChLoadNodeXYZBodyBushing between nodes of a ChElementTetraCorot_4 and a free ChBody: ChFunctionInterp force tables, clamped and extrapolated, and the default zero function, in the frame of the constructor and in a turned application frame, 50 steps of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU, the first bushing stiff and plain, with GetForce | [Generator](../src/tests/rust/fea-xyz-body-bushing.sh) · [Rust](tests/fea_xyz_body_bushing.rs) · [Wasm](tests/fea_xyz_body_bushing.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step3) |
| [fea-linearized-damping](tests/fea-linearized-damping.csv) | 240 × 40 | The free ChBody, ChElementTetraCorot_4 and three ChLoadNodeXYZBodySpring of fea-mixed-loads (no bushings), the second spring stiff and plain with rest length 0.1, 60 ms of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU in steps of 1 ms and 0.1 ms: the double damping of forces with a damping Jacobian | [Generator](../src/tests/rust/fea-linearized-damping.sh) · [Rust](tests/fea_linearized_damping.rs) · [Wasm](tests/fea_linearized_damping.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step3) |
| [fea-mixed-mate](tests/fea-mixed-mate.csv) | 61 × 10/16/17/22/302 | The mesh of fea-mixed-step with the Reissner edge held to the body by two ChLinkMateFix links on xyzrot nodes | [Generator](../src/tests/rust/fea-mixed-step.sh) · [Rust](tests/fea_mixed_step.rs) · [Wasm](tests/fea_mixed_step.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step) |
| [fea-mixed-pressure](tests/fea-mixed-pressure.csv) | 61 × 10/16/17/22/302 | The mesh of fea-mixed-step with ChLoaderPressure loads on the ANCF 3423, ANCF 3833 and Reissner shells in a ChLoadContainer | [Generator](../src/tests/rust/fea-mixed-step.sh) · [Rust](tests/fea_mixed_step.rs) · [Wasm](tests/fea_mixed_step.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step) |
| [fea-mixed-rows](tests/fea-mixed-rows.csv) | 2 × 25 | The load Q of a ChLoaderPressure on a ChElementShellANCF_3423 with its second node fixed and the residual rows of ChLoad::LoadIntLoadResidual_F, which hands the free nodes the rows of earlier nodes | [Generator](../src/tests/rust/fea-mixed-step.sh) · [Rust](tests/fea_mixed_step.rs) · [Wasm](tests/fea_mixed_step.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step) |
| [fea-mixed-state](tests/fea-mixed-state.csv) | 19 × 3/5/8/14/21/85/86/87 | The state functions of the ChMesh of fea-mixed-step: counts, gather, increment, residuals with and without gravity, applied loads, mass products, lumped mass, mass properties, call counts, force accumulators and surfaces | [Generator](../src/tests/rust/fea-mixed-step.sh) · [Rust](tests/fea_mesh_state.rs) · [Wasm](tests/fea_mesh_state.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-system-mesh) |
| [fea-mesh-reset](tests/fea-mesh-reset.csv) | 77 × 6/10/16/17/22/28/136/275 | ChMesh with one element of each of eight kinds: ResetInitialization in a deformed and moving state (forces before and after, five steps, a second reset), a mesh built in that state, IsCollisionEnabled, the timers and SyncCollisionModels | [Generator](../src/tests/rust/fea-mesh-reset.sh) · [Rust](tests/fea_mesh_reset.rs) · [Wasm](tests/fea_mesh_reset.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-core-system-rest) |
| [fea-mixed-checkpoint](tests/fea-mixed-checkpoint.csv) | 26 × 2/83/85/87/171 | ChMesh::SaveInternalState and LoadInternalState of the ChMesh of fea-mixed-step: the block before the first step and after ten steps, the state and accelerations there, and ten more steps of the same mesh and of a new one that loaded them | [Generator](../src/tests/rust/fea-mixed-step.sh) · [Rust](tests/fea_mesh_checkpoint.rs) · [Wasm](tests/fea_mesh_checkpoint.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-system-mesh) |
| [system-mesh-beam](tests/system-mesh-beam.csv) | 63 × 96/100 | A ChMesh and a ChBody in one ChSystemSMC, 20 steps each: three ChElementCableANCF held to a moving body by ChLinkNodeFrame and ChLinkNodeSlopeFrame, three ChElementBeamEuler held by ChLinkMateFix, and a body hanging on a cable; positions, velocities and accelerations of every node | [Design and measured errors](SYSTEM_MESH.md) · [Generator](../src/tests/rust/system-mesh-beam.sh) · [Rust](tests/system_mesh_beam.rs) · [Wasm](tests/system_mesh.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-system-mesh) |
| [system-constraint-rows](tests/system-constraint-rows.csv) | 72 × 53/74/95/116/137/158/179/305 | The constraint rows of a ChSystem for each link type and for four links together, at three poses: counts, C, Ct, Cq, clamped and scaled loads, scattered and gathered multipliers, descriptor right-hand sides and fetched reactions | [Generator](../src/tests/rust/system-constraint-rows.sh) · [Rust](tests/system_constraint_rows.rs) · [Wasm](tests/system_constraint_rows.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-system-mesh) |
| [system-output-motor](tests/system-output-motor.csv) | 141 × 4 | ASCII frames from ChSystem::WriteOutput for a rotation speed motor with a 0.35 rad offset. Step, measured angle, speed and torque through forward and reverse turns. Both ports restart from a checkpoint at step 48 before reversing. | [Rust](tests/system_output.rs) · [Wasm](tests/system_output.mjs) | [Generator](../src/tests/rust/system-output-motor.sh) |
| [system-items](tests/system-items.csv) | 17 × 46 | The item lists of a ChSystem after each of 16 edits: counts, searches by name, order of the links, lines of ShowHierarchy, IsUpdated, ComputeCollisions, calls of CustomEndOfStep, batch items that a step adds, a custom collision callback, and the state of an external item and a body | [Generator](../src/tests/rust/system-items.sh) · [Rust](tests/system_items.rs) · [Wasm](tests/system_items.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-system-mesh) |
| [system-copy](tests/system-copy.csv) | 26 × 17/27 | ChSystem::Create and Clone of an NSC and an SMC system: the settings of a new system, of one with items, of its copy and of the copy of the copy, and eight steps of a body in the copy | [Generator](../src/tests/rust/system-copy.sh) · [Rust](tests/system_copy.rs) · [Wasm](tests/system_copy.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-system-mesh) |
| [fea-ancf-shell-material](tests/fea-ancf-shell-material.csv) | 4 × 48 | ChMaterialShellANCF matrix of elastic coefficients for isotropic and orthotropic materials | [Generator](../src/tests/rust/fea-ancf-shell.sh) · [Rust](tests/fea_ancf_shell.rs) · [Wasm](tests/fea_ancf_shell.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells) |
| [fea-ancf-shell-element](tests/fea-ancf-shell-element.csv) | 162 × 16/19/29/31/65/85/1818 | ChElementShellANCF_3423: layer set-up, mass, internal forces with EAS, ANS and damping, K, R and M in six states of three layered elements, sections, gravity, shape data and loads | [Generator](../src/tests/rust/fea-ancf-shell.sh) · [Rust](tests/fea_ancf_shell.rs) · [Wasm](tests/fea_ancf_shell.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells) |
| [fea-ancf-shell-mesh](tests/fea-ancf-shell-mesh.csv) | 24 × 6/8/12/75 | Static linear step and ten linearized implicit Euler steps of a two-shell plate under gravity | [Generator](../src/tests/rust/fea-ancf-shell.sh) · [Rust](tests/fea_ancf_shell.rs) · [Wasm](tests/fea_ancf_shell.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells) |
| [fea-ancf-3443-element](tests/fea-ancf-3443-element.csv) | 196 × 13/16/25/39/53/56/73/109/244/2306/4612 | ChElementShellANCF_3443 with both internal force methods: layer matrices, shape functions, mass, gravity, internal forces with and without damping, K and R in six states of five elements, strain and stress sections, loads and section points | [Generator](../src/tests/rust/fea-ancf-3443.sh) · [Rust](tests/fea_ancf_3443.rs) · [Wasm](tests/fea_ancf_3443.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-3443-mesh](tests/fea-ancf-3443-mesh.csv) | 40 × 6/15/18/148 | Static linear step and ten linearized implicit Euler steps of a two-shell plate under gravity, for both methods | [Generator](../src/tests/rust/fea-ancf-3443.sh) · [Rust](tests/fea_ancf_3443.rs) · [Wasm](tests/fea_ancf_3443.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-3833-element](tests/fea-ancf-3833-element.csv) | 189 × 13/16/25/39/77/80/105/157/364/5186/10372 | ChElementShellANCF_3833 with both internal force methods: layer matrices, shape functions, mass, gravity, internal forces with and without damping, K and R in six states of five elements, strain and stress sections, loads and section points | [Generator](../src/tests/rust/fea-ancf-3833.sh) · [Rust](tests/fea_ancf_3833.rs) · [Wasm](tests/fea_ancf_3833.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-3833-mesh](tests/fea-ancf-3833-mesh.csv) | 61 × 10/12/15/238 | Static linear step and ten linearized implicit Euler steps of a two-element eight-node plate under gravity, for both methods | [Generator](../src/tests/rust/fea-ancf-3833.sh) · [Rust](tests/fea_ancf_3833.rs) · [Wasm](tests/fea_ancf_3833.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-beam-material](tests/fea-ancf-beam-material.csv) | 6 × 3/101 | ChMaterialBeamANCF: D0, Dv, E_eps and E_eps_Nu of isotropic and orthotropic materials, shear correction factors that differ, and the Poisson ratio 0.5 where Chrono divides by zero | [Generator](../src/tests/rust/fea-ancf-beam.sh) · [Rust](tests/fea_ancf_beam.rs) · [Wasm](tests/fea_ancf_beam.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-beam-3243-element](tests/fea-ancf-beam-3243-element.csv) | 159 × 12/15/24/29/31/38/61/124/578/1156 | ChElementBeamANCF_3243 with both internal force methods: shape functions, mass, gravity, internal forces with and without damping, K and R in six states of five elements (case 4 has different shear correction factors and is replayed with the compiled pairing), strain and stress, line and volume loads, section points and tangents | [Generator](../src/tests/rust/fea-ancf-beam.sh) · [Rust](tests/fea_ancf_beam.rs) · [Wasm](tests/fea_ancf_beam.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-beam-3243-mesh](tests/fea-ancf-beam-3243-mesh.csv) | 31 × 4/15/18/76 | Static linear step and ten linearized implicit Euler steps of a two-element cantilever under gravity, for both methods | [Generator](../src/tests/rust/fea-ancf-beam.sh) · [Rust](tests/fea_ancf_beam.rs) · [Wasm](tests/fea_ancf_beam.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-beam-3333-element](tests/fea-ancf-beam-3333-element.csv) | 159 × 12/15/24/32/34/42/67/139/731/1462 | ChElementBeamANCF_3333 with both internal force methods: shape functions, mass, gravity, internal forces with and without damping, K and R in six states of five elements (case 4 has different shear correction factors and is replayed with the compiled pairing), strain and stress, line and volume loads, section points and tangents | [Generator](../src/tests/rust/fea-ancf-beam.sh) · [Rust](tests/fea_ancf_beam.rs) · [Wasm](tests/fea_ancf_beam.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-beam-3333-mesh](tests/fea-ancf-beam-3333-mesh.csv) | 37 × 5/12/15/94 | Static linear step and ten linearized implicit Euler steps of a two-element cantilever of three-node beams under gravity, for both methods | [Generator](../src/tests/rust/fea-ancf-beam.sh) · [Rust](tests/fea_ancf_beam.rs) · [Wasm](tests/fea_ancf_beam.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells2) |
| [fea-ancf-3843-element](tests/fea-ancf-3843-element.csv) | 152 × 11/14/25/39/101/103/108/137/484/9218/18436 | ChElementHexaANCF_3843 with both internal force methods: material matrix, shape functions, mass, gravity, internal forces with and without damping, K and R in six states of four elements, strain and stress, volume loads and points | [Generator](../src/tests/rust/fea-ancf-3843.sh) · [Rust](tests/fea_ancf_3843.rs) · [Wasm](tests/fea_ancf_3843.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells3) |
| [fea-ancf-3813-element](tests/fea-ancf-3813-element.csv) | 80 × 9/29/30/36/37/578/1212 | ChElementHexaANCF_3813, linear elastic and Mooney-Rivlin: shape functions, mass, gravity, internal forces, K, R and the enhanced assumed strain parameters in six states of four elements (two skewed), volume loads | [Generator](../src/tests/rust/fea-ancf-3813.sh) · [Rust](tests/fea_ancf_3813.rs) · [Wasm](tests/fea_ancf_3813.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells3) |
| [fea-ancf-3813-mesh](tests/fea-ancf-3813-mesh.csv) | 58 × 6/9/10/76 | Static linear step and ten linearized implicit Euler steps of a two-brick cantilever under gravity, for the linear and the Mooney-Rivlin law | [Generator](../src/tests/rust/fea-ancf-3813.sh) · [Rust](tests/fea_ancf_3813.rs) · [Wasm](tests/fea_ancf_3813.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells3) |
| [fea-ancf-3813-9-plastic](tests/fea-ancf-3813-9-plastic.csv) | 137 × 5/16/22/38/69/86/101/1271 | ChElementHexaANCF_3813_9 with the Hencky strain: elastic, J2 (hardening and perfect), Drucker-Prager of types 1 to 3 (one with zero friction and dilatancy) and Drucker-Prager with cap (axis ratios above and below one) and its hardening table along loaded, unloaded, reversed and reloaded paths; internal forces, plastic state, K + 0.5 R, checkpoint and restore, a throw at the iteration limit and a Drucker-Prager Newton stop below rounding | [Generator](../src/tests/rust/fea-ancf-3813-9-plastic.sh) · [Rust](tests/fea_ancf_3813_9_plastic.rs) · [Wasm](tests/fea_ancf_3813_9_plastic.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells4) |
| [fea-ancf-3813-9-element](tests/fea-ancf-3813-9-element.csv) | 60 × 6/38/39/45/49/1091/2280 | ChElementHexaANCF_3813_9 with the Green-Lagrange strain: shape functions, mass, gravity, volume loads, internal forces, K and R in six states of three elements | [Generator](../src/tests/rust/fea-ancf-3813-9.sh) · [Rust](tests/fea_ancf_3813_9.rs) · [Wasm](tests/fea_ancf_3813_9.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells3) |
| [fea-ancf-3813-9-mesh](tests/fea-ancf-3813-9-mesh.csv) | 40 × 5/9/11/111 | Static linear step and ten linearized implicit Euler steps of elements with a central curvature node | [Generator](../src/tests/rust/fea-ancf-3813-9.sh) · [Rust](tests/fea_ancf_3813_9.rs) · [Wasm](tests/fea_ancf_3813_9.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells3) |
| [fea-ancf-3843-mesh](tests/fea-ancf-3843-mesh.csv) | 58 × 10/15/18/292 | Static linear step and ten linearized implicit Euler steps of a two-brick cantilever under gravity, for both methods | [Generator](../src/tests/rust/fea-ancf-3843.sh) · [Rust](tests/fea_ancf_3843.rs) · [Wasm](tests/fea_ancf_3843.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-shells3) |
| [fea-spring](tests/fea-spring.csv) | 6 × 3/144 | ChElementSpring forces, tangent and a zero rest length | [Generator](../src/tests/rust/fea-spring.sh) · [Rust](tests/fea_spring.rs) · [Wasm](tests/fea_spring.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-solids) |
| [fea-polar](tests/fea-polar.csv) | 45 × 30 | ChPolarDecomposition and PolarDecomposition: fifteen matrices (rotations near and at a half turn, stretches from 1e-3 to 1e3, reflections, tiny and large entries, rank 0, 1 and 2) through the wrapper, which ignores its tolerance, and through the wrapped class at 1e-6 and 1e-12 | [Generator](../src/tests/rust/fea-polar.sh) · [Rust](tests/fea_polar.rs) · [Wasm](tests/fea_polar.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-core-fea) |
| [fea-tetra10-corot](tests/fea-tetra10-corot.csv) | 15 × 979/1026 | ChElementTetraCorot_10 with ChContinuumElastic and Rayleigh damping: volume, stiffness, shape functions and load of a straight, a curved and a nu = 0 element; rotation, internal forces, KRM, strain and stress in four states each (at rest, rotated, near a half turn, inverted), replayed with the compiled Jacobian | [Generator](../src/tests/rust/fea-tetra10-corot.sh) · [Rust](tests/fea_tetra10_corot.rs) · [Wasm](tests/fea_tetra10_corot.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-core-fea) |
| [fea-bar-element](tests/fea-bar-element.csv) | 6 × 108 | ChElementBar: rest length, mass, current length, strain, stress and force in tension, compression, at rest, with axial and transverse speeds and a long rotated bar; internal forces, lumped nodal masses and two KRM matrices | [Generator](../src/tests/rust/fea-bar-element.sh) · [Rust](tests/fea_bar_element.rs) · [Wasm](tests/fea_bar_element.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-core-fea) |
| [fea-bar-step](tests/fea-bar-step.csv) | 122 × 50 | ChElementBar in ChTimestepperEulerImplicitLinearized with ChSolverSparseLU: four bars, a ChElementTetraCorot_4 and a ChBody on a ChLinkNodeFrame, 60 steps of 1 ms with a fixed node at rest and with a retained velocity, states and bar forces; DoStaticLinear of a tripod, twice | [Generator](../src/tests/rust/fea-bar-step.sh) · [Rust](tests/fea_bar_step.rs) · [Wasm](tests/fea_bar_step.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-fea-step3) |
| [fea-cable-element](tests/fea-cable-element.csv) | 116 × 15/16/32/160/327 | ChElementCableANCF with ChBeamSectionCableANCF: mass, gravity, shape functions, internal forces and KRM matrices in four states of four elements (sections by diameter and by area and inertia, damping on, below its threshold and negative, straight and curved references, a rigid quarter turn), section frames, velocities and strains, line and volume loads | [Generator](../src/tests/rust/fea-cable-element.sh) · [Rust](tests/fea_cable_element.rs) · [Wasm](tests/fea_cable_element.mjs) | [branch](https://github.com/danielsimonjr/chrono-rs/tree/rust-core-fea) |
| [fea-smc](tests/fea-smc.csv) | 64 × 52 | Hooke sliding and separation | [Rust](tests/fea_smc.rs) · [Wasm](tests/fea_smc.mjs) | [#154](https://github.com/danielsimonjr/chrono_rs/pull/154) |
| [fea-smc-laws](tests/fea-smc-laws.csv) | 192 × 53 | Six smooth contact configurations with distinct materials | [Rust](tests/fea_smc_laws.rs) · [Wasm](tests/fea_smc_laws.mjs) | [#155](https://github.com/danielsimonjr/chrono_rs/pull/155) |
| [smc-physical](tests/smc-physical.csv) | 322 × 31 | ChContactForcePhysicalSMC: Hooke and Hertz, None and OneStep, slip threshold edge and floor, damping clamp, Coulomb cap, float rounding of the composite and every rejection in C++ order | [Rust](tests/smc_physical.rs) · [Wasm](tests/smc_physical.mjs) | [Generator](../src/tests/rust/smc-physical.sh) |
| [smc-physical-step](tests/smc-physical-step.csv) | 2000 × 16 | ChContactForcePhysicalSMC installed in a ChSystemSMC step (SetContactForceTorqueAlgorithm): a sphere on a box sliding into rolling, rolling under tilted gravity, backspun under the None model, stopped by a slip threshold of 0.5 m/s and bouncing off, Hooke and Hertz | [Rust](tests/smc_physical_step.rs) · [Wasm](tests/smc_physical_step.mjs) | [Generator](../src/tests/rust/smc-physical-step.sh) |
| [fea-smc-linked](tests/fea-smc-linked.csv) | 32 × 61 | Contact with a mass linked to the moving tip | [Rust](tests/fea_smc_linked.rs) · [Wasm](tests/fea_smc_linked.mjs) | [#156](https://github.com/danielsimonjr/chrono_rs/pull/156) |
| [fea-smc-face](tests/fea-smc-face.csv) | 32 × 61 | Contact with a mass offset from a moving face | [Rust](tests/fea_smc_face.rs) · [Wasm](tests/fea_smc_face.mjs) | [#156](https://github.com/danielsimonjr/chrono_rs/pull/156) |
| [core-basis](tests/core-basis.csv) | 31 × 16/22/30/32 | Local weights and derivatives for several degrees and knot counts | [Rust](tests/core_basis.rs) · [Wasm](tests/core_basis.mjs) | [#157](https://github.com/danielsimonjr/chrono_rs/pull/157) |
| [core-bspline](tests/core-bspline.csv) | 147 × 8 | Scalar B-splines, interpolation and derivatives | [Rust](tests/core_bspline.rs) · [Wasm](tests/core_bspline.mjs) | [#157](https://github.com/danielsimonjr/chrono_rs/pull/157) |
| [core-cubic](tests/core-cubic.csv) | 108 × 9 | All nine pairs of endpoint conditions | [Rust](tests/core_cubic.rs) · [Wasm](tests/core_cubic.mjs) | [#157](https://github.com/danielsimonjr/chrono_rs/pull/157) |
| [core-quadrature](tests/core-quadrature.csv) | 46 × 3 | Intervals, rectangles, boxes and unit simplices | [Rust](tests/core_quadrature.rs) · [Wasm](tests/core_quadrature.mjs) | [#157](https://github.com/danielsimonjr/chrono_rs/pull/157) |
| [core-nurbs](tests/core-nurbs.csv) | 85 × 9 | Rational curves, knot derivatives and chord-length estimates | [Rust](tests/core_nurbs.rs) · [Wasm](tests/core_nurbs.mjs) | [#157](https://github.com/danielsimonjr/chrono_rs/pull/157) |
| [core-rotation](tests/core-rotation.csv) | 40 × 54 | Four angle sequences, quaternions and Rodrigues parameters | [Rust](tests/core_rotation.rs) · [Wasm](tests/core_rotation.mjs) | [#157](https://github.com/danielsimonjr/chrono_rs/pull/157) |
| [core-line](tests/core-line.csv) | 61 × 11 | Open, closed and reopened curves, length and projection | [Rust](tests/core_line.rs) · [Wasm](tests/core_line.mjs) | [#158](https://github.com/danielsimonjr/chrono_rs/pull/158) |
| [core-orientation](tests/core-orientation.csv) | 60 × 12 | Quaternion paths, local angular velocity and acceleration | [Rust](tests/core_orientation.rs) · [Wasm](tests/core_orientation.mjs) | [#158](https://github.com/danielsimonjr/chrono_rs/pull/158) |
| [core-surface](tests/core-surface.csv) | 100 × 24 | Unequal degrees, rational patches, normals and partials | [Rust](tests/core_surface.rs) · [Wasm](tests/core_surface.mjs) | [#158](https://github.com/danielsimonjr/chrono_rs/pull/158) |
| [core-gauss](tests/core-gauss.csv) | 131 × 7 | FEA point numbers, coordinates and weights | [Rust](tests/core_gauss.rs) · [Wasm](tests/core_gauss.mjs) | [#158](https://github.com/danielsimonjr/chrono_rs/pull/158) |
| [core-sparsity](tests/core-sparsity.csv) | 6 × 24/26 | Fixed-pattern scatter, structural zeros and products | [Rust](tests/core_sparsity.rs) · [Wasm](tests/core_sparsity.mjs) | [#158](https://github.com/danielsimonjr/chrono_rs/pull/158) |
| [core-inertia](tests/core-inertia.csv) | 48 × 39 | Three assemblies under an offset force | [Rust](tests/core_inertia.rs) · [Wasm](tests/core_inertia.mjs) | [#158](https://github.com/danielsimonjr/chrono_rs/pull/158) |
| [core-contact-material](tests/core-contact-material.csv) | 102 × 28/37/45/99 | NSC and SMC composites under the default and an all-override strategy, defaults and CreateMaterial | [Rust](tests/core_contact_material.rs) · [Wasm](tests/core_contact_material.mjs) | [Generator](../src/tests/rust/core-contact-material.sh) |
| [core-mass-properties](tests/core-mass-properties.csv) | 80 × 5/7/13/23/24/28/37/59/81/125 | ChInertiaUtils rotation, translation and clusters, the shift matrix and a void that cancels the mass | [Rust](tests/core_mass_properties.rs) · [Wasm](tests/core_mass_properties.mjs) | [Generator](../src/tests/rust/core-mass-properties.sh) |
| [core-body-identity](tests/core-body-identity.csv) | 38 × 6 | ChObj identity of ChBody objects in a system: identifiers, default names, tags, the ChBody copy constructor, a step, SearchBody and SearchBodyID | [Rust](tests/core_body_identity.rs) · [Wasm](tests/core_body_identity.mjs) | [Generator](../src/tests/rust/core-body-identity.sh) |
| [core-inactive-body](tests/core-inactive-body.csv) | 4490 × 23 | Fixed and sleeping ChBody objects in a ChSystem: stored velocities of a fixed body read by a TSDA and by SMC contacts (conveyor) and ignored by NSC with the default restitution, the stored acceleration of an asleep body, fix and release, SetSleeping, TrySleeping after 0.6 s, ManageSleepingBodies waking through a spring, and a sphere asleep on a fixed floor | [Rust](tests/core_inactive_body.rs) · [Wasm](tests/core_inactive_body.mjs) | [Generator](../src/tests/rust/core-inactive-body.sh) |
| [core-sleeping-joints](tests/core-sleeping-joints.csv) | 3000 × 17 | ChSystem::ManageSleepingBodies with links: two bodies joined by a ChLinkDistance fall asleep together and the rod leaves the solve, a rod wakes an asleep body, and a rod to a fixed body keeps a slow body awake | [Rust](tests/core_sleeping_joints.rs) · [Wasm](tests/core_sleeping_joints.mjs) | [Generator](../src/tests/rust/core-sleeping-joints.sh) |
| [core-sleeping-order](tests/core-sleeping-order.csv) | 480 × 17 | ChSystem::ManageSleepingBodies visits joints, springs and torsion links in the order they were added: a ChLinkTSDA or ChLinkRSDA A-B added before or after a ChLinkDistance B-C, with A and B asleep and C moving | [Rust](tests/core_sleeping_order.rs) · [Wasm](tests/core_sleeping_order.mjs) | [Generator](../src/tests/rust/core-sleeping-order.sh) |
| [core-system-timestepper](tests/core-system-timestepper.csv) | 280 × 23 | ChSystem::SetTimestepperType on a ChSystemNSC without contacts: EULER_IMPLICIT_LINEARIZED, EULER_EXPLICIT_II, RUNGE_KUTTA, HEUN and LEAPFROG on a free spinning body, a rod pendulum (sparse QR) and a ChLinkTSDA, 20 steps each | [Rust](tests/core_system_timestepper.rs) · [Wasm](tests/core_system_timestepper.mjs) | [Generator](../src/tests/rust/core-system-timestepper.sh) |
| [core-system-implicit](tests/core-system-implicit.csv) | 423 × 4/30 | ChSystem::SetTimestepperType with EULER_IMPLICIT, EULER_IMPLICIT_PROJECTED, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED, NEWMARK and HHT on a ChSystemNSC without contacts: a free spinning body, a rod pendulum (sparse QR) and a ChLinkTSDA, then the rod with steps of 0.02 s and changed Newton settings (SetMaxIters, SetRelTolerance, SetAbsTolerances, SetAlpha, SetGammaBeta), 20 steps each with the iteration, set-up, solve and terminated counts; HHT under ChSolverPSOR reaches its smallest step and throws | [Rust](tests/core_system_implicit.rs) · [Wasm](tests/core_system_implicit.mjs) | [Generator](../src/tests/rust/core-system-implicit.sh) |
| [core-system-matrices](tests/core-system-matrices.csv) | 110 × 5 | ChSystem::GetMassMatrix, GetStiffnessMatrix, GetDampingMatrix, GetConstraintJacobianMatrix and WriteSystemMatrices on a ChSystemNSC with a ground, two bodies joined by two ChLinkDistance, a ChLinkTSDA and a sleeping body, at the start and with both bodies moved: sizes, nonzero entries and the values of the written files | [Rust](tests/core_system_matrices.rs) · [Wasm](tests/core_system_matrices.mjs) | [Generator](../src/tests/rust/core-system-matrices.sh) |
| [core-system-settings](tests/core-system-settings.csv) | 16 × 4 | ChSystem::GetGravitationalAcceleration, SetGravityX, SetGravityY, SetGravityZ, SetNumThreads with its three getters, SetChTime with one step of a free ChBody from a set clock, SetName with GetName, and GetNumShafts, GetNumShaftsSleeping, GetNumShaftsFixed and GetNumShaftsTotal with a sleeping body on a ChSystemNSC | [Rust](tests/core_system_settings.rs) · [Wasm](tests/core_system_settings.mjs) | [Generator](../src/tests/rust/core-system-settings.sh) |
| [core-system-shafts](tests/core-system-shafts.csv) | 48 × 25 | ChSystem::AddShaft, RemoveShaft, RemoveAllShafts, SearchShaft, GetShafts and the shaft counts, with a ChShaftsGear and a ChShaftBodyRotation that Add takes, stepped in one solve with a free body. The separate [HMMWV exchange](tests/vehicle-train.md) checks the shared Wasm train, mixed shaft IDs and restart against native Rust. | [Rust](tests/core_system_shafts.rs) · [Wasm](tests/core_system_shafts.mjs) | [Generator](../src/tests/rust/core-system-shafts.sh) |
| [core-body-update](tests/core-body-update.csv) | 4 × 157 | `ChBody::Update` at four times without a step, with each set of update flags and once above the speed limits: the body, two markers and three forces | [Rust](tests/core_marker_force.rs) · [Wasm](tests/core_marker_force.mjs) | [Generator](../src/tests/rust/core-marker-force.sh) |
| [core-marker-force](tests/core-marker-force.csv) | 40 × 188 | ChMarker motion laws, ImposeRelativeTransform (also with an axis of length 1.53), ImposeAbsoluteTransform, UpdatedExternalTime and GetAbsFrame, and ChForce (FORCE and TORQUE, BODY and WORLD frames and directions, SetFrame, SetAlignment, GetQf, GetBodyForceTorque) on a free body, with AddMarker, AddForce, RemoveMarker, RemoveForce, SearchMarker, SearchForce, GetMarkers and GetForces | [Rust](tests/core_marker_force.rs) · [Wasm](tests/core_marker_force.mjs) | [Generator](../src/tests/rust/core-marker-force.sh) |
| [core-cluster-spheres](tests/core-cluster-spheres.csv) | 5 × 28 | ChBodyEasyClusterOfSpheres mass, inertia and collision sphere centers relative to the barycenter | [Rust](tests/core_cluster_spheres.rs) · [Wasm](tests/core_cluster_spheres.mjs) | [Generator](../src/tests/rust/core-cluster-spheres.sh) |
| [body-easy-cylinder](tests/body-easy-cylinder.csv) | 12 × 22 | ChBodyEasyCylinder along each ChAxis: mass, inertia, the contact with a ball beside it on each body axis and the free motion | [Rust](tests/body_easy_cylinder.rs) · [Wasm](tests/body_easy_cylinder.mjs) | [Generator](../src/tests/rust/body-easy-cylinder.sh) |
| [body-easy-mesh](tests/body-easy-mesh.csv) | 7 × 27 | ChBodyEasyMesh mass, center of mass, inertia, contact distance and motion of the reference frame | [Rust](tests/body_easy_mesh.rs) · [Wasm](tests/body_easy_mesh.mjs) | [Generator](../src/tests/rust/body-easy-mesh.sh) |
| [core-update-flags](tests/core-update-flags.csv) | 864 × 4 | UpdateFlags of ChUpdateFlags.h: the six constants and operator|, operator&, operator^, operator~, operator|=, operator&=, operator^= and has_flag over 121 pairs of 8-bit sets | [Rust](tests/core_update_flags.rs) · [Wasm](tests/core_update_flags.mjs) | [Generator](../src/tests/rust/core-update-flags.sh) |
| [core-gravity-update](tests/core-gravity-update.csv) | 30 × 8 | Gravity and mass changed between steps of a ChSystemNSC and a ChSystemSMC: the weight cached at ChSystem::Update, an NSC step with contacts, ForceUpdate, a body added and a mass changed | [Rust](tests/core_gravity_update.rs) · [Wasm](tests/core_gravity_update.mjs) | [Generator](../src/tests/rust/core-gravity-update.sh) |
| [core-collision-switch](tests/core-collision-switch.csv) | 1560 × 20 | ChBody::EnableCollision during a run of ChSystemNSC and ChSystemSMC: a floor, a box and a sphere of a stack disabled and enabled in turn, a body that starts disabled, three bodies enabled between two steps, and ChCollisionSystem::RayHit through a disabled body | [Rust](tests/core_collision_switch.rs) · [Wasm](tests/core_collision_switch.mjs) | [Generator](../src/tests/rust/core-collision-switch.sh) |
| [core-body-inertia](tests/core-body-inertia.csv) | 404 × 36 | ChBody::GetInertiaXX, GetInertiaXY, GetInvInertia and ComputeQInertia of tensors with products of inertia; five bodies with such a tensor (no shape, sphere, box, capsule, cylinder) that spin and fall on a floor under ChSystemNSC, and ChBody::ForceToRest | [Rust](tests/core_body_inertia.rs) · [Wasm](tests/core_body_inertia.mjs) | [Generator](../src/tests/rust/core-body-inertia.sh) |
| [core-remove](tests/core-remove.csv) | 470 × 21 | ChSystem::RemoveBody and RemoveLink during a run of ChSystemNSC with sleeping allowed: a sphere, a box and a hanging body, a rod, a spherical mate, a ChLinkTSDA and a ChLinkRSDA, a body added afterwards, and GetNumBodies, GetNumBodiesActive, GetNumBodiesSleeping, GetNumBodiesFixed and GetNumLinks | [Rust](tests/core_remove.rs) · [Wasm](tests/core_remove.mjs) | [Generator](../src/tests/rust/core-remove.sh) |
| [core-remove-all](tests/core-remove-all.csv) | 30 × 16 | ChSystem::RemoveAllLinks and RemoveAllBodies on a ChSystemNSC: a rod pendulum and a body on a ChLinkTSDA lose their links after 10 steps and their bodies after 20, then an added body falls; time, GetNumBodies, GetNumLinks, positions and velocities | [Rust](tests/core_remove_all.rs) · [Wasm](tests/core_remove_all.mjs) | [Generator](../src/tests/rust/core-remove-all.sh) |
| [core-remove-index](tests/core-remove-index.csv) | 27 × 5 | ChSystem::RemoveBody at the start, the middle and the end of the body list of a ChSystemNSC, then two AddBody calls: position in ChAssembly::GetBodies, mass, ChBody::GetIndex and GetNumBodies after each change | [Rust](tests/core_remove_index.rs) · [Wasm](tests/core_remove_index.mjs) | [Generator](../src/tests/rust/core-remove-index.sh) |
| [core-inactive-load](tests/core-inactive-load.csv) | 1204 × 15 | A ChLoadBodyBodyBushingGeneric reads the stored velocity and angular velocity of a fixed body (ChLoadable::LoadableGetStateBlockVelLevel), which the solver keeps at rest: four scenes of 300 steps with ChSolverSparseQR | [Rust](tests/core_inactive_load.rs) · [Wasm](tests/core_inactive_load.mjs) | [Generator](../src/tests/rust/core-inactive-load.sh) |
| [core-nsc-restitution](tests/core-nsc-restitution.csv) | 1500 × 15 | ChContactNSC::ContIntLoadConstraint_C restitution in a ChSystemNSC: a sphere of the default restitution 0.4f drops on, rests on and approaches a fixed floor within the envelope, minimum bounce speed 0.15 m/s and 0 (the value of the uninitialized container member in this build) | [Rust](tests/core_nsc_restitution.rs) · [Wasm](tests/core_nsc_restitution.mjs) | [Generator](../src/tests/rust/core-nsc-restitution.sh) |
| [core-feeder](tests/core-feeder.csv) | 2400 × 15 | ChFeeder::IntLoadConstraint_Ct in a ChSystemNSC: a sphere on a fixed floor that is the feeder object, driven by a vibration frame turned about Z, with both signs of the normal screw speed, a gap within the envelope that the compiled feeder never closes, a zero vibration that keeps the overlap, a tilted vibration axis with separated witness points and a normal speed of exactly zero, the last two with both body orders, 300 steps of 1 ms each | [Rust](tests/core_feeder.rs) · [Wasm](tests/core_feeder.mjs) | [Generator](../src/tests/rust/core-feeder.sh) |
| [core-contactable](tests/core-contactable.csv) | 134 × 8/15/27/29/30/33 | ChContactable as ChBody implements it, for five bodies (fixed with a stored speed, free and turned, ChBodyAuxRef with an offset reference frame, asleep, at the origin): type, activity, mass, collision frame, state blocks and increments, contact points and speeds at a given state (historical and corrected reference columns) and at the stored one, ContactForceLoadResidual_F, ContactComputeQ and both Jacobian halves | [Rust](tests/core_contactable.rs) · [Wasm](tests/core_contactable.mjs) | [Generator](../src/tests/rust/core-contactable.sh) |
| [core-contact-objects](tests/core-contact-objects.csv) | 359 × 2/14/17/23/31/33/34/41/47/57/83/109/114/135/138/161/174/189/831 | ChContactNSC and ChContactNSCrolling (78 contacts: plane, coordinates, Jacobians, bounce, compliance, cohesion, every descriptor hook, a reused object), ChContactSMC (24 contacts: forces of the four models, residual, CalculateQ and Jacobians with historical and current C++ reference values), ChContactContainerNSC and ChContactContainerSMC over three passes with own materials, an AddContactCallback and early stops of ReportAllContacts, 80 steps of each system with the callback, and 12 implicit steps with stiff contacts; the class archives of the contact materials, their composites, the contactable, the two containers, the load container, the feeder and the indexed items in [30 documents](tests/core-contact-archives.txt): [native replay](tests/core_contact_archives.rs) · [Wasm replay](tests/core_contact_archives.mjs) · [generator](../src/tests/rust/core-contact-archives.sh) | [Rust](tests/core_contact_objects.rs) · [Wasm](tests/core_contact_objects.mjs) | [Generator](../src/tests/rust/core-contact-objects.sh) |
| [core-link-mask](tests/core-link-mask.csv) | 15 × 23/31/39/63 | ChLinkMask and ChLinkMaskLF rows through setters, counts, copies and resizing | [Rust](tests/core_link_mask.rs) · [Wasm](tests/core_link_mask.mjs) | [Generator](../src/tests/rust/core-link-mask.sh) |
| [core-body-frame](tests/core-body-frame.csv) | 9 × 53 | ChBodyFrame of a ChBody: both applied-force wrenches, points and directions in both frames, and an accumulator after local and world forces and torques | [Rust](tests/core_body_frame.rs) · [Wasm](tests/core_body_frame.mjs) | [Generator](../src/tests/rust/core-body-frame.sh) |
| [core-body-motion](tests/core-body-motion.csv) | 60 × 38 | Frame setters of ChBodyAuxRef (SetRot with a matrix, SetCoordsys, SetRotDt, SetAngVelLocal, SetCoordsysDt, SetPos, SetFrameCOMToAbs) with the moved reference frame, and the ChFrameMoving and ChFrame assignments of ChBodyFrame on a ChBody | [Rust](tests/core_body_motion.rs) · [Wasm](tests/core_body_motion.mjs) | [Generator](../src/tests/rust/core-body-motion.sh) |
| [core-checkpoint](tests/core-checkpoint.csv) | 4 × 21/23 | Four bodies and two shafts from an ASCII component checkpoint. The block lines of ChCheckpointWriter and ChCheckpointReader against ChCheckpointASCII::WriteBlock and ParseBlock (every entry kind, the values read back to the bit, 13 failure messages and the subnormal line that ParseBlock refuses) are in [io-checkpoint-block.txt](tests/io-checkpoint-block.txt): [native replay](tests/io_checkpoint_block.rs) · [Wasm replay](tests/io_checkpoint_block.mjs) · [generator](../src/tests/rust/io-checkpoint-block.sh). Twelve files of ChCheckpointASCII, six systems with their history, two older layouts and four component files are read and written byte for byte in [io-checkpoint-ascii.txt](tests/io-checkpoint-ascii.txt), with the messages of the C++ exceptions: [native replay](tests/io_checkpoint_ascii.rs) · [Wasm replay](tests/io_checkpoint_ascii.mjs) · [generator](../src/tests/rust/io-checkpoint-ascii.sh). Five of the systems are built in the port (three of them continue in Wasm), load the file, write it again byte for byte and continue as C++ within 6.1e-14, and a system restored from its own file continues to the bit: [native replay](tests/system_checkpoint.rs) · [Wasm replay](tests/system_checkpoint.mjs) | [Rust](tests/core_checkpoint.rs) · [Wasm](tests/core_checkpoint.mjs) | [#158](https://github.com/danielsimonjr/chrono_rs/pull/158) |
| [core-integral](tests/core-integral.csv) | 84 × 11 | Cumulative trapezoids, interpolation and three numerical derivatives | [Rust](tests/core_integral.rs) · [Wasm](tests/core_integral.mjs) | [#159](https://github.com/danielsimonjr/chrono_rs/pull/159) |
| [core-profile](tests/core-profile.csv) | 60 × 11 | Fractional acceleration ramps and cubic fillets with zero-initialized Eigen matrices | [Rust](tests/core_profile.rs) · [Wasm](tests/core_profile.mjs) | [#159](https://github.com/danielsimonjr/chrono_rs/pull/159) |
| [core-jerk](tests/core-jerk.csv) | 173 × 26 | Seven-phase motion, reached limits, end speeds and infeasibility | [Rust](tests/core_jerk.rs) · [Wasm](tests/core_jerk.mjs) | [#159](https://github.com/danielsimonjr/chrono_rs/pull/159) |
| [core-path](tests/core-path.csv) | 60 × 12 | Timed segments and arcs, closed paths and joins | [Rust](tests/core_path.rs) · [Wasm](tests/core_path.mjs) | [#159](https://github.com/danielsimonjr/chrono_rs/pull/159) |
| [core-line-pieces](tests/core-line-pieces.csv) | 101 × 10/13/20 | ChLineArc wraps and lengths, ChLineSegment frames, compiled ChLinePath edits and closing gaps | [Rust](tests/core_line_pieces.rs) · [Wasm](tests/core_line_pieces.mjs) | [Generator](../src/tests/rust/core-line-pieces.sh) |
| [core-line-spline](tests/core-line-spline.csv) | 73 × 5/9/13/16/19/22 | ChLineBSpline and ChLineNurbs defaults, SetClosed, knot maps, layout and closed NURBS projection | [Rust](tests/core_line_spline.rs) · [Wasm](tests/core_line_spline.mjs) | [Generator](../src/tests/rust/core-line-spline.sh) |
| [core-basis-tools](tests/core-basis-tools.csv) | 22 × 9/13/16/22/28 | Clamped and uniform knot vectors over shifted ranges and rational bases with two derivatives | [Rust](tests/core_basis_tools.rs) · [Wasm](tests/core_basis_tools.mjs) | [Generator](../src/tests/rust/core-basis-tools.sh) |
| [core-solids](tests/core-solids.csv) | 50 × 8/9/17 | ChBox, ChSphere, ChCylinder and ChCapsule properties, ChBox::Evaluate, ChAABB and ChIntAABB operations, InflateBoundingBox and ChOverlapTestAABB | [Rust](tests/core_solids.rs) · [Wasm](tests/core_solids.mjs) | [Generator](../src/tests/rust/core-solids.sh) |
| [core-squad](tests/core-squad.csv) | 60 × 12 | Signed quaternion interpolation, speed and acceleration | [Rust](tests/core_squad.rs) · [Wasm](tests/core_squad.mjs) | [#159](https://github.com/danielsimonjr/chrono_rs/pull/159) |
| [core-angles](tests/core-angles.csv) | 96 × 12 | Driven rotations in four angle sequences and about a fixed axis | [Rust](tests/core_angles.rs) · [Wasm](tests/core_angles.mjs) | [#159](https://github.com/danielsimonjr/chrono_rs/pull/159) |
| [core-setpoint](tests/core-setpoint.csv) | 70 × 25 | Scalar, position and rotation histories and override rates | [Rust](tests/core_setpoint.rs) · [Wasm](tests/core_setpoint.mjs) | [#159](https://github.com/danielsimonjr/chrono_rs/pull/159) |
| [core-scalar](tests/core-scalar.csv) | 149 × 6 | Nine scalar laws, including polynomial cancellation and table extrapolation | [Rust](tests/core_scalar.rs) · [Wasm](tests/core_scalar.mjs) | [#160](https://github.com/danielsimonjr/chrono_rs/pull/160) |
| [particle-factory](tests/particle-factory.csv) | 329 × 4/6/7/8/9/10/15/18/20/21/22/23/24/35/36/38/45/48/50/53/56 | The six random creators of particlefactory with default and random sizes, ratios, twists and densities (placement, mass, inertia, solid, shape flags and callbacks), mixtures by count and by mass, nested and with a repeated Setup, the position, velocity and alignment samplers, ChParticleEmitter in both flow modes with a moving owner, reservoirs and jitter, ChParticleProcessor with each trigger and event and ChParticleRemoverBox, each with the ChRandom draw that follows | [Rust](tests/particle_factory.rs) · [Wasm](tests/particle_factory.mjs) | [Generator](../src/tests/rust/particle-factory.sh) |
| [utils-force-functors](tests/utils-force-functors.csv) | 429 × 3/4/7/25/49/58/60/71/72/74/101/107/119/123/150/160/191/201/251/442/467/510/520/620 | The eight translational force functors of ChForceFunctors with every constructor, empty tables, setters, added points and bump stops (default, scaled, own and overlapping): forces at ten states, the stops alone, the exportJSON and print_data texts, and the exception of a second enable_stops | [Rust](tests/utils_force_functors.rs) · [Wasm](tests/utils_force_functors.mjs) | [Generator](../src/tests/rust/utils-force-functors.sh) |
| [utils-torque-functors](tests/utils-torque-functors.csv) | 168 × 6/57/72/103/114/126/128/160/215 | The six rotational torque functors of ChForceFunctors (linear and tabulated springs, dampers and spring-dampers) at ten states before and after their setters and added table points, two spring-dampers with very large and very small coefficients, and their exportJSON text | [Rust](tests/utils_torque_functors.rs) · [Wasm](tests/utils_torque_functors.mjs) | [Generator](../src/tests/rust/utils-torque-functors.sh) |
| [assets-color](tests/assets-color.csv) | 210 × 4/6/7/8/9/10/11/12/13/20/21/22/23/24/25/26/27/37/38/39/40/41/42/43/44 | ChColor defaults, RGB2HSV, HSV2RGB with negative and wrapped hues, Interp outside [0, 1] (the compiled C++ discards its clamp), Mix, and ChColormap Get of the twelve maps inside, at and beyond both ends and with reversed and empty intervals (the compiled C++ drops the first entry of the three tables without a header), with the type and file names | [Rust](tests/assets_color.rs) · [Wasm](tests/assets_color.mjs) | [Generator](../src/tests/rust/assets-color.sh) |
| [assets-data-shapes](tests/assets-data-shapes.csv) | 26 × 3/4/5/6/8/10/12/15/18 | ChVisualShape flags and material list (ignored SetMaterial indices), ChVisualShapeModelFile scales and OBJ, binary STL, ASCII STL (empty box: the C++ reads STL as binary; `bounding_box_compiled`), unknown and missing file boxes, ChVisualShapeLine defaults, names and the boxes of a Bézier line and a segment, ChVisualShapePath defaults, ChVisualShapeTriangleMesh flags, scale, modified vertices and boxes, ChCamera defaults, setters and a normalized and a zero up vector | [Rust](tests/assets_data_shapes.rs) · [Wasm](tests/assets_data_shapes.mjs) | [Generator](../src/tests/rust/assets-data-shapes.sh) |
| [assets-material](tests/assets-material.csv) | 8 × 37 | Defaults of ChVisualMaterial, each setter with a value in range, the values its setters ignore, the clamps at both ends of each clamped range, the BSDF label, GetUseHapke and the Hapke parameters, a negative emissive power and doubles just outside a limit that round onto it, in single precision | [Rust](tests/assets_material.rs) · [Wasm](tests/assets_material.mjs) | [Generator](../src/tests/rust/assets-material.sh) |
| [assets-point-point](tests/assets-point-point.csv) | 61 × 26/32/56/68/416 | ChVisualShapeSegment and ChVisualShapeSpring updated from a ChLinkTSDA in five model frames (coincident end points, a spring of negative radius, of zero resolution and with geometry updates disabled), and ChVisualShapeRotSpring from a ChLinkRSDA at four angles and resolutions including zero: end points and line segments | [Rust](tests/assets_point_point.rs) · [Wasm](tests/assets_point_point.mjs) | [Generator](../src/tests/rust/assets-point-point.sh) |
| [assets-shapes](tests/assets-shapes.csv) | 29 × 4/5/6/7/8/9/10/11/12/13/14/15 | GetBoundingBox, the size getters and GetTypeAsString of the primitive visual shapes (box, sphere, ellipsoid, cylinder, capsule, cone, rounded box and cylinder, barrel with ends inside and outside its ellipse), the defaults of a visual shape and ReportUnsupported once per pair. The shapes built from their geometry objects and GetGeometry are in [assets-shape-geometry.txt](tests/assets-shape-geometry.txt): [native replay](tests/assets_shape_geometry.rs) · [Wasm replay](tests/assets_shape_geometry.mjs) · [generator](../src/tests/rust/assets-shape-geometry.sh) | [Rust](tests/assets_shapes.rs) · [Wasm](tests/assets_shapes.mjs) | [Generator](../src/tests/rust/assets-shapes.sh) |
| [core-function-law](tests/core-function-law.csv) | 308 × 3/4/5/6/7/8/9/11 | Getters, setters, defaults, rejections and GetType of the ChFunction classes: Const, Ramp, Sine, Poly, Poly23, Poly345, Cycloidal, ConstAcc (clamped ramp ends), Fillet3 (stale cubic until Setup), SineStep, ConstJerk, Interp (AddPoint with overwrite, Reset and the lookup cursor at interior knots), Lambda, Mirror, Repeat, Operator, and the knot maps of the rotation B-spline and SQUAD | [Rust](tests/core_function_law.rs) · [Wasm](tests/core_function_law.mjs) | [Generator](../src/tests/rust/core-function-law.sh) |
| [core-utils](tests/core-utils.csv) | 66 × 3/4/6/13/15/16/21/22/30 | The constants of ChConstants.h (CH_PI_3 one unit in the last place below π/3, as its literal), ChWrapAngle in both ranges at multiples of π and far from zero, ChClamp and ChClampValue with empty ranges, ChSignum of signed zeros, ChToUpper and ChToLower with non-ASCII bytes, PointLineDistance inside, before, after and along tiny and huge segments, ClosestLinesPoints of crossing, skew, parallel and nearly parallel lines and of zero segments | [Rust](tests/core_utils.rs) · [Wasm](tests/core_utils.mjs) | [Generator](../src/tests/rust/core-utils.sh) |
| [core-lambda](tests/core-lambda.csv) | 24 × 6 | User-defined values and nested forward differences | [Rust](tests/core_lambda.rs) · [Wasm](tests/core_lambda.mjs) | [#160](https://github.com/danielsimonjr/chrono_rs/pull/160) |
| [core-operator](tests/core-operator.csv) | 104 × 6 | Ten operators, repetition, reflection and differentiation | [Rust](tests/core_operator.rs) · [Wasm](tests/core_operator.mjs) | [#160](https://github.com/danielsimonjr/chrono_rs/pull/160) |
| [core-analysis](tests/core-analysis.csv) | 36 × 10/20/25/30/50 | Statistics, integration and sampled derivative tables | [Rust](tests/core_analysis.rs) · [Wasm](tests/core_analysis.mjs) | [#160](https://github.com/danielsimonjr/chrono_rs/pull/160) |
| [core-sequence](tests/core-sequence.csv) | 90 × 7 | Weighted motion sequences, joins, clamping and automatic fillets | [Rust](tests/core_sequence.rs) · [Wasm](tests/core_sequence.mjs) | [#160](https://github.com/danielsimonjr/chrono_rs/pull/160) |
| [core-position](tests/core-position.csv) | 105 × 11 | Custom positions, XYZ functions and motion on a curve | [Rust](tests/core_position.rs) · [Wasm](tests/core_position.mjs) | [#160](https://github.com/danielsimonjr/chrono_rs/pull/160) |
| [core-cam](tests/core-cam.csv) | 288 × 10 | Five planar cam forms with pressure angle and curvature | [Rust](tests/core_cam.rs) · [Wasm](tests/core_cam.mjs) | [#160](https://github.com/danielsimonjr/chrono_rs/pull/160) |
| [robot-arm](tests/robot-arm.csv) | 50 × 38 | Six-axis tool, six mass centers and six static motor torques on two bases | [Rust](tests/robot_arm.rs) · [Wasm](tests/robot_arm.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-spherical](tests/robot-spherical.csv) | 18 × 77 | Six-axis link frames, forward poses, inverse angles and wrist lock | [Rust](tests/robot_spherical.rs) · [Wasm](tests/robot_spherical.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-scara](tests/robot-scara.csv) | 18 × 27 | SCARA forward poses and both inverse elbow branches | [Rust](tests/robot_scara.rs) · [Wasm](tests/robot_scara.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-gravity](tests/robot-gravity.csv) | 39 × 97 | SCARA body and marker poses, potential and gravity loads | [Rust](tests/robot_gravity.rs) · [Wasm](tests/robot_gravity.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-numerical](tests/robot-numerical.csv) | 46 × 10/11/13/16/17 | Numerical inverse solutions and joint frames for 1, 3, 6 and 7 axes | [Rust](tests/robot_numerical.rs) · [Wasm](tests/robot_numerical.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-joints](tests/robot-joints.csv) | 152 × 19/23 | Joint displacements through jerk, segment times and boundaries | [Rust](tests/robot_joints.rs) · [Wasm](tests/robot_joints.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-pose](tests/robot-pose.csv) | 117 × 18 | Tool trajectories with nine geometry pairs and eight timing options | [Rust](tests/robot_pose.rs) · [Wasm](tests/robot_pose.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-setup](tests/robot-setup.csv) | 931 × 3 | Default constructors and setters of the industrial kinematics, both trajectory interpolators and the robot actuation, with their printed lines | [Rust](tests/robot_setup.rs) · [Wasm](tests/robot_setup.mjs) | [#161](https://github.com/danielsimonjr/chrono_rs/pull/161) |
| [robot-copter](tests/robot-copter.csv) | 276 × 8/9/10/13/45 | Little_Hexy: seven body masses, frames and inertias, six motor frames, and 240 steps of the control, thrust, back torque, drag and air laws on the C++ state of the previous step; the same 240 steps stepped with the ChLinkMotorRotationSpeed joints (motor speeds, chassis pose, velocity and spin) with the compiled drag quirk; the getters and three compiled RotateCopter calls | [Rust](tests/robot_copter.rs) · [Wasm](tests/robot_copter.mjs) | [Generator](../src/tests/rust/robot-copter.sh) |
| [robot-shapes](tests/robot-shapes.csv) | 874 × 4/6/19 | Visual and collision shapes of the robot classes: body, kind, dimensions, frame, color, mesh file, collision family and mask. Little_Hexy with identity and given frames, Turtlebot, the rovers, RoboSimian and the industrial robots | [Rust](tests/robot_shapes.rs) · [Wasm](tests/robot_shapes.mjs) | [Generator](../src/tests/rust/robot-shapes.sh) |
| [robot-turtlebot](tests/robot-turtlebot.csv) | 163 × 5/7/12/19/28 | Turtlebot assembly: 26 body masses, reference frames, centers of mass and world inertia from the meshes, and 40 link frames; 64 steps of the wheel and chassis motion with a motor speed change, at 40000 C++ and 20000 Rust PSOR sweeps (tolerance 5e-9 for the Rust iteration residual); Translate and EnableCollision of the 26 parts; contacts of the meshes with a floor (equal number for each body pair) and one step with contacts of the driven wheels | [Rust](tests/robot_turtlebot.rs) · [Wasm](tests/robot_turtlebot.mjs) | [Generator](../src/tests/rust/robot-turtlebot.sh) |
| [robot-curiosity](tests/robot-curiosity.csv) | 72 × 13/14/20/32 | Curiosity: 18 body masses, frames and inertias with the full and scarecrow chassis, 19 links under speed and DC motor control, and 15 driver updates through ramp, repeated and decreasing times, the steering limit and the DC torque line | [Rust](tests/robot_curiosity.rs) · [Wasm](tests/robot_curiosity.mjs) | [Generator](../src/tests/rust/robot-curiosity.sh) |
| [robot-viper](tests/robot-viper.csv) | 90 × 13/16/20/28 | Viper: 21 body masses, frames and inertias, 28 links with the suspension springs under speed and DC motor control, and 13 driver updates through ramp, steering limit, lifting and the DC torque line | [Rust](tests/robot_viper.rs) · [Wasm](tests/robot_viper.mjs) | [Generator](../src/tests/rust/robot-viper.sh) |
| [robot-curiosity-step](tests/robot-curiosity-step.csv) | 4720 × 6/21/29 | Curiosity stepped 200 times in the air with Update in the loop under the speed driver and DC motor control (steering changes, one beyond the 85 degree clamp): reference frame pose, velocity and acceleration of the 18 bodies every 10 steps (the accelerations of the last step and, compiled, of the step before), each step the wheel contact, applied and traction loads, drive shaft speed and load and drive motor angle, and the four steering motor angles (C++ and Rust ChSolverBB at 2000 iterations, where the solve of the differential loops stalls: tolerances are 1.2 to 2.3 times the spread against 4096 to 80000 iterations) | [Rust](tests/robot_curiosity_step.rs) · [Wasm](tests/robot_curiosity_step.mjs) | [Generator](../src/tests/rust/robot-curiosity-step.sh) |
| [robot-rover](tests/robot-rover.csv) | 90 × 6/40/52 | Viper and Curiosity with their collision meshes: number of contacts and smallest distance of each wheel on a floor (equal); 10 steps on a floor with smooth contacts and simple wheels (Curiosity to 1e-7 m, 1e-4 and 1 N; Viper only within the distance between 16 C++ runs whose starts differ by single precision rounding: 6.5e-6 m, 2.9e-3 and 294 N of 925 N); 20 steps with a fixed chassis and locked suspension joints; 10 steps with a force and a torque on each wheel, also through `RoverNode` | [Rust](tests/robot_rover.rs) · [Wasm](tests/robot_rover.mjs) | [Generator](../src/tests/rust/robot-rover.sh) |
| [robot-viper-scm](tests/robot-viper-scm.csv) | 887 × 7/9/52 | Viper with its wheel meshes on SCMTerrain (turned soil frame, active domains, bulldozing) over 40 steps of a turn, with the rays of Bullet and with the reference rays, these also for 60 steps on a soft soil with a pressure that depends on the patch shape: chassis pose and velocities, spin, soil force and torque of each wheel, ray casts, hits, patches and erosion nodes (equal), and the soil nodes at the end | [Rust](tests/robot_viper_scm.rs) · [Wasm](tests/robot_viper_scm.mjs) | [Generator](../src/tests/rust/robot-viper-scm.sh) |
| [robot-viper-step](tests/robot-viper-step.csv) | 2440 × 24/29 | Viper stepped 200 times in the air with Update in the loop under the speed driver and DC motor control (steering and lift changes): reference frame pose, velocity and acceleration of the 21 bodies every 10 steps (the accelerations of the last step and, compiled, of the step before), and each step the wheel contact, applied and traction loads, drive shaft speed and load, steering and drive motor angles and the suspension spring length and force (converged C++ BB solve; the Rust BB stops at 1e-10 per row, so velocities hold to 1e-9 and accelerations to 1e-6) | [Rust](tests/robot_viper_step.rs) · [Wasm](tests/robot_viper_step.mjs) | [Generator](../src/tests/rust/robot-viper-step.sh) |
| [robot-actuation](tests/robot-actuation.csv) | 1900 × 14 | Phase machine of the data-file robot driver: Pose logistic, Hold, Start, Cycle with and without repeat, table ends with and without a final newline, external actuations and forced phases | [Rust](tests/robot_actuation.rs) · [Wasm](tests/robot_actuation.mjs) | [Generator](../src/tests/rust/robot-actuation.sh) |
| [robot-robosimian](tests/robot-robosimian.csv) | 2864 × 4/7/10/13/15/20/61/69 | RoboSimian: 83 body masses, frames and inertias with and without the sled, 81 welds and joint motors in speed and angle wheel mode, the robot and limb masses, 1840 driver setpoints through Pose, Hold, Start, Cycle restarts, a forced Stop, the end of a cycle table that does not repeat and driving mode, with the driving tables and the integrated angle-mode wheels, 400 steps of the free robot in the air without and with the driver with the motor angles (converged C++ BB solve), the NSC contact material override on 56 body pairs and the default NSC and SMC materials | [Rust](tests/robot_robosimian.rs) · [Wasm](tests/robot_robosimian.mjs) | [Generator](../src/tests/rust/robot-robosimian.sh) |
| [robot-robosimian-rig](tests/robot-robosimian-rig.csv) | 349 × 6/10/16/39/44/90 | RoboSimian: 60 driven steps with the 32 motor torques (to 1e-7 N m, less the moment of the joint drift, which the C++ adds), wheel positions and angular velocities, and the output lines; contacts of the wheels, limb links, sled hull and chassis with a floor (equal pairs, distances to 6e-7 m, the tilted sled hull to 8.5e-6 m, where the order of the mesh vertices moves the C++ by 3.4e-5 m); 10 steps on the wheels on a floor with smooth contacts (to 2e-9 m) and with non-smooth ones and the friction of the wheels (to 4.3e-5 m and 730 N of 30 kN, where 4096 against 20000 BB iterations move the C++ by 7.5e-5 m and 1410 N); a wheel motor in angle mode over 8.9 rad in both senses and through setpoint jumps of up to 1.3 pi; the direct-drive wheel | [Rust](tests/robot_robosimian_rig.rs) · [Wasm](tests/robot_robosimian_rig.mjs) | [Generator](../src/tests/rust/robot-robosimian-rig.sh) |
| [robot-robosimian-urdf](tests/robot-robosimian-urdf.csv) | 725 × 4/5/9/12/15/21/25/34/39 | RoboSimianURDF: 43 bodies, 42 links, the wheel and sled geometry and 10 rows of the 32 motor functions (to 8.9e-16); the start pose after 0.2 s with a fixed root and the 554 states of its checkpoint (to 2.4e-15 and 1.2e-12); 30 steps with smooth contacts after LoadCheckpoint on a floor to 9.0e-14 m, 2.0e-11 m/s and 1.3e-9 N, with the contact points that Bullet holds of a wheel from step to step (the C++ itself moves by 2.4e-4 m, 2.8e-2 m/s and 112 N when its floor slides sideways); the wheel motors with their states | [Rust](tests/robot_robosimian_urdf.rs) · [Wasm](tests/robot_robosimian_urdf.mjs) | [Generator](../src/tests/rust/robot-robosimian-urdf.sh) |
| [core-basis3](tests/core-basis3.csv) | 57 × 28 | Direction axes, quaternion signs, transforms and three rejected bases | [Rust](tests/core_basis3.rs) · [Wasm](tests/core_basis3.mjs) | [#162](https://github.com/danielsimonjr/chrono_rs/pull/162) |
| [core-quaternion](tests/core-quaternion.csv) | 36 × 43 | Local and parent angular velocity, acceleration and signed derivatives | [Rust](tests/core_quaternion.rs) · [Wasm](tests/core_quaternion.mjs) | [#162](https://github.com/danielsimonjr/chrono_rs/pull/162) |
| [core-mbd](tests/core-mbd.csv) | 9 × 194 | Multibody matrices, quaternion operators and products | [Rust](tests/core_mbd.rs) · [Wasm](tests/core_mbd.mjs) | [#162](https://github.com/danielsimonjr/chrono_rs/pull/162) |
| [core-eigen](tests/core-eigen.csv) | 12 × 21 | Symmetric eigenvalues and eigenspaces, repeated and widely separated values | [Rust](tests/core_eigen.rs) · [Wasm](tests/core_eigen.mjs) | [#162](https://github.com/danielsimonjr/chrono_rs/pull/162) |
| [core-tensor](tests/core-tensor.csv) | 8 × 52 | Stress and engineering strain, invariants, principal stresses, rotation and work | [Rust](tests/core_tensor.rs) · [Wasm](tests/core_tensor.mjs) | [#162](https://github.com/danielsimonjr/chrono_rs/pull/162) |
| [core-random](tests/core-random.csv) | 84 × 13 | Four seeds, seven distribution types and cumulative probabilities | [Rust](tests/core_random.rs) · [Wasm](tests/core_random.mjs) | [#162](https://github.com/danielsimonjr/chrono_rs/pull/162) |
| [core-edits](tests/core-edits.csv) | 132 × 16 | Composite path edits, projection, convergence and reconstructed schedules | [Rust](tests/core_edits.rs) · [Wasm](tests/core_edits.mjs) | [#162](https://github.com/danielsimonjr/chrono_rs/pull/162) |
| [core-archive](tests/core-archive.csv) | 112 × 19 | JSON assembly identity, changing flywheel speeds and signed torques | [Rust](tests/core_archive.rs) · [Wasm](tests/core_archive.mjs) | [#163](https://github.com/danielsimonjr/chrono_rs/pull/163) · [#165](https://github.com/danielsimonjr/chrono_rs/pull/165) · [Generator](../src/tests/rust/core-archive.sh) |
| [mesh-slide-release](tests/mesh-slide-release.csv) | 128 × 32 | Sliding rigid mesh tip, release, impulses and contact moments under SMC and NSC | [Rust](tests/mesh_slide_release.rs) · [Wasm](tests/mesh_slide_release.mjs) | [Generator](../src/tests/rust/mesh-slide-release.sh) |
| [moving-emitter](tests/moving-emitter.csv) | 80 × 31/44/57/70/83/96 | Moving outlet, inherited spin, count and mass quotas and rectangle crossings | [Rust](tests/moving_emitter.rs) · [Wasm](tests/moving_emitter.mjs) | [Generator](../src/tests/rust/moving-emitter.sh) |
| [nurbs-projection](tests/nurbs-projection.csv) | 44 × 17 | Weighted spline projection and curvature on either side of a knot | [Rust](tests/nurbs_projection.rs) · [Wasm](tests/nurbs_projection.mjs) | [Generator](../src/tests/rust/nurbs-projection.sh) |
| [curve-distance](tests/curve-distance.csv) | 48 × 5 | Bidirectional mean and maximum distance between paths and splines | [Rust](tests/curve_distance.rs) · [Wasm](tests/curve_distance.mjs) | [Generator](../src/tests/rust/curve-distance.sh) |
| [multicore-compact](tests/multicore-compact.csv) | 12 × 62/71 | Signed and unsigned integer vectors, Thrust expansion, compact matrices and quaternion helpers on the scalar CPU | [Rust](tests/multicore_compact.rs) · [Wasm](tests/multicore_compact.mjs) | [Generator](../src/tests/rust/multicore-compact.sh) |
| [multicore-helpers](tests/multicore-helpers.csv) | 28 × 67 | Scalar helpers, XYZ normalization, opposite bounds and compiled versus capped lengths | [Rust](tests/multicore_vectors.rs) · [Wasm](tests/multicore_vectors.mjs) | [Generator](../src/tests/rust/multicore-vectors.sh) |
| [multicore-vectors](tests/multicore-vectors.csv) | 20 × 127 | Packed vectors and WXYZ broadcasts in float and double, including scalar subtraction and rounding differences | [Rust](tests/multicore_vectors.rs) · [Wasm](tests/multicore_vectors.mjs) | [Generator](../src/tests/rust/multicore-vectors.sh) |
| [multicore-matrix](tests/multicore-matrix.csv) | 13 × 187 | 25 double-precision Mat33 operations against scalar and AVX C++ | [Rust](tests/multicore_matrix.rs) · [Wasm](tests/multicore_matrix.mjs) | [Generator](../src/tests/rust/multicore-matrix.sh) |
| [joint-prismatic](tests/joint-prismatic.csv) | 102 × 22 | Inclined slider, transverse drift and guide reaction after a global rotation | [Rust](tests/joint_prismatic.rs) · [Wasm](tests/joint_prismatic.mjs) | [Generator](../src/tests/rust/joint-prismatic.sh) |
| [field-electrostatics](tests/field-electrostatics.csv) | 28318 × 3/4/7 | Electrode charges, potentials, cell connectivity, sampled field and energy | [Rust](tests/field_electrostatics.rs) · [Wasm](tests/field_electrostatics.mjs) | [Generator](../src/tests/rust/field-electrostatics.sh) |
| [archive-angle](tests/archive-angle.csv) | 120 × 19 | Signed angle constraints, mixed motor commands, flywheel motion and torque | [Rust](tests/archive_angle.rs) · [Wasm](tests/archive_angle.mjs) | [Generator](../src/tests/rust/archive-angle.sh) |
| [slider-hht](tests/slider-hht.csv) | 1040 × 14 | HHT refinement on a spring-loaded slider and pendulum with LinkLock and LinkMate | [Rust](tests/slider_hht.rs) · [Wasm](tests/slider_hht.mjs) | [Generator](../src/tests/rust/slider-hht.sh) |
| [solver-stack](tests/solver-stack.csv) | 2 × 3139 | BB and APGD on the same assembled 15-sphere contact stack | [Rust](tests/solver_stack.rs) · [Wasm](tests/solver_stack.mjs) | [Generator](../src/tests/rust/solver-stack.sh) |
| [multicore-svd](tests/multicore-svd.csv) | 13 × 48 | Signed SVD, polar factors, reflections and rank loss | [Rust](tests/multicore_svd.rs) · [Wasm](tests/multicore_svd.mjs) | [Generator](../src/tests/rust/multicore-svd.sh) |
| [joint-screw](tests/joint-screw.csv) | 204 × 16 | ChLinkLockScrew nuts driven by gravity: right- and left-handed threads, a tilted axis spun through several turns, and a nut twisted off the thread | [Rust](tests/joint_screw.rs) · [Wasm](tests/joint_screw.mjs) | [Generator](../src/tests/rust/joint-screw.sh) |
| [joint-universal](tests/joint-universal.csv) | 153 × 26 | Three universal pendulum orientations with reactions and restore | [Rust](tests/joint_universal.rs) · [Wasm](tests/joint_universal.mjs) | [Generator](../src/tests/rust/joint-universal.sh) |
| [vehicle-steering](tests/vehicle-steering.csv) | 41 × 22 | Wheel centers, shocks, steering and torques on a fixed HMMWV front assembly | [Rust](tests/vehicle_steering.rs) · [Wasm](tests/vehicle_steering.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [axle-rigid](tests/axle-rigid.csv) | 74 × 9/10/16/37 | ChRigidSuspension and ChRigidPinnedAxle read from JSON by the real chrono_vehicle classes: bodies, joints, then four wheel-load phases | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-leaf](tests/axle-leaf.csv) | 232 × 9/10/12/16/49 | ChLeafspringAxle and ChToeBarLeafspringAxle on eight data files, with bushed and unbushed leaf elements | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-sae](tests/axle-sae.csv) | 104 × 9/10/12/16/49 | ChSAELeafspringAxle and ChSAEToeBarLeafspringAxle with paired torsional springs | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-guided](tests/axle-guided.csv) | 288 × 9/10/12/16/49 | ChDeDionAxle, ChPushPipeAxle and ChRigidPanhardAxle with their toe-bar variants, including the anti-roll bar of the Panhard axle | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-truck](tests/axle-truck.csv) | 284 × 9/10/12/16/49 | ChSolidThreeLinkAxle and ChSolidBellcrankThreeLinkAxle on seven data files | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-solid](tests/axle-solid.csv) | 51 × 9/10/12/16/49 | ChSolidAxle with four links, trackbar and bell crank | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-generic](tests/axle-generic.csv) | 130 × 9/10/12/13/16/49 | ChHendricksonPRIMAXX: assembly and load phases, with distance-constraint tie rods, with tie rod bodies (primaxx-tierod-body) and with bushed tie rod bodies (primaxx-bushings) | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-double](tests/axle-double.csv) | 334 × 9/10/12/13/16/43/49 | ChDoubleWishbone (plain, curve and map shock, products of inertia in the body frames and moments in the chassis frame) and ChDoubleWishboneReduced | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-strut](tests/axle-strut.csv) | 116 × 9/10/12/13/16/49 | ChMacPhersonStrut: assembly and load phases, with distance-constraint tie rods, with tie rod bodies (strut-tierod-body) and with bushed tie rod bodies and a bushed control arm (strut-bushings) | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-single](tests/axle-single.csv) | 122 × 9/10/12/13/16/43 | ChSingleWishbone on the Gator data file and on copies with a horizontal control arm: with distance-constraint tie rods (arm-level), tie rod bodies (single-tierod-body), and bushed tie rod bodies, a bushed arm pivot and products of inertia (single-bushings); Chrono skews the frame of a slanted arm (ChSingleWishbone.cpp:144-154), so only the copies are replayed and the data file is checked in closed form | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-multilink](tests/axle-multilink.csv) | 224 × 9/10/12/13/16/49 | ChMultiLink on two data files and on copies with a unit universal-joint axis: distance-constraint tie rods (univ-unit), tie rod bodies (multilink-tierod-body) and bushed tie rod bodies (multilink-bushings); the non-unit axis of the data files makes Chrono skew the joint frame, so the copies are replayed and the data files are checked at assembly and for the first-step defect | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-three](tests/axle-three.csv) | 142 × 9/10/12/16/49 | ChThreeLinkIRS on the generic, HMMWV and Polaris trailing-arm data files and on a generic copy with bushing data on every joint (three-bushings) | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-semi](tests/axle-semi.csv) | 50 × 9/10/12/16/49 | ChSemiTrailingArm: assembly and load phases, with a rigid pivot and with a bushed pivot (variant semi-bushing) | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-arb](tests/axle-arb.csv) | 126 × 9/10/12/13/16/43/49 | ChAntirollBarRSD on a wishbone, a reduced wishbone and the HMMWV front wishbone (replayed for 10 steps: its droplink reaches a dead centre at step 33) | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [antiroll-inertia](tests/antiroll-inertia.csv) | 3 × 30 | ChAntirollBarRSD of Vehicle_DoubleWishbones_ARB.json on a chassis at three poses: arm positions and the InitializeInertiaProperties and UpdateInertiaProperties mass, COM and inertia in the bar frame | [Rust](tests/antiroll_inertia.rs) · [Wasm](tests/antiroll_inertia.mjs) | [Generator](../src/tests/rust/antiroll-inertia.sh) |
| [axle-unsolved](tests/axle-unsolved.csv) | 98 × 9/10/12/16/49 | ChDoubleWishbone with bushed joints (stiff loads in the system matrix, 160 steps), the same with bushed tie rod bodies (tierod-bushing) and the VW van semi-trailing arm, whose spring-damper diverges in Chrono and Rust alike (agreement through step 2) | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [axle-restart](tests/axle-restart.csv) | 292 × 9/10/12/16/59/111/137/163/176/228 | The nine suspension templates that take bushing data (double wishbone, semi-trailing arm, MacPherson strut, multi-link, single wishbone, PRIMAXX, three-link, SAE leaf spring with and without a toe bar): assembly, and the state of every body each 20 steps, from which each replay window restarts | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/axle-assembly.sh) |
| [suspension-getters](tests/suspension-getters.csv) | 1156 × 3/5/6/9/10 | The data getters of the 23 JSON suspension classes other than the generic one, by their C++ names, on 26 data files and 22 variants of them ([suspension-getters-variants.tsv](tests/suspension-getters-variants.tsv)) that give a nonzero camber, toe, axle tube or housing COM, portal offset, shock rest length, product of inertia and bushing DOF value to each class: masses, COMs, inertias, radii, alignment, rest lengths, bushing data, and the spring, shock and SAE torque functors at their own rest length and past the stops; the SAE variants carry all three leaf spring bushing keys and replay what the compiled readers store (`compiledQuirks`) | [Rust](tests/suspension_getters.rs) · [Wasm](tests/suspension_getters.mjs) | [Generator](../src/tests/rust/suspension-getters.sh) |
| [suspension-queries](tests/suspension-queries.csv) | 1046 × 7/8/22 | The queries of the 23 ChSuspension templates other than the generic one, on 26 data files: GetTemplateName, IsSteerable, IsIndependent, GetTrack, GetMass, GetCOMFrame, GetInertia, GetTransform, ReportSuspensionForce and the spring and shock getters at assembly and after four load phases, with the miscounted masses and inertia of the compiled templates (compiled quirks) | [Rust](tests/suspension_queries.rs) · [Wasm](tests/suspension_queries.mjs) | [Generator](../src/tests/rust/suspension-queries.sh) |
| [suspension-logs](tests/suspension-logs.csv) | 1062 × 3/5/6/7/8/9/12 | The reports of the same 26 suspensions at assembly: LogConstraintViolations of both sides with every free body displaced, LogHardpointLocations in metres and inches, GetAntirollBody, the cylinders, springs and segments of AddVisualizationAssets(PRIMITIVES) and the shapes left by RemoveVisualizationAssets | [Rust](tests/suspension_queries.rs) · [Wasm](tests/suspension_queries.mjs) | [Generator](../src/tests/rust/suspension-queries.sh) |
| [generic-suspension](tests/generic-suspension.csv) | 306 × 3/6/8/9/10/12/14/15/17/19 | GenericWheeledSuspension with a real steering, on the HMMWV and UAZBUS replicas and a file with every definition (bushings, a subchassis, named sides, camber, toe): bodies and component counts at assembly, GetCOMFrame, GetInertia, ReportSuspensionForce, ReportSuspensionTorque and the spindles over four load phases, GetAntirollBody, AddVisualizationAssets, RemoveVisualizationAssets and LogConstraintViolations | [Rust](tests/generic_suspension.rs) · [Wasm](tests/generic_suspension.mjs) | [Generator](../src/tests/rust/generic-suspension.sh) |
| [subsystem-reports](tests/subsystem-reports.csv) | 125 × 3/4/5/7/8/12/17/23 | PopulateComponentList, GetMass, GetCOMFrame, GetInertia, GetTransform, LogConstraintViolations, AddVisualizationAssets and RemoveVisualizationAssets of ChRackPinion, ChPitmanArm, ChPitmanArmShafts, ChRotaryArm (with vehicle-frame inertia), ChAntirollBarRSD, ChBalancer, ChBrakeShafts and ChBrakeSimple at assembly and at displaced poses, and the swing of a Balancer with Bushing Data | [Rust](tests/subsystem_reports.rs) · [Wasm](tests/subsystem_reports.mjs) | [Generator](../src/tests/rust/subsystem-reports.sh) |
| [bushing-contact](tests/bushing-contact.csv) | 248 × 30/49/65 | ChLoadBodyBodyBushingGeneric and ChLoadBodyBodyBushingPlastic in ChTimestepperEulerImplicitLinearized with NSC contact and ChSolverADMM: a table that lands on three bushed feet with and without friction, a bushed HMMWV axle with a rigid ball per wheel on the ground, a plastic mount in free flight | [Rust](tests/bushing_contact.rs) · [Wasm](tests/bushing_contact.mjs) | [Generator](../src/tests/rust/bushing-contact.sh) |
| [loads-body-jacobian](tests/loads-body-jacobian.csv) | 100 × 15 | Historical C++ at `47d2a9b0d1`. ChLoadCustomMultiple::ComputeJacobian (Q, K = -dQ/dx and R = -dQ/dv by forward differences of 1e-8) of ChLoadBodyBodyBushingSpherical, ChLoadBodyBodyBushingMate, ChLoadBodyBodyBushingGeneric with coupled matrices and neutral offsets, and ChLoadBodyBodyBushingPlastic inside its limits, in one displaced, rotated and moving state; K and R within a declared bound of 64 eps S L / 1e-8; `Bushing::compiled_quirks` applies the Q that ChLoadBase::Update leaves (B's angular velocity about its z plus 1e-8), checked in closed form by [loads_update_state.rs](tests/loads_update_state.rs) and [.mjs](tests/loads_update_state.mjs) | [Rust](tests/loads_body_jacobian.rs) · [Wasm](tests/loads_body_jacobian.mjs) | [Generator](../src/tests/rust/loads-body-jacobian.sh) |
| [loads-body-torque](tests/loads-body-torque.csv) | 400 × 17 | ChLoadBodyBodyTorque between two free spinning bodies, local and world torques, with body B rotated when the load is made and turned again after it: the compiled class turns the torque with R_B(t) R_B0^T (ChLoadsBody.cpp:304, :333, :385), replayed with compiled_quirks; largest error 9.4e-14 | [Rust](tests/loads_body_torque.rs) · [Wasm](tests/loads_body_torque.mjs) | [Generator](../src/tests/rust/loads-body-torque.sh) |
| [loads-body-access](tests/loads-body-access.csv) | 46 × 5/6/10/39/124 | The accessors of registered ChLoadBodyForce, ChLoadBodyTorque and four ChLoadBodyBody bushings (spherical, mate, plastic, generic) (25 parameter rows, 21 step rows) through 20 implicit steps, with SetForce, SetTorque, SetApplicationPoint and SetApplicationFrameA/B between steps; each step restarts from the compiled state of the row before; getters 1.1e-16, stepped values 9.2e-8 relative above 1 (the noise of the compiled finite-difference damping) | [Rust](tests/loads_body_access.rs) · [Wasm](tests/loads_body_access.mjs) | [Generator](../src/tests/rust/loads-body-access.sh) |
| [load-step](tests/load-step.csv) | 123 × 41 | ChLoadBodyInertia and stiff ChLoadCustom / ChLoadCustomMultiple loads of a ChLoadContainer in 40 steps of EULER_IMPLICIT_LINEARIZED with ChSolverSparseLU, three variants (all loads, the inertia load alone, the springs alone); each step restarts from the compiled state of the row before, with the accelerations that the compiled inertial stiffness reads (those of the step before the last one); inertia load 9.2e-14, springs with forward differences 1.03e-7 in the accelerations, relative above 1 | [Rust](tests/load_step.rs) · [Wasm](tests/load_step.mjs) | [Generator](../src/tests/rust/load-step.sh) |
| [steering-rack](tests/steering-rack.csv) | 119 × 6/9/16/33 | ChRackPinion on seven data files: bodies, prismatic joint, then 160 steps of steering input under a force at a point of the rack | [Rust](tests/steering_replay.rs) · [Wasm](tests/steering_replay.mjs) | [Generator](../src/tests/rust/steering-assembly.sh) |
| [steering-rack-stale](tests/steering-rack-stale.csv) | 119 × 6/9/16/33 | The racks of steering-rack without ChSystem::Update between Synchronize and DoStepDynamics: the ChLinkLockLinActuator corrects toward the input of the last step (`Drive::set_stale_residual`) | [Rust](tests/steering_replay.rs) · [Wasm](tests/steering_replay.mjs) | [Generator](../src/tests/rust/steering-assembly.sh) |
| [steering-shafts-stale](tests/steering-shafts-stale.csv) | 38 × 6/9/16/49/50 | The columns of steering-shafts without ChSystem::Update between Synchronize and DoStepDynamics: ChShaftsMotorPosition evaluates its residual afresh, and the ChLoadBodyForce on the link acts with the load of the previous step | [Rust](tests/steering_replay.rs) · [Wasm](tests/steering_replay.mjs) | [Generator](../src/tests/rust/steering-assembly.sh) |
| [steering-pitman](tests/steering-pitman.csv) | 95 × 6/9/16/33 | ChPitmanArm on five data files: bodies, hinge, universal and revolute-spherical joints, then 160 steps of steering input under a force at a point of the steering link | [Rust](tests/steering_replay.rs) · [Wasm](tests/steering_replay.mjs) | [Generator](../src/tests/rust/steering-assembly.sh) |
| [steering-rotary](tests/steering-rotary.csv) | 128 × 6/9/16/33 | ChRotaryArm on eight data files: arm body and hinge, then 160 steps of steering input under a force at a point of the arm | [Rust](tests/steering_replay.rs) · [Wasm](tests/steering_replay.mjs) | [Generator](../src/tests/rust/steering-assembly.sh) |
| [steering-shafts](tests/steering-shafts.csv) | 38 × 6/9/16/49/50 | HMMWV_PitmanArmShafts (ChPitmanArmShafts) with a rigid and with a compliant steering column: bodies and joints, then 160 steps of steering input under a force at a point of the steering link, with the angles and speeds of the four shafts | [Rust](tests/steering_replay.rs) · [Wasm](tests/steering_replay.mjs) | [Generator](../src/tests/rust/steering-assembly.sh) |
| [pitman-solvers](tests/pitman-solvers.csv) | 6 × 21 | One 10 ms step of the HMMWV ChPitmanArm with ChSolverSparseQR, ChSolverMINRES, ChSolverAPGD (50 and 1000 iterations), ChSolverPSOR and ChSolverBB: motor angle and rate, link and arm states | [Rust](tests/pitman_solvers.rs) · [Wasm](tests/pitman_solvers.mjs) | [Generator](../src/tests/rust/pitman-solvers.sh) |
| [vehicle-balancer](tests/vehicle-balancer.csv) | 24 × 37 | ChBalancer from two Balancer files on an FMTV RigidChassis at three poses, at rest and at 3 m/s: beam pose, velocity, mass and inertia, revolute joint frame and pitch limits, compared in the documented mode and with compiled_quirks | [Rust](tests/vehicle_balancer.rs) · [Wasm](tests/vehicle_balancer.mjs) | [Generator](../src/tests/rust/vehicle-balancer.sh) |
| [vehicle-balancer-stop](tests/vehicle-balancer-stop.csv) | 128 × 12 | ChBalancer beam on a fixed FMTV chassis, swung at +2 and -3 rad/s into the LimitRz of its revolute joint: 64 steps of beam rotation, angular velocity and position under ChSystemNSC | [Rust](tests/vehicle_balancer.rs) · [Wasm](tests/vehicle_balancer.mjs) | [Generator](../src/tests/rust/vehicle-balancer-stop.sh) |
| [vehicle-balancer-inertia](tests/vehicle-balancer-inertia.csv) | 12 × 16 | ChBalancer InitializeInertiaProperties and UpdateInertiaProperties after the chassis update, on the twelve placements of vehicle-balancer: subsystem mass, COM and inertia tensor in the subchassis frame, in both modes | [Rust](tests/vehicle_balancer.rs) · [Wasm](tests/vehicle_balancer.mjs) | [Generator](../src/tests/rust/vehicle-balancer-inertia.sh) |
| [trailer-hitch](tests/trailer-hitch.csv) | 54 × 9/10/12/16/62 | WheeledTrailer on two data files (a leaf spring axle, with and without hub brakes) behind a fixed tilted chassis through a spherical hitch: bodies, joints, spring-dampers, then 160 steps of vertical spindle loads | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/trailer-assembly.sh) |
| [trailer-fifth](tests/trailer-fifth.csv) | 54 × 9/10/12/16/62 | The same two trailers with a ChChassisConnectorFifthWheel (universal joint) in place of the hitch | [Rust](tests/axle_replay.rs) · [Wasm](tests/axle_replay.mjs) | [Generator](../src/tests/rust/trailer-assembly.sh) |
| [vehicle-path](tests/vehicle-path.csv) | 298 × 12/13 | StraightLinePath, CirclePath and DoubleLaneChangePath of ChVehiclePath: knots, handles and segment samples with two derivatives for ten paths, including zero turns and a negative and a zero radius | [Rust](tests/vehicle_path.rs) · [Wasm](tests/vehicle_path.mjs) | [Generator](../src/tests/rust/vehicle-path.sh) |
| [vehicle-part](tests/vehicle-part.csv) | 252 × 4/6/24/29/40 | VehicleObjTag encoding of 126 vehicle and part tag pairs (vehicle tags of 0x8000 and more give a negative int) and decoding of 11 ints; ChPart::TransformInertiaMatrix for 108 rotation pairs and three tensors with products; AddMass and AddInertiaProperties of two three-part vehicles, with a massless part and a part 1 km away; the ChPart defaults | [Rust](tests/vehicle_part.rs) · [Wasm](tests/vehicle_part.mjs) | [Generator](../src/tests/rust/vehicle-part.sh) |
| [vehicle-record](tests/vehicle-record.csv) | 7993 × 4 | The descriptive queries of ChPart, ChAxle, ChVehicle and ChWheeledVehicle on compiled objects: ExportComponentList of a part with every component kind (332 leaves) and of the JSON HMMWV after 6 steps (2716 leaves) with its visualization types, GetBodyList, the output times, frames and database files of Advance, LogSubsystemTypes, LogConstraintViolations and WriteCheckpoint of the HMMWV, the MTV walking beam vehicle and the generic vehicle with anti-roll bars, and the names and visualization types of a WheeledTrailer | [Rust](tests/vehicle_record.rs) · [Wasm](tests/vehicle_record.mjs) | [Generator](../src/tests/rust/vehicle-record.sh) |
| [tracked-record](tests/tracked-record.csv) | 29050 × 4 | The descriptive queries of ChTrackedVehicle, ChTrackAssembly and their parts on compiled objects: component lists, frames, body lists, log text, constraint violations, collision and visualization switches, violations of joints out of place, output databases after 3 steps and WriteCheckpoint of the M113 with single pins, the Marder with rollers, the M113 with double pins and band bushings, and rigs with a distance idler and with rotational dampers | [Rust](tests/tracked_record.rs) · [Wasm](tests/tracked_record.mjs) | [Generator](../src/tests/rust/tracked-record.sh) |
| [tracked-sync](tests/tracked-sync.csv) | 3933 × 11/13/18/20/24 | ChTrackedVehicle::Synchronize and Advance of the wrappers `m113::M113` and `marder::Marder` and of `M113_Vehicle_SinglePin`: 60 steps of 0.5 ms in a row from Initialize without contacts, with ChSolverSparseLU. Single-pin tracks with drag and shoe forces, double-pin tracks on a fixed chassis, simple and BDS drivelines, simple and shaft brakes, shaft, map and simple powertrains, reverse, the differential lock, the disconnected driveline and a transverse engine; bushings at the suspension arms; the track bending springs of the three shoe topologies switched off and on (20 steps); the suspension forces. Queries, bodies and inertia properties within 1.1e-11 without tracks and 1.9e-10 with them; 9.9e-11 with bending springs; 8.3e-7 and 1.8e-6 rad/s with compiled bushings, whose forward-difference Jacobians change by 6.0e-7 and 2.5e-6 rad/s when the vehicle is moved | [Rust](tests/tracked_sync.rs) · [Wasm](tests/tracked_sync.mjs) | [Generator](../src/tests/rust/tracked-sync.sh) |
| [tracked-terrain](tests/tracked-terrain.csv) | 8758 × 4/7/9/11/16/17 | ChTrackedVehicle::Synchronize and Advance of `marder::Marder` on a RigidTerrain with Bullet contacts and ChSolverBB at 150 iterations: the step after Initialize and the steps from the compiled states 400 and 600 (two in a row) of a moving run, with 1502 to 1975 contacts of the shoes with the ground, the sprockets, the wheels and the rollers. The bounds are ten times the change of the compiled step when the chassis moves by seven units in the last place: 2.9e-9 m/s and 2.5e-8 rad/s after one step, 7.9e-6 m/s after the second. The powertrain is the simple map one: the gearbox of a shaft powertrain takes its housing torque on the transmission block, which a solver that stops early tells from the chassis | [Rust](tests/tracked_terrain.rs) · [Wasm](tests/tracked_terrain.mjs) | [Generator](../src/tests/rust/tracked-terrain.sh) |
| [vehicle-world-frame](tests/vehicle-world-frame.csv) | 35 × 51 | ChWorldFrame in the default ISO frame, after SetYUP and after Set with five rotations (identity, ±90° about X, a general and a half turn) at five locations: IsISO, quaternion, matrix, vertical, forward, ToISO, FromISO, Height and Project, with the base ChTerrain point, height, normal and float friction; the point is compared in the compiled mode (compiled_quirks) | [Rust](tests/vehicle_world_frame.rs) · [Wasm](tests/vehicle_world_frame.mjs) | [Generator](../src/tests/rust/vehicle-world-frame.sh) |
| [vehicle-transmission](tests/vehicle-transmission.csv) | 85 × 12 | The gear state machine of ChAutomaticTransmission (three gear sets, a positive and a zero reverse ratio) and ChManualTransmission (two): Initialize, SetGear, ShiftUp, ShiftDown, SetDriveMode and SetShiftMode with the gear, ratio, maximum gear, OnGearShift and OnNeutralShift counts and the modes after each operation; four out-of-range SetGear calls, which the compiled class stores and the port rejects | [Rust](tests/vehicle_transmission.rs) · [Wasm](tests/vehicle_transmission.mjs) | [Generator](../src/tests/rust/vehicle-transmission.sh) |
| [powertrain-queries](tests/powertrain-queries.csv) | 1044 × 19/20/69/79/98 | The queries of ChEngineShafts, ChEngineSimpleMap and ChEngineSimple and of ChAutomaticTransmissionShafts, ChManualTransmissionShafts, ChAutomaticTransmissionSimpleMap and ChAutomaticTransmissionSimpleCVT, built from their JSON files: template names, HasTorqueConverter, HasClutch and the parameters of each class (4 records), then 260 steps of 10 ms per pair in a ChPowertrainAssembly on a fixed chassis (throttle ramps, a driveshaft speed that changes sign, neutral and reverse, manual shifts with the clutch): motor speed and torque, chassis reactions, the torque converter queries, the output torque and speed, gear and ratio | [Rust](tests/powertrain_queries.rs) · [Wasm](tests/powertrain_queries.mjs) | [Generator](../src/tests/rust/powertrain-queries.sh) |
| [vehicle-chassis](tests/vehicle-chassis.csv) | 42 × 28/50/63 | The real ChChassis::Initialize of four chassis (an offset and a rotated COM frame with products of inertia, a reverse and a zero speed, a 90° pitch) in the ISO and the Y-up world; 32 COM motions with GetSpeed, GetCOMSpeed, the rates, GetTurnRate, point location, velocity and acceleration (in REF axes), the SetAerodynamicDrag force and ChVehicle GetRoll, GetPitch, GetSlipAngle (including the 1e-4 m/s branch) and GetRoll, GetPitch on four terrain normals; ChChassisRear::Initialize behind a moving front chassis | [Rust](tests/vehicle_chassis.rs) · [Wasm](tests/vehicle_chassis.mjs) | [Generator](../src/tests/rust/vehicle-chassis.sh) |
| [vehicle-driver-inputs](tests/vehicle-driver-inputs.csv) | 9 × 13 | The real ChDriver SetSteering, SetThrottle, SetBraking and SetClutch on in-range, out-of-range and boundary requests with GetInputs, then a second driver after WriteCheckpoint (ASCII) and ReadCheckpoint | [Rust](tests/vehicle_driver_inputs.rs) · [Wasm](tests/vehicle_driver_inputs.mjs) | [Generator](../src/tests/rust/vehicle-driver-inputs.sh) |
| [vehicle-speed-controller](tests/vehicle-speed-controller.csv) | 104 × 5/19 | ChSpeedControllerPID from a JSON file and from SetGains: resets, a reversing and a zero forward speed, uneven steps and the text of the data collection | [Rust](tests/vehicle_speed_controller.rs) · [Wasm](tests/vehicle_speed_controller.mjs) | [Generator](../src/tests/rust/vehicle-speed-controller.sh) |
| [driver-outputs](tests/driver-outputs.csv) | 379 × 4/5/6/9/10/15/16 | The path steering controllers and the adaptive speed controller collecting data in two intervals: the inputs and the text of WriteOutputFile; the path line that ChPathFollowerDriver, ChPathFollowerACCDriver and ChHumanDriver add on a JSON HMMWV and the file of ExportPathPovray (driver-path.inc); the ACC driver with gains set through its controllers, the throttle threshold of both followers, and the enumeration values of ChSubsysDefs.h | [Rust](tests/driver_outputs.rs) · [Wasm](tests/driver_outputs.mjs) | [Generator](../src/tests/rust/driver-outputs.sh) |
| [terrain-functors](tests/terrain-functors.csv) | 48 × 12 | RigidTerrain with one tilted patch and the 16 combinations of the registered height, point, normal and friction functors, at two points on the patch and one beside it | [Rust](tests/driver_outputs.rs) · [Wasm](tests/driver_outputs.mjs) | [Generator](../src/tests/rust/driver-outputs.sh) |
| [vehicle-data-driver](tests/vehicle-data-driver.csv) | 230 × 3/8 | ChDataDriver from thirteen driver files with a manual or automatic transmission (a read that stops at the first bad line, values outside the pedal ranges, CRLF endings whose empty line ends the read on Linux (compiled_quirks; the default skips it), istream numbers, inf, hexadecimal, unsorted times kept in file order) and from unsorted entries: stored entries and 14 interpolated times each | [Rust](tests/vehicle_data_driver.rs) · [Wasm](tests/vehicle_data_driver.mjs) | [Generator](../src/tests/rust/vehicle-data-driver.sh) |
| [wheeled-sync](tests/wheeled-sync.csv) | 393 × 22 | WheeledVehicle::Synchronize and Advance of the JSON HMMWV (4WD shaft driveline, Pitman arm, simple brakes) with a ChPowertrainAssembly of HMMWV_EngineShafts and HMMWV_AutomaticTransmissionShafts, TMeasy tires and a flat RigidTerrain: 2.6 s from rest with throttle, a steering sine, the upshift to second gear and braking; reference frame, speed, spindle omegas, gear, engine, transmission and driveshaft speeds, output torque, mass and shift step, with the ChVehicle solver, with 2000 and with 4096 iterations. [wheeled-sync-state](tests/wheeled-sync-state.csv) (131 × 324) holds the restart state of each row of the ChVehicle run: body motion, shaft angles and speeds, TMeasy bristles and lagged tire forces, brake torques, gear, shift time, output torque, throttle and the steering ChFunctionSetpoint; the replay restarts from each row over the next 20 steps; [wheeled-sync-converged](tests/wheeled-sync-converged.csv) (131 × 324) holds the same state for the run with 4096 iterations, which the converged replay restarts from with 4096 sweeps. Both ports check the brake and powertrain timing against controls without lag. [Window 82](tests/wheeled-windows.md) retains its distinct limits | [Rust](tests/wheeled_sync.rs) · [Wasm](tests/wheeled_sync.mjs) | [Generator](../src/tests/rust/wheeled-sync.sh) |
| [wheeled-simple-map](tests/wheeled-simple-map.csv) | 66 × 182/270 | WheeledVehicle::Synchronize of the JSON Sedan (rear 2WD shaft driveline, rack and pinion, simple brakes) with a ChPowertrainAssembly of Sedan_EngineSimpleMap and Sedan_AutomaticTransmissionSimpleMap, TMeasy tires and a flat RigidTerrain: the throttle onset, the upshift from first to second gear on rolling tires and the braking onset, each step restarted from the driveshaft speed and the powertrain state of the row before; gear, engine motor speed and motorshaft torque, transmission motorshaft speed and driveshaft torque, the torque that the driveline receives, and the body and shaft states of the compiled vehicle | [Rust](tests/wheeled_simple_map.rs) · [Wasm](tests/wheeled_simple_map.mjs) | [Generator](../src/tests/rust/wheeled-simple-map.sh) |
| [wheeled-wheel-spin](tests/wheeled-wheel-spin.csv) | 23 × 47/263 | WheeledVehicle::install_spinning with `compiled_quirks` (SetInitWheelAngVel) on the JSON Sedan without powertrain, wheel angular velocities (10, 12, 8, 9) rad/s, chassis at rest and at 3 m/s, ten steps of 1 ms in the air with ChSolverBB converged (3000 iterations) on both sides; the body and shaft states after Initialize to 1e-12, then the steps in which the driveline and the suspension at rest take up the spin and the chassis speed | [Rust](tests/wheeled_wheel_spin.rs) · [Wasm](tests/wheeled_wheel_spin.mjs) | [Generator](../src/tests/rust/wheeled-wheel-spin.sh) |
| [wheeled-brake-lock](tests/wheeled-brake-lock.csv) | 22 × 47/275 | ChWheeledVehicle::EnableBrakeLocking with ChBrakeSimple: WheeledVehicle::enable_brake_locking_with (`compiled_quirks`) on the JSON Sedan at rest in the air with the wheel spin of wheeled-wheel-spin, braking 0.5 then 1 (the hubs lock), locking disabled (the hubs stay locked, also with braking 0.5) and enabled again (the hubs release), 20 steps with ChSolverBB converged on both sides; brake torques exact, lock state on every row, body, shaft and brake speed states within the measured departure, the release step with the recorded sign of the relative spin of each locked hub | [Rust](tests/wheeled_brake_lock.rs) · [Wasm](tests/wheeled_brake_lock.mjs) | [Generator](../src/tests/rust/wheeled-brake-lock.sh) |
| [brake-release](tests/brake-release.csv) | 64 × 8 | Four controlled ChLinkLockBrake releases, 3000 and 4096 BB sweeps. Positive, negative, exact-zero and ±1e-9 rad/s initial spins. Lock transitions and torque directions agree on both ports without the Sedan sign override. The largest speed error was 5.33e-15 rad/s. | [Rust](tests/brake_release.rs) · [Wasm](tests/brake_release.mjs) | [Generator](../src/tests/rust/brake-release.sh) |
| [wheeled-queries](tests/wheeled-queries.csv) | 36 × 2/66 | The JSON HMMWV of wheeled-sync at 5 m/s with steering and EnableBrakeLocking for 0.34 s: GetNumberAxles and GetWheelbase, then every 10 ms GetChTime and for the four spindles GetSpindlePos, GetSpindleRot, GetSpindleLinVel, GetSpindleAngVel, GetSpindleOmega and GetSteeringAngle, with the hubs locked by a braking input of 1 from 0.1 s to 0.18 s | [Rust](tests/wheeled_queries.rs) · [Wasm](tests/wheeled_queries.mjs) | [Generator](../src/tests/rust/wheeled-queries.sh) |
| [wheeled-reverse](tests/wheeled-reverse.csv) | 101 × 14 | ChAutomaticTransmission::SetDriveMode through WheeledVehicle between Synchronize and Advance calls: the JSON HMMWV of wheeled-sync settles for 0.3 s, backs up in reverse with throttle 0.5 and drives forward again from 1.2 s, 2 s in steps of 1 ms; reference position, speed, spindle omegas, gear, transmission motorshaft and driveshaft speeds and output torque | [Rust](tests/wheeled_reverse.rs) · [Wasm](tests/wheeled_reverse.mjs) | [Generator](../src/tests/rust/wheeled-reverse.sh) |
| [wheeled-parking](tests/wheeled-parking.csv) | 222 × 14 | ChWheeledVehicle::ApplyParkingBrake and ParkingBrake on the JSON HMMWV with the HMMWV_ThreeLinkIRS rear suspension, which is not steerable: braked after 1 s of throttle and released at 1.8 s, and parked from the start under a gravity tilted as on a slope, released at 1.2 s; reference position, speed, spindle omegas, rear spindle angles on their arms and the brake state | [Rust](tests/wheeled_parking.rs) · [Wasm](tests/wheeled_parking.mjs) | [Generator](../src/tests/rust/wheeled-parking.sh) |
| [wheeled-difflock](tests/wheeled-difflock.csv) | 202 × 13 | ChWheeledVehicle::LockAxleDifferential, LockCentralDifferential and DisconnectDriveline on the JSON HMMWV (ChShaftsDriveline4WD) turning under throttle, with 4096 solver iterations: rear, central and both axle locks then their release, and a disconnect followed by axle locks, which the disabled clutches ignore, and a central lock; reference position, speed, spindle omegas, transmission motorshaft and driveshaft speeds | [Rust](tests/wheeled_difflock.rs) · [Wasm](tests/wheeled_difflock.mjs) also checks rejection of oversized JS indices without changing clutch state ([#569](https://github.com/danielsimonjr/chrono-rs/issues/569)) | [Generator](../src/tests/rust/wheeled-difflock.sh) |
| [wheeled-chassis-loads](tests/wheeled-chassis-loads.csv) | 258 × 13 | ChChassis::SetAerodynamicDrag and AddExternalForceTorque on the JSON HMMWV in first gear: an exaggerated drag, two drag loads with a time-varying force and torque at a point of the chassis, and no load; reference position, speed, yaw rate, spindle omegas and gear | [Rust](tests/wheeled_chassis_loads.rs) · [Wasm](tests/wheeled_chassis_loads.mjs) | [Generator](../src/tests/rust/wheeled-chassis-loads.sh) |
| [wheeled-input-lag](tests/wheeled-input-lag.csv) | 62 × 13 | The steering rack and the chassis loads of the JSON HMMWV in free fall at 20 m/s, 30 steps: the compiled step order, which applies the input of ChRackPinion::Synchronize and the loads of ChChassis::Synchronize one step late, and the same run with ChSystem::Update between Synchronize and Advance; rack position and speed, chassis position, velocity and angular velocity | [Rust](tests/wheeled_input_lag.rs) · [Wasm](tests/wheeled_input_lag.mjs) | [Generator](../src/tests/rust/wheeled-input-lag.sh) |
| [wheeled-relocate](tests/wheeled-relocate.csv) | 77 × 17 | ChVehicle::Relocate on the JSON HMMWV turning under throttle, moved to (10, -5) m with yaw 1 rad at 0.8 s and driven on to 1.5 s; reference position and quaternion, speed, spindle omegas and COM velocity, with the row right after the relocation. Both ports check the event invariants. This historical mixed-sweep smoke test predates the [system refresh](tests/wheeled-windows.md) after relocation. | [Rust](tests/wheeled_relocate.rs) · [Wasm](tests/wheeled_relocate.mjs) | [Generator](../src/tests/rust/wheeled-relocate.sh) |
| [relocate-150](tests/relocate-150.csv) | 82 × 28 | Default 150-sweep HMMWV smoke test. Both ports run freely and restart every 20 steps. The native free-run speed discrepancy at 340 remains [open](tests/wheeled-windows.md#solver-sensitivity-near-the-steering-commands). The [state](tests/relocate-150-state.csv), [forces](tests/relocate-150-forces.csv) and [solver trace](tests/relocate-150-reactions.csv) separate steering sensitivity from relocation. | [Rust](tests/wheeled_sync.rs) · [Wasm](tests/wheeled_sync.mjs) | [Generator](../src/tests/rust/wheeled-relocate.sh) |
| [relocate-4096](tests/relocate-4096.csv) | 82 × 28 | At 4096 BB sweeps, replay 75 windows from the [compiled states](tests/relocate-4096-state.csv), four single steps across the steering jump, the 780–820 window and the first step after relocation. Both ports check the target, invariants and [applied wrenches](tests/relocate-4096-forces.csv) in two frames. [Measured limits](tests/wheeled-windows.md). | [Rust](tests/wheeled_sync.rs) · [Wasm](tests/wheeled_sync.mjs) | [Generator](../src/tests/rust/wheeled-relocate.sh) |
| [steering-4096](tests/steering-4096.csv) | 8 × 28 | HMMWV steering window 82 and its four one-step restarts. Compare [state](tests/steering-4096-state.csv), setpoint timing and [steering impulse](tests/steering-4096-reactions.csv) against compiled C++. [Controls](tests/wheeled-windows.md) cover frame normalization and the BB iteration count. | [Rust](tests/wheeled_sync.rs) · [Wasm](tests/wheeled_sync.mjs) | [Generator](../src/tests/rust/wheeled-sync.sh) |
| [vehicle-steering-limits](tests/vehicle-steering-limits.csv) | 13 × 5 | WheeledVehicle::GetMinTurningRadius and GetMaxSteeringAngle of HMMWV_Vehicle_4WD.json as shipped, without the radius (default 20 m), without the angle (the ChWheeledVehicle estimate from the wheelbase and front track), without both, with a 2 m radius and no angle (NaN), with a zero or negative radius or angle (kept, as Create keeps them), and of the three-axle Vehicle_ThreeAxles.json and the walking-beam MTV_Vehicle_WalkingBeam.json with and without their angle | [Rust](tests/vehicle_steering_limits.rs) · [Wasm](tests/vehicle_steering_limits.mjs) | [Generator](../src/tests/rust/vehicle-steering-limits.sh) |
| [interactive-driver](tests/interactive-driver.csv) | 68 × 14 | ChInteractiveDriver through two scripts: cumulative key presses up to every clamp, the braking coupling of the throttle keys, Advance with steps that are and are not multiples of the internal step, zero and negative steps, gains, increments and internal steps, the lock and joystick modes, the held keyboard mode with throttle, brake, steering and clutch keys, and the default keyboard mode before and after an explicit one: the modes, the four targets and the four inputs after each run | [Rust](tests/interactive_driver.rs) · [Wasm](tests/interactive_driver.mjs) | [Generator](../src/tests/rust/interactive-driver.sh) |
| [chassis-shapes](tests/chassis-shapes.csv) | 82 × 1/7/15 | ChRigidChassis and ChRigidChassisRear built from the 31 chassis files of data/vehicle: HasCollision, HasPrimitives, HasMesh and the shapes that SetVisualizationType(PRIMITIVES), MESH and COLLISION puts on the body (kind, frame, radius, height, lengths); the row of the one file whose mesh is not in the data directory holds its index alone | [Rust](tests/rigid_chassis.rs) · [Wasm](tests/rigid_chassis.mjs) | [Generator](../src/tests/rust/chassis-shapes.sh) |
| [rigid-chassis](tests/rigid-chassis.csv) | 31 × 28 | Every RigidChassis and RigidChassisRear file of data/vehicle read by the real classes: body mass, COM position, inertia tensor about the COM, driver frame, rear and front connector points | [Rust](tests/rigid_chassis.rs) · [Wasm](tests/rigid_chassis.mjs) | [Generator](../src/tests/rust/rigid-chassis.sh) |
| [connector-articulated](tests/connector-articulated.csv) | 45 × 1/30 | ChassisConnectorArticulated of data/vehicle/articulated_chassis: GetMaxSteeringAngle, then the motor angle and the state of both chassis in 1000 steps of 1 ms, with the front chassis fixed and free | [Rust](tests/connectors.rs) · [Wasm](tests/connectors.mjs) |
| [controller-steering](tests/controller-steering.csv) | 122 × 24 | Forward and rear steering, speed saturation and reset on a lane change | [Rust](tests/controller_steering.rs) · [Wasm](tests/controller_steering.mjs) | [Generator](../src/tests/rust/controller-steering.sh) |
| [control-filters](tests/control-filters.csv) | 15094 × 12 | Analogue, Butterworth, ISO 2631-1 and 2631-5 filters, running and moving averages, motion filters and both seat loggers | [Rust](tests/control_filters.rs) · [Wasm](tests/control_filters.mjs) | [Generator](../src/tests/rust/control-filters.sh) |
| [control-steering](tests/control-steering.csv) | 1142 × 24 | XT, SR (open and closed path), Stanley and pure-pursuit steering controllers and the adaptive speed controller on a lane change and a circle, with resets, rear steering and JSON file constructors. The pure-pursuit rows compare with a derived class that has the documented target and angle. The compiled class is in the last column and differs | [Rust](tests/control_steering.rs) · [Wasm](tests/control_steering.mjs) | [Generator](../src/tests/rust/control-steering.sh) |
| [control-drivers](tests/control-drivers.csv) | 853 × 40 | Adaptive cruise, closed-loop (PID, XT, SR, Stanley and pure-pursuit steering), AI and human drivers on a Sedan chassis that the generator moves along a lane change and a circle. The human driver takes the lateral acceleration in chassis axes | [Rust](tests/control_drivers.rs) · [Wasm](tests/control_drivers.mjs) | [Generator](../src/tests/rust/control-drivers.sh) |
| [control-defects](tests/control-defects.csv) | 75 × 4/5/8/11 | Pure pursuit, SR driver arguments, SR reset, closed-path SR search, XT heading error, Stanley timer and adaptive speed scaling through the compiled classes, with the documented output beside each compiled one | [Rust](tests/control_defects.rs) · [Wasm](tests/control_defects.mjs) | [Generator](../src/tests/rust/control-defects.sh) |
| [shaft-gear](tests/shaft-gear.csv) | 162 × 15 | Compliant gear deflection, shaft reactions and torque reversal | [Rust](tests/shaft_gear.rs) · [Wasm](tests/shaft_gear.mjs) | [Generator](../src/tests/rust/shaft-gear.sh) |
| [archive-restart](tests/archive-restart.csv) | 120 × 19 | Mixed angle and speed commands across a multi-turn restart | [Rust](tests/archive_restart.rs) · [Wasm](tests/archive_restart.mjs) | [Generator](../src/tests/rust/archive-restart.sh) |
| [asset-instances](tests/asset-instances.csv) | 19 × 36 | Shared visual shapes, material identity, visibility and rotated bounds. Erase, EnableWireframe of all instances, the FEA shapes and Clear of ChVisualModel are in [assets-visual-model.txt](tests/assets-visual-model.txt): [native replay](tests/assets_visual_model.rs) · [Wasm replay](tests/assets_visual_model.mjs) · [generator](../src/tests/rust/assets-visual-model.sh) | [Rust](tests/asset_instances.rs) · [Wasm](tests/asset_instances.mjs) | [Generator](../src/tests/rust/asset-instances.sh) |
| [coupling-buoyancy](tests/coupling-buoyancy.csv) | 1080 × 14 | Serial force exchange, immersion and solid substeps in the sphere-drop demo | [Rust](tests/coupling_buoyancy.rs) · [Wasm](tests/coupling_buoyancy.mjs) | [Generator](../src/tests/rust/coupling-buoyancy.sh) |
| [precice-adapter](tests/precice-adapter.csv) | 236 × 2/3/4/5/6/7/8/10/11/12/13/14/41/77/112/220 | ChPreciceAdapter driven by a scripted preCICE participant: serial explicit run with initial data, implicit YAML run with WINDOW_END and three passes per window, added mass received and sent, frame acceleration, configuration errors and the point and vertex helpers | [Rust](tests/precice_adapter.rs) · [Wasm](tests/precice_adapter.mjs) | [Generator](../src/tests/rust/precice-adapter.sh) |
| [precice-output](tests/precice-output.csv) | 852 × 2/3/4/5/7/8/10/11/13/14/41/77/112/220 | The verbose ChPreciceAdapter with output enabled: terminal messages of ParseXML, initialization, mesh registration, data exchange, checkpoints and added mass, the output frames and ASCII output file in FRAMES and SERIES mode, format NONE, visualization without rendering, an unknown participant and the function-static frame counter over six adapters | [Rust](tests/precice_output.rs) · [Wasm](tests/precice_output.mjs) | [Generator](../src/tests/rust/precice-output.sh) |
| [precice-mbs](tests/precice-mbs.csv) | 456 × 2/3/7/8/9/10/11/14/15/19/20/30 | ChPreciceAdapterMbs over two ChBodyAuxRef bodies of a ChSystemNSC with the scripted preCICE participant: rigid-body reference and point meshes in 3D and 2D with every read and write type, explicit and implicit windows with checkpoints, a step longer than the window, frame acceleration, the compiled assertion of a two-step implicit window and seven rejected configurations | [Rust](tests/precice_mbs.rs) · [Wasm](tests/precice_mbs.mjs) | [Generator](../src/tests/rust/precice-mbs.sh) |
| [precice-mbs-am](tests/precice-mbs-am.csv) | 356 × 2/3/7/8/9/10/11/15/30/77/220 | The added mass of ChPreciceAdapterMbs (ChLoadHydrodynamics) on two ChBodyAuxRef bodies: fixed blocks in inertial and in body axes, reference points, increments received with and without a baseline and over repeated windows, the SparseLU and Barzilai-Borwein solvers, a revolute joint, the blocks of sphere.h5, three rejected configurations and blocks without added-mass meshes | [Rust](tests/precice_mbs_am.rs) · [Wasm](tests/precice_mbs_am.mjs) | [Generator](../src/tests/rust/precice-mbs-am.sh) |
| [precice-mbs-yaml](tests/precice-mbs-yaml.csv) | 353 × 2/3/7/8/9/10/11/15/17/25/26/30 | The YAML constructor of ChPreciceAdapterMbs with the compiled ChParserMbsYAML: a model with a speed motor, a body load and a frame acceleration coupled at OBJ and text points, its ASCII output file, added mass from YAML blocks with reference points and from sphere.h5, and seven rejected inputs | [Rust](tests/precice_mbs_yaml.rs) · [Wasm](tests/precice_mbs_yaml.mjs) | [Generator](../src/tests/rust/precice-mbs-yaml.sh) |
| [precice-cable](tests/precice-cable.csv) | 179 × 2/3/19/34/35 | The FEA meshes of ChPreciceAdapterMbs: two ANCF cables with two bodies from YAML, their nodes and edges registered, nodal forces read, positions, displacements, velocities and accelerations written, the output nodes, and two rejected inputs | [Rust](tests/precice_cable.rs) · [Wasm](tests/precice_cable.mjs) | [Generator](../src/tests/rust/precice-cable.sh) |
| [precice-beam](tests/precice-beam.csv) | 303 × 2/3/13/25/26/31 | The meshes of a ChSystem coupled by ChPreciceAdapterMbs: an Euler beam on ChNodeFEAxyzrot nodes that carries a body and a chain of bars on ChNodeFEAxyz nodes, with their edges, nodal forces and states, implicit windows with a checkpoint, a frame acceleration and a run without a coupling mesh | [Rust](tests/precice_beam.rs) · [Wasm](tests/precice_beam.mjs) | [Generator](../src/tests/rust/precice-beam.sh) |
| [precice-tdpf](tests/precice-tdpf.csv) | 80 × 2/3/4/10/11/77/220 | ChPreciceAdapterTdpf over the OSWEC flap and base of oswec.h5 in a regular wave (ChFsiFluidSystemTDPF) with the scripted preCICE participant: rigid-body reference meshes reading positions, rotations and velocities and writing hydrodynamic forces and torques, initial data, zero added-mass increments, the compiled rejection of checkpoints and of a missing state refresh, and four rejected configurations | [Rust](tests/precice_tdpf.rs) · [Wasm](tests/precice_tdpf.mjs) | [Generator](../src/tests/rust/precice-tdpf.sh) |
| [precice-tdpf-yaml](tests/precice-tdpf-yaml.csv) | 37 × 2/3/4/10/11 | The YAML constructor of ChPreciceAdapterTdpf with the compiled ChParserTdpfYAML: the OSWEC fluid in a regular wave with its coupling bodies and settings, the empty output file and three rejected inputs | [Rust](tests/precice_tdpf_yaml.rs) · [Wasm](tests/precice_tdpf_yaml.mjs) | [Generator](../src/tests/rust/precice-tdpf-yaml.sh) |
| [precice-sph](tests/precice-sph.csv) | 249 × 2/3/4/7/10/11/14/19/20/22/24/25/26/40/103 | The real ChPreciceAdapterSph.cpp on a scripted fluid in place of the CUDA solver: two bodies and two cable meshes from YAML, all read and write types, frame acceleration, states kept without data, the refused checkpoint and ten rejected inputs | [Rust](tests/precice_sph.rs) · [Wasm](tests/precice_sph.mjs) | [Generator](../src/tests/rust/precice-sph.sh) |
| [mesh-free-slide](tests/mesh-free-slide.csv) | 128 × 43/53 | Two moving meshes sliding across a shared edge with Hertz and NSC loads | [Rust](tests/mesh_free_slide.rs) · [Wasm](tests/mesh_free_slide.mjs) | [Generator](../src/tests/rust/mesh-free-slide.sh) |
| [sequence-edit](tests/sequence-edit.csv) | 51 × 7 | Aliased ramps, JSON edits and sequence continuity after Setup | [Rust](tests/sequence_edit.rs) · [Wasm](tests/sequence_edit.mjs) | [Generator](../src/tests/rust/sequence-edit.sh) |
| [parser-adams](tests/parser-adams.csv) | 26 × 56 | 13 Adams mechanisms, frames, inertia and initial motion | [Rust](tests/parser_adams.rs) · [Wasm](tests/parser_adams.mjs) | [Generator](../src/tests/rust/parser-adams.sh) |
| [parser-adams-shapes](tests/parser-adams-shapes.csv) | 254 × 3/4/6/14 | The 13 Adams decks and a deck with an ellipsoid, a box and a spring drawing, with LOADED and NONE visualization and verbose output: cylinder, ellipsoid and box shapes with their frames, GetBodyList and GetJointList lengths, GetBody and GetJoint, the sorted PrintReport text and the console text of a COR box to 1.3e-15 | [Rust](tests/parser_adams_shapes.rs) · [Wasm](tests/parser_adams_shapes.mjs) | [Generator](../src/tests/rust/parser-adams-shapes.sh) |
| [parser-urdf](tests/parser-urdf.csv) | 640 × 3/4/8/15/16/20/38 | ChParserURDF on a rover with all six joint types, box.urdf, r2d2.urdf and rs.urdf: GetXMLstring by size and hash, the names, PrintModelBodyTree, PrintModelBodies and PrintModelJoints byte for byte (also with an actuated joint) and the 309 records of GetModelTree to 1.1e-16 | [Rust](tests/parser_urdf.rs) · [Wasm](tests/parser_urdf.mjs) | [Generator](../src/tests/rust/parser-urdf.sh) |
| [parser-urdf-shapes](tests/parser-urdf-shapes.csv) | 622 × 3/4/5/7/8/9/13/14/15/16/17/18/19/21/22/23 | ChParserURDF::PopulateSystem for five settings, the last a second robot in the same system, with what it adds to the bodies of the first: visual shapes, collision shapes with their materials and vertices, model bounds, GetCollisionGeometry, both bounding boxes, the queries by name, PrintChronoBodies, PrintChronoJoints, the warnings and the CustomProcess document byte for byte; numbers to 1.1e-15 | [Rust](tests/parser_urdf_shapes.rs) · [Wasm](tests/parser_urdf_shapes.mjs) | [Generator](../src/tests/rust/parser-urdf-shapes.sh) |
| [parser-urdf-step](tests/parser-urdf-step.csv) | 636 × 4/7/17/20/26 | ChParserURDF::PopulateSystem for the six joint types, passive and as position, speed and force motors: body masses, inertias and poses (3.3e-16), joint frames (1.4e-15) and 20 steps of 2 ms of the compiled system (2.5e-12) | [Rust](tests/parser_urdf_step.rs) · [Wasm](tests/parser_urdf_step.mjs) | [Generator](../src/tests/rust/parser-urdf-step.sh) |
| [field-thermal](tests/field-thermal.csv) | 501 × 9/425 | Lumped heat capacity and 501 thermal steps on the full beam | [Rust](tests/field_thermal.rs) · [Wasm](tests/field_thermal.mjs) | [Generator](../src/tests/rust/field-thermal.sh) |
| [direct-diagnostics](tests/direct-diagnostics.csv) | 4 × 17/21/993 | Direct solve diagnostics, rank loss and factor reuse on two wheel snapshots | [Rust](tests/direct_diagnostics.rs) · [Wasm](tests/direct_diagnostics.mjs) | [Generator](../src/tests/rust/direct-diagnostics.sh) |
| [multicore-contact](tests/multicore-contact.csv) | 24 × 175/279/435 | Sliding, spinning and cohesive impulse projection on supplied contacts | [Rust](tests/multicore_contact.rs) · [Wasm](tests/multicore_contact.mjs) | [Generator](../src/tests/rust/multicore-contact.sh) |
| [tire-sweep](tests/tire-sweep.csv) | 513 × 21 | Single-point, four-point and envelope tire geometry through terrain transitions | [Rust](tests/tire_sweep.rs) · [Wasm](tests/tire_sweep.mjs) | [Generator](../src/tests/rust/tire-sweep.sh) |
| [tire-fea-mounts](tests/tire-fea-mounts.csv) | 1658 × 11/12/15/16 | Five FEA tires at three signed offsets. Node positions and velocities, slope rates or angular velocities, rim anchors, moments at the wheel center, local centers of mass and centroidal inertia | [Rust](tests/tire_fea.rs) · [Wasm](tests/tire_fea.mjs) | [Generator](../src/tests/rust/tire-fea-links.sh) |
| [tire-fea-links](tests/tire-fea-links.csv) | 2026 × 6/8/9/11/12/15/21 | Historical ChFEATire::Initialize at `47d2a9b0d1` with five spindle-centered tires. Covers the default switches, pressure, contact material and node cloud, the triangles of GetSurfaceMesh and of a TRIANGLE_MESH contact surface, the rim connections with their constraint violations after a motion, and ReportTireForce for set reactions | [Rust](tests/tire_fea.rs) · [Wasm](tests/tire_fea.mjs) | [Generator](../src/tests/rust/tire-fea-links.sh) |
| [tire-fea](tests/tire-fea.csv) | 5315 × 4/7/9/11/12/13/15/16/19/21/22/23/26 | Historical C++ `47d2a9b0d1`. ANCFTire (4 and 8 nodes), ReissnerTire with lugs, ANCFToroidalTire, ReissnerToroidalTire and the HMMWV ANCF, ANCF4 lumped and Reissner classes in a rotated, moving wheel frame: node states, element layers, rim nodes, all 400 full-size lug link assignments with portable circular sampling, mass and inertia, pressure loads and internal forces at a perturbed state | [Rust](tests/tire_fea.rs) · [Wasm](tests/tire_fea.mjs) | [Generator](../src/tests/rust/tire-fea.sh) |
| [tire-estimate-inertia](tests/tire-estimate-inertia.csv) | 48 × 8 | Static ChTire::EstimateInertia for twelve passenger, truck and small tires with thickness factors 1, 2, 2.5 and 3, one heavier than its solid section (compiled mode only); the documented spin inertia is compared where the factor is 2 | [Rust](tests/tire_estimate_inertia.rs) · [Wasm](tests/tire_estimate_inertia.mjs) | [Generator](../src/tests/rust/tire-estimate-inertia.sh) |
| [tire-queries](tests/tire-queries.csv) | 241 × 3/5/7/8/35 | The queries of one HMMWV wheel over FlatTerrain at 40 prescribed states with a tire step of 0.4 ms in steps of 2 ms: ReportTireForceLocal with its frame, GetDeflection, GetTireOmega, the grip saturations of ChPac02Tire and the internal states of the TMeasy, Fiala, Pac89, Pac02 and TMsimple tires, the numbers of their WriteCheckpoint files, the slips of a RigidTire, GetMeshVertexStates of its contact mesh and one step of a bare rim under ChWheel::Synchronize(TerrainForce). The WritePlots files of the Fiala, TMeasy and TMsimple tires are in [tire-plots.txt](tests/tire-plots.txt) | [Rust](tests/tire_queries.rs) · [Wasm](tests/tire_queries.mjs) | [Generator](../src/tests/rust/tire-queries.sh) |
| [tire-visual](tests/tire-visual.csv) | 91 × 4/29 | The spindle visualization assets of the JSON Wheel and the JSON TMeasyTire, FialaTire, Pac89Tire, Pac02Tire, TMsimpleTire and RigidTire with a cylinder and a contact mesh (HMMWV): GetVisualizationWidth and GetRadius, then per tire, wheel offset 0 and 0.1 m, left and right side and PRIMITIVES, MESH or COLLISION the shapes ChWheel and the tire add (kind, frame, cylinder radius and height), the mesh file names and the count after RemoveVisualizationAssets | [Rust](tests/tire_visual.rs) · [Wasm](tests/tire_visual.mjs) | [Generator](../src/tests/rust/tire-visual.sh) |
| [terrain-rigid](tests/terrain-rigid.csv) | 2908 × 5/14/66 | FlatTerrain and RigidTerrain: box patches (rotated, tiled, tied and edge points), a Wavefront mesh patch over a box, a bump64.bmp height map, the RigidObstacle2.json file, a mesh with a 2 cm sweep radius and a mesh rolled and pitched out of the horizontal, with FindPoint hits, heights, points, normals and float frictions through the single-precision Bullet ray | [Rust](tests/terrain_rigid.rs) · [Wasm](tests/terrain_rigid.mjs) | [Generator](../src/tests/rust/terrain-rigid.sh) |
| [terrain-fea](tests/terrain-fea.csv) | 1380 × 7/9/13/15 | FEATerrain: default and set soil parameters, corner nodes with their fixed flags (the compiled side indices of FEATerrain.cpp:147 and 151 on a 4 × 2 × 2 box, where they fix interior node 22 and leave side nodes 20 and 24 free), the nine nodes of every ANCF 3813_9 brick, the flat height, point, normal and friction queries, ten linearized implicit Euler steps of elastic bricks under a 3 kN load and five steps of the 4 × 2 × 2 box under gravity. The compiled Drucker-Prager bricks give a NaN solve and do not move; the port steps them | [Rust](tests/terrain_fea.rs) · [Wasm](tests/terrain_fea.mjs) | [Generator](../src/tests/rust/terrain-fea.sh) |
| [terrain-granular](tests/terrain-granular.csv) | 1132 × 6/7/9/10/12/13/15/17 | GranularTerrain: walls, envelope, the particles of every layer with their mass properties, the visual shapes of the ground body, the point, height, normal and friction queries, the contacts of the custom collision callback with the bottom, the walls and the fixed spheres, 300 SMC steps with two moves of the patch, 100 PSOR steps of a layer thrown at two walls, and the [verbose lines](tests/terrain-granular.txt). The points of the C++ random engine are read from the table; the sampler of the port gives others | [Rust](tests/terrain_granular.rs) · [Wasm](tests/terrain_granular.mjs) | [Generator](../src/tests/rust/terrain-granular.sh) |
| [terrain-crg](tests/terrain-crg.csv) | 22270 × 3/4/7/8/9/12/13/18 | CRGTerrain and the OpenCRG 2.0.1 library it calls, replayed in row order with the compiled quirks: ranges, increments and closed range of the 41 roads of data/vehicle/terrain/crg_roads and 16 edited variants (border modes, smoothing, offsets, start and end values, the checks that refuse three of them); uv to xy, z, heading and curvature on grids reaching past the road; xy to uv round trips and off-road points through the 50-query search history; length, width, start pose, mesh vertices, curve points, roadside posts, the ground body and height, point, normal and friction queries. The compiled library tests border_mode_u for the closed-track continuation (crgEvalxy2uv.c:386, crgLoader.c:2663) and refuses a lone grid_nan_offset (crgLoader.c:2905); the port documents both | [Rust](tests/terrain_crg.rs) · [Wasm](tests/terrain_crg.mjs) | [Generator](../src/tests/rust/terrain-crg.sh) |
| [terrain-rigid-patches](tests/terrain-rigid-patches.csv) | 5028 × 5/6/10/12/15/25 | RigidTerrain patch records: PatchType, names after RemovePatch, float friction, colour and texture, bounding radius, ground body pose, collision family and mask, the tiles of a tiled box, BindPatch before and after Initialize; GetProperties with a height functor and with all four functors; two point-cloud patches (vertices, faces and ray hits); a triangle-soup height map (hits within 2.4e-7 m of the GImpact ray); Wavefront and flat POV-Ray exports | [Rust](tests/terrain_rigid_patches.rs) · [Wasm](tests/terrain_rigid_patches.mjs) | [Generator](../src/tests/rust/terrain-rigid-patches.sh) |
| [terrain-random-surface](tests/terrain-random-surface.csv) | 13083 × 9 | RandomSurfaceTerrain: all 19 presets, the unevenness and IRI overloads across ISO classes A to H and both clamps, heights, normals, RMS, IRI, mesh and boundary curves, the compiled behaviour of repeated generation, with correlated calls in classes A to E and the correlated IRI overload, and the documented correlated calls on fresh objects in classes A (from the lower clamp) to E and the IRI overload in classes B and E | [Rust](tests/terrain_random_surface.rs) · [Wasm](tests/terrain_random_surface.mjs) | [Generator](../src/tests/rust/terrain-random-surface.sh) |
| [terrain-road-ground](tests/terrain-road-ground.csv) | 3785 × 6/7/9/10/13/14 | The ground body of RandomSurfaceTerrain and ObsModTerrain: collision mesh with its sweep radius, start and end lanes, visual meshes, contour lines and boxes, vertices, normals and faces of a class C road, a mound, a trench and a flat road, and the contacts of a sphere on each | [Rust](tests/terrain_road_ground.rs) · [Wasm](tests/terrain_road_ground.mjs) | [Generator](../src/tests/rust/terrain-road-ground.sh) |
| [terrain-scm-geometry](tests/terrain-scm-geometry.csv) | 340 × 16 | SCMTerrain GetHeight, GetNormal, GetInitHeight, GetInitNormal and GetPoint before contact, with double node storage: a bump64.bmp height map and a flat patch, both in a raised, yawed and rolled reference frame, 240 queries inside the patch and 60 reaching 1.6 times as far, where the height map clamps the node to its edge, and 40 queries of a height map in the identity frame exactly halfway between nodes; the compiled GetPoint off the surface | [Rust](tests/terrain_scm_geometry.rs) · [Wasm](tests/terrain_scm_geometry.mjs) | [Generator](../src/tests/rust/terrain-scm-geometry.sh) |
| [terrain-scm-report](tests/terrain-scm-report.csv) | 96 × 2/3/4/6/7/8 | SCMTerrain in a build without a GPU: the back-ends and GpuSettings, the step timers, the text of PrintStepStatistics before and after 20 steps of a box with bulldozing, and GetContactForceNode for the 9 nodes of a moving deformable plate over 6 steps | [Rust](tests/terrain_scm_report.rs) · [Wasm](tests/terrain_scm_report.mjs) | [Generator](../src/tests/rust/terrain-scm-report.sh) |
| [terrain-scm](tests/terrain-scm.csv) | 13349 × 4/5/6/8/10/13/14 | SCMTerrain with imposed motion of triangle-mesh bodies through the reference ray cast of the active domains: a wheel pressed, unloaded, lifted clear and pressed again with slip; a box with contactable data beside it on a soil with Kc, n < 1 and damping (two patches, elastic unloading); a tilted, shifted patch; overlapping, rotating and yawed domains whose slab test rejects nodes; bulldozing without erosion iterations (raised boundaries, raised references, erosion counts); the +X traction of a zero tangential speed (compiled quirk); three erosion iterations, whose in-place sweep over an unordered set the generator pins to row, then column order; a 6 cm test height with a visualization mesh whose plot type cycles through all fourteen values and two colour maps, SetModifiedNodes with a repeated node, co-simulation and a boundary that the reference ray cast ignores (compiled quirk); and the boundary of the Bullet ray loop. Body loads, hit, patch, loaded node, ray-cast and recorded node counts, every loaded node, the final history of every recorded node, every vertex of the mesh (position, normal, colour, UV), the WriteMesh file hash, GetTestHeight, GetColormapType and GetCoefficientFriction with and without a functor. The [native](tests/scm.rs) and [WebAssembly](tests/scm.mjs) regressions also retain the first body in ascending ID order on exact ties. The [C++ ray tests](../src/tests/rust/scm-rays.sh) check the first input face, shape radii and mesh edits with 256 synchronized host threads at both precisions. CUDA device verification remains open | [Rust](tests/terrain_scm.rs) · [Wasm](tests/terrain_scm.mjs) | [Generator](../src/tests/rust/terrain-scm.sh) |
| [wheel-rig](tests/wheel-rig.csv) | 64 × 18 | Imposed driving and braking slip, exchanged force, moment and work | [Rust](tests/wheel_rig.rs) · [Wasm](tests/wheel_rig.mjs) | [Generator](../src/tests/rust/wheel-rig.sh) |
| [synchrono-wheeled](tests/synchrono-wheeled.csv) | 110 × 47 | Timestamped chassis and wheel motion on two vehicle replicas | [Rust](tests/synchrono_wheeled.rs) · [Wasm](tests/synchrono_wheeled.mjs) | [Generator](../src/tests/rust/synchrono-wheeled.sh) |
| [blender-export](tests/blender-export.csv) | 6 × 26 | Shared visual assets and local attachments over two frames | [Rust](tests/blender_export.rs) · [Wasm](tests/blender_export.mjs) | [Generator](../src/tests/rust/blender-export.sh) |
| [ros-imu](tests/ros-imu.csv) | 72 × 12/328/336/344 | Handler clock, timestamp carry, covariance and exact IMU message bytes | [Rust](tests/ros_imu.rs) · [Wasm](tests/ros_imu.mjs) | [Generator](../src/tests/rust/ros-imu.sh) |
| [binding-pendulum](tests/binding-pendulum.csv) | 1002 × 8 | Two LinkLock pendulums sampled every 10 ms through the native ABI and JS | [Rust](tests/binding_pendulum.rs) · [Wasm](tests/binding_pendulum.mjs) | [Generator](../src/tests/rust/binding-pendulum.sh) |
| [binding-callback](tests/binding-callback.csv) | 61 × 15 | A ball that a ChSystem::CustomCollisionCallback keeps on a plane, also through the [Python](bindings/test_stepper.py) and [C#](bindings/TestStepper.cs) bindings | [Rust](tests/native_stepper.rs) · [Wasm](tests/native_stepper.mjs) | [Generator](../src/tests/rust/binding-callback.sh) |
| [cascade-lookup](tests/cascade-lookup.csv) | 294 × 18 | ChCascadeDoc::GetNamedShape with wildcards, copy numbers and both location flags, GetRootShape and Dump on a flat and a nested assembly and on the 40-occurrence robot of demo_CAS_robot | [Rust](tests/cascade_lookup.rs) · [Wasm](tests/cascade_lookup.mjs) | [Generator](../src/tests/rust/cascade-lookup.sh) |
| [cascade-mass](tests/cascade-mass.csv) | 43 × 24 | ChCascadeDoc::GetVolumeProperties and adaptive BRepGProp on every occurrence of the flat assembly and of the robot (trimmed rational B-spline, extruded and analytic faces, a solid with a cavity) | [Rust](tests/cascade_mass.rs) · [Wasm](tests/cascade_mass.mjs) | [Generator](../src/tests/rust/cascade-mass.sh) |
| [cascade-step](tests/cascade-step.csv) | 3 × 20 | Mapped STEP placements, volumes and centroids against OpenCascade | [Rust](tests/cascade_step.rs) · [Wasm](tests/cascade_step.mjs) | [Generator](../src/tests/rust/cascade-step.sh) |
| [fmi-drive](tests/fmi-drive.csv) | 64 × 11 | Torque reversal and asymmetric wheel loads at 64 communication points | [Rust](tests/fmi_drive.rs) · [Wasm](tests/fmi_drive.mjs) | [Generator](../src/tests/rust/fmi-drive.sh) |
| [irrlicht-paths](tests/irrlicht-paths.csv) | 101 × 41 | Headless wheel, spline follower and trajectory markers with analytic camera projection | [Rust](tests/irrlicht_paths.rs) · [Wasm](tests/irrlicht_paths.mjs) | [Generator](../src/tests/rust/irrlicht-paths.sh) |
| [parser-opensim](tests/parser-opensim.csv) | 153 × 44 | Three OpenSim trees, reference frames, mass centers, joint poses and 16 steps | [Rust](tests/parser_opensim.rs) · [Wasm](tests/parser_opensim.mjs) | [Generator](../src/tests/rust/parser-opensim.sh) |
| [parser-opensim-actuators](tests/parser-opensim-actuators.csv) | 201 × 17 | Point and torque actuators with local and global forces, points and axes on an offset universal lever with a welded weight: 32 steps with ramp, constant and zero excitations, 16 steps with activated actuators, and 16 steps with the torque reactions on the moving bodies | [Rust](tests/parser_opensim_actuators.rs) · [Wasm](tests/parser_opensim_actuators.mjs) | [Generator](../src/tests/rust/parser-opensim-actuators.sh) |
| [parser-opensim-shapes](tests/parser-opensim-shapes.csv) | 315 × 3/4/5/6/8/11/12/14/15 | ChParserOpenSim settings on three decks in seven cases (NSC and SMC, friction, restitution, Young modulus, Poisson ratio, kn, gn, kt, gt, collision families, primitive, mesh and no visualization, verbose output, mesh folders from the file name): collision cylinders, family groups and masks, contact materials, visual spheres, cylinders and colors, mesh files, the sorted PrintReport text and the console text of Parse to 1.4e-15 | [Rust](tests/parser_opensim_shapes.rs) · [Wasm](tests/parser_opensim_shapes.mjs) | [Generator](../src/tests/rust/parser-opensim-shapes.sh) |
| [parser-opensim-standin](tests/parser-opensim-standin.csv) | 167 × 5/11/14 | CustomJoint stand-ins with spline, linear and constant rotations and translations, an unknown joint type, a PinJoint with an ignored SpatialTransform, the actuator demo decks with their PrescribedController records, and the decks Rajagopal2015, ScapulothorachicJoint_Shoulder, dancing_dude and newton_cradle with skipped constraints and forces, products of inertia, non-unit CustomJoint axes (under compiled_quirks) and repeated joint names: body frames, masses, inertias, mass centers, JointInfo types, stand-in flags, link kinds and joint frames to 6.7e-16 | [Rust](tests/parser_opensim_standin.rs) · [Wasm](tests/parser_opensim_standin.mjs) | [Generator](../src/tests/rust/parser-opensim-standin.sh) |
| [tdpf-heave](tests/tdpf-heave.csv) | 307 × 11/14 | Guided sphere under regular waves, still-water decay and ramped forcing | [Rust](tests/tdpf_heave.rs) · [Wasm](tests/tdpf_heave.mjs) | [Generator](../src/tests/rust/tdpf-heave.sh) |
| [tdpf-bemio](tests/tdpf-bemio.csv) | 53 × 3/5/6/7/16/41/77/243/303/503/863/1004/1446/1806/4292/5154/10302 | SEA-Stack's H5FileInfo::ReadH5Data on the 5 m and 0.12 m BEMIO spheres and the OSWEC flap, read without the HDF5 library, and on 14 water depth strings (`std::stod` rules; a variable-length string keeps 0 as compiled) | [Rust](tests/tdpf_bemio.rs) · [Wasm](tests/tdpf_bemio.mjs) | [Generator](../src/tests/rust/tdpf-bemio.sh) |
| [tdpf-hydro](tests/tdpf-hydro.csv) | 1389 × 4/8/24/39 | ChFsiFluidSystemTDPF loads under prescribed six-axis motions: still water with taper and truncation, regular, JONSWAP through the excitation IRF, spread Pierson-Moskowitz and JONSWAP in the frequency domain with polar interpolation, the two-body OSWEC in regular and spread waves past its last heading, and an elevation record with a user gravity | [Rust](tests/tdpf_hydro.rs) · [Wasm](tests/tdpf_hydro.mjs) | [Generator](../src/tests/rust/tdpf-hydro.sh) |
| [tdpf-floating](tests/tdpf-floating.csv) | 184 × 23 | Free bodies in ChFsiSystemTDPF with the coupled added mass of ChLoadHydrodynamics: sphere decay with tilt and spin, regular waves with an offset reference point, OSWEC flap and base | [Rust](tests/tdpf_floating.rs) · [Wasm](tests/tdpf_floating.mjs) | [Generator](../src/tests/rust/tdpf-floating.sh) |
| [tdpf-joints](tests/tdpf-joints.csv) | 270 × 23 | Bodies with joints in ChFsiSystemTDPF (SparseLU on the KKT system with the added mass of ChLoadHydrodynamics; ChSolverSparseQR does not enforce the joints next to the 1e6 kg masses, the welded base moves 4 m in 200 steps): OSWEC flap on a ChLinkLockRevolute with its base on an offset ChLinkLockLock to ground (clamped C / h), RM3 float and plate on a ChLinkLockPrismatic with a ChLinkTSDA power take-off, sphere on a ChLinkLockRevolute to ground with an off-center ChLinkTSDA mooring, free tilted sphere on two off-center ChLinkTSDA moorings, 200 steps each | [Rust](tests/tdpf_joints.rs) · [Wasm](tests/tdpf_joints.mjs) | [Generator](../src/tests/rust/tdpf-joints.sh) |
| [tdpf-added-mass](tests/tdpf-added-mass.csv) | 125 × 23 | ChFsiSystemTDPF::SetBodyAddedMassBlocks after initialization: free sphere with an offset reference point (Barzilai-Borwein), OSWEC flap on its hinge to a welded base (SparseLU); the new blocks enter unshifted | [Rust](tests/tdpf_added_mass.rs) · [Wasm](tests/tdpf_added_mass.mjs) | [Generator](../src/tests/rust/tdpf-added-mass.sh) |
| [tdpf-state-space](tests/tdpf-state-space.csv) | 533 × 9/11/24 | State-space radiation of ChFsiFluidSystemTDPF (SEA-Stack RadiationStateSpaceFitter, Model and Component): Hankel SVD fits of every nonzero kernel of the 5 m sphere (default, reduced and max_hankel_size 500 with 800 R² samples) and the OSWEC flap with their orders, R² and fitted kernels, FitKernel on synthetic kernels (singular-value cutoff, R² samples above and below the sample count), and the loads under prescribed six-axis motions with the mode states integrated exactly | [Rust](tests/tdpf_state_space.rs) · [Wasm](tests/tdpf_state_space.mjs) | [Generator](../src/tests/rust/tdpf-state-space.sh) |
| [tdpf-view](tests/tdpf-view.csv) | 1171 × 2/5/6/7/8/11/14/15/19/20/22/37/54/66/139/140/142/149/154 | The real ChTdpfVisualizationVSG.cpp over stand-in headers of VulkanSceneGraph and of the fluid system, with two Airy waves written in the generator in place of SEA-Stack: 936 corners of seven surfaces over time, and Settings with PrintInfo of five YAML blocks | [Rust](tests/tdpf_view.rs) · [Wasm](tests/tdpf_view.mjs) | [Generator](../src/tests/rust/tdpf-view.sh) |
| [vsg-wave](tests/vsg-wave.csv) | 112 × 18 | Eight frames of CPU vertex positions, normals and colors including reset | [Rust](tests/vsg_wave.rs) · [Wasm](tests/vsg_wave.mjs) | [Generator](../src/tests/rust/vsg-wave.sh) |
| [step-control](tests/step-control.csv) | 128 × 8 | Adaptive HHT retries, step growth, nonlinear spring response and Newton counts | [Rust](tests/step_control.rs) · [Wasm](tests/step_control.mjs) | [Generator](../src/tests/rust/step-control.sh) |
| [solver-admm](tests/solver-admm.csv) | 2 × 3727 | BASIC and Nesterov ADMM with fixed and adaptive penalties on two contact descriptors | [Rust](tests/solver_admm.rs) · [Wasm](tests/solver_admm.mjs) | [Generator](../src/tests/rust/solver-admm.sh) |
| [solver-admm-direct](tests/solver-admm-direct.csv) | 2 × 8255 | ChSolverADMM with a ChSolverSparseLU or ChSolverSparseQR of the caller: 32 solves with the KKT matrix, its unknowns and the numbers of set-ups and solves | [Rust](tests/solver_admm_direct.rs) · [Wasm](tests/solver_admm_direct.mjs) | [Generator](../src/tests/rust/solver-admm-direct.sh) |
| [field-plasticity](tests/field-plasticity.csv) | 144 × 35 | Axial, shear and mixed unloading cycles with residual strain and plastic work | [Rust](tests/field_plasticity.rs) · [Wasm](tests/field_plasticity.mjs) | [Generator](../src/tests/rust/field-plasticity.sh) |
| [mesh-vertex-spin](tests/mesh-vertex-spin.csv) | 128 × 43/60/77/94 | Spinning free meshes with 192 contacts at a concave shared vertex | [Rust](tests/mesh_vertex_spin.rs) · [Wasm](tests/mesh_vertex_spin.mjs) | [Generator](../src/tests/rust/mesh-vertex-spin.sh) |
| [mesh-vertex-flat](tests/mesh-vertex-flat.csv) | 128 × 43/60/94 | Flat three-way seam under rotating impact, 68 contacts | [Rust](tests/mesh_vertex_spin.rs) · [Wasm](tests/mesh_vertex_spin.mjs) | [Generator](../src/tests/rust/mesh-vertex-spin.sh) |
| [mesh-free-seam](tests/mesh-free-seam.csv) | 128 × 43/53/63 | Exact shared-edge start for two translating meshes | [Rust](tests/mesh_free_slide.rs) · [Wasm](tests/mesh_free_slide.mjs) | [Generator](../src/tests/rust/mesh-free-slide.sh) |
| [curve-segment](tests/curve-segment.csv) | 126 × 7 | One-way projected distances on paths and rational curves | [Rust](tests/curve_distance.rs) · [Wasm](tests/curve_distance.mjs) | [Generator](../src/tests/rust/curve-segment.sh) |
| [sequence-operator](tests/sequence-operator.csv) | 51 × 7 | Repeated operator and editable ramp shared across segments | [Rust](tests/sequence_edit.rs) · [Wasm](tests/sequence_edit.mjs) | [Generator](../src/tests/rust/sequence-edit.sh) |
| [sequence-fillet](tests/sequence-fillet.csv) | 51 × 7 | Recomputed cubic joins after a shared ramp edit | [Rust](tests/sequence_edit.rs) · [Wasm](tests/sequence_edit.mjs) | [Generator](../src/tests/rust/sequence-edit.sh) |
| [tire-edge](tests/tire-edge.csv) | 2 × 5 | Disc endpoint rounding at a raised edge | [Rust](tests/tire_sweep.rs) · [Wasm](tests/tire_sweep.mjs) | [Generator](../src/tests/rust/tire-sweep.sh) |
| [modal-ffrf](tests/modal-ffrf.csv) | 6 × 2138/9556 | Instantaneous floating-frame mass, force and mean-axis constraints at five slewing-beam states | [Rust](tests/modal_ffrf.rs) · [Wasm](tests/modal_ffrf.mjs) | [Generator](../src/tests/rust/modal-ffrf.sh) |
| [beam-sections](tests/beam-sections.csv) | 15 × 47/53/59/65/71 | Centered, compensated and rotated section deflections and support reactions | [Rust](tests/beam_sections.rs) · [Wasm](tests/beam_sections.mjs) | [Generator](../src/tests/rust/beam-sections.sh) |
| [shaft-chain](tests/shaft-chain.csv) | 162 × 29 | Two compliant gear links through preload, release and torque reversal | [Rust](tests/shaft_chain.rs) · [Wasm](tests/shaft_chain.mjs) | [Generator](../src/tests/rust/shaft-chain.sh) |
| [tire-tmeasy](tests/tire-tmeasy.csv) | 96 × 19 | Truck and passenger wheel loads, camber, bristle history and geometric separation | [Rust](tests/tire_tmeasy.rs) · [Wasm](tests/tire_tmeasy.mjs) | [Generator](../src/tests/rust/tire-tmeasy.sh) |
| [tire-methods](tests/tire-methods.csv) | 150 × 19 | Mounted TMeasy and Fiala loads with single, four-point and envelope contact | [Rust](tests/tire_methods.rs) · [Wasm](tests/tire_methods.mjs) | [Generator](../src/tests/rust/tire-tmeasy.sh) |
| [tire-pac89](tests/tire-pac89.csv) | 346 × 26 | Pac89 HMMWV and SUV tires on a prescribed sweep: standstill, creep, slip, camber, load, lift-off and friction limits | [Rust](tests/tire_handling.rs) · [Wasm](tests/tire_handling.mjs) | [Generator](../src/tests/rust/tire-handling.sh) |
| [tire-tmsimple](tests/tire-tmsimple.csv) | 865 × 26 | TMsimple truck, passenger, fitted-spring and bearing-capacity tires on the same sweep | [Rust](tests/tire_handling.rs) · [Wasm](tests/tire_handling.mjs) | [Generator](../src/tests/rust/tire-handling.sh) |
| [tire-pac02](tests/tire-pac02.csv) | 1903 × 26 | Pac02 HMMWV and van tires: use modes 0-4, friction ellipse, left and right side, compiled quirks and documented behaviour | [Rust](tests/tire_handling.rs) · [Wasm](tests/tire_handling.mjs) | [Generator](../src/tests/rust/tire-handling.sh) |
| [models-tires](tests/models-tires.csv) | 7439 × 26 | The 43 force-element tire classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan models, then of the Duro, Kraz, MTV and Unimog U401 models, then of the MAN, mrole and UAZBUS models (Fiala, TMeasy, TMsimple, Pac89 and Pac02; FEDA_Pac02Tire is left out, see the inventory) built from the parameters read from the compiled classes, on the same sweep | [Rust](tests/models_tires.rs) · [Wasm](tests/models_tires.mjs) | [Generator](../src/tests/rust/models-tires.sh) |
| [models-tires-deep](tests/models-tires-deep.csv) | 516 × 26 | The 43 tire classes with a force law at 0.5 to 0.7 of the radius in depth: past the vertical curves and onto the bottoming springs | [Rust](tests/models_tires.rs) · [Wasm](tests/models_tires.mjs) | [Generator](../src/tests/rust/models-tires.sh) |
| [models-tires-right](tests/models-tires-right.csv) | 865 × 26 | CityBus, Generic, HMMWV, Sedan and UAZBUS Pac02 tire classes on the right side, with mirrored coefficients, on the same sweep | [Rust](tests/models_tires.rs) · [Wasm](tests/models_tires.mjs) | [Generator](../src/tests/rust/models-tires.sh) |
| [models-tires-mount](tests/models-tires-mount.csv) | 60 × 17 | Spindle mass and inertia after the mount of each tire class, its radius and width, and the contact material of the rigid tires | [Rust](tests/models_tires.rs) · [Wasm](tests/models_tires.mjs) | [Generator](../src/tests/rust/models-tires.sh) |
| [models-powertrain](tests/models-powertrain.csv) | 8908 × 10 | EngineSimpleMap, EngineSimple, AutomaticTransmissionSimple and AutomaticTransmissionSimpleMap classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan models, then of the Kraz, MTV and Unimog U401 models, then of the HMMWV, MAN 5t and 7t, mrole and UAZBUS models (24 engine and gearbox pairs), and HMMWV_EngineSimple with HMMWV_AutomaticTransmissionSimpleCVT, whose rows add the driveshaft speed 1e-9 on each side of both knots of its ratio ramp, in a ChPowertrainAssembly: full-throttle upshifts, coasting downshifts, stop, reverse, neutral and negative shaft speed | [Rust](tests/models_powertrain.rs) · [Wasm](tests/models_powertrain.mjs) | [Generator](../src/tests/rust/models-powertrain.sh) |
| [models-powertrain-shift](tests/models-powertrain-shift.csv) | 816 × 10 | The same pairs with more than one forward gear (not the one-gear MAN gearboxes or the CVT), with the engine speed 1e-9 (relative) on each side of every shift point | [Rust](tests/models_powertrain.rs) · [Wasm](tests/models_powertrain.mjs) | [Generator](../src/tests/rust/models-powertrain.sh) |
| [models-powertrain-shafts](tests/models-powertrain-shafts.csv) | 8 × 11/37/43/47/49/51/52/57 | Duro, FMTV and Generic EngineShafts and AutomaticTransmissionShafts classes and Generic_ManualTransmissionShafts (inertias, gears, clutch torque limit): inertias, torque and losses maps, gears, shift speeds and latency, torque converter maps, against the ShaftPowertrainSpec read from their descriptions; FMTV_AutomaticTransmissionShafts holds the engine torque map as its capacity factor map, which the reader refuses (the test compares it with the Duro converter map in its place); the Wasm test compares every number of the descriptions and installs and drives each pair | [Rust](tests/models_powertrain.rs) · [Wasm](tests/models_powertrain.mjs) | [Generator](../src/tests/rust/models-powertrain.sh) |
| [models-parts](tests/models-parts.csv) | 78 × 25 | RigidChassis, Wheel, BrakeSimple and BrakeShafts classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan models, then of the Duro, Kraz, MTV (FMTV, LMTV) and Unimog U401 models with their RigidChassisRear classes and torsion and fifth wheel chassis connectors, then of MAN 5t, 7t and 10t, mrole and UAZBUS with the CityBus and HMMWV BrakeShafts: mass, COM, inertia, driver pose, front and rear connectors, torsional stiffness, wheel inertia and size, braking torque and brake shaft inertia, through the native port readers; the Wasm test installs each rear chassis and connector behind FMTV_ChassisFront; the Wasm test reads mass, COM and inertia back from the world and also builds the three vehicles of data/vehicle with the class parts and TMeasy tires, and checks the yaw of each front wheel at steering inputs 0, ±0.2 and ±1 against [models-steering-turn](tests/models-steering-turn.csv), a C++ run of Sedan_Vehicle, CityBus_Vehicle and HMMWV_VehicleFull ([generator](../src/tests/rust/models-steering-turn.sh); 1e-3 rad, free chassis against fixed, with the C++ rack correction clamp of 0.6 m/s) | [Rust](tests/models_parts.rs) · [Wasm](tests/models_parts.mjs) | [Generator](../src/tests/rust/models-parts.sh) |
| [models-tracked](tests/models-tracked.csv) | 62 × 4/5/7/13/19/20/22/31/33/35/47/55/59/63/78/98 | Tracked vehicle classes of the M113 and Marder models (sprockets of the three pin layouts, idlers, idler and road wheels, support rollers, damper suspensions, single-pin, double-pin, band-bushing and band-ANCF shoes, brakes, drivelines, chassis, track assemblies and vehicles): parameters, the layers of the ANCF webs, sampled tensioner, spring and shock laws, and the vehicle placement after Initialize, through the track readers natively and the track exports in Wasm | [Rust](tests/models_tracked.rs) · [Wasm](tests/models_tracked.mjs) | [Generator](../src/tests/rust/models-tracked.sh) |
| [models-tracked-powertrain](tests/models-tracked-powertrain.csv) | 1504 × 10 | M113 and Marder EngineSimple with the single-gear AutomaticTransmissionSimple and EngineSimpleMap with AutomaticTransmissionSimpleMap in a ChPowertrainAssembly on the sweep of models-powertrain.h and the shift points: gear, ratio, motorshaft speed, engine and driveshaft torque, through ConfiguredPowertrain and createPowertrain | [Rust](tests/models_tracked_powertrain.rs) · [Wasm](tests/models_tracked_powertrain.mjs) | [Generator](../src/tests/rust/models-tracked-powertrain.sh) |
| [models-tracked-shafts](tests/models-tracked-shafts.csv) | 8 × 35/37/40/52/55/57 | M113, Marder, HMMWV and mrole EngineShafts and AutomaticTransmissionShafts classes: inertias, torque and losses maps, gears, shift speeds and latency, torque converter maps, against the ShaftPowertrainSpec read from their descriptions; the Wasm test installs and drives each pair | [Rust](tests/models_tracked_powertrain.rs) · [Wasm](tests/models_tracked_powertrain.mjs) | [Generator](../src/tests/rust/models-tracked-powertrain.sh) |
| [models-tracked-bodies](tests/models-tracked-bodies.csv) | 1314 × 15 | Every body of M113_Vehicle_SinglePin, M113_Vehicle_DoublePin, M113_Vehicle_BandBushing, Marder_Vehicle and M113_Vehicle_BandANCF after Initialize at the origin: mass, centre of mass and reference pose of the chassis, sprocket gears, idler carriers and wheels, suspension arms, road wheels, rollers, shoes and double-pin connectors, against `TrackedVehicleParts::bodies` of each vehicle read from the table (1076 bodies, 1.6e-14 relative) | [Rust](tests/models_tracked.rs) · [Wasm](tests/models_tracked.mjs) | [Generator](../src/tests/rust/models-tracked.sh) |
| [models-tracked-shoes](tests/models-tracked-shoes.csv) | 127 × 9 | The 63 left and 64 right shoe bodies of M113_Vehicle_SinglePin after Initialize at the origin: position and rotation, against the single-pin chain laid out from the track descriptions of the table at the track offsets (1.8e-15 m) | [Rust](tests/models_tracked.rs) · [Wasm](tests/models_tracked.mjs) | [Generator](../src/tests/rust/models-tracked.sh) |
| [models-tracked-visual](tests/models-tracked-visual.csv) | 168 × 11 | The shapes that `AddVisualizationAssets` of the M113 and Marder sprocket, idler wheel, road wheel, support roller and band shoe classes adds for NONE, PRIMITIVES and MESH on five vehicles initialized at the origin: count, type, cylinder radius, mesh name and the vertex and face counts of the mesh file, against `vehicle_models::tracked::part_visuals` (124 shapes exact; the counts of the four procedural gear meshes are not built), with `GetVehicleSide`, `GetMeshFile`, `GetType`, `GetTreadVisualizationMeshName` and `getArmBushingData` from `tracked-visual.tsv` | [Rust](tests/models_tracked_visual.rs) · [Wasm](tests/models_tracked_visual.mjs) | [Generator](../src/tests/rust/models-tracked-visual.sh) |
| [models-tracked-wrapper](tests/models-tracked-wrapper.csv) | 420 × 15/24 | The wrappers M113 and Marder after Initialize in eleven cases of their setters (shoe types, double-pin topology, driveline, brake, engine and transmission types with the CVT that builds no powertrain, track bushings and RSDA with the band shoes that ignore them, gyration, fixed chassis, pose, forward and backward speed, drag, CreateTrack): the selected classes, shoe counts, chassis velocity, drag force, the solver, gravity and recovery speed of the system, and the mass, position, rotation, friction and restitution of 409 bodies, through `TrackedModel` natively and `trackedModel` in Wasm | [Rust](tests/models_tracked_wrapper.rs) · [Wasm](tests/models_tracked_wrapper.mjs) | [Generator](../src/tests/rust/models-tracked-wrapper.sh) |
| [models-tracked-contact](tests/models-tracked-contact.csv) | 935 × 7/12/13/14/22 | The wrappers M113 and Marder after Initialize with SetContactMethod and SetChassisCollisionType in eight cases (NSC and SMC with every shoe type; no, box, convex hull and mesh shapes): the kind of system, the boxes and hull points of the chassis body with their family, group and mask, and the friction, restitution, Young modulus, Poisson ratio and coefficients of the material of every contact shape of the sprockets, track wheels and shoes and of the shoe material that meets the sprocket, the solver, gravity and recovery speed of the system, and the shapes that SetChassisVisualizationType(COLLISION) adds | [Rust](tests/models_tracked_contact.rs) · [Wasm](tests/models_tracked_contact.mjs) | [Generator](../src/tests/rust/models-tracked-contact.sh) |
| [models-tracked-wrapper-visual](tests/models-tracked-wrapper-visual.csv) | 1633 × 18 | The shapes that the Set*VisualizationType methods of the M113 (single-pin, band-bushing and double-pin with one and two connectors) and Marder wrappers add after Initialize, in four runs that give each subsystem, the chassis included, a different type of NONE, PRIMITIVES, MESH and COLLISION: per body the shape count, type, mesh counts, and the size, centre and axis of boxes and cylinders, through `InstalledTracked::visual_shapes` natively and `trackedModelVisuals` in Wasm | [Rust](tests/models_tracked_wrapper.rs) · [Wasm](tests/models_tracked_wrapper.mjs) | [Generator](../src/tests/rust/models-tracked-wrapper.sh) |
| [models-tracked-wrapper-ancf](tests/models-tracked-wrapper-ancf.csv) | 1032 × 10/11/13/14/16 | The M113 with an ANCF band track after `Initialize` with three sets of the SetANCFTrackShoe*, SetContactMethod, SetBrakeType and SetInitPosition options (4-node 3 × 4, 8-node 2 × 1 with held curvature, 8-node 1 × 3): counts and contact surface of both belts, every tread, the web nodes of three shoes with weighted sums over all nodes, and the mass and pose of every other body, through `TrackedModel::ancf_belt` and `TrackedVehicleParts::bodies` natively, `trackedModelBelt` and `trackedVehicleBodies` in Wasm | [Rust](tests/models_tracked_wrapper.rs) · [Wasm](tests/models_tracked_wrapper.mjs) | [Generator](../src/tests/rust/models-tracked-wrapper.sh) |
| [models-drivelines](tests/models-drivelines.csv) | 31 × 18 | ShaftsDriveline2WD (BMW E90, CityBus, Gator, Generic, HMMWV, Sedan, Unimog U401, mrole, UAZBUS), ShaftsDriveline4WD (ARTcar, FEDA, G500, Generic, HMMWV, Jeep Cherokee, Duro, Kraz, FMTV, Unimog U401, MAN 5t, mrole, UAZBUS), SimpleDriveline (Generic, HMMWV, FMTV, MAN 5t, mrole) and SimpleDrivelineXWD (MAN 5t, mrole, with its differential bias), mrole_Driveline6WD and mrole_Driveline8WD classes: shaft directions, inertias, conical gear ratios, locking limits and torque split parameters, read back from the installed shaft train. The direct mrole constructor and JSON installer share the [C++ model data](src/vehicle_models/drivelines.tsv) for all four widths. The native test checks the direct installation against compiled values as well. The Wasm test spins each driveline for one step under a driveshaft torque and checks the speeds of the driveshaft and the axles, and the torque split of the simple driveline | [Rust](tests/models_drivelines.rs) · [Wasm](tests/models_drivelines.mjs) | [Generator](../src/tests/rust/models-drivelines.sh) |
| [driveline-locks](tests/driveline-locks.csv) | 240 × 10/18/26/34 | LockAxleDifferential, LockCentralDifferential, Disconnect and GetSpindleTorque of the 2WD, 4WD, 6WD and 8WD shaft drivelines on spinning rigid axles with 60 N m on the drive shaft, 300 steps: clutch modulations, axle and drive shaft speeds, the compiled spindle torques and the same from the reactions of each differential and clutch | [Rust](tests/driveline_locks.rs) · [Wasm](tests/driveline_locks.mjs) also checks rejection of oversized JS indices without changing clutch state ([#569](https://github.com/danielsimonjr/chrono-rs/issues/569)) | [Generator](../src/tests/rust/driveline-locks.sh) |
| [driveline-initial](tests/driveline-initial.csv) | 12 × 7/12/16/22 | ChShaftsDriveline2WD, 4WD (HMMWV files), 6WD and 8WD (mrole classes) Initialize on spinning RigidSuspension axles, one step and 200 steps: compiled_quirks gives the C++ start and box inertias, the default start satisfies the gear rows and a free driveline keeps its speeds | [Rust](tests/driveline_initial.rs) · [Wasm](tests/driveline_initial.mjs) | [Generator](../src/tests/rust/driveline-initial.sh) |
| [driveline-sync](tests/driveline-sync.csv) | 84 × 2/8/12/16/20 | The run-time interface of ChShaftsDriveline2WD, 4WD (HMMWV files), 6WD and 8WD (mrole classes) on spinning RigidSuspension axles: GetTemplateName, Synchronize through three torque phases, LockAxleDifferential and LockCentralDifferential, Disconnect, GetNumDrivenAxles, GetOutputDriveshaftSpeed and GetSpindleTorque every 20 of 400 steps, with the compiled 8WD reactions and the reactions kept after Disconnect | [Rust](tests/driveline_sync.rs) · [Wasm](tests/driveline_sync.mjs) | [Generator](../src/tests/rust/driveline-sync.sh) |
| [driveline-simple](tests/driveline-simple.csv) | 294 × 2/9/13/14/17/21 | ChSimpleDriveline (HMMWV and MAN 5t files) and ChSimpleDrivelineXWD (MAN 5t file, one to four axles): GetTemplateName, eight probes with imposed axle speeds across the bias ramp under both torque signs, then every 5 of 200 steps through Synchronize, SetZeroTorqueBand and Disconnect: GetNumDrivenAxles, GetOutputDriveshaftSpeed, axle speeds, GetSpindleTorque and the differential biases | [Rust](tests/driveline_simple.rs) · [Wasm](tests/driveline_simple.mjs) | [Generator](../src/tests/rust/driveline-simple.sh) |
| [models-steering](tests/models-steering.csv) | 25 × 62 | PitmanArm (ARTcar, FEDA, Generic, HMMWV, mrole), RackPinion (BMW E90, CityBus, Gator, Generic, HMMWV, Sedan, mrole 1 and 2), RotaryArm (CityBus, G500, Jeep Cherokee, Duro, Kraz, FMTV, Unimog U401, MAN 5t, MAN 10t RotaryArm2, UAZBUS) and PitmanArmShafts (HMMWV, mrole) classes: masses, inertias, hardpoints, axes, limits and the column of the shafts variant; the Wasm test installs each one and checks its mass, center and full-lock target | [Rust](tests/models_steering.rs) · [Wasm](tests/models_steering.mjs) | [Generator](../src/tests/rust/models-steering.sh) |
| [models-feda-tire-corrected](tests/models-feda-tire-corrected.csv) | 704 × 26 | Four FEDA classes and JSON descriptors reading the same TIR per variant. Twelve additional pressure-sensitive contact states compare independent TIR and inline JSON coefficients. Separate checks cover inline pressure comments, invalid inflation pressure, the C++ rolling resistance fallback, vanishing friction peaks and zero stiffness with nonzero force offsets. Both default replays compare the complete wrench, bristles, depth, radius and slip at every step. | [Rust](tests/models_feda_tire.rs) · [Wasm](tests/models_feda_tire.mjs) | [Generator](../src/tests/rust/models-feda-tire.sh) |
| [models-feda-tire](tests/models-feda-tire.csv) | 519 × 26 | Historical FEDA sweep from 40, 60 and 95 psi tires. The archived C++ class dropped camber and integrated the bristles through 48 nonfinite wrenches. These rows retain the compatibility checks. | [Rust](tests/models_feda_tire.rs) · [Wasm](tests/models_feda_tire.mjs) | [Generator](../src/tests/rust/models-feda-tire.sh) |
| [models-feda-tire-pressure](tests/models-feda-tire-pressure.csv) | 16 × 2 | Historical file selection across the 50, 65 and 82.5 psi thresholds and their floating-point neighbors. Four failure markers correspond to the 70 psi file. The current reader selects file index 2 in all four cases. | [Rust](tests/models_feda_tire.rs) · [Wasm](tests/models_feda_tire.mjs) | [Generator](../src/tests/rust/models-feda-tire.sh) |
| [models-truck-wrappers-defaults](tests/models-truck-wrappers-defaults.csv) | 7 × 24 | The members of `uaz::UAZBUS`, `uaz::UAZBUS_SAE`, `fmtv::LMTV`, `fmtv::MTV`, `mrole::mrole_Full`, `mrole::mrole_Reduced` and `kraz::Kraz` as their constructors set them, equal to the options of `VehicleModel::new`; the same in Wasm | [Rust](tests/models_truck_wrappers.rs) · [Wasm](tests/models_truck_wrappers.mjs) | [Generator](../src/tests/rust/models-truck-wrappers.sh) |
| [models-truck-wrappers-choices](tests/models-truck-wrappers-choices.csv) | 89 × 15 | The vehicle, engine, transmission, tire, brake and steering classes, the tire mass and `GetMaxTireSpeed` that the first five wrappers build for each tire, engine, transmission, brake and steering type and each tire inflation mode, and those of the tractor of the Kraz, all equal; the brakes as compiled (`UAZBUS_Vehicle` puts the front brakes on its rear axle); the same in Wasm | [Rust](tests/models_truck_wrappers.rs) · [Wasm](tests/models_truck_wrappers.mjs) | [Generator](../src/tests/rust/models-truck-wrappers.sh) |
| [models-truck-wrappers-run](tests/models-truck-wrappers-run.csv) | 39 × 21 | `mrole::mrole_Reduced` with TMeasy tires for 0.4 s with throttle, steering and braking, then for 0.16 s from 20 m/s with aerodynamic drag, the front and the central differential locked, and for 0.16 s with a fixed chassis, restarted from every row of [models-truck-wrappers-states](tests/models-truck-wrappers-states.csv) and compared 20 steps later with 4096 solver sweeps on both sides: position 1.2e-13 m, rotation 1.6e-14, speed 3.1e-12 m/s, spindle omegas 5.5e-10 rad/s, output torque 1.9e-7 N·m. The compiled `Initialize` of this wrapper puts tires on the axles 2 and 3 (mrole.cpp:158, 202, 228 and 254) of a vehicle with two (mrole_VehicleReduced.cpp:75) and crashes: the generator with the argument `crash` ends with signal 11. So the generator takes its steps with tires on the two real axles, and removes the contact boxes that `mrole_Chassis` adds for `CollisionType::NONE`. The compiled rack and drag are one step late: the test feeds the steering of the step before, the generator updates the drag load after `Synchronize` | [Rust](tests/models_truck_wrappers.rs) · [Wasm](tests/models_truck_wrappers.mjs) | [Generator](../src/tests/rust/models-truck-wrappers.sh) |
| [models-truck-wrappers-states](tests/models-truck-wrappers-states.csv) | 42 × 29/30/190/203 | The bodies, shafts, tire bristles and forces, brake torques and shift clock of the runs above, from which the replay restarts | [Rust](tests/models_truck_wrappers.rs) · [Wasm](tests/models_truck_wrappers.mjs) | [Generator](../src/tests/rust/models-truck-wrappers.sh) |
| [models-wrapper](tests/models-wrapper.csv) | 304 × 19 | `hmmwv::HMMWV_Full` (variant 0) and `hmmwv::HMMWV_Reduced` (variant 2) with TMeasy tires built by the shared wrapper `vehicle_models::wrapper::VehicleModel` from the model class descriptions, settled, under throttle from 0.2 s and steering from 0.4 s for 1.5 s; variants 1 and 3 are the compiled wrappers with 2000 solver iterations. HMMWV_Full with the compiled Pitman row and update timing reaches peak position errors of 3.83e-5 m in Linux Rust and 9.86e-6 m in WebAssembly. Peak rear-left spindle error rises to 0.488 rad/s in Rust and 0.292 rad/s in WebAssembly. [Paired measurements and controls](tests/wheeled-jacobian.md) document the 150-iteration smoke limits. HMMWV_Reduced: until 0.4 s position 2.2e-7 m, rotation 1.1e-6; after 1.5 s y 7.5e-4 m, z 1.2e-5 m, rotation 1.6e-4, spindle omegas 0.013 rad/s. Gear on every row, mass to 1e-12 relative; the same in Wasm | [Rust](tests/models_wrapper.rs) · [Wasm](tests/models_wrapper.mjs) | [Generator](../src/tests/rust/models-wrapper.sh) |
| [models-wishbones](tests/models-wishbones.csv) | 9 × 89 | DoubleWishbone classes of the BMW E90 rear, the Generic plain, front and rear, the HMMWV front and rear, the Sedan and the ARTcar front and rear (with products of inertia, in `artcar.tsv`): bodies, hardpoints, axle inertia, angles and spring free length through the DoubleSpec reader; the Wasm test checks the mass and center of the installed axle | [Rust](tests/models_wishbones.rs) · [Wasm](tests/models_wishbones.mjs) | [Generator](../src/tests/rust/models-wishbones.sh) |
| [models-wishbones-bodies](tests/models-wishbones-bodies.csv) | 74 × 11 | Every body of the same nine classes initialized on a fixed chassis: mass, COM and the inertia tensor in world axes, which carries the products of inertia of the ARTcar arms and uprights; compared body by body after `SuspensionSpec::install` (1.4e-15 of the largest moment) and as the inertia of the whole system in Wasm | [Rust](tests/models_wishbones.rs) · [Wasm](tests/models_wishbones.mjs) | [Generator](../src/tests/rust/models-wishbones.sh) |
| [models-wishbones-forces](tests/models-wishbones-forces.csv) | 698 × 6 | Spring and shock forces of the same nine classes across the stops and the bump windows, at each stop and window length and the next double on each side, and at 15 m/s; the class laws without a C++ template key (Sedan and BMW E90 stop curves, HMMWV_ShockForce and Generic_ShockForce) take port keys of `tsda`. Column 6, the C++ template, differs from the class at 218 samples | [Rust](tests/models_wishbones.rs) · [Wasm](tests/models_wishbones.mjs) | [Generator](../src/tests/rust/models-wishbones.sh) |
| [models-multilink](tests/models-multilink.csv) | 2 × 97 | Generic_MultiLink and Sedan_MultiLink classes: bodies, hardpoints, universal joint axes, axle inertia, angles and spring free length through the MultiLinkSpec reader; the Wasm test checks the positions and masses of the installed axle and its spring and shock lengths | [Rust](tests/models_multilink.rs) · [Wasm](tests/models_multilink.mjs) | [Generator](../src/tests/rust/models-multilink.sh) |
| [models-multilink-forces](tests/models-multilink-forces.csv) | 60 × 6 | Linear spring and damper forces of Generic_MultiLink and Sedan_MultiLink, equal for the class and for the C++ template built from the description | [Rust](tests/models_multilink.rs) · [Wasm](tests/models_multilink.mjs) | [Generator](../src/tests/rust/models-multilink.sh) |
| [models-leafsprings](tests/models-leafsprings.csv) | 19 × 34 | Tube axle classes: CityBus_LeafspringAxle, the Kraz tractor front (ToeBarLeafspringAxle) and rear and trailer leaf spring axles, FMTV_ToebarLeafspringAxle, LMTV_LeafspringAxle, MTV_LeafspringAxle1 and 2, Duro_DeDionAxle and Duro_ToeBarDeDionAxle, U401_PushPipeAxle and U401_ToeBarPushPipeAxle, MTV_Solid3LinkAxle1 and 2, then UAZBUS_LeafspringAxle, CityBus_ToeBarLeafspringAxle, UAZBUS_ToeBarLeafspringAxle and UAZBUS_SAELeafspringAxle (through SaeSpec): spindle, axle tube, spring and shock points, axle inertia, angles and spring free length through the LeafSpec, GuidedSpec and TruckSpec readers (SaeSpec for the SAE class); the Wasm test installs each axle on a fixed chassis and checks the positions and masses of its bodies and its spring and shock lengths | [Rust](tests/models_leafsprings.rs) · [Wasm](tests/models_leafsprings.mjs) | [Generator](../src/tests/rust/models-leafsprings.sh) |
| [models-leafsprings-steering](tests/models-leafsprings-steering.csv) | 7 × 34 | Knuckle, tie rod and drag link of the seven toe-bar classes, with the drag link point of the knuckle signed by the actuated side (right for Duro_ToeBarDeDionAxle) | [Rust](tests/models_leafsprings.rs) · [Wasm](tests/models_leafsprings.mjs) | [Generator](../src/tests/rust/models-leafsprings.sh) |
| [models-leafsprings-guides](tests/models-leafsprings-guides.csv) | 6 × 26 | Push pipe and Panhard rod of the U401 axles, Watt linkage of the Duro axles, triangle and longitudinal links of the MTV three-link axles | [Rust](tests/models_leafsprings.rs) · [Wasm](tests/models_leafsprings.mjs) | [Generator](../src/tests/rust/models-leafsprings.sh) |
| [models-leafsprings-forces](tests/models-leafsprings-forces.csv) | 1235 × 6 | Spring forces across both stops, at each stop length and the next double on each side, and degressive shock forces to 15 m/s of the 19 tube axle classes, whose stop curves take port keys of `tsda`. Column 6, the C++ template, differs from the class at the 10 samples of each class past the end of its stop curve and at the minimum length of the SAE auxiliary spring, where the class gives 1.4e-12 N | [Rust](tests/models_leafsprings.rs) · [Wasm](tests/models_leafsprings.mjs) | [Generator](../src/tests/rust/models-leafsprings.sh) |
| [degressive-damper](tests/degressive-damper.csv) | 66 × 7 | DegressiveDamperForce from its four constructors, with a coefficient and a degressivity per stroke, at eleven extension speeds to 15 m/s | [Rust](tests/degressive_damper.rs) · [Wasm](tests/degressive_damper.mjs) | [Generator](../src/tests/rust/degressive-damper.sh) |
| [models-leafsprings-sae](tests/models-leafsprings-sae.csv) | 2 × 32 | Leaves of UAZBUS_SAELeafspringAxle and UAZBUS_SAEToeBarLeafspringAxle: front and rear hanger, clamp and shackle points, and the mass and inertia of the leaves, the half clamp and the shackle, through SaeSpec; the Wasm test checks the positions of the installed leaves, clamps and shackle and the added mass | [Rust](tests/models_leafsprings.rs) · [Wasm](tests/models_leafsprings.mjs) | [Generator](../src/tests/rust/models-leafsprings.sh) |
| [models-leafsprings-sae-torques](tests/models-leafsprings-sae-torques.csv) | 96 × 6 | Torques of the four left rotational springs of UAZBUS_SAELeafspringAxle and, with its compiled damping, UAZBUS_SAEToeBarLeafspringAxle (lateral and vertical, front and rear half) at four angles and three rates, against the springs that SaeSpec installs from the leaf stiffness, bias and preload read back from the class functors; the C++ template gives the same torques | [Rust](tests/models_leafsprings.rs) · [Wasm](tests/models_leafsprings.mjs) | [Generator](../src/tests/rust/models-leafsprings.sh) |
| [models-man-suspensions](tests/models-man-suspensions.csv) | 5 × 94 | Axle classes of the MAN 5t, 7t and 10t trucks: spindle, tube, spring and shock points, triangle and longitudinal links and, for the three bell crank axles, knuckle, bell crank, drag link and tie rod | [Rust](tests/models_man.rs) · [Wasm](tests/models_man.mjs) | [Generator](../src/tests/rust/models-man.sh) |
| [models-man-suspensions-forces](tests/models-man-suspensions-forces.csv) | 340 × 5 | Spring forces `k1 d + k2 d abs(d)` with their stop curves across both stop lengths and degressive shock forces to 15 m/s of the five MAN axle classes | [Rust](tests/models_man.rs) · [Wasm](tests/models_man.mjs) | [Generator](../src/tests/rust/models-man.sh) |
| [models-man-vehicles](tests/models-man-vehicles.csv) | 10 × 54 | MAN_5t_Vehicle, MAN_7t_Vehicle and MAN_10t_Vehicle with simple and shaft brakes, the 4WD shaft driveline and the analytical driveline on all axles, after SetInitWheelAngVel and Initialize at a turned pose: masses, chassis, steering links and spindles, axle shaft speeds, wheelbase, steering limits, driven axles and brakes | [Rust](tests/models_man.rs) · [Wasm](tests/models_man.mjs) | [Generator](../src/tests/rust/models-man.sh) |
| [models-man-hardpoints](tests/models-man-hardpoints.csv) | 113 × 7 | Names and points that LogHardpointLocations of the three MAN vehicles prints for every axle | [Rust](tests/models_man.rs) · [Wasm](tests/models_man.mjs) | [Generator](../src/tests/rust/models-man.sh) |
| [models-man-debug-log](tests/models-man-debug-log.csv) | 24 × 7 | Length and force of the springs and shocks that DebugLog of the three MAN vehicles prints with the chassis dropped by 0.06 m and moving | [Rust](tests/models_man.rs) · [Wasm](tests/models_man.mjs) | [Generator](../src/tests/rust/models-man.sh) |
| [models-wrapper-shapes](tests/models-wrapper-shapes.csv) | 2604 × 8/10/11/14/16/30 | The 21 wrapper classes (Kraz with its trailer, HMMWV_Full, HMMWV_Reduced, Sedan, BMW_E90, ARTcar, G500, Gator, CityBus, Cherokee, U401, UAZBUS, UAZBUS_SAE, Duro, LMTV, MTV with both rear suspensions, mrole_Reduced, mrole_Full, MAN_5t, MAN_7t, MAN_10t) after Initialize: every shape on a body and every spring and segment along a link that `SetChassisVisualizationType`, `SetChassisRearVisualizationType`, `SetSubchassisVisualizationType`, `SetSuspensionVisualizationType`, `SetSteeringVisualizationType`, `SetWheelVisualizationType` and `SetTireVisualizationType` (for the tractor and for the trailer of the Kraz) show with NONE, PRIMITIVES, MESH and COLLISION, and the contact shapes, family, group, mask and material of every chassis for the four types of `SetChassisCollisionType`; the contact shapes of the chassis classes of the FEDA, Generic and Kraz models | [Rust](tests/models_wrapper_shapes.rs) · [Wasm](tests/models_wrapper_shapes.mjs) | [Generator](../src/tests/rust/models-wrapper-shapes.sh) |
| [models-wrapper-rigid](tests/models-wrapper-rigid.csv) | 224 × 26 | The same wrappers with `TireModelType::RIGID`, `RIGID_MESH` and `TMEASY` after Initialize: the mass of the vehicle and, of every spindle with its rim and tire, the mass, the inertia matrix, every contact cylinder and mesh with its frame and friction, and the collision family and mask | [Rust](tests/models_wrapper_shapes.rs) · [Wasm](tests/models_wrapper_shapes.mjs) | [Generator](../src/tests/rust/models-wrapper-shapes.sh) |
| [models-fleet-wrappers](tests/models-fleet-wrappers.csv) | 405 × 24/26/28/29/30/31/32/35/36/37/38/40/41/42/45/46/51/52/53/55/59/61/63/64/66/68/72/191/195/201/203/213/227/235/237/245/248/252/261/305/313/325/326/333/339/403/411/417/495/516/574/578/582/584/588/592/600 | The wrappers Sedan, BMW_E90, ARTcar, G500, Gator, CityBus, Cherokee, U401, UAZBUS, UAZBUS_SAE, Duro, LMTV, mrole_Reduced and mrole_Full with TMeasy tires, stepped by their own Synchronize and Advance: with the options of the constructor and a tire step, and with SMC contact, envelope sampling, initial speeds, drag, the other brake type, locked differentials and the simple-map powertrain; then mrole_Reduced and mrole_Full with every other `SetDriveType` (2WD, 6WD, 8WD, simple and simple XWD drivelines), the MTV with leaf spring and with walking beam rear axles, the ARTcar with other motor values and rolling resistance, the Kraz with its trailer and the U401 with Fiala tires. For 4 windows of each variant (settling, throttle, steering, braking) the whole state at the start and after 20 steps, replayed from each start state; the solver converges on both sides (Barzilai-Borwein, or PSOR with relaxation 1.95), and the measured errors stand in [models-fleet-wrappers-measured.tsv](tests/models-fleet-wrappers-measured.tsv) | [Rust](tests/models_fleet_wrappers.rs) · [Wasm](tests/models_fleet_wrappers.mjs) | [Generator](../src/tests/rust/models-fleet-wrappers.sh) |
| [models-car-wrappers-defaults](tests/models-car-wrappers-defaults.csv) | 14 × 26 | The members of `sedan::Sedan`, `bmw::BMW_E90`, `artcar::ARTcar`, `gclass::G500`, `gator::Gator`, `citybus::CityBus` and `jeep::Cherokee` that each of their two constructors sets | [Rust](tests/models_car_wrappers.rs) · [Wasm](tests/models_car_wrappers.mjs) | [Generator](../src/tests/rust/models-car-wrappers.sh) |
| [models-car-wrappers-choices](tests/models-car-wrappers-choices.csv) | 85 × 14 | The vehicle, engine, transmission, tire, brake, steering and driveline classes and the tire masses that `Initialize` of the car wrappers builds for each value of each option | [Rust](tests/models_car_wrappers.rs) · [Wasm](tests/models_car_wrappers.mjs) | [Generator](../src/tests/rust/models-car-wrappers.sh) |
| [models-car-wrappers-fixed](tests/models-car-wrappers-fixed.csv) | 15 × 5 | The car and truck wrappers with `SetChassisFixed(true)` after one step: chassis position and speed; the chassis of the Kraz moves (Kraz_tractor_Chassis.cpp:39-40 drops the argument), in the port under `compiled_quirks` only | [Rust](tests/models_car_wrappers.rs) · [Wasm](tests/models_car_wrappers.mjs) | [Generator](../src/tests/rust/models-car-wrappers.sh) |
| [models-man-wrapper](tests/models-man-wrapper.csv) | 161 × 21/23/25/38/41/42/46/56/61/64/329/337/419/429/612/622/628 | The wrappers `man::MAN_5t`, `man::MAN_7t` and `man::MAN_10t` with TMeasy tires, stepped by their own Synchronize and Advance with 4096 solver iterations: the 4WD shaft driveline and `SetDriveline6WD` and `SetDriveline8WD`, simple and shaft brakes, the simple-map and simple engines, initial wheel speeds, brake locking and aerodynamic drag, and SMC contact with a tire step and envelope sampling (9 variants). For 76 windows (settling, throttle, steering, braking) the whole state at the start and the pose, speed, wheel speeds and powertrain after 20 steps, replayed from each start state | [Rust](tests/models_man_wrapper.rs) · [Wasm](tests/models_man_wrapper.mjs) | [Generator](../src/tests/rust/models-man-wrapper.sh) |
| [models-subsystems](tests/models-subsystems.csv) | 4 × 19 | FMTV_AntirollBarRSD, Generic_AntirollBarRSD and FEDA_AntirollBarRSD (arm, droplink and rotational spring-damper) and MTV_Balancer (beam, pin and maximum pitch) classes; the Wasm test installs the bar between two supports and checks its composite inertia, and places the balancer on MTV_ChassisRear and checks both beams, their mirrored hinges and pitch limits | [Rust](tests/models_subsystems.rs) · [Wasm](tests/models_subsystems.mjs) | [Generator](../src/tests/rust/models-subsystems.sh) |
| [models-cars2](tests/models-cars2.csv) | 14 × 4/12/36/42/55/57/60/71/93/108/119 | The subsystem classes of the family tables: BMW_E90_AntiRollBarFront and Rear (AntirollBarRSD) and BMW_E90_MacPhersonStrut with its tierod bodies, its spring with stop curves and its degressive shock (`bmw.tsv`), Gator_SingleWishbone, Gator_RigidSuspension and Gator_SimpleDriveline as a one-axle SimpleDrivelineXWD (`gator.tsv`), Cherokee_EngineShafts, Cherokee_AutomaticTransmissionShafts, Cherokee_SolidAxleFront (SolidAxle) and Cherokee_SolidAxleRear (LeafspringAxle) (`jeep.tsv`), G500_FrontAxle (ToeBarRigidPanhardAxle) and G500_RearAxle (RigidPanhardAxle) (`gclass.tsv`), CityBus_SolidAxleFront and Rear (`citybus.tsv`: a SolidAxle without trackbar, since the classes leave the trackbar getters pure and C++ cannot construct them; the readers refuse it), against their getters, through the descriptions and the AntirollBarSpec, StrutSpec, SingleSpec, RigidAxleSpec, SimpleDriveline, ShaftPowertrainSpec, SolidSpec, LeafSpec and GuidedSpec readers; the Wasm test installs the bars and checks their composite inertia | [Rust](tests/models_cars2.rs) · [Wasm](tests/models_cars2.mjs) | [Generator](../src/tests/rust/models-cars2.sh) |
| [models-cars2-forces](tests/models-cars2-forces.csv) | 287 × 5 | The spring (linear with stop curves) and the degressive shock of BMW_E90_MacPhersonStrut the spring-damper of Gator_SingleWishbone and the springs with stops and degressive shocks of the two Cherokee and the two G500 axles, the linear springs and dampers of the two CityBus solid axles, the springs from 0.2 m below to 0.2 m above their free length, past both stops, and the dampers at speeds from -15 to 15 m/s, against the port force law of the description | [Rust](tests/models_cars2.rs) · [Wasm](tests/models_cars2.mjs) | [Generator](../src/tests/rust/models-cars2.sh) |
| [models-cars2-driveline](tests/models-cars2-driveline.csv) | 17 × 8 | Gator_SimpleDriveline::Synchronize on two axle shafts across its bias ramp (0.25 to 0.5 rad/s), with sign changes, zero speed, zero and negative torque, then Disconnect: driveshaft speed and spindle torques of the driven and an undriven axle, replayed with SimpleLine on the one-axle SimpleDrivelineXWD description | [Rust](tests/models_cars2.rs) · [Wasm](tests/models_cars2.mjs) | [Generator](../src/tests/rust/models-cars2.sh) |
| [models-cars2-vehicle](tests/models-cars2-vehicle.csv) | 1 × 20 | Cherokee_Vehicle after Initialize: the suspension locations of both axles, the steering location and orientation, GetWheelbase, GetMinTurningRadius, GetMaxSteeringAngle, GetNumberAxles and the driven axles, against the description in jeep.tsv and the ShaftVehicleSpec that reads it; the generator checks that the part classes named in jeep.tsv are those of the compiled vehicle | [Rust](tests/models_cars2.rs) · [Wasm](tests/models_cars2.mjs) | [Generator](../src/tests/rust/models-cars2.sh) |
| [models-cars3-visual](tests/models-cars3-visual.csv) | 939 × 4/6/13/18 | The visualization width and radius of 23 tire classes of the HMMWV, Sedan, BMW E90, ARTcar, G500, Gator, Cherokee, CityBus and MAN models, the spindle shape that AddVisualizationAssets of these classes and of the two ARTcar wheels adds (count, kind, frame, size, mesh file and mesh name) for two offsets, both sides and four VisualizationType values, the count after RemoveVisualizationAssets, the steady TMeasy forces at 21 slips on two axes under one and two nominal loads, and the rim shapes that Construct of HMMWV_Wheel and Cherokee_Wheel adds; `models-cars3-meshes.txt` holds the mesh names and `models-cars3-plots.txt` of the same generator holds the 17 Gnuplot files of GenerateCharacteristicPlots of the TMeasy and TMsimple classes, equal byte for byte with `compiled_quirks` (the TMeasy files are empty, the TMsimple files have an open quote, four classes write beside the folder) | [Rust](tests/models_cars3_visual.rs) · [Wasm](tests/models_cars3_visual.mjs) | [Generator](../src/tests/rust/models-cars3-visual.sh) |
| [models-cars3-vehicles](tests/models-cars3-vehicles.csv) | 1217 × 7/8/11/12/16 | Sedan_Vehicle, BMW_E90_Vehicle, ARTcar_Vehicle, G500_Vehicle, Gator_Vehicle, CityBus_Vehicle, Cherokee_Vehicle and HMMWV_VehicleFull with their brake, driveline and tierod choices (17 vehicles) after Initialize: mass, wheelbase, steering limits, driven axles, wheels and brakes, every body with its inertia tensor, LogHardpointLocations, SetInitWheelAngVel, and with a rolled and turning chassis the spring and shock getters and LogConstraintViolations | [Rust](tests/models_cars3_vehicles.rs) · [Wasm](tests/models_cars3_vehicles.mjs) | [Generator](../src/tests/rust/models-cars3-vehicles.sh) |
| [models-cars3-wrappers](tests/models-cars3-wrappers.csv) | 98 × 24/28/36/41/42/46/186/232/308/320/321/406 | The wrappers Sedan, BMW_E90, ARTcar, G500 (shaft engine option), Gator, CityBus and Cherokee with TMeasy tires on a flat road at 8 m/s: throttle, one period of steering at 10 Hz, braking; a restart from every recorded state and 20 steps of 1 ms to the next one | [Rust](tests/models_cars3_wrappers.rs) · [Wasm](tests/models_cars3_wrappers.mjs) | [Generator](../src/tests/rust/models-cars3-wrappers.sh) |
| [models-sedan-driver](tests/models-sedan-driver.csv) | 61 × 3/4/10 | Sedan_AIDriver: steering law and pedals for a chassis with a prescribed speed; the torque and shaft inertia of Sedan_BrakeShafts | [Rust](tests/models_sedan_driver.rs) · [Wasm](tests/models_sedan_driver.mjs) | [Generator](../src/tests/rust/models-sedan-driver.sh) |
| [models-generic-suspension](tests/models-generic-suspension.csv) | 211 × 4/6/8/9/10/12/18 | Generic_RigidSuspension, Generic_RigidPinnedAxle, Generic_MacPhersonStrut, Generic_SolidAxle and Generic_HendricksonPRIMAXX (`generic-suspension.tsv`) installed on a fixed tilted chassis with spinning wheels: steerability, track, mass and axle inertias, every body (mass, position, inertia tensor in world axes, velocities), visualization cylinder, spring-damper (points, rest length, force) and massless rod, and every getter of the five headers by its C++ name, force functors at seven lengths and speeds. The generator checks that the C++ JSON templates build the same suspensions from the descriptions | [Rust](tests/models_generic_suspension.rs) · [Wasm](tests/models_generic_suspension.mjs) | [Generator](../src/tests/rust/models-generic-suspension.sh) |
| [models-feda-rolling](tests/models-feda-rolling.csv) | 101 × 14 | FEDA TMeasy rolling start on flat terrain, 100 steps of 1 ms at 1500 BB iterations. Step, clock, chassis reference position and speed, four spindle speeds, gear, motorshaft speed, driveshaft torque and mass. Both ports reproduce shifts at 2, 3, 9 and 25 ms. | [Rust](tests/models_feda_wrapper.rs) · [Wasm](tests/models_feda_wrapper.mjs) | [Generator](../src/tests/rust/feda-settings.sh) |
| [models-feda-suspension](tests/models-feda-suspension.csv) | 580 × 4/6/8/10/12/18 | FEDA_DoubleWishboneFront and Rear (`feda-suspension.tsv`, `feda::suspension_json`) for five pairs of ride height (clamped) and damper mode, with the rows of models-generic-suspension: the coil and air spring AirCoilSpringBistopForce with its stops and the two passive shocks. The force of a closed air spring is NaN in C++ and infinite in the port | [Rust](tests/models_feda_suspension.rs) · [Wasm](tests/models_feda_suspension.mjs) | [Generator](../src/tests/rust/models-feda-suspension.sh) |
| [models-feda-shock](tests/models-feda-shock.csv) | 25 × 4 | Mode 1 on both FEDA axles. Prescribed velocity, delayed velocity, delayed force and reaction after each 0.5 ms step. The probe compiles FEDA_ShockODE, FEDA_ShockForce and the ChFunctionInterp methods with test doubles for the link and vector accessors. | [Rust](tests/models_feda_suspension.rs) · [Wasm](tests/models_feda_suspension.mjs) | [Generator](../src/tests/rust/models-feda-shock.sh) |
| [models-feda-strut](tests/models-feda-strut.csv) | 600 × 7 | A mass on the spring and the shock of each variant of models-feda-suspension, in EULER_IMPLICIT_LINEARIZED steps of 1 ms: into the bump stop, from past the rebound stop and a fast light mass, with height, speed and both forces every ten steps. Each sample starts from the compiled sample before it (largest error 1.5e-14); a free run of 200 steps is a smoke test (7.3e-13, the rounding of the steps added up) | [Rust](tests/models_feda_suspension.rs) · [Wasm](tests/models_feda_suspension.mjs) | [Generator](../src/tests/rust/models-feda-suspension.sh) |
| [models-two-axle](tests/models-two-axle.csv) | 990 × 4/5/6/7/8/9/10/12/13/14/17/18 | Historical `47d2a9b0d1` behavior of FEDA_Vehicle for three and Generic_Vehicle for nine choices of their constructor arguments (`two-axle.tsv`, `vehicle_models::feda`, `generic` and `cars`): part classes, limits, every body and shaft after Initialize at 3 m/s with `compiled_quirks` (C++ moves the chassis body only, the port every part by default), spindle speeds and brake torque, and for a rolled chassis the spring, shock and constraint values of DebugLog; the hardpoints of the FEDA; the tires of 11 types and the parts of 12 powertrain pairs of Generic_Vehicle. The universal joints of Generic_MultiLink are the compiled ones, on a quaternion that is not a unit one; the default has unit axes at a right angle and differs by up to 2.3e-4 | [Rust](tests/models_two_axle.rs) · [Wasm](tests/models_two_axle.mjs) | [Generator](../src/tests/rust/models-two-axle.sh) |
| [models-tire-visual](tests/models-tire-visual.csv) | 104 × 4/29 | The records of tire-visual for the five Generic tires on Generic_Wheel and the three FEDA tires on FEDA_Wheel, from their descriptions (`tire-visual.tsv`) | [Rust](tests/models_tire_visual.rs) · [Wasm](tests/models_tire_visual.mjs) | [Generator](../src/tests/rust/models-tire-visual.sh) |
| [models-tire-plots](tests/models-tire-plots.csv) | 434 × 2/3 | Path and text of the files that GenerateCharacteristicPlots of the TMeasy and TMsimple tires of both vehicles writes, for a wheel at rest | [Rust](tests/models_tire_visual.rs) · [Wasm](tests/models_tire_visual.mjs) | [Generator](../src/tests/rust/models-tire-visual.sh) |
| [models-rim-shape](tests/models-rim-shape.csv) | 12 × 3/12 | The collision cylinder that Generic_Wheel::Construct adds to the spindle (radius, height, frame) for both sides and three offsets, and none for FEDA_Wheel | [Rust](tests/models_tire_visual.rs) · [Wasm](tests/models_tire_visual.mjs) | [Generator](../src/tests/rust/models-tire-visual.sh) |
| [models-reduced](tests/models-reduced.csv) | 6 × 55 | DoubleWishboneReduced classes of the HMMWV, mrole and Generic, front and rear: spindle, upright, arm, tierod and shock points, axle inertia, camber, toe and the linear shock, through ReducedSpec; the Wasm test installs each one and checks the spindle mass and position | [Rust](tests/models_reduced.rs) · [Wasm](tests/models_reduced.mjs) | [Generator](../src/tests/rust/models-reduced.sh) |
| [models-vehicles](tests/models-vehicles.csv) | 12 × 11/30 | Duro_Vehicle, U401_Vehicle, Kraz_tractor, Kraz_trailer on the tractor and MTV_Vehicle with the walking beam after Initialize: mass, chassis center of mass, wheelbase, steering limits, driven suspension indexes as compiled and spindle positions; then, at the origin, CityBus_Vehicle, HMMWV_VehicleFull (AWD with Pitman arm and simple brakes; RWD with rack and shaft brakes), HMMWV_VehicleReduced, mrole_VehicleReduced and UAZBUS_Vehicle (simple and shaft brakes): the mass of all bodies, wheelbase, steering limits, steering link position and driven axles as compiled. Duro_Vehicle, U401_Vehicle and UAZBUS_Vehicle drive the rear axle twice and UAZBUS_Vehicle has the front brakes on the rear axle; the descriptions hold the documented parts and `vehicle_models::compiled_json` gives the compiled ones; the descriptions name the part classes of the other tables and are read by ShaftVehicleSpec, MultiAxleSpec, TrailerSpec and WalkingBeamSpec, natively and through Wasm | [Rust](tests/models_vehicles.rs) · [Wasm](tests/models_vehicles.mjs) | [Generator](../src/tests/rust/models-vehicles.sh) |
| [models-vehicles-wheels](tests/models-vehicles-wheels.csv) | 30 × 11 | Spindle and wheel positions of every wheel of the seven vehicles of variants 5 to 11, including the dual rear wheels of the CityBus, and the kind and capacity of the brake of each side as compiled, against the vehicle built from the description with compiled quirks | [Rust](tests/models_vehicles.rs) · [Wasm](tests/models_vehicles.mjs) | [Generator](../src/tests/rust/models-vehicles.sh) |
| [models-vehicles-bodies](tests/models-vehicles-bodies.csv) | 193 × 5 | Every body that the twelve vehicles of models-vehicles and LMTV_Vehicle add, with the roll stabilizer of Duro_Vehicle marked and ChVehicle::GetMass; the installed bodies are compared one by one natively and as a sum through Wasm | [Rust](tests/models_vehicles.rs) · [Wasm](tests/models_vehicles.mjs) | [Generator](../src/tests/rust/models-vehicles.sh) |
| [models-vehicles-run](tests/models-vehicles-run.csv) | 402 × 26 | Duro and U401 with shaft brakes and TMeasy tires. Both ports check all 200 steps and initialization at the default 150 sweeps. Two differentials act on the rear axle and front driveline torques remain exactly zero. See [the matched runs and the ordinary axle control](tests/models-vehicles-run.md). | [Rust](tests/models_vehicles.rs) · [Wasm](tests/models_vehicles.mjs) | [Generator](../src/tests/rust/models-vehicles-run.sh) |
| [models-vehicles-run-converged](tests/models-vehicles-run-converged.csv) | 402 × 26 | Same compiled classes, inputs and columns at 4096 BB sweeps. The first 50 steps settle, followed by full throttle and a steering step at 120. Covers chassis motion, all four spindle speeds, driveshaft, carriers, differential reactions, spindle torques, engine speed and mass. | [Rust](tests/models_vehicles.rs) · [Wasm](tests/models_vehicles.mjs) | [Generator](../src/tests/rust/models-vehicles-run.sh) |
| [models-tire-output](tests/models-tire-output.csv) | 403 × 4/9/19 | Visualization width and radius of the 19 compiled tire classes of the duro, kraz, mtv, unimog, uaz and mrole models, and the shapes of AddVisualizationAssets for four types, both sides and two wheel offsets, with and without the contact mesh of the rigid tires; [models-tire-plots](tests/models-tire-plots.txt) holds the twelve files of GenerateCharacteristicPlots | [Rust](tests/models_tire_output.rs) · [Wasm](tests/models_tire_output.mjs) | [Generator](../src/tests/rust/models-tire-output.sh) |
| [models-truck-hardpoints](tests/models-truck-hardpoints.csv) | 181 × 6 | LogHardpointLocations of the compiled UAZBUS_Vehicle, UAZBUS_SAEVehicle, LMTV_Vehicle, MTV_Vehicle, Duro_Vehicle, U401_Vehicle, mrole_VehicleFull and Kraz_tractor, under the printed names | [Rust](tests/models_truck_logs.rs) · [Wasm](tests/models_truck_logs.mjs) | [Generator](../src/tests/rust/models-truck-logs.sh) |
| [models-truck-links](tests/models-truck-links.csv) | 8 × 11 | The cylinders of Duro_Vehicle::AddVisualizationLink on the roll stabilizer, in body axes | [Rust](tests/models_truck_logs.rs) · [Wasm](tests/models_truck_logs.mjs) | [Generator](../src/tests/rust/models-truck-logs.sh) |
| [models-truck-placement](tests/models-truck-placement.csv) | 9 × 30/38/46 | UAZBUS_Vehicle, UAZBUS_SAEVehicle, Duro_Vehicle and U401_Vehicle with shaft brakes, LMTV_Vehicle and mrole_VehicleFull (both with simple and shaft brakes) and MTV_Vehicle with shaft brakes after Initialize at 3 m/s with four spindle speeds: masses, chassis and spindle positions, spindle speeds, wheelbase, turning radius and steering angle | [Rust](tests/models_truck_logs.rs) · [Wasm](tests/models_truck_logs.mjs) | [Generator](../src/tests/rust/models-truck-logs.sh) |
| [models-truck-queries](tests/models-truck-queries.csv) | 40 × 9 | The spring and shock getters of every axle and side of the vehicles of models-truck-hardpoints after a roll of every chassis body; [models-truck-springs](tests/models-truck-springs.txt) is the text that DebugLog prints for two of them | [Rust](tests/models_truck_logs.rs) · [Wasm](tests/models_truck_logs.mjs) | [Generator](../src/tests/rust/models-truck-logs.sh) |
| [models-truck-violations](tests/models-truck-violations.csv) | 130 × 5/7/8/9 | The constraint block of DebugLog of the same vehicles once every body is displaced: suspension joints by axle and side, rack guides and actuators | [Rust](tests/models_truck_logs.rs) · [Wasm](tests/models_truck_logs.mjs) | [Generator](../src/tests/rust/models-truck-logs.sh) |
| [models-trucks-configs](tests/models-trucks-configs.csv) | 34 × 34 | The compiled duro::Duro and unimog::U401 wrappers after Initialize with 17 option sets: body count, mass, chassis frame and speed, the engine, transmission, tire and brake templates, tire mass, step and collision type, brake locking, contact method, spindle speeds and chassis loads | [Rust](tests/models_trucks.rs) · [Wasm](tests/models_trucks.mjs) | [Generator](../src/tests/rust/models-trucks.sh) |
| [models-trucks-defaults](tests/models-trucks-defaults.csv) | 2 × 26 | The members of the duro::Duro and unimog::U401 wrappers as their constructors set them (the enum values as compiled) | [Rust](tests/models_trucks.rs) · [Wasm](tests/models_trucks.mjs) | [Generator](../src/tests/rust/models-trucks.sh) |
| [models-trucks-stabilizer](tests/models-trucks-stabilizer.csv) | 16 × 13 | The roll stabilizer of the compiled Duro_Vehicle::Initialize (two rockers, four rods, two revolute and eight spherical joints) with the vehicle at (1, 2, 0.5) turned 0.3 rad: body masses, positions, rotations and inertias, joint points, hinge axes and joined bodies | [Rust](tests/models_trucks.rs) · [Wasm](tests/models_trucks.mjs) | [Generator](../src/tests/rust/models-trucks.sh) |
| [models-trucks-springs](tests/models-trucks-springs.csv) | 26 × 9 | The spring and shock getters (length, deformation, force; length, velocity, force) of every axle and side of the compiled Duro_Vehicle, U401_Vehicle, Kraz_tractor with Kraz_trailer and MTV_Vehicle after Initialize, a roll of 0.02 rad and 0.3 rad/s of every chassis body and one update | [Rust](tests/models_trucks.rs) · [Wasm](tests/models_trucks.mjs) | [Generator](../src/tests/rust/models-trucks.sh) |
| [models-trucks-wishbones](tests/models-trucks-wishbones.csv) | 2 × 89 | The geometry and inertia of the compiled mrole_DoubleWishboneFront and Rear, read from their descriptions | [Rust](tests/models_trucks.rs) · [Wasm](tests/models_trucks.mjs) | [Generator](../src/tests/rust/models-wishbones.sh) |
| [models-trucks-wishbones-forces](tests/models-trucks-wishbones-forces.csv) | 120 × 6 | Spring and shock forces of the mrole double wishbones (linear spring with stops, degressive damper with one coefficient per stroke) against the class functors | [Rust](tests/models_trucks.rs) · [Wasm](tests/models_trucks.mjs) | [Generator](../src/tests/rust/models-wishbones.sh) |
| [tire-rigid](tests/tire-rigid.csv) | 2600 × 15 | RigidTire cylinder and mesh on a fixed box floor: mass, deepest penetration and the rest height of a dropped wheel | [Rust](tests/tire_rigid.rs) · [Wasm](tests/tire_rigid.mjs) | [Generator](../src/tests/rust/tire-rigid.sh) |
| [lidar-window](tests/lidar-window.csv) | 54 × 12 | Per-column firing times, range and labels with a moving sensor and targets | [Rust](tests/lidar_window.rs) · [Wasm](tests/lidar_window.mjs) | [Generator](../src/tests/rust/lidar-window.sh) |
| [universal-swing](tests/universal-swing.csv) | 65 × 60 | Both anchor wrenches and moments at each center of mass over 4,096 steps | [Rust](tests/universal_swing.rs) · [Wasm](tests/universal_swing.mjs) | [Generator](../src/tests/rust/universal-swing.sh) |
| [parser-yaml](tests/parser-yaml.csv) | 45 × 43 | Slider-crank wrapper, solver settings, motor command and eight steps on five bodies | [Rust](tests/parser_yaml.rs) · [Wasm](tests/parser_yaml.mjs) | [Generator](../src/tests/rust/parser-yaml.sh) |
| [parser-output](tests/parser-output.csv) | 1315 × 3 | ChParserYAML, the base of the YAML parsers: the settings that LoadSimData and ReadFrameAcceleration keep for 6 texts (ASCII, HDF5, no output, rates of zero), the terminal text of SetOutputDir, PrintOutputFileInfo and PrintOutputFileName, the file of WriteOutput, and the frames and images at 14 times for two independent parsers. [Headless C++ tests](../src/tests/unit_tests/parsers/utest_PARSERS_yaml_sessions.cpp), Rust and Wasm check interleaved 10 and 20 Hz renderers, a closed window and disabled output. | [Rust](tests/parser_output.rs) · [Wasm](tests/parser_output.mjs) | [Generator](../src/tests/rust/parser-output.sh) |
| [mbs-yaml-build](tests/mbs-yaml-build.csv) | 549 × 17 | Five models of `data/yaml/mbs`, a synthetic model, a model with a point-line and a point-plane joint, a model with SPEED rotation motors on the REVOLUTE, CYLINDRICAL and FREE spindles, and a framed model (placed by `Populate` with a model frame and a name prefix) built from their YAML files by the real ChParserMbsYAML and stepped 400 times with load and motor controllers (bodies every 20 steps); the bushing model is refused by ChSolverBB, as by the port; the Wasm replay builds at the identity frame and skips the framed model | [Rust](tests/mbs_yaml_build.rs) · [Wasm](tests/mbs_yaml_build.mjs) | [Generator](../src/tests/rust/mbs-yaml-build.sh) · [Cylindrical joint reproduction](reviews/556.md) |
| [mbs-yaml-instances](tests/mbs-yaml-instances.csv) | 2412 × 44 | The CSV preserves 15 legacy C++ cases (controllers, output, removal, cable meshes and invalid calls) with up to 20 SparseLU steps. Use `compiled_quirks` to replay old behavior. The current [C++ instance tests](../src/tests/unit_tests/parsers/utest_PARSERS_mbs_instances.cpp), Rust and Wasm independently verify all five ANCF node positions and slopes in four placements to 1e-12. C++ also checks removal, rollback and Euler placement using an in-memory section. Euler YAML input remains unsupported. | [Rust](tests/mbs_yaml_instances.rs) · [Wasm](tests/mbs_yaml_instances.mjs) | [Generator](../src/tests/rust/mbs-yaml-instances.sh) |
| [mbs-yaml-node-pair](tests/mbs-yaml-node-pair.csv) | 34 × 23 | [C++](https://github.com/danielsimonjr/chrono-rs/issues/578) and [Rust/Wasm](https://github.com/danielsimonjr/chrono-rs/issues/579) join two cable meshes per instance with `NODE_NODE`. Two placements, 16 SparseLU steps of 1 ms. Bounds for each endpoint and the three residuals 1e-10 m, velocities 1e-8 m/s, reactions on both nodes 1e-6 N. Peak errors across native Rust and Wasm were 6.05e-12 m, 7.12e-9 m/s and 3.75e-7 N (rounded up). A separate test projects signed XYZ offsets in one step. Both cable profiles replay the first placement. They require coincident tips and independent constraints. Legacy `compiled_quirks` retains the former refusal. | [Rust](tests/mbs_yaml_node_pair.rs) · [Wasm](tests/mbs_yaml_node_pair.mjs) | [Generator](../src/tests/rust/mbs-yaml-node-pair.sh) |
| [wheel-rig-yaml](tests/wheel-rig-yaml.csv) | 74 × 26 | The test rig of the real ChParserWheelRigYAML for nine WHEEL_RIG files: the 21 or 22 output channels of a TMeasy tire with FOUR_POINTS on rigid ground, a steered double wishbone, a mesh tire on SCM soil, a custom assembly of a registered factory with a steering actuator and two SUSPEND rigs, in up to 60 steps with ChSolverSparseQR; the codes of the errors of CreateRig. The output files, the Gnuplot scripts and the warnings of GeneratePlots are in wheel-rig-yaml.txt | [Rust](tests/wheel_rig_yaml.rs) · [Wasm](tests/wheel_rig_yaml.mjs) | [Generator](../src/tests/rust/wheel-rig-yaml.sh) |
| [vehicle-yaml](tests/vehicle-yaml.csv) | 551 × 26 | The vehicles that the real ChParserVehicleYAML creates from VEHICLE files, stepped as in demo_YAML_vehicle: the Polaris on a plane with ChSolverSparseLU and with ChSolverBB, the HMMWV with 4WD shafts on two patches (also with a sudden steering input), the Marder and the M113 with collisions off, a vehicle with three axles on a mesh and the Polaris on a height map, 40 to 200 steps: chassis, spindles or bodies, powertrain, terrain queries, visual shape counts and output flags. The texts of PrintOutputFileInfo are in vehicle-yaml.txt | [Rust](tests/vehicle_yaml.rs) · [Wasm](tests/vehicle_yaml.mjs) | [Generator](../src/tests/rust/vehicle-yaml.sh) |
| [mbs-yaml-kinds](tests/mbs-yaml-kinds.csv) | 4116 × 17 | 98 models, one for each joint, bushing, distance constraint, TSDA, RSDA, body load, load controller and motor kind of the ChParserMbsYAML schema, loaded by the real parser and stepped 20 times with ChSolverSparseLU; two bodies at each step | [Rust](tests/mbs_yaml_kinds.rs) · [Wasm](tests/mbs_yaml_kinds.mjs) | [Generator](../src/tests/rust/mbs-yaml-kinds.sh) |
| [mbs-yaml-integrators-archive](tests/mbs-yaml-integrators-archive.csv) | 208 × 48 | Before [#580](https://github.com/danielsimonjr/chrono-rs/issues/580), PSOR ignored HHT mass scaling. The explicit legacy option reproduces eight additional failures for both models and step sizes. | [Rust](tests/mbs_yaml_integrators.rs) · [Wasm](tests/mbs_yaml_integrators.mjs) | [Generator](../src/tests/rust/mbs-yaml-integrators-archive.sh) |
| [mbs-yaml-integrators](tests/mbs-yaml-integrators.csv) | 248 × 48 | All four YAML integration methods on a lock and a torque-driven revolute joint at 1 and 0.5 ms. Check Newton counts, both bodies, gaps and reactions across 240 accepted steps and eight intentional Newton iteration failures. Compiled mode reproduces lock Jacobian timing. The new methods support rigid bilateral models with SPARSE_LU or cold-start PSOR. [#582](https://github.com/danielsimonjr/chrono-rs/issues/582) tracks other model and solver combinations. | [Rust](tests/mbs_yaml_integrators.rs) · [Wasm](tests/mbs_yaml_integrators.mjs) | [Generator](../src/tests/rust/mbs-yaml-integrators.sh) |
| [mbs-yaml-solvers](tests/mbs-yaml-solvers.csv) | 2295 × 18 | Seven models of mbs-yaml-kinds with nine solver blocks of the real ChParserMbsYAML: PSOR, APGD and BARZILAI_BORWEIN with 6 to 100 iterations, relaxation and sharpness factors, without the diagonal preconditioner and with a warm start, 20 steps with rows that the iterations leave unsolved | [Rust](tests/mbs_yaml_solvers.rs) · [Wasm](tests/mbs_yaml_solvers.mjs) | [Generator](../src/tests/rust/mbs-yaml-solvers.sh) |
| [parser-fluid-yaml](tests/parser-fluid-yaml.csv) | 2530 × 3 | Members of the real ChParserSphYAML and ChParserTdpfYAML (sources compiled against stand-in Chrono::FSI headers whose SPH parameter structures and constructors are cut from the real ones) after they load the 10 fluid files of `data/yaml/fsi` and 28 synthetic files (every key, every enumeration value, unknown names, cylindrical walls, wave tank profiles, sea states, kernel processing, settings of the visualization plugins), 14 of which they reject; the settings of the plugins come from the parsers compiled with CHRONO_VSG and the real `Settings` classes cut from the visualization sources. The wave tank now selects DIFFUSION. Tests check all six shifting methods and reject the historical typo explicitly. | [Rust](tests/parser_fluid_yaml.rs) · [Wasm](tests/parser_fluid_yaml.mjs) | [Generator](../src/tests/rust/parser-fluid-yaml.sh) |
| [rig-crm-yaml](tests/rig-crm-yaml.csv) | 378 × 3 | LoadTerrainSPH of the real ChParserWheelRigYAML, compiled with CHRONO_CRM and CHRONO_VSG against stand-in headers of Chrono::FSI (no fluid is computed): patch size, SPH and soil parameters, step, walls, initial pressure, visualization settings and notes of the three shipped CRM rigs and ten scenes of rig-crm-scenes.txt, the refusals with their texts, and the refusals of the parser compiled without CHRONO_CRM | [Rust](tests/rig_crm_yaml.rs) · [Wasm](tests/rig_crm_yaml.mjs) | [Generator](../src/tests/rust/rig-crm-yaml.sh) |
| [parser-fsi-yaml](tests/parser-fsi-yaml.csv) | 5076 × 3 | Every call, with all its arguments, that the real ChParserSphYAML, ChParserTdpfYAML and ChParserFsiYAML make on Chrono::FSI (sources compiled against stand-in headers that record the calls, no fluid is computed) for the files of `data/yaml/fsi`, the files of parser-fluid-yaml and the scenes of parser-fsi-scenes.txt: problem construction, properties, bodies, meshes, wave maker laws and the state that the particle callback gives; the fluid type, getters, output folders, frames and output lines of FSI wrappers, and independent schedules for a second wrapper in the same process | [Rust](tests/parser_fsi_yaml.rs) · [Wasm](tests/parser_fsi_yaml.mjs) | [Generator](../src/tests/rust/parser-fsi-yaml.sh) |
| [parser-fsi-reactions](tests/parser-fsi-reactions.csv) | 120 × 20 | TDPF wrapper output for lock, revolute and prismatic guides with both body orders. Each step compares both marker wrenches and the active constraint violations to a separate C++ SparseLU solve with shifted added mass. The [prescribed loads](tests/parser-fsi-loads.txt) come from the Rust sphere scene. This checks multibody reactions independently of SEA-Stack. | [Rust](tests/parser_fsi_yaml.rs) · [Wasm](tests/parser_fsi_yaml.mjs) | [Generator](../src/tests/rust/parser-fsi-reactions.sh) |
| [parser-mbs-yaml](tests/parser-mbs-yaml.csv) | 10314 × 3 | Members of the real ChParserMbsYAML, ChParserVehicleYAML and ChParserWheelRigYAML after they load 51 YAML files of `data/yaml`, and of the ChParserFsiYAML reader (its source compiled against stand-ins of the Chrono::FSI types) after it loads the 10 FSI wrappers of `data/yaml/fsi` and 11 synthetic files (bodies, geometry, joints, bushings, constraints, springs, loads, controllers, motors, FEA beams, solvers, output and visualization settings, vehicle model files, wheel rig tests and plots), six of which they reject (three are CRM terrains that the reference build cannot load) | [Rust](tests/parser_mbs_yaml.rs) · [Wasm](tests/parser_mbs_yaml.mjs) | [Generator](../src/tests/rust/parser-mbs-yaml.sh) |
| [field-boundary](tests/field-boundary.csv) | 34 × 37/85 | Directed surface heat flux on linear and quadratic faces with transients and steady states | [Rust](tests/field_boundary.rs) · [Wasm](tests/field_boundary.mjs) | [Generator](../src/tests/rust/field-boundary.sh) |
| [mumps-engine](tests/mumps-engine.csv) | 2 × 11 | MUMPS 5.8.2 diagonal solve and singular null pivot, residual and backward error | [Rust](tests/direct_diagnostics.rs) · [Wasm](tests/direct_diagnostics.mjs) | [Generator](../src/tests/rust/mumps-engine.sh) |
| [robot-reversal](tests/robot-reversal.csv) | 132 × 44 | Industrial arm accelerations and torques through reversal with tool loads and rigid payload | [Rust](tests/robot_reversal.rs) · [Wasm](tests/robot_reversal.mjs) | [Generator](../src/tests/rust/robot-reversal.sh) |
| [controller-loop](tests/controller-loop.csv) | 130 × 25 | Closed path steering and speed PID through reverse motion, clipping and resets | [Rust](tests/controller_loop.rs) · [Wasm](tests/controller_loop.mjs) | [Generator](../src/tests/rust/controller-loop.sh) |
| [dem-mesh-rolling](tests/dem-mesh-rolling.csv) | 63 × 11 | Schwartz resistance on a single facet through the stopping threshold | [Rust](tests/dem_mesh_rolling.rs) · [Wasm](tests/dem_mesh_rolling.mjs) | [Generator](../src/tests/rust/dem-mesh-rolling.sh) |
| [mixed-emitter](tests/mixed-emitter.csv) | 128 × 5/22/39 | Moving outlet with jitter, three creator families, two seeds and two balancing modes | [Rust](tests/mixed_emitter.rs) · [Wasm](tests/mixed_emitter.mjs) | [Generator](../src/tests/rust/mixed-emitter.sh) |
| [emitter-detector](tests/emitter-detector.csv) | 128 × 9/13/17/21/25/29/33/37/41/45 | Box removal, detector crossings, cumulative masses and survivor positions at two margins | [Rust](tests/mixed_emitter.rs) · [Wasm](tests/mixed_emitter.mjs) | [Generator](../src/tests/rust/mixed-emitter.sh) |
| [peri-fill](tests/peri-fill.csv) | 220 × 11 | FillBox with truncated counts and a rotated frame, FillBox jittered after ChRandom::SetSeed, two FillSphere clouds and Fill from sampled points: position, mass, volume, horizon, collision radius, volume size, boundary flag | [Rust](tests/peri_fill.rs) · [Wasm](tests/peri_fill.mjs) | [Generator](../src/tests/rust/peri-fill.sh) |
| [peri-fill-layers](tests/peri-fill-layers.csv) | 24 × 12 | Layered FillBox with three layers, plain and jittered after ChRandom::SetSeed: position, mass, volume, volume size, boundary flag and layer membership | [Rust](tests/peri_fill_layers.rs) · [Wasm](tests/peri_fill_layers.mjs) | [Generator](../src/tests/rust/peri-fill-layers.sh) |
| [peri-materials](tests/peri-materials.csv) | 720 × 14 | Twelve semi-implicit Euler steps of ChMatterPeriSprings, ChMatterPeriLinearElastic (both setters), ChMatterPeriBB and ChMatterPeriLiquid on one cloud with a fixed node and gravity: positions, velocities, F_peridyn, liquid volume and node address rank | [Rust](tests/peri_materials.rs) · [Wasm](tests/peri_materials.mjs) | [Generator](../src/tests/rust/peri-materials.sh) |
| [peri-springs-breakable](tests/peri-springs-breakable.csv) | 152 × 14 | ChMatterPeriSpringsBreakable with `compiled_quirks`: the peri-materials cloud with forces divided by node volume, and a two-node bond that breaks and zeroes both node forces | [Rust](tests/peri_springs_breakable.rs) · [Wasm](tests/peri_springs_breakable.mjs) | [Generator](../src/tests/rust/peri-springs-breakable.sh) |
| [peri-bb-implicit](tests/peri-bb-implicit.csv) | 192 × 14 | ChMatterPeriBBimplicit with Euler implicit linearized and PSOR on the peri-materials cloud, without fracture and through fracture and breaks | [Rust](tests/peri_bb_implicit.rs) · [Wasm](tests/peri_bb_implicit.mjs) | [Generator](../src/tests/rust/peri-bb-implicit.sh) |
| [peri-fracture](tests/peri-fracture.csv) | 50 × 12/16/17/20/24/28/36/40/438 | Two sphere impacts on 75 nodes, fracture history, surviving bond IDs and energy | [Rust](tests/peri_fracture.rs) · [Wasm](tests/peri_fracture.mjs) | [Generator](../src/tests/rust/peri-fracture.sh) |
| [track-single-pin](tests/track-single-pin.csv) | 262 × 15 | M113 shoe chains in both directions, short chain and sprocket profile | [Rust](tests/track_single_pin.rs) · [Wasm](tests/track_single_pin.mjs) | [Generator](../src/tests/rust/track-single-pin.sh) |
| [track-sprocket](tests/track-sprocket.csv) | 102 × 17/29/41/53/65/77 | Sprocket rollers and lateral guide contacts on M113 single-pin shoes | [Rust](tests/track_sprocket.rs) · [Wasm](tests/track_sprocket.mjs) | [Generator](../src/tests/rust/track-sprocket.sh) |
| [track-double-sprocket](tests/track-double-sprocket.csv) | 1130 × 10/33/45/57/69/81/93/105/117/129 | Double-pin M113 sprocket outline and connector, flank, seat and guide pin contacts, with the right arc as shipped and as drawn | [Rust](tests/track_double_sprocket.rs) · [Wasm](tests/track_double_sprocket.mjs) | [Generator](../src/tests/rust/track-double-sprocket.sh) |
| [track-double-pin](tests/track-double-pin.csv) | 947 × 14/24 | Double-pin M113 chains on both sides with one and two connectors, the clockwise wrap, open and closed chains and a custom twelve-tooth gear | [Rust](tests/track_double_pin.rs) · [Wasm](tests/track_double_pin.mjs) | [Generator](../src/tests/rust/track-double-pin.sh) |
| [track-contact](tests/track-contact.csv) | 1456 × 3/4/5/7/9/10/11/13/14/16/17/20/23/26/28/29/31/32/35/42/45/48/50/51/54/56/57/60/62/63/78/84/90 | ChTrackContactManager on the M113 single-pin vehicle of its JSON file over 24 steps of seeded contacts (zero and positive distances, zero forces, shoe-sprocket pairs, flags added between steps), the rig mode on three real ChTrackTestRig assemblies over 18 steps, and ChTrackCollisionManager with a ChTrackCustomContact over 320 collisions and 145 loads; the segments that renderOtherGraphics of the Irrlicht vehicle window draws for the contacts, and the numbers of the WriteContacts file | [Rust](tests/track_contact.rs) · [Wasm](tests/track_contact.mjs) | [Generator](../src/tests/rust/track-contact.sh) |
| [track-damper-suspension](tests/track-damper-suspension.csv) | 131 × 5/8/35 | Torsional spring and shock functors, and trailing-arm placement of the rotational and translational M113 damper suspensions on four chassis poses | [Rust](tests/track_damper_suspension.rs) · [Wasm](tests/track_damper_suspension.mjs) | [Generator](../src/tests/rust/track-damper-suspension.sh) |
| [track-idler](tests/track-idler.csv) | 166 × 5/6/9/38 | Spring-damper tensioner force, distance-tensioner ramp and carrier placement of the distance and translational idlers on four chassis poses and three pitch angles | [Rust](tests/track_idler.rs) · [Wasm](tests/track_idler.mjs) | [Generator](../src/tests/rust/track-idler.sh) |
| [track-test-rig](tests/track-test-rig.csv) | 46 × 21/35 | The real ChTrackTestRig on M113 single-pin and double-pin and M113_RS rear-sprocket assemblies with and without shoes, advanced with its dynamics: post layout, ride-height offset, driver post locations, and per step the throttle input, sprocket axle load, displacement inputs, actuator setpoints and their rates with a data driver, an interactive driver throttling during the delay and the road driver | [Rust](tests/track_test_rig.rs) · [Wasm](tests/track_test_rig.mjs) | [Generator](../src/tests/rust/track-test-rig.sh) |
| [track-rig-dynamics](tests/track-rig-dynamics.csv) | 377 × 8/13/26/27 | The real ChTrackTestRig on the M113 single-pin left assembly with its 63 shoes, Bullet collision and the ChSolverBB settings of ChVehicle: every body after Initialize, then one step from rest with the 209 contacts of the C++ step (shoes on road wheels, idler and sprocket), every body, the tensioner and the axle after the step | [Rust](tests/track_rig_dynamics.rs) · [Wasm](tests/track_rig_dynamics.mjs) | [Generator](../src/tests/rust/track-rig-dynamics.sh) |
| [track-rig-moving](tests/track-rig-moving.csv) | 1476 × 8/13/26/27 | The rig of track-rig-dynamics advanced four steps of 2 ms in a row with the contacts of each C++ step (shoes that bounce on the wheels; the minimum bounce speed of 0.15 m/s decides step 3): every body, the tensioner rate, the axle speed, GetMass and per post GetActuatorMarkerDist and GetActuatorForce after each step, and step 3 from the exact C++ state | [Rust](tests/track_rig_moving.rs) · [Wasm](tests/track_rig_moving.mjs) | [Generator](../src/tests/rust/track-rig-moving.sh) |
| [track-rig-inertia](tests/track-rig-inertia.csv) | 314 × 27 | ChPart inertia properties (GetMass, GetTransform, GetCOMFrame, GetInertia) of the sprocket, brake, idler, idler wheel, suspensions, road wheels, rollers, shoes and track assembly of the rig after Initialize, for the M113 single-pin assembly, the M113_RS distance assembly, the rotational assembly and the assembly with rollers; the compiled assembly inertia subtracts M² S(c) for M S(c) | [Rust](tests/track_rig_inertia.rs) · [Wasm](tests/track_rig_inertia.mjs) | [Generator](../src/tests/rust/track-rig-inertia.sh) |
| [track-rig-locked](tests/track-rig-locked.csv) | 1074 × 8/13/26/27 | The rig of track-rig-dynamics on the M113 single-pin assembly with the arm of its third suspension locked ([track-rig-locked.json](tests/track-rig-locked.json), a ChLinkLockLock at the chassis pin): the construction and three steps of 2 ms in a row with the contacts of each C++ step | [Rust](tests/track_rig_locked.rs) · [Wasm](tests/track_rig_locked.mjs) | [Generator](../src/tests/rust/track-rig-locked.sh) |
| [track-rig-double](tests/track-rig-double.csv) | 1247 × 8/13/26/27/28 | The rig of track-rig-dynamics on the M113 double-pin assembly (63 shoes with one connector, a spherical and a universal joint on shoe 0, revolutes on the others, a ChLinkRSDA at every pin): the construction, the inertia properties of every part and three steps of 2 ms in a row with the contacts of each C++ step and 60 iterations of ChSolverBB | [Rust](tests/track_rig_double.rs) · [Wasm](tests/track_rig_double.mjs) | [Generator](../src/tests/rust/track-rig-double.sh) |
| [track-rig-double-two](tests/track-rig-double-two.csv) | 1380 × 6/8/13/26/27/28 | The same rig with two connectors per shoe, a ChLoadBodyBodyBushingGeneric and a ChLinkRSDA at each of 252 pins ([track-rig-double-two.json](tests/track-rig-double-two.json), [shoe](tests/track-rig-double-two-shoe.json)): the construction, the inertia properties, four steps of 2 ms without contacts solved by ChSolverSparseLU, and GetTension of every shoe | [Rust](tests/track_rig_double.rs) · [Wasm](tests/track_rig_double.mjs) | [Generator](../src/tests/rust/track-rig-double-two.sh) |
| [track-rig-band](tests/track-rig-band.csv) | 1695 × 6/8/13/26/27/28 | The rig of track-rig-dynamics on the M113 band bushing assembly (105 shoes of a tread body and a web segment, a ChLoadBodyBodyBushingGeneric at each of 210 pins) with a tread and a web segment that start in motion: the construction, the inertia properties, four steps of 2 ms without contacts solved by ChSolverSparseLU, and GetTension of every shoe | [Rust](tests/track_rig_band.rs) · [Wasm](tests/track_rig_band.mjs) | [Generator](../src/tests/rust/track-rig-band.sh) |
| [track-band-sprocket](tests/track-band-sprocket.csv) | 1811 × 12/17 | The collision callback that ChSprocketBand registers on 600 poses of the M113 gear and one tread: contacts of the tooth tip, both flanks and the guide pin | [Rust](tests/track_band_sprocket.rs) · [Wasm](tests/track_band_sprocket.mjs) | [Generator](../src/tests/rust/track-band-sprocket.sh) |
| [track-visual](tests/track-visual.csv) | 835 × 7/8/19 | The visual models that ChTrackAssembly makes with VisualizationType::PRIMITIVES for seven assemblies (single-pin, double-pin with one and two connectors, band bushing, distance idler, rotational dampers, rollers): shapes, poses, sizes and colors of every body up to the third shoe, the tooth meshes, the tensioner and the shocks | [Rust](tests/track_visual.rs) · [Wasm](tests/track_visual.mjs) | [Generator](../src/tests/rust/track-visual.sh) |
| [track-rig-marder](tests/track-rig-marder.csv) | 1245 × 8/15/26/27/30 | The rig of track-rig-dynamics on the Marder left assembly (77 single-pin shoes, six suspensions, three rollers, ChTrackBrakeShafts): the construction and three steps of 2 ms in a row with the contacts of each C++ step and 30 iterations of ChSolverBB | [Rust](tests/track_rig_marder.rs) · [Wasm](tests/track_rig_marder.mjs) | [Generator](../src/tests/rust/track-rig-marder.sh) |
| [track-rig-rollers](tests/track-rig-rollers.csv) | 1268 × 8/13/26/27 | The rig of track-rig-dynamics on the M113 single-pin assembly with two Marder rollers on the chassis ([track-rig-rollers.json](tests/track-rig-rollers.json)), 2 mm into the upper run: the construction and three steps of 2 ms in a row with the contacts of each C++ step, the rollers carrying 3 to 4 kN | [Rust](tests/track_rig_rollers.rs) · [Wasm](tests/track_rig_rollers.mjs) | [Generator](../src/tests/rust/track-rig-rollers.sh) |
| [track-rig-throttle](tests/track-rig-throttle.csv) | 1087 × 8/13/26/27 | The rig of track-rig-dynamics on the M113 single-pin assembly without the displacement delay and with the driver table [track-rig-throttle.dat](tests/track-rig-throttle.dat): the axle load (-3000 and -3500 N·m) and the post setpoints act in steps 1 and 2; three steps of 2 ms in a row with the contacts of each C++ step | [Rust](tests/track_rig_throttle.rs) · [Wasm](tests/track_rig_throttle.mjs) | [Generator](../src/tests/rust/track-rig-throttle.sh) |
| [track-rig-rotational](tests/track-rig-rotational.csv) | 1081 × 8/13/26/27 | The rig of track-rig-dynamics on the M113 single-pin assembly with rotational damper suspensions ([track-rig-rotational.json](tests/track-rig-rotational.json), [suspension](tests/track-rig-rotational-suspension.json): the M113 arm and torsion spring without damping, and a ChLinkRSDA damper of 5e3 N·m·s/rad on the three suspensions with a shock): the construction and three steps of 2 ms in a row with the contacts of each C++ step | [Rust](tests/track_rig_rotational.rs) · [Wasm](tests/track_rig_rotational.mjs) | [Generator](../src/tests/rust/track-rig-rotational.sh) |
| [track-rig-distance](tests/track-rig-distance.csv) | 1098 × 8/13/26/27 | The rig of track-rig-dynamics on the M113_RS single-pin assembly with a distance idler (ChDistanceIdler: carrier revolute and ChLinkLockLinActuator from the last arm): the construction and three steps of 2 ms in a row with the contacts of each C++ step, with the distance, rate and force of the actuator | [Rust](tests/track_rig_distance.rs) · [Wasm](tests/track_rig_distance.mjs) | [Generator](../src/tests/rust/track-rig-distance.sh) |
| [track-vehicle](tests/track-vehicle.csv) | 5 × 27/30 | The M113 single-pin, double-pin, double-pin BDS, band-bushing and ANCF band TrackedVehicle files loaded by the real file constructor and initialized at one rotated pose: offsets, chassis mass, driveline parameters, shoe counts and the world positions of each sprocket gear and idler wheel | [Rust](tests/track_vehicle.rs) · [Wasm](tests/track_vehicle.mjs) | [Generator](../src/tests/rust/track-vehicle.sh) |
| [track-wheel](tests/track-wheel.csv) | 192 × 20/27 | Placement and contact cylinders of single and double track wheels on four chassis poses, read back from a real rigid body | [Rust](tests/track_wheel.rs) · [Wasm](tests/track_wheel.mjs) | [Generator](../src/tests/rust/track-wheel.sh) |
| [track-ancf](tests/track-ancf.csv) | 1087 × 3/5/6/9/12/13/14/16/17/20/23/30/45/163/193 | TrackAssemblyBandANCF and TrackShoeBandANCF: the layers of the M113 files, the belts of both sides with 4-node and 8-node webs in two chassis poses (tread frames, inertia, nodes, elements, links and the node cloud or triangles of the contact), ten steps of a ring of ten shoes with each element and GetTension, and the visual shapes of the mesh | [Rust](tests/track_ancf.rs) · [Wasm](tests/track_ancf.mjs) | [Generator](../src/tests/rust/track-ancf.sh) |
| [track-outputs](tests/track-outputs.csv) | 12247 × 2/3/4/5/6/8/9/12/24 | ChSprocket::CreateVisualizationMesh on five M113 and Marder sprockets (single-pin, double-pin and band outlines), the tread mesh name, colors, mass and web contact box of TrackShoeBandBushing with its Wavefront and PovRay files, the plot file of ChTrackTestRig over 60 rows of motions and the message of ChTrackTestRigRoadDriver | [Rust](tests/track_outputs.rs) · [Wasm](tests/track_outputs.mjs) | [Generator](../src/tests/rust/track-outputs.sh) |
| [track-parts](tests/track-parts.csv) | 36 × 5/20/22/47/63/78/98 | Track shoe, sprocket (single pin, double pin and band), brake and track assembly (single pin, double pin and band bushing) description files of the M113, M113_RS and Marder vehicles, loaded by the real file constructors: shoes, gears, materials, shapes, brake torques, part locations, RSDA and bushing data, and the radii of the parts that each assembly names | [Rust](tests/track_parts.rs) · [Wasm](tests/track_parts.mjs) | [Generator](../src/tests/rust/track-parts.sh) |
| [track-band](tests/track-band.csv) | 354 × 8/10/42/106/122/330/554/1290 | TrackShoeBandBushing files with five varied tooth inputs and the tooth arcs, outline points and contact boxes of ChTrackShoeBand, the ChSprocketBand outline of SprocketBand files with six varied inputs, and the segmented track bending spring at 336 angles (10 shoe, 8 sprocket and 336 spring rows) | [Rust](tests/track_band.rs) · [Wasm](tests/track_band.mjs) | [Generator](../src/tests/rust/track-band.sh) |
| [track-rig](tests/track-rig.csv) | 352 × 18/19 | The data driver and the road driver of the track test rig on the M113 and M113_RS rig files, one row for each call of Synchronize: time, started and ended flags, throttle, and the displacement and speed of each of five posts | [Rust](tests/track_rig.rs) · [Wasm](tests/track_rig.mjs) | [Generator](../src/tests/rust/track-rig.sh) |
| [track-rig-interactive](tests/track-rig-interactive.csv) | 366 × 15/17/23 | ChTrackTestRigInteractiveDriver with one, two and five posts and two delays through a script of key actions: post wrap both ways, both clamps of a post and of the throttle, zero, negative and large steps, and synchronize before, at and after the delay | [Rust](tests/track_rig_interactive.rs) · [Wasm](tests/track_rig_interactive.mjs) | [Generator](../src/tests/rust/track-rig-interactive.sh) |
| [suspension-rig-drivers](tests/suspension-rig-drivers.csv) | 652 × 12/16/18/26 | ChSuspensionTestRigDataDriver on the suspension test tables of the generic, HMMWV, MTV and UAZ rigs and on a table with unsorted rows, steering beyond [-1, 1], extra columns and a row that ends the read, one and two axles, delays 0 and 0.5 s, one row for each call of Synchronize (before and at the delay, knots, the end, the time going back); ChSuspensionTestRigInteractiveDriver with one and three axles through a script of key actions and the clamped setters of the base class | [Rust](tests/suspension_rig_drivers.rs) · [Wasm](tests/suspension_rig_drivers.mjs) | [Generator](../src/tests/rust/suspension-rig-drivers.sh) |
| [suspension-rig-outputs](tests/suspension-rig-outputs.csv) | 424 × 5/6/9/15/18/19 | The output side of the real ChSuspensionTestRigPlatform and ChSuspensionTestRigPushrod on the HMMWV front rig file, advanced 750 steps: the steps at which SetPlotOutput collects a row, the values of each row and the text of the files of PlotOutput, the cylinders of the posts, sleeves and rods, the properties of the rig terrain and the output flags of the vehicle parts | [Rust](tests/suspension_rig_outputs.rs) · [Wasm](tests/suspension_rig_outputs.mjs) | [Generator](../src/tests/rust/suspension-rig-outputs.sh) |
| [suspension-rig-model](tests/suspension-rig-model.csv) | 634 × 17/46 | The dynamics of the real ChSuspensionTestRigPushrod and ChSuspensionTestRigPlatform on the HMMWV front rig file with TMeasy tires and steering, without and with a ride height, and the platform rig with the contact point of its terrain on the post: steering, ride height, setpoints, actuator forces, posts, spindle poses and velocities, wheel travel and spring and shock forces | [Rust](tests/suspension_rig_model.rs) · [Wasm](tests/suspension_rig_model.mjs) | [Generator](../src/tests/rust/suspension-rig-model.sh) |
| [suspension-test-rig](tests/suspension-test-rig.csv) | 521 × 22/30/37/54 | The real ChSuspensionTestRigPlatform and ChSuspensionTestRigPushrod built from the HMMWV front (both mechanisms), MTV rear (two axles), generic front and UAZ front (no ride height) rig files with the demo tires and advanced with their dynamics: delay, offsets, post layout and start ride height, then per step the steering passed to the vehicle, the inputs kept, the actuator setpoints and rates during and after the ride-height ramp, the wheel travel, the ride height and the terrain under each spindle | [Rust](tests/suspension_test_rig.rs) · [Wasm](tests/suspension_test_rig.mjs) | [Generator](../src/tests/rust/suspension-test-rig.sh) |
| [mesh-vertex-resistance](tests/mesh-vertex-resistance.csv) | 64 × 43/60/77/94 | NSC rolling and spinning at the concave shared vertex, 122 contacts | [Rust](tests/mesh_vertex_spin.rs) · [Wasm](tests/mesh_vertex_spin.mjs) | [Generator](../src/tests/rust/mesh-vertex-spin.sh) |
| [mesh-vertex-flat-resistance](tests/mesh-vertex-flat-resistance.csv) | 64 × 43/60/94 | NSC direct couples at the flat three-way seam, 46 contacts | [Rust](tests/mesh_vertex_spin.rs) · [Wasm](tests/mesh_vertex_spin.mjs) | [Generator](../src/tests/rust/mesh-vertex-spin.sh) |
| [triangle-sweep](tests/triangle-sweep.csv) | 128 × 27 | First contact fraction for 128 translating triangle pairs, 88 hits and 40 misses | [Rust](tests/triangle_sweep.rs) · [Wasm](tests/triangle_sweep.mjs) | [Generator](../src/tests/rust/triangle-sweep.sh) |
| [joint-loop](tests/joint-loop.csv) | 68 × 59 | Moving loop of two universal joints and a rod with six endpoint wrenches | [Rust](tests/joint_loop.rs) · [Wasm](tests/joint_loop.mjs) | [Generator](../src/tests/rust/joint-loop.sh) |
| [sequence-motion](tests/sequence-motion.csv) | 64 × 31 | Two rotation axes sharing a retimed sequence, nested ramp edits and JSON reload | [Rust](tests/sequence_motion.rs) · [Wasm](tests/sequence_motion.mjs) | [Generator](../src/tests/rust/sequence-motion.sh) |
| [archive-anchor](tests/archive-anchor.csv) | 120 × 19 | Displaced rotation motor frames, orbital motion and torque through reversal | [Rust](tests/archive_anchor.rs) · [Wasm](tests/archive_anchor.mjs) | [Generator](../src/tests/rust/archive-anchor.sh) |
| [slider-control](tests/slider-control.csv) | 180 × 25 | Adaptive constrained HHT substeps, iterations, rejected trials, energy and multipliers | [Rust](tests/slider_control.rs) · [Wasm](tests/slider_control.mjs) | [Generator](../src/tests/rust/slider-control.sh) |
| [solver-mixed](tests/solver-mixed.csv) | 3 × 552/666 | Cold and warm ADMM on bilateral rows with and without frictional contact | [Rust](tests/solver_mixed.rs) · [Wasm](tests/solver_mixed.mjs) | [Generator](../src/tests/rust/solver-mixed.sh) |
| [vehicle-free](tests/vehicle-free.csv) | 21 × 69 | Two moving axles, steering, suspension, wheel loads and reversing shaft torques | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_free.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [vehicle-limited](tests/vehicle-limited.csv) | 21 × 69 | Moving chassis with a 0.6 m/s rack correction limit | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_free.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [mesh-sweep](tests/mesh-sweep.csv) | 96 × 35 | First contact fraction and face indices for 96 translating mesh pairs in both orders | [Rust](tests/mesh_sweep.rs) · [Wasm](tests/mesh_sweep.mjs) | [Generator](../src/tests/rust/mesh-sweep.sh) |
| [joint-slider-loop](tests/joint-slider-loop.csv) | 36 × 60 | Moving prismatic guide, universal joint and rod with endpoint loads and accumulated guide work | [Rust](tests/joint_loop.rs) · [Wasm](tests/joint_loop.mjs) | [Generator](../src/tests/rust/joint-loop.sh) |
| [solver-precondition](tests/solver-precondition.csv) | 4 × 552/666/780 | Preconditioned ADMM with zero to two contacts, 48 cold starts and 48 warm starts | [Rust](tests/solver_precondition.rs) · [Wasm](tests/solver_precondition.mjs) | [Generator](../src/tests/rust/solver-precondition.sh) |
| [sequence-splice](tests/sequence-splice.csv) | 168 × 41 | Twelve shared sequence edits and reloads with two rotation commands | [Rust](tests/sequence_splice.rs) · [Wasm](tests/sequence_splice.mjs) | [Generator](../src/tests/rust/sequence-splice.sh) |
| [archive-anchor-restart](tests/archive-anchor-restart.csv) | 120 × 19 | Offset speed and angle motor restarts, steps 113–124 of four assemblies | [Rust](tests/archive_anchor_restart.rs) · [Wasm](tests/archive_anchor_restart.mjs) | [Generator](../src/tests/rust/archive-anchor-restart.sh) |
| [shaft-branch](tests/shaft-branch.csv) | 128 × 37 | Branched compliant gears with a modulated clutch, slip, re-engagement and work | [Rust](tests/shaft_branch.rs) · [Wasm](tests/shaft_branch.mjs) | [Generator](../src/tests/rust/shaft-branch.sh) |
| [beam-transient](tests/beam-transient.csv) | 192 × 33 | Three transient cantilevers with Euler or Rayleigh inertia, clamp loads and eccentric mass | [Rust](tests/beam_transient.rs) · [Wasm](tests/beam_transient.mjs) | [Generator](../src/tests/rust/beam-transient.sh) |
| [core-planar](tests/core-planar.csv) | 72 × 42 | ChVector2d arithmetic, rotation, normalization, comparison and tie cases | [Rust](tests/core_planar.rs) · [Wasm](tests/core_planar.mjs) | [Generator](../src/tests/rust/core-planar.sh) |
| [utils-samplers](tests/utils-samplers.csv) | 7719 × 3/6/13 | ChGridSampler and ChHCPSampler points in boxes, flat boxes, spheres, disks and cylinders along X, Y and Z, with uneven grid spacing and single-point volumes, compared exactly in sampler order | [Rust](tests/utils_samplers.rs) · [Wasm](tests/utils_samplers.mjs) | [Generator](../src/tests/rust/utils-samplers.sh) |
| [utils-benchmark](tests/utils-benchmark.csv) | 64 × 7/10/11/12/13/14/15 | ChBenchmark.h with fixed times of 40 steps: the sums of the ten phase timers after each call, the counters of Report, and the macros CH_BM_SIMULATION_LOOP and CH_BM_SIMULATION_ONCE run through a stand-in for the Google benchmark library | [Rust](tests/utils_benchmark.rs) · [Wasm](tests/utils_benchmark.mjs) | [Generator](../src/tests/rust/utils-benchmark.sh) |
| [utils-generators](tests/utils-generators.csv) | 3732 × 5/7/8/10/11/12/18/27 | ChGenerator with ChMixtureIngredient: ten mixtures of the six shapes for NSC and SMC, constant properties and truncated normal distributions of all of them, 13 calls with grid, HCP and Poisson disk samplers in boxes, spheres and cylinders, callbacks, the 1781 bodies with materials, tags, masses and inertias, the engine and totals after each call, and the text of writeObjectInfo | [Rust](tests/utils_generators.rs) · [Wasm](tests/utils_generators.mjs) | [Generator](../src/tests/rust/utils-generators.sh) |
| [utils-poisson](tests/utils-poisson.csv) | 3277 × 5/6/11/15/26/47 | ChSampler objects of the grid, HCP and Poisson disk samplers in double and float, with repeated calls on one ChPDSampler, the engine value after each call, ChPDLayerSamplerBox, sampleTruncatedDist, SetSeparation and ChPDGrid | [Rust](tests/utils_poisson.rs) · [Wasm](tests/utils_poisson.mjs) | [Generator](../src/tests/rust/utils-poisson.sh) |
| [utils-validation](tests/utils-validation.csv) | 404 × 3/5/6/7/8/9 | ChValidation norms of eleven table pairs and single tables (2 to 40 rows), Test at, below and above the largest norm, file input with comments, time and column mismatches | [Rust](tests/utils_validation.rs) · [Wasm](tests/utils_validation.mjs) | [Generator](../src/tests/rust/utils-validation.sh) |
| [utils-validation-state](tests/utils-validation-state.csv) | 29 × 3/4/5/6/7/8 | ChValidation headers, data and sizes for a table pair, a single table and the empty state, norm names and the validation data path; `utils-seat-plot.txt` is the file of ChISO2631_Vibration_SeatCushionLogger::GeneratePlotFile after 60 samples | [Rust](tests/utils_validation_state.rs) · [Wasm](tests/utils_validation_state.mjs) | [Generator](../src/tests/rust/utils-validation-state.sh) |
| [utils-body-geometry](tests/utils-body-geometry.csv) | 163 × 10/11/20/21/22/23/24/25/26/27/36/42/48/60/140/238/241/257/339/345/349/353/362/749/1152 | ChBodyGeometry on `utils-body-shapes.obj` and records of every kind: visual shapes of each type and their materials, collision shapes with NSC and SMC materials, bounding box, flags and Combine; the visual shapes of ChTSDAGeometry | [Rust](tests/utils_body_shapes.rs) · [Wasm](tests/utils_body_shapes.mjs) | [Generator](../src/tests/rust/utils-body-shapes.sh) |
| [utils-creators](tests/utils-creators.csv) | 767 × 16/17/18/19/20/21/22/23/24/25/26/27/30/34/36/41/42/48/54/60/63/77/80/99/116/135/152/171/188/259/349/366 | Every function of ChUtilsCreators.h with NSC and SMC materials, with and without a visual shape: single shapes, torus, box and cylindrical containers, mesh, convex decompositions and hull lists of `utils-body-shapes.obj`, and both decompositions of an arch | [Rust](tests/utils_body_shapes.rs) · [Wasm](tests/utils_body_shapes.mjs) | [Generator](../src/tests/rust/utils-body-shapes.sh) |
| [planar-hull](tests/planar-hull.csv) | 53 × 8/12/16/20/22/26/28/30/32/34/36/38/42/48/50/52/56/58/60/62/66/68/70/72/76/78/84/86/88/90/94/98/102/104/106/108/110/114/116/118/120/124/126 | Compiled Jarvis hull order, perimeter and area on small, collinear and irregular point sets | [Rust](tests/core_planar.rs) · [Wasm](tests/core_planar.mjs) | [Generator](../src/tests/rust/core-planar.sh) |
| [planar-hull-methods](tests/planar-hull-methods.csv) | 18 × 9/13/15/17/19/23/25/31 | JARVIS and GRAHAM of ChConvexHull2D on one to seven points, points on one line and repeated points: the wrapping closes early there, and GRAHAM gives no hull above three points | [Rust](tests/core_planar.rs) · [Wasm](tests/core_planar.mjs) | [Generator](../src/tests/rust/core-planar.sh) |
| [rotating-sweep](tests/rotating-sweep.csv) | 96 × 47 | First contact with both triangles rotating and translating, both orders | [Rust](tests/rotating_sweep.rs) · [Wasm](tests/rotating_sweep.mjs) | [Generator](../src/tests/rust/rotating-sweep.sh) |
| [nurbs-split](tests/nurbs-split.csv) | 189 × 12 | Trimmed and split rational arcs, unequal knot widths and one-sided tangents | [Rust](tests/nurbs_split.rs) · [Wasm](tests/nurbs_split.mjs) | [Generator](../src/tests/rust/nurbs-split.sh) |
| [solver-blocks](tests/solver-blocks.csv) | 8 × 612/726/840 | ADMM with unequal full inertia tensors and 96 pairs of cold and warm starts | [Rust](tests/solver_blocks.rs) · [Wasm](tests/solver_blocks.mjs) | [Generator](../src/tests/rust/solver-blocks.sh) |
| [archive-profiles](tests/archive-profiles.csv) | 180 × 20 | Five shared scalar profile types, motor torques and derivatives across edits | [Rust](tests/archive_profiles.rs) · [Wasm](tests/archive_profiles.mjs) | [Generator](../src/tests/rust/archive-profiles.sh) |
| [field-curved](tests/field-curved.csv) | 18 × 97/427/2383 | Heating, cooling, reactions and face flux on three graded quadratic meshes | [Rust](tests/field_curved.rs) · [Wasm](tests/field_curved.mjs) | [Generator](../src/tests/rust/field-curved.sh) |
| [vehicle-road](tests/vehicle-road.csv) | 21 × 117 | Four Fiala tires on a moving HMMWV bench with split friction and drive reversal | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_free.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [core-vector3](tests/core-vector3.csv) | 117 × 68 | ChVector3d component operations, signed Y comparisons, orthogonal vectors and polar angles | [Rust](tests/core_vector3.rs) · [Wasm](tests/core_vector3.mjs) | [Generator](../src/tests/rust/core-vector3.sh) |
| [core-matrix33](tests/core-matrix33.csv) | 8 × 174 | ChMatrix33 constructors, angle and quaternion extraction, tensor products and rotated inertia | [Rust](tests/core_matrix33.rs) · [Wasm](tests/core_matrix33.mjs) | [Generator](../src/tests/rust/core-matrix33.sh) |
| [sequence-xyz](tests/sequence-xyz.csv) | 80 × 58 | Shared translation and rotation sequence, derivatives, edits and JSON reload | [Rust](tests/sequence_xyz.rs) · [Wasm](tests/sequence_xyz.mjs) | [Generator](../src/tests/rust/sequence-xyz.sh) |
| [rotating-mesh-sweep](tests/rotating-mesh-sweep.csv) | 96 × 55 | Time and face pair for two translating and rotating indexed patches, both orders | [Rust](tests/rotating_mesh_sweep.rs) · [Wasm](tests/rotating_mesh_sweep.mjs) | [Generator](../src/tests/rust/rotating-mesh-sweep.sh) |
| [solver-steps](tests/solver-steps.csv) | 4 × 1002/1152 | Three adaptive ADMM step policies, each with cold and warm starts | [Rust](tests/solver_steps.rs) · [Wasm](tests/solver_steps.mjs) | [Generator](../src/tests/rust/solver-steps.sh) |
| [thermal-prescribed](tests/thermal-prescribed.csv) | 64 × 77 | Two-material block with five changing thermal boundary configurations | [Rust](tests/thermal_prescribed.rs) · [Wasm](tests/thermal_prescribed.mjs) | [Generator](../src/tests/rust/thermal-prescribed.sh) |
| [vehicle-powered](tests/vehicle-powered.csv) | 21 × 131 | Rear drive and braking with four Fiala tires on split friction | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_free.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [core-quaternion-ops](tests/core-quaternion-ops.csv) | 12 × 130 | Quaternion algebra, rotation vectors, angle extraction and Cardan sequences | [Rust](tests/core_quaternion_ops.rs) · [Wasm](tests/core_quaternion_ops.mjs) | [Generator](../src/tests/rust/core-quaternion-ops.sh) |
| [core-quaternion-constants](tests/core-quaternion-constants.csv) | 11 × 4 | Named ChQuaterniond constants in WXYZ order | [Rust](tests/core_quaternion_ops.rs) · [Wasm](tests/core_quaternion_ops.mjs) | [Generator](../src/tests/rust/core-quaternion-ops.sh) |
| [mesh-impact](tests/mesh-impact.csv) | 48 × 75 | Predicted contact times, poses and witness speeds on two moving mesh bodies | [Rust](tests/mesh_impact.rs) · [Wasm](tests/mesh_impact.mjs) | [Generator](../src/tests/rust/mesh-impact.sh) |
| [solver-remap](tests/solver-remap.csv) | 22 × 97/148/199 | ADMM warm starts across moving and reordered contacts with a persistent joint | [Rust](tests/solver_remap.rs) · [Wasm](tests/solver_remap.mjs) | [Generator](../src/tests/rust/solver-remap.sh) |
| [archive-math](tests/archive-math.csv) | 12 × 35 | Named planar and spatial vectors, raw coordinates, non-unit quaternions, frames and moving frames in Chrono JSON | [Rust](tests/archive_math.rs) · [Wasm](tests/archive_math.mjs) | [Generator](../src/tests/rust/archive-math.sh) |
| [archive-heads](tests/archive-heads.csv) | 1473 × 3/5/6 | ChArchiveOutJSON text at full precision and with six digits and ChArchiveOutBinary streams of the class of archive-model under nine settings of ChArchive and ChArchiveOut, and of strings and numbers that JSON cannot hold, with whether the compiled readers take them back | [Rust](tests/archive_heads.rs) · [Wasm](tests/archive_heads.mjs) | [Generator](../src/tests/rust/archive-model.sh) |
| [class-factory](tests/class-factory.csv) | 367 × 3/4/5/6/7/9/12 | Traits and versions of eight registered test classes, eight registration steps with two names of a type and two types of a name, the exception texts for unregistered classes and classes without a constructor, ChCastingMap conversions by name and by pointer type, 21 archives written through the factory in three formats with constructor parameters, and 22 reads | [Rust](tests/class_factory.rs) · [Wasm](tests/class_factory.mjs) | [Generator](../src/tests/rust/class-factory.sh) |
| [archive-laws](tests/archive-laws.csv) | 979 × 3/4/5/6/8 | ChArchiveOutJSON text and ChArchiveOutBinary stream of 30 scalar ChFunction objects of 14 classes, by default and with parameters set, what the compiled archives read back, the samples of the written and the read objects, and refused changes of the text | [Rust](tests/archive_functions.rs) · [Wasm](tests/archive_functions.mjs) | [Generator](../src/tests/rust/archive-functions.sh) |
| [archive-graphs](tests/archive-graphs.csv) | 846 × 3/4/5/6/8 | The same for ChFunctionMirror, Repeat, Operator with its ten operations and shared operands, Derivative and Integral | [Rust](tests/archive_functions.rs) · [Wasm](tests/archive_functions.mjs) | [Generator](../src/tests/rust/archive-functions.sh) |
| [archive-position-laws](tests/archive-position-laws.csv) | 504 × 3/4/5/6/13 | The same for ChFunctionPositionXYZFunctions, PositionLine and PositionSetpoint, also with the class version that the compiled writer leaves out | [Rust](tests/archive_functions.rs) · [Wasm](tests/archive_functions.mjs) | [Generator](../src/tests/rust/archive-functions.sh) |
| [archive-rotation-laws](tests/archive-rotation-laws.csv) | 997 × 3/4/5/6/14 | The same for ChFunctionRotationABCFunctions, RotationAxis, RotationBSpline, RotationSQUAD and RotationSetpoint | [Rust](tests/archive_functions.rs) · [Wasm](tests/archive_functions.mjs) | [Generator](../src/tests/rust/archive-functions.sh) |
| [archive-in](tests/archive-in.csv) | 6352 × 2/3/4/5/7 | ChArchiveInJSON reads of 120 documents written by ChArchiveOutJSON and changed (std::map keys out of order and repeated, repeated keys of std::unordered_map and std::unordered_set, missing members with and without TryTolerateMissingTokens, values of other JSON types, object, reference and external IDs, polymorphic, unregistered and non-polymorphic `_type`, duplicate IDs, versions with and without clustering, external conflicts with and without rebinding) into a default-constructed class with every ChArchive value kind: the ChArchiveOutASCII text of the object read, the exception text, the reader state and the tolerance of ChArchiveInBinary | [Rust](tests/archive_in.rs) · [Wasm](tests/archive_in.mjs) | [Generator](../src/tests/rust/archive-in.sh) |
| [archive-in-binary](tests/archive-in-binary.csv) | 1093 × 3/4/5/7 | ChArchiveInBinary reads of 21 streams written by ChArchiveOutBinary and changed (versions, external conflicts, reference IDs, class names, sizes, pointer tags, streams that end early) into the class of archive-in: the ChArchiveOutASCII text of the object read, the exception text, the reader state, and what the compiled reader does with seven damaged streams | [Rust](tests/archive_in.rs) · [Wasm](tests/archive_in.mjs) | [Generator](../src/tests/rust/archive-in.sh) |
| [archive-in-xml](tests/archive-in-xml.csv) | 4486 × 2/3/4/5/6/7 | ChArchiveInXML reads of 552 documents written by ChArchiveOutXML and changed (every member missing with and without TryTolerateMissingTokens, the texts that std::stoi, std::stoul, std::stoull, std::from_chars and strncmp take or refuse, character references, comments, CDATA, items by name and out of order, object, reference and external IDs, class names, and the markup that rapidxml takes or refuses) into the class of archive-in: the ChArchiveOutASCII text of the object read, the exception text with the line of a parse error, and the reader state | [Rust](tests/archive_in.rs) · [Wasm](tests/archive_in.mjs) | [Generator](../src/tests/rust/archive-in.sh) |
| [archive-model](tests/archive-model.csv) | 1106 × 3/4/5/6/10 | ChArchiveOutASCII text of a class with every ChArchive value kind (scalars, enums, containers, pairs, maps, shared, raw, null, tracked and shallow pointers, versions) under ten settings of ChArchive and ChArchiveOut, 20 ChObjectExplorer searches with wildcards and user names, ChArchivePointerMap and ChArchiveSetUniqueTags, and the defects of the compiled classes | [Rust](tests/archive_model.rs) · [Wasm](tests/archive_model.mjs) | [Generator](../src/tests/rust/archive-model.sh) |
| [archive-xml](tests/archive-xml.csv) | 12 × 35 | The same twelve values in ChArchiveOutXML, read by name and rewritten for a second C++ read | [Rust](tests/archive_xml.rs) · [Wasm](tests/archive_xml.mjs) | [Generator](../src/tests/rust/archive-xml.sh) |
| [archive-binary](tests/archive-binary.csv) | 12 × 35 | The same twelve values in ChArchiveOutBinary, decoded and re-encoded byte for byte | [Rust](tests/archive_binary.rs) · [Wasm](tests/archive_binary.mjs) | [Generator](../src/tests/rust/archive-binary.sh) |
| [gnuplot-script](tests/gnuplot-script.csv) | 232 × 2 | Every ChGnuPlot command, script lines byte for byte, with the Matlab colour sequence quirk and the data block names that collide across subplots ($x111 in subplots 1 and 11) under compiled_quirks | [Rust](tests/gnuplot_script.rs) · [Wasm](tests/gnuplot_script.mjs) | [Generator](../src/tests/rust/gnuplot-script.sh) |
| [gnuplot-run](tests/gnuplot-run.csv) | 44 × 4 | The destructor of ChGnuPlot compiled with CHRONO_HAS_GNUPLOT and run with a stand-in gnuplot: the script file name, the arguments of gnuplot (-persist of SetPersist) and the script, for the default file with FlushPlots between two plots, a named file without persistence and an empty plot | [Rust](tests/gnuplot_script.rs) · [Wasm](tests/gnuplot_script.mjs) | [Generator](../src/tests/rust/gnuplot-run.sh) |
| [exchange-path-samples](tests/exchange-path-samples.csv) | 42 × 5 | Bezier curve samples behind the PovRay sphere sweep. The same scene compares the ChWriterCSV, mesh, curve and body checkpoint text byte for byte. WriteVisualizationAssets, the names, settings text and node states of ChOutput are in [exchange-assets.json](tests/exchange-assets.json) and [exchange-assets-output.txt](tests/exchange-assets-output.txt): [native replay](tests/exchange_assets.rs) · [Wasm replay](tests/exchange_assets.mjs) · [generator](../src/tests/rust/exchange-assets.sh). What the readers of ChUtilsJSON.h and ChUtilsYAML.h return for 210 documents is in [chrono-io-readers.txt](tests/chrono-io-readers.txt): [native replay](tests/chrono_io_readers.rs) · [Wasm replay](tests/chrono_io_readers.mjs) · [generator](../src/tests/rust/chrono-io-readers.sh) | [Rust](tests/exchange_text.rs) · [Wasm](tests/exchange_text.mjs) | [Generator](../src/tests/rust/exchange-text.sh) |
| [exchange-povray-program](tests/exchange-povray-program.csv) | 147 × 1/2/3/4/5/7/9/10/11/12/13/14/16/19/20/27 | The scene that ChPovRay reads: spheres, an ellipsoid shared by two bodies, a rotated cylinder, boxes, a colored mesh, materials with transparency and a texture, custom commands, a body camera, a particle cloud, a link with frames and resting contacts. The script, ini, asset and two frames of files are compared byte for byte | [Rust](tests/exchange_povray.rs) · [Wasm](tests/exchange_povray.mjs) | [Generator](../src/tests/rust/exchange-povray.sh) |
| [exchange-povray-names-program](tests/exchange-povray-names-program.csv) | 70 × 1/3/4/11/19 | ChPovRay with a base path, script, picture and data names, start frame 7, a wireframe thickness and custom texts, for a body with a colored wireframe tetrahedron and an uncolored wireframe strip (a degenerate face, an edge of three faces); script, two frames, the script again (base path with a second '/') and a third frame, then a scene with the default names. Every file, its path and the getters are compared byte for byte | [Rust](tests/exchange_povray.rs) · [Wasm](tests/exchange_povray.mjs) | [Generator](../src/tests/rust/exchange-povray-names.sh) |
| [exchange-output-program](tests/exchange-output-program.csv) | 75 × 1/3/4/6/7/9/10/12/16/20/41 | The state that ChOutputASCII reads from bodies, shafts, joints, a gear couple, a bushing, springs, motors and FEA nodes in three frames, replayed through `chrono_io::output_ascii`. The FRAMES and SERIES text is compared byte for byte | [Rust](tests/exchange_output.rs) · [Wasm](tests/exchange_output.mjs) | [Generator](../src/tests/rust/exchange-output.sh) |
| [hdf5-utils](tests/hdf5-utils.csv) | 38 × 5/6/7/8/11/41/245 | ChUtilsHDF5 ReadDouble, ReadVector and ReadMatrix on the BEMIO sphere and on h5py files with superblock 0, 2 and 3 | [Rust](tests/hdf5_utils.rs) · [Wasm](tests/hdf5_utils.mjs) | [Generator](../src/tests/rust/hdf5-utils.sh) |
| [output-hdf5](tests/output-hdf5.csv) | 92 × 3/4/6/7/8/9/12/21/23/43 | ChOutputASCII and ChOutputHDF5 in FRAMES and SERIES mode over 5 frames: bodies in two component sets, shafts, a revolute joint, a gear, TSDA, RSDA, bushing, linear and rotational motors, beam and slope FEA nodes and two channels; the archived sample retains the earlier component overwrite under `compiled_quirks`. The live C++ run retains all three bodies and matches native Rust and Wasm across 76 FRAMES and 61 SERIES objects with zero compound padding. Checked with h5diff and h5py. SERIES rejects schema changes before appending (#433–435) | [Rust](tests/output_hdf5.rs) · [Wasm](tests/output_hdf5.mjs) | [Generator](../src/tests/rust/output-hdf5.sh) |
| [thermal-implicit](tests/thermal-implicit.csv) | 108 × 43 | Implicit heating and cooling with temperature-dependent conductivity | [Rust](tests/thermal_implicit.rs) · [Wasm](tests/thermal_implicit.mjs) | [Generator](../src/tests/rust/thermal-implicit.sh) |
| [vehicle-locking](tests/vehicle-locking.csv) | 160 × 137 | Slip, lock and release of the powered rear differential with split traction | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_free.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [core-frame](tests/core-frame.csv) | 8 × 126 | Static frame composition, points, directions, lever arms and wrench transforms | [Rust](tests/core_frame.rs) · [Wasm](tests/core_frame.mjs) | [Generator](../src/tests/rust/core-frame.sh) |
| [core-moving](tests/core-moving.csv) | 60 × 115 | ChFrameMoving composition, rates, matrix derivatives and point acceleration | [Rust](tests/core_moving.rs) · [Wasm](tests/core_moving.mjs) | [Generator](../src/tests/rust/core-moving.sh) |
| [mesh-response](tests/mesh-response.csv) | 28 × 35 | Free flight and discrete ChSystemNSC response of an isolated pair in both orders | [Rust](tests/mesh_response.rs) · [Wasm](tests/mesh_response.mjs) | [Generator](../src/tests/rust/mesh-response.sh) |
| [nsc-default](tests/nsc-default.csv) | 480 × 18 | ChSystemNSC with default ChContactMaterialNSC surfaces and the default recovery clamp, under the compiled ChSolverPSOR defaults and under PSOR run to convergence: a sphere stack with overlaps above and below the clamp, a sphere sliding into rolling and an oblique drop | [Rust](tests/nsc_default.rs) · [Wasm](tests/nsc_default.mjs) | [Generator](../src/tests/rust/nsc-default.sh) |
| [nsc-default-envelope](tests/nsc-default-envelope.csv) | 1000 × 18 | The nsc-default scenes and solver modes for 100 steps each, with the suggested envelope of 0.03 m and margin of 0.01 m of ChSystemNSC | [Rust](tests/nsc_default_envelope.rs) · [Wasm](tests/nsc_default_envelope.mjs) | [Generator](../src/tests/rust/nsc-default-envelope.sh) |
| [solver-history](tests/solver-history.csv) | 22 × 145/202/259 | BASIC and NESTEROV violation histories, multiplier changes and descriptor diagnostics | [Rust](tests/solver_history.rs) · [Wasm](tests/solver_history.mjs) | [Generator](../src/tests/rust/solver-history.sh) |
| [thermal-element](tests/thermal-element.csv) | 24 × 101 | Scalar tetrahedral operators, load shape functions and frame rotation | [Rust](tests/thermal_element.rs) · [Wasm](tests/thermal_element.mjs) | [Generator](../src/tests/rust/thermal-element.sh) |
| [shaft-clutch](tests/shaft-clutch.csv) | 192 × 24 | One-way, asymmetric and disabled clutches with SparseQR and PSOR | [Rust](tests/shaft_clutch.rs) · [Wasm](tests/shaft_clutch.mjs) | [Generator](../src/tests/rust/shaft-clutch.sh) |
| [shaft-freewheel](tests/shaft-freewheel.csv) | 854 × 19 | ChShaftsFreewheel with a converged PSOR: 24 and 16 teeth, a step of 0.5 rad and jamming, free forward and backward; engage, drag and release, recovery past a tooth at 0.6 rad/s, and the compiled floor of the last tooth, with every getter | [Rust](tests/shaft_freewheel.rs) · [Wasm](tests/shaft_freewheel.mjs) | [Generator](../src/tests/rust/shaft-freewheel.sh) |
| [shaft-coordinates](tests/shaft-coordinates.csv) | 1 × 7 | The coordinate and block counts of ChShaft | [Rust](tests/shaft_coordinates.rs) · [Wasm](tests/shaft_coordinates.mjs) | [Generator](../src/tests/rust/shaft-coordinates.sh) |
| [shafts-loads](tests/shafts-loads.csv) | 62 × 15 | ChShaftsTorsionSpringDamper and ChShaftsElasticGear ComputeQ at seven states, rest phases, outer and inner meshes, SetTransmissionRatioFromRadii and the zero ratio | [Rust](tests/shafts_loads.rs) · [Wasm](tests/shafts_loads.mjs) | [Generator](../src/tests/rust/shafts-loads.sh) |
| [shafts-fixed-speed](tests/shafts-fixed-speed.csv) | 25 × 10/13 | A fixed ChShaft with a stored speed (SetPosDt after SetFixed), 5 steps of a compiled ChSystemNSC each: ChShaftsTorsionSpring, ChShaftsThermalEngine, ChShaftsTorqueConverter with a fixed stator and ChShaftsClutch with ChSolverSparseQR (sticking at an equal stored speed, slipping at rest), with the element reactions | [Rust](tests/shafts_fixed_speed.rs) · [Wasm](tests/shafts_fixed_speed.mjs) | [Generator](../src/tests/rust/shafts-fixed-speed.sh) |
| [shafts-elastic-gear-step](tests/shafts-elastic-gear-step.csv) | 800 × 8 | ChShaftsElasticGear stepped 200 times in a compiled ChSystemNSC (linearized implicit Euler, numerical K and R): an outer gear with a rest phase, a pure damper, a fixed shaft B with a stored speed of 2 rad/s and an inner gear, with GetContactForce | [Rust](tests/shafts_elastic_gear_step.rs) · [Wasm](tests/shafts_elastic_gear_step.mjs) | [Generator](../src/tests/rust/shafts-elastic-gear-step.sh) |
| [shafts-torsion-damper-step](tests/shafts-torsion-damper-step.csv) | 800 × 8 | ChShaftsTorsionSpringDamper stepped 200 times in a compiled ChSystemNSC (linearized implicit Euler, numerical K and R, the load of the last difference at the speed of B plus 1e-8): a spring with a rest phase, a pure damper, a fixed shaft B with a stored speed of 2 rad/s and a stiff spring, with GetTorque | [Rust](tests/shafts_torsion_damper_step.rs) · [Wasm](tests/shafts_torsion_damper_step.mjs) | [Generator](../src/tests/rust/shafts-torsion-damper-step.sh) |
| [loads-node](tests/loads-node.csv) | 67 × 32 | ChLoadNodeXYZNodeXYZSpring and Bushing ComputeQ at six motions (coincident nodes, a 1e-160 length whose square is subnormal, default and ramp, constant and sine laws) and ChLoadNodeXYZForceAbs with four modulations at five times; a reversed sine step is rejected | [Rust](tests/loads_node.rs) · [Wasm](tests/loads_node.mjs) | [Generator](../src/tests/rust/loads-node.sh) |
| [core-coordsys](tests/core-coordsys.csv) | 8 × 125 | Raw ChCoordsys coefficients, planar projection and non-unit frame products | [Rust](tests/core_coordsys.rs) · [Wasm](tests/core_coordsys.mjs) | [Generator](../src/tests/rust/core-coordsys.sh) |
| [core-rotation-rates](tests/core-rotation-rates.csv) | 16 × 119 | Signed quaternion conversion and first and second rotation differences | [Rust](tests/core_rotation_rates.rs) · [Wasm](tests/core_rotation_rates.mjs) | [Generator](../src/tests/rust/core-rotation-rates.sh) |
| [core-quadrature-points](tests/core-quadrature-points.csv) | 267 × 7 | Gaussian nodes, simplex coordinates and normalized weights | [Rust](tests/core_quadrature_values.rs) · [Wasm](tests/core_quadrature_values.mjs) | [Generator](../src/tests/rust/core-quadrature-values.sh) |
| [core-quadrature-values](tests/core-quadrature-values.csv) | 70 × 9 | Matrix-valued integrands, traversal and signed integration domains | [Rust](tests/core_quadrature_values.rs) · [Wasm](tests/core_quadrature_values.mjs) | [Generator](../src/tests/rust/core-quadrature-values.sh) |
| [mesh-group](tests/mesh-group.csv) | 24 × 52/58/64 | Ricochet, simultaneous strikes, masks and momentum transfer in all six body orders | [Rust](tests/mesh_group.rs) · [Wasm](tests/mesh_group.mjs) | [Generator](../src/tests/rust/mesh-group.sh) |
| [shaft-gearbox](tests/shaft-gearbox.csv) | 128 × 34 | Changing shaft axes and ratios on straight and angled gearboxes with a moving housing | [Rust](tests/shaft_gearbox.rs) · [Wasm](tests/shaft_gearbox.mjs) | [Generator](../src/tests/rust/shaft-gearbox.sh) |
| [solver-archive](tests/solver-archive.csv) | 5 × 29 | Chrono ADMM settings, by-value and shared-pointer JSON records and the first solve after reload | [Rust](tests/solver_archive.rs) · [Wasm](tests/solver_archive.mjs) | [Generator](../src/tests/rust/solver-archive.sh) |
| [core-values](tests/core-values.csv) | 6 × 106 | Copy, assignment and reset of vectors, static frames and moving frames | [Rust](tests/core_values.rs) · [Wasm](tests/core_values.mjs) | [Generator](../src/tests/rust/core-values.sh) |
| [core-matrix33-raw](tests/core-matrix33-raw.csv) | 9 × 68 | Non-unit rotation matrices, angle extraction and lower-triangle eigenproblems | [Rust](tests/core_matrix33_raw.rs) · [Wasm](tests/core_matrix33_raw.mjs) | [Generator](../src/tests/rust/core-matrix33-raw.sh) |
| [core-cubic-live](tests/core-cubic-live.csv) | 132 × 9 | Live cubic spline endpoint changes and two-point samples | [Rust](tests/core_cubic_live.rs) · [Wasm](tests/core_cubic_live.mjs) | [Generator](../src/tests/rust/core-cubic-live.sh) |
| [core-random-parameters](tests/core-random-parameters.csv) | 24 × 17 | Distribution parameters, original weighted samples and fractional seed conversion | [Rust](tests/core_random_parameters.rs) · [Wasm](tests/core_random_parameters.mjs) | [Generator](../src/tests/rust/core-random-parameters.sh) |
| [mesh-connected](tests/mesh-connected.csv) | 10 × 116/125/155/177/210/256/310/518 | Connected mesh adjacency, edge wings, welding, offsets and signed mass properties | [Rust](tests/mesh_connected.rs) · [Wasm](tests/mesh_connected.mjs) | [Generator](../src/tests/rust/mesh-connected.sh) |
| [shaft-motion](tests/shaft-motion.csv) | 64 × 15 | Live shaft limits, edits, manual sleep and stored motion while inactive | [Rust](tests/shaft_motion.rs) · [Wasm](tests/shaft_motion.mjs) | [Generator](../src/tests/rust/shaft-motion.sh) |
| [solver-bb](tests/solver-bb.csv) | 69 × 18/21/22/23/24/27/30/33/36/76/79/82 | Mixed scalar and sliding BB constraints with Armijo controls and iteration history | [Rust](tests/solver_bb.rs) · [Wasm](tests/solver_bb.mjs) | [Generator](../src/tests/rust/solver-bb.sh) |
| [core-bezier](tests/core-bezier.csv) | 70 × 37 | Bézier handle preservation, projection, segment tracking and Chrono JSON fields | [Rust](tests/core_bezier.rs) · [Wasm](tests/core_bezier.mjs) | [Generator](../src/tests/rust/core-bezier.sh) |
| [core-mbd-products](tests/core-mbd-products.csv) | 7 × 286 | Multibody matrix layout, quaternion shortcut cancellation and signed zeros | [Rust](tests/core_mbd.rs) · [Wasm](tests/core_mbd.mjs) | [Generator](../src/tests/rust/core-mbd-products.sh) |
| [core-tensor-ops](tests/core-tensor-ops.csv) | 36 × 62 | Stress and strain edits, principal values and principal direction subspaces | [Rust](tests/core_tensor_ops.rs) · [Wasm](tests/core_tensor_ops.mjs) | [Generator](../src/tests/rust/core-tensor-ops.sh) |
| [core-function](tests/core-function.csv) | 54 × 18 | Overridden scalar derivatives, motion coefficients and tabulated ASCII output | [Rust](tests/core_function.rs) · [Wasm](tests/core_function.mjs) | [Generator](../src/tests/rust/core-function.sh) |
| [core-stream](tests/core-stream.csv) | 30 × 8 | Vector, quaternion and frame output with five choices of precision | [Rust](tests/core_stream.rs) · [Wasm](tests/core_stream.mjs) | [Generator](../src/tests/rust/core-stream.sh) |
| [mesh-edit](tests/mesh-edit.csv) | 9 × 518/519/520/521/584 | Affine transforms, merging, edge splitting, interpolated fields and geometry export | [Rust](tests/mesh_edit.rs) · [Wasm](tests/mesh_edit.mjs) | [Generator](../src/tests/rust/mesh-edit.sh) |
| [shaft-phase](tests/shaft-phase.csv) | 256 × 25 | Gear and planetary phase changes, discrete compliance and disabled torque | [Rust](tests/shaft_phase.rs) · [Wasm](tests/shaft_phase.mjs) | [Generator](../src/tests/rust/shaft-phase.sh) |
| [solver-bb-archive](tests/solver-bb-archive.csv) | 5 × 20 | Inherited VI settings, BB archive reload and mixed descriptor solves | [Rust](tests/solver_bb_archive.rs) · [Wasm](tests/solver_bb_archive.mjs) | [Generator](../src/tests/rust/solver-bb-archive.sh) |
| [core-matrix](tests/core-matrix.csv) | 13 × 5/6/12/36 | Dense matrix arithmetic and storage order, sparse assembly and precision-controlled text | [Rust](tests/core_matrix.rs) · [Wasm](tests/core_matrix.mjs) | [Generator](../src/tests/rust/core-matrix.sh) |
| [core-sparse-archive](tests/core-sparse-archive.csv) | 8 × 9/18/22 | Real and complex sparse matrices, structural zeros, sorted entries and Chrono JSON | [Rust](tests/core_sparse_archive.rs) · [Wasm](tests/core_sparse_archive.mjs) | [Generator](../src/tests/rust/core-sparse-archive.sh) |
| [apgd-history](tests/apgd-history.csv) | 72 × 12/14/16/18/20/22/24/28/54/58/114/118 | Projected gradient trials, convergence and rollback including empty descriptors. Regenerated after #429 with the same gradient on every retry, a bounded line search and a feasible initial rollback point. Standalone, rigid and YAML solves now share this default. The tests cover large seeds, zero operators, overflow recovery and cohesive rupture. Historical stack, solver-archive and YAML replays select the 47d2a9b0d1 search explicitly. | [Rust](tests/apgd.rs) · [Wasm](tests/apgd.mjs) | [Generator](../src/tests/rust/apgd.sh) |
| [solver-apgd-archive](tests/solver-apgd-archive.csv) | 5 × 18 | APGD base solver fields and post-reload solves | [Rust](tests/solver_apgd_archive.rs) · [Wasm](tests/solver_apgd_archive.mjs) | [Generator](../src/tests/rust/solver-apgd-archive.sh) |
| [mesh-refine](tests/mesh-refine.csv) | 9 × 30/48/49/53/65/102/137/207 | Conforming longest-edge propagation under Euclidean and anisotropic metrics | [Rust](tests/mesh_refine.rs) · [Wasm](tests/mesh_refine.mjs) | [Generator](../src/tests/rust/mesh-refine.sh) |
| [shaft-torque](tests/shaft-torque.csv) | 192 × 27 | Explicit spring, damper and motor torques across parameter changes | [Rust](tests/shaft_torque.rs) · [Wasm](tests/shaft_torque.mjs) | [Generator](../src/tests/rust/shaft-torque.sh) |
| [core-sequence-live](tests/core-sequence-live.csv) | 144 × 21 | Node times and continuity offsets before and after callback changes and setup | [Rust](tests/core_sequence_live.rs) · [Wasm](tests/core_sequence_live.mjs) | [Generator](../src/tests/rust/core-sequence-live.sh) |
| [core-factory](tests/core-factory.csv) | 53 × 12 | Registered class tags, versions and construction and archive traits | [Rust](tests/core_factory.rs) · [Wasm](tests/core_factory.mjs) | [Generator](../src/tests/rust/core-factory.sh) |
| [core-factory-samples](tests/core-factory-samples.csv) | 10 × 4 | Sampled functions before and after editing a shared ramp | [Rust](tests/core_factory.rs) · [Wasm](tests/core_factory.mjs) | [Generator](../src/tests/rust/core-factory.sh) |
| [core-sequence-splice](tests/core-sequence-splice.csv) | 160 × 22 | Callback indices, residual offsets and cached endpoints after inserting and removing nodes | [Rust](tests/core_sequence_splice.rs) · [Wasm](tests/core_sequence_splice.mjs) | [Generator](../src/tests/rust/core-sequence-splice.sh) |
| [core-timer](tests/core-timer.csv) | 22 × 8 | Running and stopped intervals and step deadlines with a deterministic C++ clock | [Rust](tests/core_timer.rs) · [Wasm](tests/core_timer.mjs) | [Generator](../src/tests/rust/core-timer.sh) |
| [mesh-import](tests/mesh-import.csv) | 10 × 86/101/211/223/229/247/1079/5549 | OBJ and STL geometry, winding, normals and per-corner indices | [Rust](tests/mesh_import.rs) · [Wasm](tests/mesh_import.mjs) | [Generator](../src/tests/rust/mesh-import.sh) |
| [shaft-drive](tests/shaft-drive.csv) | 288 × 23 | Time-dependent speed, position and torque drives with phase control and reversals | [Rust](tests/shaft_drive.rs) · [Wasm](tests/shaft_drive.mjs) | [Generator](../src/tests/rust/shaft-drive.sh) |
| [solver-sweep](tests/solver-sweep.csv) | 144 × 23/26/29/32/35/38/41/44/45/48/51/54/61/64/67/70/121/124/127/130/1021/1024/1027/1030 | Projected Jacobi and SOR updates at 1, 7, 12, 20, 50 and 500 sweeps, cold and warm, violation histories and cone constraints | [Rust](tests/solver_sweep.rs) · [Wasm](tests/solver_sweep.mjs) | [Generator](../src/tests/rust/solver-sweep.sh) |
| [solver-sweep-archive](tests/solver-sweep-archive.csv) | 10 × 19 | Warm starts, relaxation and stopping controls after loading solver JSON | [Rust](tests/solver_sweep_archive.rs) · [Wasm](tests/solver_sweep_archive.mjs) | [Generator](../src/tests/rust/solver-sweep-archive.sh) |
| [solver-variables](tests/solver-variables.csv) | 6 × 27/41/49/60/64 | Dense and diagonal variable blocks, mass products, sparse assembly and metadata | [Rust](tests/solver_variables.rs) · [Wasm](tests/solver_variables.mjs) | [Generator](../src/tests/rust/solver-variables.sh) |
| [core-data-path](tests/core-data-path.csv) | 8 × 5 | Chrono path concatenation and independent data and output directories | [Rust](tests/core_data_path.rs) · [Wasm](tests/core_data_path.mjs) | [Generator](../src/tests/rust/core-data-path.sh) |
| [core-data-samples](tests/core-data-samples.csv) | 14 × 3/4 | Loading a single OBJ face and sampling a Bézier path by resource name | [Rust](tests/core_data_path.rs) · [Wasm](tests/core_data_path.mjs) | [Generator](../src/tests/rust/core-data-path.sh) |
| [core-calculus](tests/core-calculus.csv) | 99 × 21 | Derivative and integral composition, cloning and operand edits | [Rust](tests/core_calculus.rs) · [Wasm](tests/core_calculus.mjs) | [Generator](../src/tests/rust/core-calculus.sh) |
| [mesh-channels](tests/mesh-channels.csv) | 7 × 85/105/119/120/160/188 | Connected mesh attributes, affine transformation, merging and point bounds | [Rust](tests/mesh_channels.rs) · [Wasm](tests/mesh_channels.mjs) | [Generator](../src/tests/rust/mesh-channels.sh) |
| [shaft-power](tests/shaft-power.csv) | 256 × 29 | Converter and thermal engine edits, slip, reaction torque and overload | [Rust](tests/shaft_power.rs) · [Wasm](tests/shaft_power.mjs) | [Generator](../src/tests/rust/shaft-power.sh) |
| [solver-descriptor](tests/solver-descriptor.csv) | 6 × 195/254/300/302/341/452 | Overlapping KRM blocks, Jacobian products, compliance, disabled variables and unilateral projection | [Rust](tests/solver_descriptor.rs) · [Wasm](tests/solver_descriptor.mjs) | [Generator](../src/tests/rust/solver-descriptor.sh) |
| [solver-krylov](tests/solver-krylov.csv) | 504 × 14/26/33/47 | ChSolverGMRES, ChSolverBiCGSTAB and ChSolverMINRES on seven descriptors (a redundant joint loop, a contact stack on a disabled ground, KRM blocks, compliant rows, a zero right-hand side and two BiCGSTAB restarts) at 1, 5, 50, 500 and default iterations, with and without preconditioner and warm start | [Rust](tests/solver_krylov.rs) · [Wasm](tests/solver_krylov.mjs) | [Generator](../src/tests/rust/solver-krylov.sh) |
| [solver-variable-kinds](tests/solver-variable-kinds.csv) | 13 × 32/41/92 | ChVariablesBodyOwnMass, ChVariablesBodySharedMass, ChVariablesNode and ChVariablesShaft: mass products, inverses, increments, copies (with the assignment quirk of ChVariablesShaft) and archives | [Rust](tests/solver_variable_kinds.rs) · [Wasm](tests/solver_variable_kinds.mjs) | [Generator](../src/tests/rust/solver-variable-kinds.sh) |
| [solver-constraint-rows](tests/solver-constraint-rows.csv) | 180 × 6/7/8/9/10/11/90/98/111/133/147/154/161/174 | ChConstraintNgeneric, TwoGeneric, ThreeGeneric, TwoBodies, ThreeBBShaft, TwoGenericBoxed, TwoTuples and the contact and rolling rows: Jacobians, g_i, products, projections at every cone branch, copies and archives | [Rust](tests/solver_constraint_rows.rs) · [Wasm](tests/solver_constraint_rows.mjs) | [Generator](../src/tests/rust/solver-constraint-rows.sh) |
| [solver-refine-ladder](tests/solver-refine-ladder.csv) | 12 × 24/60/150 | Singular ladders of revolute joints (1, 3 and 8 cells, mass ratios 1 to 1e8) solved by ChSolverSparseQR and ChSolverMINRES; the active-set correction of refine.rs against the best C++ velocities | [Rust](tests/solver_refine_ladder.rs) · [Wasm](tests/solver_refine_ladder.mjs) | [Generator](../src/tests/rust/solver-refine-ladder.sh) |
| [solver-direct-ls](tests/solver-direct-ls.csv) | 96 × 2/4/7/12/21/25/52/55 | ChDirectSolverLS with ChSolverSparseLU and ChSolverSparseQR: pattern lock and learner, sparsity estimate, singular and failed set-ups, counters, printed text and written files; ChDirectSolverLScomplex; ChSolver types; ChIterativeSolver checks. [C++](../src/tests/unit_tests/core/utest_CH_solver_analyze.cpp), Rust and Wasm also check SparseLU on an empty system and a 1 × 1 → 0 × 0 → 1 × 1 transition, including call counts and the restored solution. | [Rust](tests/solver_direct_ls.rs) · [Wasm](tests/solver_direct_ls.mjs) | [Generator](../src/tests/rust/solver-direct-ls.sh) |
| [solver-eigen](tests/solver-eigen.csv) | 73 × 5/9/10/12/14/15/19/21/23/24/75/84/92/98/102/114/122/132/138/147/156/188/194/196/200/203/211/221/229/243/248/255/264/291/319/320/328/336/410/512/596/708 | ChGeneralizedEigenSolverBase with Krylov-Schur and Lanczos: undamped and damped pencils, residuals, shift-invert operators, SolveEigenProblem over several requests, ChModalProblem and ChRigidBodyModes | [Rust](tests/solver_eigen.rs) · [Wasm](tests/solver_eigen.mjs) | [Generator](../src/tests/rust/solver-eigen.sh) |
| [solver-newton](tests/solver-newton.csv) | 30 × 9/10/12/15/18/45 | ChNonlinearSolver: JacobianCompute with two steps and NewtonRaphson with analytic and difference Jacobians on three polynomial systems | [Rust](tests/solver_newton.rs) · [Wasm](tests/solver_newton.mjs) | [Generator](../src/tests/rust/solver-newton.sh) |
| [timestepper-user](tests/timestepper-user.csv) | 135 × 5/6/15/22/23/26/27/38/41/61/104/107/109/110/112/115/128/132/136/191/200/212/222 | The 13 ChTimestepper methods, ChTimestepperExplicitProjected, ChStaticAnalysis and ChAssemblyAnalysis on user-made ChIntegrableIIorder systems: states, multipliers, counters, step size control, printed text and archive | [Rust](tests/timestepper_user.rs) · [Wasm](tests/timestepper_user.mjs) | [Generator](../src/tests/rust/timestepper-user.sh) |
| [solver-lumped-archive](tests/solver-lumped-archive.csv) | 8 × 10/15 | Lumped and lumped PSOR JSON round trips and solver flags | [Rust](tests/solver_lumped_archive.rs) · [Wasm](tests/solver_lumped_archive.mjs) | [Generator](../src/tests/rust/solver-lumped-archive.sh) |
| [lumped-history](tests/lumped-history.csv) | 58 × 4/6/12/42 | Lumped PSOR violation and multiplier histories | [Rust](tests/lumped.rs) · [Wasm](tests/lumped.mjs) | [Generator](../src/tests/rust/lumped.sh) |
| [core-members](tests/core-members.csv) | 3 × 4 | Class names, item names, initial and edited signed tags on bodies and a motor | [Rust](tests/core_members.rs) · [Wasm](tests/core_members.mjs) | [Generator](../src/tests/rust/core-members.sh) |
| [mesh-vehicles](tests/mesh-vehicles.csv) | 23 × 11 | Counts, zero-area faces and ordered buffer checksums for vehicle collision geometry | [Rust](tests/mesh_vehicles.rs) · [Wasm](tests/mesh_vehicles.mjs) | [Generator](../src/tests/rust/mesh-vehicles.sh) |
| [shaft-body](tests/shaft-body.csv) | 96 × 44 | Simultaneous rotation and translation constraints with axis and anchor edits on a shared body | [Rust](tests/shaft_body.rs) · [Wasm](tests/shaft_body.mjs) | [Generator](../src/tests/rust/shaft-body.sh) |
| [beam-inertia](tests/beam-inertia.csv) | 9 × 137 | Section mass, gyroscopic damping and inertia stiffness for Euler and Rayleigh beams | [Rust](tests/beam_spin.rs) · [Wasm](tests/beam_spin.mjs) | [Generator](../src/tests/rust/beam-spin.sh) |
| [beam-spin](tests/beam-spin.csv) | 195 × 31 | Prescribed translation and rotation, support reaction, work and clamped beam frequencies | [Rust](tests/beam_spin.rs) · [Wasm](tests/beam_spin.mjs) | [Generator](../src/tests/rust/beam-spin.sh) |
| [slider-assembly](tests/slider-assembly.csv) | 856 × 58 | Adaptive HHT states, retries, Newton corrections and multipliers using LinkLock and LinkMate | [Rust](tests/slider_assembly.rs) · [Wasm](tests/slider_assembly.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [vehicle-feedback](tests/vehicle-feedback.csv) | 640 × 35 | Closed-loop steering, chassis motion, filtered telemetry and four Fiala tire loads on a short S-bend | [Rust](tests/vehicle_feedback.rs) · [Wasm](tests/vehicle_feedback.mjs) | [Generator](../src/tests/rust/vehicle-feedback.sh) |
| [emitter-collector](tests/emitter-collector.csv) | 320 × 30 | Weighted sphere families, removals, detector crossings and impulses on a moving collection tray | [Rust](tests/emitter_collector.rs) · [Wasm](tests/emitter_collector.mjs) | [Generator](../src/tests/rust/emitter-collector.sh) |
| [field-deformation](tests/field-deformation.csv) | 56 × 199/679 | ChFEModelDeformation element internal loads and K + R + M on a ChFieldElementTetrahedron4 and a distorted ChFieldElementHexahedron8 with St Venant, Neo-Hookean, Neo-Hookean plus Newtonian viscosity and Ogden, in two rotated, stretched and perturbed states with nodal velocities; default and third-order quadrature, with combined, stiffness-only and mass-only factors | [Rust](tests/field_deformation.rs) · [Wasm](tests/field_deformation.mjs) | [Generator](../src/tests/rust/field-deformation.sh) |
| [field-model](tests/field-model.csv) | 106 × 121 | ChFEModelDeformation assembled over two ChFieldElementHexahedron8 and one ChFieldElementTetrahedron4 in a ChSystemNSC with ChSolverSparseLU, four fixed nodes, automatic gravity with 1 and 2 points and a nodal load: the residual at rest, three DoStaticLinear solves with Neo-Hookean, and 50 steps of ChTimestepperEulerImplicitLinearized each with Neo-Hookean plus Newtonian viscosity and with St Venant (compiled density) | [Rust](tests/field_model.rs) · [Wasm](tests/field_model.mjs) | [Generator](../src/tests/rust/field-model.sh) |
| [field-newton](tests/field-newton.csv) | 70 × 129 | ChStaticNonLinearAnalysis with the correction test of DoStaticNonlinear and with the residual test, converged and exhausted, under changing loads, and 30 steps each of ChTimestepperEulerImplicit with the default settings (every step terminated) and with abstolS 1e-6 (every step converged), on the field-model mesh: iteration counts, converged flags, terminated steps, states and residuals | [Rust](tests/field_newton.rs) · [Wasm](tests/field_newton.mjs) | [Generator](../src/tests/rust/field-newton.sh) |
| [field-thermal-shared](tests/field-thermal-shared.csv) | 12 × 13 | TET4 (#549) with fixed supports, a nodal heat source and thermal expansion. The mesh and field APIs use the same consistent capacity and conduction matrices. A separate ChElementTetraCorot_4_P supplies the lumped control. Absolute tolerances are 1e-9 K, 1e-7 W/m², 1e-10 m and 1e-8 m/s. | [Rust](tests/field_thermal_shared.rs) · [Wasm](tests/field_thermal_shared.mjs) | [Generator](../src/tests/rust/field-thermal-shared.sh) |
| [field-thermo-model](tests/field-thermo-model.csv) | 66 × 32/149/262 | ChFEModelThermal with ChMaterial3DThermalNonlinear and ChFEModelThermoDeformation with Neo-Hookean and Neo-Hookean plus Newtonian viscosity on the field-model mesh (tetrahedron of order 2), fixed temperatures, nodal heat and force, automatic gravity, EULER_IMPLICIT steps converged and terminated: iteration counts, temperatures, heat and force residuals, states, and the tetrahedron K, R and M of the coupled model with its zero cross blocks | [Rust](tests/field_thermo_model.rs) · [Wasm](tests/field_thermo_model.mjs) | [Generator](../src/tests/rust/field-thermo-model.sh) |
| [field-pressure](tests/field-pressure.csv) | 34 × 22/26/49/88 | ChLoaderPressure on displacement fields (#550). Normals, Jacobians, node order and integrated forces on all TET4 and warped HEX8 faces at orders 1 and 3. Two constrained six-step trajectories check forces after a fixed node, residuals and motion. Face 3 uses its physical area (#557). | [Rust](tests/field_pressure.rs) · [Wasm](tests/field_pressure.mjs) | [Generator](../src/tests/rust/field-pressure.sh) |
| [field-pressure-legacy](tests/field-pressure-legacy.csv) | 2 × 22 | Archived TET4 face 3 rows at 1877b8c3cd. The historical area scale 1 instead of √3 is available with `compiled_quirks` for reproducing earlier pressure and heat loads. | [Rust](tests/field_pressure.rs) · [Wasm](tests/field_pressure.mjs) | [Generator](../src/tests/rust/field-pressure.sh) |
| [field-faces](tests/field-faces.csv) | 91 × 11/22/31 | ChLoaderHeatFlux, ChLoaderHeatConvection and ChLoaderHeatRadiation on the six ChFieldHexahedron8Face of a distorted ChFieldElementHexahedron8 with orders 1 to 3 (shape functions, ComputeJ, ComputeNormal, face nodes), ChLoaderHeatVolumetricSource on the hexahedron, and 15 EULER_IMPLICIT steps of a ChFEModelThermal mesh with face loads on hexahedra and a tetrahedron and a volumetric source in a ChLoadContainer, next to fixed nodes | [Rust](tests/field_faces.rs) · [Wasm](tests/field_faces.mjs) | [Generator](../src/tests/rust/field-faces.sh) |
| [field-thermo-plastic](tests/field-thermo-plastic.csv) | 15 × 15/167/216/323 | Point data of ChFEModelThermoDeformation: the plastic material of field-point-data (consistent tangent) as the stress part of ChMaterial3DThermalStress on the field-model mesh, 12 converged EULER_IMPLICIT steps with thermal expansion, a load that is released, and the committed plastic strain of the 20 points; CreateMaterialPointData and ComputeUpdateEndStep of the material alone; the private ComputeB for 4 and 8 nodes | [Rust](tests/field_thermo_plastic.rs) · [Wasm](tests/field_thermo_plastic.mjs) | [Generator](../src/tests/rust/field-thermo-plastic.sh) |
| [field-plastic-newton](tests/field-plastic-newton.csv) | 65 × 231 | The operations of field-point-data with the consistent tangent of the return map (`K 1⊗1 + 2μθ P_dev − 2μθ n⊗n`) in the C++ material: the yielding Newton loops take 3, 4 and 5 solves where the inherited elastic C takes 9, 35 and 18; iteration counts exact, states within 1e-11 | [Rust](tests/field_point_data.rs) · [Wasm](tests/field_point_data.mjs) | [Generator](../src/tests/rust/field-point-data.sh) |
| [field-point-data](tests/field-point-data.csv) | 65 × 231 | Point data (ChFieldData from CreateMaterialPointData, committed by StateOnEndStep) of a von Mises material written in the generator through the ChMaterial3DStress hooks, alone and on both sides of ChMaterial3DStressParallel with ChMaterial3DStressViscoNewton, on the field-newton mesh: DoStaticNonlinear and the residual test with commits after each continuing iteration, DoStaticLinear, terminated and converged EULER_IMPLICIT steps and EULER_IMPLICIT_LINEARIZED steps, with the committed plastic strain of every point | [Rust](tests/field_point_data.rs) · [Wasm](tests/field_point_data.mjs) | [Generator](../src/tests/rust/field-point-data.sh) |
| [field-builder](tests/field-builder.csv) | 312 × 5/6/7/11/42 | ChBuilderVolumeBox and ChBuilderVolumeBoxTetra on a rotated box (nodes, connectivity, the six side lists of ChFieldHexahedron8Face and ChFieldTetrahedron4Face), AddToModel into a ChFEModelThermal, AddFacesFromNodeSet and the first-node keys of AddFacesFromBoundary, Getmodel, Setmodel, a double AddFace and GetFaces, and eight EULER_IMPLICIT steps with flux and convection on the builder faces | [Rust](tests/field_builder.rs) · [Wasm](tests/field_builder.mjs) | [Generator](../src/tests/rust/field-builder.sh) |
| [field-links](tests/field-links.csv) | 7 × 25 | ChLinkField (on a ChFunctionRamp and a constant) and ChLinkFieldField on the temperature field of a ChFEModelThermal built by ChBuilderVolumeBox with a face flux: six EULER_IMPLICIT steps with the multipliers in the Newton loop, the reactions, GetReactionOnNode and the compiled GetConstraintViolation of the pair | [Rust](tests/field_links.rs) · [Wasm](tests/field_links.mjs) | [Generator](../src/tests/rust/field-links.sh) |
| [field-heat](tests/field-heat.csv) | 216 × 14/19/28 | ChMaterial3DThermalLinear and ChMaterial3DThermalNonlinear flux, tangent and storage below, between and above the curve knots; ChContinuumPoisson3D, ChContinuumThermal and ChContinuumElectrostatics; ChLoaderHeatFlux, ChLoaderHeatConvection and ChLoaderHeatRadiation integrated on the four ChFieldTetrahedron4Face faces of two tetrahedra (one negatively oriented) with triangle orders 1–3, and ChLoaderHeatVolumetricSource on the volume | [Rust](tests/field_heat.rs) · [Wasm](tests/field_heat.mjs) | [Generator](../src/tests/rust/field-heat.sh) |
| [field-properties](tests/field-properties.csv) | 34 × 6/11/12/29 | Getters after constructors and setters: ChMaterial3DStressStVenant, ChMaterial3DStressNeoHookean (Young modulus, Poisson ratio, shear modulus, density, Rayleigh α and β), ChMaterial3DStressViscoLinear and ChMaterial3DStressViscoNewton dampings, ChMaterial3DStressParallel with its parts A and B, ChMaterial3DThermalLinear and ChMaterial3DThermalNonlinear at temperatures around the knots, ChLoaderHeatFlux, ChLoaderHeatConvection, ChLoaderHeatRadiation and ChLoaderHeatVolumetricSource defaults and set values, and ChMaterial3DThermalStress with its part densities | [Rust](tests/field_properties.rs) · [Wasm](tests/field_properties.mjs) | [Generator](../src/tests/rust/field-properties.sh) |
| [field-nodes](tests/field-nodes.csv) | 265 × 4/5/6/7/8/10 | ChField and ChFieldData on three ChNodeFEAfieldXYZ nodes, one fixed, for ChFieldScalar, ChFieldVector, ChFieldTemperature, ChFieldElectricPotential, ChFieldDisplacement3D and ChField<ChFieldDataGeneric<2>>: Setup offsets, IntStateGather and IntStateScatter, the acceleration gather and scatter, IntStateIncrement and IntStateGetIncrement, IntLoadResidual_F, IntLoadResidual_Mv, IntLoadLumpedMass_Md, IntToDescriptor and IntFromDescriptor, Vpos, T() and V(), RemoveNode and the node iterator; the ChNodeFEAfieldXYZ getters and its copy | [Rust](tests/field_nodes.rs) · [Wasm](tests/field_nodes.mjs) | [Generator](../src/tests/rust/field-nodes.sh) |
| [field-arrays](tests/field-arrays.csv) | 7 × 3/11/13/25 | Ch3DArrayOfItems and Ch2DArrayOfItems of ChBuilderVolume: list after at, after Resize, at after the resize, and the default arrays | [Rust](tests/field_arrays.rs) · [Wasm](tests/field_arrays.mjs) | [Generator](../src/tests/rust/field-arrays.sh) |
| [field-visual](tests/field-visual.csv) | 14 × 6/10/13/17/18/27/34 | ChVisualDataExtractor: ExtractPos, ExtractPosDt, ExtractPosDt2, ExtractTemperature, ExtractElectricPotential and their X, Y, Z, Length on four data types; VonMises, Principal1–3, I1–I3 of four tensors; IsDataAtNode and IsDataAtMaterialpoint of the wrappers; a quaternion extractor on ChFieldDataGeneric<4> data alone, in a compound and missing, its clone and locations | [Rust](tests/field_visual.rs) · [Wasm](tests/field_visual.mjs) | [Generator](../src/tests/rust/field-visual.sh) |
| [field-drawer](tests/field-drawer.csv) | 28 × 3/4/5/10/14/26/38/50/74/86 | ChVisualModelMesh::Update of ChDrawer.h on a ChFEModelDeformation through ChElementDrawerDispatcher, ChDrawerTetrahedron_4, ChDrawerHexahedron_8 and AutoComputeNormals: buffer sizes, element order, vertex and normal index triples, vertices, normals, with reference positions, with ExtractPos, shrinking 0.75, the properties ExtractPos().Length() and ExtractPosDt(), and a hexahedron with two triangles without area | [Rust](tests/field_drawer.rs) · [Wasm](tests/field_drawer.mjs) | [Generator](../src/tests/rust/field-drawer.sh) |
| [field-glyphs](tests/field-glyphs.csv) | 88 × 2/5/8/14/15/19/24/27/29/35/38/41/43/65/68/125/132/156 | ChVisualModelGlyphs::Update and ChVisualModelMesh::Update of ChDrawer.h on thermal, deformation, thermo-deformation and generic models: glyphs at nodes and material points of scalars, vectors and tensors with positions, colors, eigenvalues and rotations, and vertex properties extrapolated from the material points, with uniform colors and colormaps, and the color of a new model | [Rust](tests/field_glyphs.rs) · [Wasm](tests/field_glyphs.mjs) | [Generator](../src/tests/rust/field-glyphs.sh) |
| [field-elements](tests/field-elements.csv) | 26 × 13/21/26/29/33/38/42/44/53/89 | ChFieldElementTetrahedron4 and ChFieldElementHexahedron8 on distorted nodes: dimensions, node and face counts, integration flags, quadrature order and nodes after Update and SetupInitial; every ChFieldTetrahedron4Face and ChFieldHexahedron8Face: ComputeJ, ComputeNormal, ComputeN, the face nodes and the methods that throw; the fallback ComputeJ of ChFieldElementLine and ChFieldElementSurface; ChFieldElementLoadableVolume and ChFieldElementLoadableSurface on a ChFieldDisplacement3D: counts, density, integration flags, variables, the state blocks and LoadableStateIncrement, and the same after SetField of a ChFieldTemperature | [Rust](tests/field_elements.rs) · [Wasm](tests/field_elements.mjs) | [Generator](../src/tests/rust/field-elements.sh) |
| [field-models](tests/field-models.csv) | 26 × 3/7/8/10/12/16/20/28/36/65/137 | The bookkeeping of ChFEModel on ChFEModelThermal, ChFEModelDeformation and ChFEModelThermoDeformation with three elements sharing nodes: IsElementAdded before and after AddElement and RemoveElement, GetNumFields, the per-node coordinates and GetNumNodes before and after InitialDataSetup, CreateIteratorOnElements with get_data_per_node, GetField with the node data, GetMaterial, GetAutomaticGravity, and ElementData on an element the model does not hold | [Rust](tests/field_models.rs) · [Wasm](tests/field_models.mjs) | [Generator](../src/tests/rust/field-models.sh) |
| [field-extractors](tests/field-extractors.csv) | 27 × 6/66/69 | The material-point extractors of ChFEModelDeformation (F, C, B, E, e, S, σ), ChFEModelThermal (heat flux) and ChFEModelThermoDeformation (all eight; its two stress extractors return nothing) at every point of a tetrahedron and a hexahedron, read through get_data_per_matpoint_aux after IntLoadResidual_F | [Rust](tests/field_extractors.rs) · [Wasm](tests/field_extractors.mjs) | [Generator](../src/tests/rust/field-extractors.sh) |
| [field-scalar-link](tests/field-scalar-link.csv) | 12 × 34 | ChLinkField and ChLinkFieldField on a ChFieldTemperature and a ChFieldScalar, each alone and mixed, with a ramp offset at time 0.7: GetConstraintViolation, IntLoadConstraint_C with and without clamping, IntLoadConstraint_Ct, the right-hand side after ConstraintsBiReset, ConstraintsBiLoad_C and ConstraintsBiLoad_Ct, both frames, the empty archive methods, and the reaction on the first node; with a sine offset the exchange with the solver: IntLoadResidual_CqL before and after LoadConstraintJacobians and with a fixed node, IntToDescriptor, IntFromDescriptor, ConstraintsFetch_react, all reactions and the Clone without a node | [Rust](tests/field_scalar_link.rs) · [Wasm](tests/field_scalar_link.mjs) | [Generator](../src/tests/rust/field-scalar-link.sh) |
| [field-generic-model](tests/field-generic-model.csv) | 76 × 3/4/10/12/16/17/19/20/26/28/29/35/36/41/53/56/58/59/60/62/64/65/68/70/71/76/107/113/115/125/137/144/147/166/170/588/607/700/709/730/794/1044 | Models derived from ChFEModelIntegrating (temperature and displacement on a hexahedron, displacement on two, temperature on two of quadrature order 3 and 1) and ChFEModelGeneric (vector field on a tetrahedron, scalar and temperature on two) with states at the material points, free and fixed: Setup offsets, the IntState exchange, increments, IntLoadResidual_F and _Mv, the lumped mass per element and model, LoadKRMMatrices with ChElementDataKRM and ChElementDataNONE, the descriptor exchange and the DataPerElement sizes | [Rust](tests/field_generic_model.rs) · [Wasm](tests/field_generic_model.mjs) | [Generator](../src/tests/rust/field-generic-model.sh) |
| [field-moving-frame](tests/field-moving-frame.csv) | 39 × 42 | ChLinkFieldFrame (#548) with an offset spinning body, a fixed control and coupled thermoelasticity over twelve implicit Euler steps. Newton iteration counts match exactly. Absolute bounds are 1e-10 for SI kinematics and attachment error, 1e-9 K for temperature, 1e-7 N for reactions and 1e-7 N m for moments. | [Rust](tests/field_moving_frame.rs) · [Wasm](tests/field_moving_frame.mjs) | [Generator](../src/tests/rust/field-moving-frame.sh) |
| [field-frame-link](tests/field-frame-link.csv) | 10 × 8/19/28/37/42 | ChLinkFieldFrame joining a node of a ChFieldDisplacement3D to a ChBody, attached at the node and at a given point: the counts, the attachment after Initialize, GetConstraintViolation and the frames after moving node and body, IntLoadResidual_CqL after LoadConstraintJacobians, IntLoadConstraint_C with and without clamping, the reactions, the descriptor exchange and right-hand sides, ConstraintsFetch_react, the four attachment setters, Clone and the copy constructor, GetConstrainedBodyFrame, the time after Update and the empty archive methods | [Rust](tests/field_frame_link.rs) · [Wasm](tests/field_frame_link.mjs) | [Generator](../src/tests/rust/field-frame-link.sh) |
| [field-materials](tests/field-materials.csv) | 179 × 8/13/143 | ChMaterial3DStress laws: St Venant, Neo-Hookean and Ogden stress and tangents, the forward-difference tangent of ChMaterial3DHyperelastic, linear and Newtonian viscous stress and damping tangents, and parallel sums, at the identity, a rotation, uniaxial, volumetric, general and inverted-shear deformations with zero and nonzero velocity gradients; elastic moduli, the compiled P-wave modulus and density, and the Ogden equivalent of Neo-Hookean | [Rust](tests/field_materials.rs) · [Wasm](tests/field_materials.mjs) | [Generator](../src/tests/rust/field-materials.sh) |
| [field-thermoelastic](tests/field-thermoelastic.csv) | 64 × 76 | Transient heat and finite-strain expansion on two adjoining tetrahedra | [Rust](tests/field_thermoelastic.rs) · [Wasm](tests/field_thermoelastic.mjs) | [Generator](../src/tests/rust/field-thermoelastic.sh) |
| [lidar-occlusion](tests/lidar-occlusion.csv) | 252 × 10 | Moving surfaces, clipping and labels from the host renderer on 252 rays | [Rust](tests/lidar_occlusion.rs) · [Wasm](tests/lidar_occlusion.mjs) | [Generator](../src/tests/rust/lidar-occlusion.sh) |
| [optix-sensors](tests/optix-sensors.csv) | 15418 × 2/3/4/5/9/11/27/29 | The OptiX shaders of the lidar, the radar, the depth, normal and segmentation cameras in three scenes, compiled for the host | [Rust](tests/optix_sensors.rs) · [GPU](gpu/tests/rays.rs) · [Wasm](tests/ray_sensors.mjs) | [Generator](../src/tests/rust/optix-sensors.sh) |
| [ray-cylinder](tests/ray-cylinder.csv) | 161 × 3/17 | cylinder.cu on 160 single rays from outside and inside to cylinders higher and lower than their radius: range, texture coordinates and tangent; and the wavelengths of phys_cam_ops.cu | [Rust](tests/ray_cylinder.rs) · [Wasm](tests/ray_cylinder.mjs) | [Generator](../src/tests/rust/ray-cylinder.sh) |
| [optix-camera](tests/optix-camera.csv) | 10049 × 2/3/4/10/11/12/14/15/16/27/31/32/39/43/51/63/67/83/99/115/131/147/339 | The OptiX programs of the color camera and the physics-based camera in nine scenes: both integrators, six light types, textures, transparency, fog and the Hapke reflectance, compiled for the host | [Rust](tests/optix_camera.rs) · [GPU](gpu/tests/camera.rs) · [Wasm](tests/ray_camera.mjs) | [Generator](../src/tests/rust/optix-camera.sh) |
| [optix-epsilon](tests/optix-epsilon.csv) | 936 × 2/3/4/10/11/12/14/15/16/27/31/32 | Two images of the OptiX color camera with a scene epsilon of 2.5 m (SetSceneEpsilon) | [Rust](tests/optix_camera.rs) · [Wasm](tests/ray_camera.mjs) | [Generator](../src/tests/rust/optix-camera.sh) |
| [optix-integrators](tests/optix-integrators.csv) | 2478 × 2/3/4/10/11/12/15/16/27/31/32 | The OptiX programs of the color camera and the physics-based camera with VOLUMETRIC, TRANSIENT, TIMEGATED and MITRANSIENT, which camera_shader.cuh does not dispatch, in two scenes compiled for the host | [Rust](tests/optix_camera.rs) · [Wasm](tests/ray_camera.mjs) | [Generator](../src/tests/rust/optix-camera.sh) |
| [gps-utils](tests/gps-utils.csv) | 216 × 10 | The six ChGPSUtils conversions on six references (equator, poles, both sides of the antimeridian): metric points for the Cartesian and ENU inputs, GPS points near each reference and across the antimeridian for GPS2Cartesian and GPS2ENU. Every row replays under compiled_quirks (raw longitude difference, one wrap) to 4.6e-16 relative; by default the 10 crossing rows match after the whole turns of longitude between the raw and the short difference | [Rust](tests/gps_utils.rs) · [Wasm](tests/gps_utils.mjs) | [Generator](../src/tests/rust/gps-utils.sh) |
| [sensor-image-ops](tests/sensor-image-ops.csv) | 295 × 7/8/9/10/12/14/15/16/18/19/20/21/22/30/35/36/38/41/54/63/64/66/67/68/70/99/100/102/146/195/196/198 | The conversions of ChFilterImageOps on eight images, compiled without OptiX and as CUDA kernels with half floats: RGBA8, RGBA16, RGBD to color and gray, depth, normal, resize and decimation, and the image that ChFilterVisualize shows for nine buffer kinds | [Rust](tests/sensor_image_ops.rs) · [Wasm](tests/sensor_image_ops.mjs) | [Generator](../src/tests/rust/sensor-image-ops.sh) |
| [sensor-cuda](tests/sensor-cuda.csv) | 222 × 14/16/18/26/30/32/34/40/42/46/50/58/62/64/70/74/82/90/98/100/106/110/120/122/138/154/190/202/218/226/250/270/274/280/298/370/442/514/586/634/658/730/874/1738/2410/3610/4810/5770/9610 | The CUDA filters of the lidar, the radar and the camera, whole .cu files compiled for the host: grayscale, clip, the four reductions, single and dual point clouds, radar points, lidar and camera noise, tensors, blur, averages and exposure | [Rust](tests/sensor_cuda.rs) · [Wasm](tests/sensor_cuda.mjs) | [Generator](../src/tests/rust/sensor-cuda.sh) |
| [sensor-json](tests/sensor-json.csv) | 84 × 3/5/7/8/9/11/12/18/20 | The JSON readers of the GPS, accelerometer, gyroscope and magnetometer with single precision noise parameters, typed readers and rejected templates, noise models and filters; the camera, lidar and radar readers on the files of data/sensor/json and six more, and CreateFilterJSON for all 25 filters, compiled against recording classes; the lens key and DUAL_RETURN branches under compiled_quirks | [Rust](tests/sensor_json.rs) · [Wasm](tests/sensor_json.mjs) | [Generator](../src/tests/rust/sensor-json.sh) |
| [radar-process](tests/radar-process.csv) | 18932 × 4/5/6/7/8/9/10/11 | ChFilterRadarProcess::Apply on seven scans: bins by body, std::shuffle sampling of bins above 10,000 returns on both libstdc++ paths, DBSCAN in the member order of Dbscan.cpp and Kdtree.cpp, f32 cluster sums; DBSCAN::Run at epsilon boundaries, empty input and zero minimum; a neighbour at exactly epsilon behind a splitting plane, which the compiled tree drops (compiled_quirks) and the inclusive default keeps; the compiled std::shuffle of 16 lengths | [Rust](tests/radar_process.rs) · [Wasm](tests/radar_process.mjs) | [Generator](../src/tests/rust/radar-process.sh) |
| [sensor-save](tests/sensor-save.csv) | 9 × 4 | PNG images of three pixel formats with stb filters and deflate, matches near the 32 KiB window, RGBA16 and depth dumps and the point cloud and radar CSV files of the save filters, byte for byte | [Rust](tests/sensor_save.rs) · [Wasm](tests/sensor_save.mjs) | [Generator](../src/tests/rust/sensor-save.sh) |
| [sensor-save-paths](tests/sensor-save-paths.csv) | 11 × 6 | The files of three frames of ChFilterSave and ChFilterSavePtCloud for directories, prefixes and a ChangeDataPath after the first frame | [Rust](tests/sensor_save.rs) · [Wasm](tests/sensor_save.mjs) | [Generator](../src/tests/rust/sensor-save.sh) |
| [sensor-image-compare](tests/sensor-image-compare.csv) | 70 × 4/24/28/30/31/39/40/41/42/43/52/54/61/68/73/75/76/77/82/86/90/91/256 | CompareRGBA8, PrintImageCompareResult and MakeAbsDiffRGBA8 of ChSensorImageCompare.h: offsets, an equal pair, full-scale and alpha differences, four gains, sizes that disagree and a zero width | [Rust](tests/sensor_image_compare.rs) · [Wasm](tests/sensor_image_compare.mjs) | [Generator](../src/tests/rust/sensor-image-compare.sh) |
| [sensor-formulas](tests/sensor-formulas.csv) | 72 × 33/34/50/63/130/134/193/194/197/202/274/754/772/780 | The lidar reduction, point noise, camera noise and grayscale filters, once with the CUDA kernel and once with the code for the other back-ends, the five filters of the physics-based camera, and the exposure correction of the camera with and without a channel mean | [Rust](tests/sensor_formulas.rs) · [Wasm](tests/sensor_formulas.mjs) | [Generator](../src/tests/rust/sensor-formulas.sh) |
| [metal-despeckle](tests/metal-despeckle.csv) | 12 × 6/8/38/40/194/196/310/312/770/772 | denoiseMain, the despeckle pass of the Metal back-end of Chrono::Sensor, cut from ChMetalRTShaderMSL.h and compiled for the host against a stand-in for the MSL types: one pixel, one column, one row, a flat image, speckles on a smooth field and noise | [Rust](tests/metal_despeckle.rs) · [Wasm](tests/metal_despeckle.mjs) | [Generator](../src/tests/rust/metal-despeckle.sh) |
| [metal-lens](tests/metal-lens.csv) | 48 × 27 | The thin lens of the Metal back-end of Chrono::Sensor (SetDepthOfField): camRayDir and the lens block of computeMain, cut from ChMetalRTShaderMSL.h and compiled for the host over stand-in MSL types, for two camera bases, seven apertures with zero among them, nine focal distances and the random numbers of the shader | [Rust](tests/rays_lens.rs) · [Wasm](tests/rays_lens.mjs) | [Generator](../src/tests/rust/metal-lens.sh) |
| [metal-post](tests/metal-post.csv) | 18 × 5/13/20/28/107/110/115/118/122/130/146/154/326/334 | cameraPost of the Metal back-end of Chrono::Sensor, cut from ChMetalRTShaderMSL.h with its random numbers and compiled for the host: the exposure, the vignette, the gamma and the sensor noise of nine images, each setting alone and all together, both halves of the seed, a vignette that leaves the corners black, one pixel and a gamma below its limit | [Rust](tests/metal_post.rs) · [Wasm](tests/metal_post.mjs) | [Generator](../src/tests/rust/metal-post.sh) |
| [camera-intrinsics](tests/camera-intrinsics.csv) | 115 × 14/15 | GetCameraIntrinsicMatrix of ChCameraSensor for the pinhole, FOV and radial lenses at six fields of view and five sizes, and of ChPhysCameraSensor with the field of view from its sensor width and focal length, compiled from the sensor sources | [Rust](tests/camera_intrinsics.rs) · [Wasm](tests/camera_intrinsics.mjs) | [Generator](../src/tests/rust/camera-intrinsics.sh) |
| [phys-camera](tests/phys-camera.csv) | 39 × 2/48/770/771 | ChPhysCameraSensor.cpp compiled against recording filters with the kernels of phys_cam_ops.cu and image_ops.cu: the parameters each filter holds, field of view, collection window and lag, the image before the last filter and the RGBA16 image of 12 filter chains, and the throw of an invalid response curve | [Rust](tests/phys_camera.rs) · [Wasm](tests/phys_camera.mjs) | [Generator](../src/tests/rust/phys-camera.sh) |
| [sensor-dynamics](tests/sensor-dynamics.csv) | 4912 × 3/8/11/23 | ChDynamicsManager with GPS, accelerometer, gyroscope, magnetometer and tachometer sensors, collection windows, lags and late construction, and the four noise models with reseeded C++ generators. All 3,956 buffer comparisons use sample-time metadata, mounted IMU frames and a geographic dipole finite at both poles. Historical behavior at 47d2a9b0d1 remains available with `compiled_quirks` | [Rust](tests/sensor_dynamics.rs) · [Wasm](tests/sensor_dynamics.mjs) | [Generator](../src/tests/rust/sensor-dynamics.sh) |
| [fsi-sph-render](tests/fsi-sph-render.csv) | 193 × 5/11/27/51/54/57 | The sprite instances of fsi_sph_render.cu for SPH markers (hash jitter, render spacing, several templates) and EstimateFsiSphRenderCount of ChOptixEngine (counts above 2^32 and 2^64, NaN spacings; the documented default saturates an infinite estimate, `compiled_quirks` gives the C++ 1), compiled for the host with float | [Rust](tests/fsi_sph_render.rs) · [Wasm](tests/fsi_sph_render.mjs) | [Generator](../src/tests/rust/fsi-sph-render.sh) |
| [sensor-graph](tests/sensor-graph.csv) | 11628 × 4/5 | ChFilter::Initialize of every filter class of the OptiX build on the twelve sensor classes and nineteen input buffers, compiled for the host: the output buffer or the error of an invalid graph | [Rust](tests/sensor_graph.rs) · [Wasm](tests/sensor_graph.mjs) | [Generator](../src/tests/rust/sensor-graph.sh) |
| [sensor-access](tests/sensor-access.csv) | 1188 × 3/5/10/13 | ChFilterAccess of the eleven buffer types of the ray-traced sensors (OptiX build): launches, lags, collection windows, a full queue, a later SetLag, and the size, stamp, elements and lost metadata of each GetBuffer, compiled with sensor-graph.sh | [Rust](tests/sensor_access.rs) · [Wasm](tests/sensor_access.mjs) | [Generator](../src/tests/rust/sensor-graph.sh) |
| [sensor-settings](tests/sensor-settings.csv) | 100 × 12/19/20/21/38/68 | The constructors, setters and getters of the camera, physics-based, depth, normal, segmentation, lidar and radar sensors of the OptiX build and of ChVulkanCameraSensor: launch size, rate, lag, collection window, filter list and every setting, with the inverse coefficients of 60 random radial lenses, compiled with sensor-graph.sh | [Rust](tests/sensor_settings.rs) · [Wasm](tests/sensor_settings.mjs) | [Generator](../src/tests/rust/sensor-graph.sh) |
| [sensor-names](tests/sensor-names.csv) | 30 × 3 | The five enum name functions of ChSensorUtils for every value and two past the last, compiled with sensor-graph.sh | [Rust](tests/sensor_graph.rs) · [Wasm](tests/sensor_graph.mjs) | [Generator](../src/tests/rust/sensor-graph.sh) |
| [sensor-defaults](tests/sensor-defaults.csv) | 51 × 2 | The names that the constructors of the 51 filter classes give without a name argument, compiled with sensor-graph.sh | [Rust](tests/sensor_graph.rs) · [Wasm](tests/sensor_graph.mjs) | [Generator](../src/tests/rust/sensor-graph.sh) |
| [sensor-scene](tests/sensor-scene.csv) | 27 × 2/4/6/17/78/153 | The fog scattering of ChOptixScene and ChMetalRTScene from a distance, the sprite list, the device buffers of UpdateDeformableMeshes with and without normals, and the mass, the inertia and the box of ChNVDBVolume | [Rust](tests/sensor_scene.rs) · [Wasm](tests/sensor_scene.mjs) | [Generator](../src/tests/rust/sensor-scene.sh) |
| [sensor-window](tests/sensor-window.csv) | 219 × 3/9/12/16/20 | The point cloud windows of the lidar, the radar and the radar clusters: window size, projection times model view, and the vertex and color of each point of 21 windows, from the compiled Apply on a stand-in of the OpenGL calls | [Rust](tests/sensor_window.rs) · [Wasm](tests/sensor_window.mjs) | [Generator](../src/tests/rust/sensor-graph.sh) |
| [sensor-kdtree](tests/sensor-kdtree.csv) | 543 × 4/5/6/7/8/9/10/11/13/14/15/16/17/18/19/21/22/24/25/26/29/31/32/33/34/35/44/45/49/65/73 | The k-d tree of Kdtree.cpp: inserts, bounding box, range queries in list order, nearest points with ties, the result cursor and clear | [Rust](tests/sensor_kdtree.rs) · [Wasm](tests/sensor_kdtree.mjs) | [Generator](../src/tests/rust/sensor-kdtree.sh) |
| [sensor-manager](tests/sensor-manager.csv) | 237 × 4/5/6/7/9/10/11 | ChSensorManager: RNG stream keys, filter lists and stream indices, deterministic seeds, manager slots, setters, engine groups of the OptiX AddSensor branch, the launch schedule of ChOptixEngine::UpdateSensors and the dynamic sensors through Update | [Rust](tests/sensor_manager.rs) · [Wasm](tests/sensor_manager.mjs) | [Generator](../src/tests/rust/sensor-manager.sh) |
| [modal-slew](tests/modal-slew.csv) | 2501 × 6 | Full-order 40-element beam during motor spin-up and steady rotation | [Rust](tests/modal_slew.rs) · [Wasm](tests/modal_slew.mjs) | [Generator](../src/tests/rust/modal-slew.sh) |
| [modal-rigid](tests/modal-rigid.csv) | 13 × 225/264/286/314/375/472/626/1014/1116/1148/1212/1398/3764 | Scaled modal problems, shifted constrained solves and rigid-body modes of free, supported, tied, massless and redundantly constrained systems | [Rust](tests/modal_rigid.rs) · [Wasm](tests/modal_rigid.mjs) | [Generator](../src/tests/rust/modal-rigid.sh) |
| [modal-krylov](tests/modal-krylov.csv) | 17 × 213/287/305/336/340/363/390/483/675/876/1242/1274/1287/1592/1891/5882 | Undamped modes by Krylov-Schur: free, clamped, tied, pinned, massless, redundantly constrained, repeated and 150-coordinate systems with overlapping requests and rejected inaccurate modes | [Rust](tests/modal_krylov.rs) · [Wasm](tests/modal_krylov.mjs) | [Generator](../src/tests/rust/modal-krylov.sh) |
| [modal-lanczos](tests/modal-lanczos.csv) | 17 × 213/287/336/340/363/390/483/675/876/1242/1274/1287/1592/1891/5882 | Undamped modes by the Lanczos method for the systems of the Krylov-Schur row, with the rows that Chrono rejects | [Rust](tests/modal_lanczos.rs) · [Wasm](tests/modal_lanczos.mjs) | [Generator](../src/tests/rust/modal-lanczos.sh) |
| [modal-damped](tests/modal-damped.csv) | 16 × 345/371/397/409/436/471/525/615/693/1233/1305/1398/1469/1619/2506/5909 | Damped modes by Krylov-Schur: eigenvalues, natural and damped frequencies, damping ratios and the states [u; λu; μ] of free, clamped, tied, pinned, massless, spinning and 150-coordinate systems | [Rust](tests/modal_damped.rs) · [Wasm](tests/modal_damped.mjs) | [Generator](../src/tests/rust/modal-damped.sh) |
| [modal-generic](tests/modal-generic.csv) | 17 × 149/213/247/253/279/293/461/977/1601 | Generic problems A x = λ B x by Krylov-Schur and Lanczos: symmetric, constrained, massless, gyroscopic and damped state-space pencils, complex shifts, modes beyond the rank of B, no modes and unsorted results | [Rust](tests/modal_generic.rs) · [Wasm](tests/modal_generic.mjs) | [Generator](../src/tests/rust/modal-generic.sh) |
| [modal-cms](tests/modal-cms.csv) | 40 × 1680/2058/2149/2357/2575/3041/3547/4583/5531/8311/9045/9153/9453/9479/9941/11027/12132/20024/22134 | `ChCmsAssembly` reductions (Craig-Bampton, Herting, static correction, the six damping models, plus eight native probes for empty and repeated factors, static modes, rotated constrained projection, load-dependent damping, retries after invalid damping and lumping) of a slewing-beam part (two boundary nodes), a free floating beam with an internal body and a Reissner shell (several boundary nodes), the static correction mode also with the Herting basis and with several boundary items, each with three reduced states: floating frame, local deformations, quadratic velocity terms, forces, tangent matrices and full state | [Rust](tests/modal_cms.rs) · [Wasm](tests/modal_cms.mjs) | [Generator](../src/tests/rust/modal-cms.sh) |
| [modal-cms-system](tests/modal-cms-system.csv) | 119 × 3/14/21/26/27/34/45/58/59/80/277/442/1642/1845/5805 | Item lists of `ChCmsAssembly` (counts after 12 list operations, the full matrices of `GetSubassemblyMatrices` from bodies, a beam mesh, links and a load container) and the reduced assembly stepped 40 times in a `ChSystemNSC` with a spinning boundary body, then its lumped mass (`IntLoadLumpedMass_Md`, both C++ prefills give 0.7620895969 including the incoming 0.5, with the historical estimate available via `compiled_quirks`) and `ForceToRest`; the internal reactions after each step (`IntStateScatterReactions`), `IntStateGetIncrement`, `SupportsCheckpoint`, `ComputeQuadraticVelocityJacobian` and the reduction with `SetModalSolver(ChSolverSparseLU)` | [Rust](tests/modal_cms_system.rs) · [Wasm](tests/modal_cms_system.mjs) | [Generator](../src/tests/rust/modal-cms-system.sh) |
| [modal-cms-links](tests/modal-cms-links.csv) | 103 × 24/26/27/31/32/58/61/80/442/1845 | The scene of modal-cms-system with active boundary links, a `ChLinkMotionImposed` from the spinning body to a fixed one and a `ChLinkMateGeneric` on the boundary node: 40 steps of the reduced assembly with initial violations above and below the recovery speed, the multipliers (`ChCmsAssembly::IntStateGatherReactions`) and the violations after each step | [Rust](tests/modal_cms_system.rs) · [Wasm](tests/modal_cms_system.mjs) | [Generator](../src/tests/rust/modal-cms-system.sh) |
| [nurbs-elevate](tests/nurbs-elevate.csv) | 45 × 11 | Curve position and derivatives before and after degree elevation or redundant knot removal | [Rust](tests/nurbs_elevate.rs) · [Wasm](tests/nurbs_elevate.mjs) | [Generator](../src/tests/rust/nurbs-elevate.sh) |
| [slider-assembly-step](tests/slider-assembly-step.csv) | 764 × 63 | Stepwise Jacobian reuse, factorization and solve counts for both slider formulations | [Rust](tests/slider_assembly.rs) · [Wasm](tests/slider_assembly.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [solver-schur-mass](tests/solver-schur-mass.csv) | 12 × 26/27/35 | [#584](https://github.com/danielsimonjr/chrono-rs/issues/584) and [#585](https://github.com/danielsimonjr/chrono-rs/issues/585) apply mass factors 1.25 and 0.5 before Schur projection. Local and supplied inverses check the force response, compliance, diagonal and multiplier increments against C++. The unit-factor controls remain in solver-schur. | [Rust](tests/solver_schur.rs) · [Wasm](tests/solver_schur.mjs) | [Generator](../src/tests/rust/solver-schur.sh) |
| [solver-schur](tests/solver-schur.csv) | 6 × 25/26/34 | Scalar Schur systems with local and supplied inverse mass, diagonal, state increments and feasibility | [Rust](tests/solver_schur.rs) · [Wasm](tests/solver_schur.mjs) | [Generator](../src/tests/rust/solver-schur.sh) |
| [solver-dump](tests/solver-dump.csv) | 109 × 3/42/51/60/61/67/74/80/99/119/139/143/158/166/190/215/378/405/588/658/706/1010 | Bytes of the block, assembled and matrix-free diagnostic files at both index bases, and descriptor JSON | [Rust](tests/solver_descriptor.rs) · [Wasm](tests/solver_descriptor.mjs) | [Generator](../src/tests/rust/solver-descriptor.sh) |
| [cascade-body](tests/cascade-body.csv) | 389 × 4/7/8/9/10/16/23/24/25/28/32/36/44/46/52/58/60/85/87/92/379/383/386/387/391/392/395/399/404 | ChBodyEasyCascade by shape and by name, ChBodyEasyCascadeProfile with AddProfile, ClearProfiles and its exceptions, and FillTriangleMeshFromCascadeFace and FillObjFileFromCascade per face, from the C++ sources with OpenCASCADE; the row kinds are in the generator | [Rust](tests/cascade_body.rs) · [Wasm](tests/cascade_body.mjs) | [Generator](../src/tests/rust/cascade-body.sh) |
| [cascade-mesh](tests/cascade-mesh.csv) | 129 × 11 | ChCascadeMeshTools::FillTriangleMeshFromCascade at three ChCascadeTriangulate settings on every occurrence of assembly.stp and the robot, with BRepGProp area and volume; the Rust and Wasm meshes are closed and within area × deflection of the volume | [Rust](tests/cascade_mesh.rs) · [Wasm](tests/cascade_mesh.mjs) | [Generator](../src/tests/rust/cascade-mesh.sh) |
| [cascade-inertia](tests/cascade-inertia.csv) | 3 × 65 | STEP component and assembly inertia tensors and principal moments at the demo density | [Rust](tests/cascade_step.rs) · [Wasm](tests/cascade_step.mjs) | [Generator](../src/tests/rust/cascade-step.sh) |
| [cascade-tessellation](tests/cascade-tessellation.csv) | 11 × 10 | OpenCascade intersections with trimmed planar and curved faces | [Rust](tests/cascade_step.rs) · [Wasm](tests/cascade_step.mjs) | [Generator](../src/tests/rust/cascade-step.sh) |
| [hht-archive](tests/hht-archive.csv) | 48 × 31 | HHT parameters, inherited Newton settings and dynamics after reloading six C++ JSON records | [Rust](tests/hht_archive.rs) · [Wasm](tests/hht_archive.mjs) | [Generator](../src/tests/rust/hht-archive.sh) |
| [parser-cable](tests/parser-cable.csv) | 20 × 26 | ANCF cable topology, support constraints and vertical first-step response from the original YAML demo | [Rust](tests/parser_cable.rs) · [Wasm](tests/parser_cable.mjs) | [Generator](../src/tests/rust/parser-cable.sh) |
| [robot-torque](tests/robot-torque.csv) | 128 × 57 | Closed-loop torque drive of six hinges with a welded offset payload | [Rust](tests/robot_torque.rs) · [Wasm](tests/robot_torque.mjs) | [Generator](../src/tests/rust/robot-torque.sh) |
| [robot-industrial](tests/robot-industrial.csv) | 495 × 7/8/10/11/14/30/38/48 | Six-axis, SCARA and CAD robots on a system: motors with setpoints, encoder, disabled motors, SetBaseFrame, SetPoseTCP, attached body, wrapped angles | [Rust](tests/robot_industrial.rs) · [Wasm](tests/robot_industrial.mjs) | [Generator](../src/tests/rust/robot-industrial.sh) |
| [tdpf-rm3](tests/tdpf-rm3.csv) | 186 × 20 | Heave, relative stroke, bearing load, cross-radiation and power take-off forces in regular waves | [Rust](tests/tdpf_rm3.rs) · [Wasm](tests/tdpf_rm3.mjs) | [Generator](../src/tests/rust/tdpf-rm3.sh) |
| [profile](tests/profile.csv) | 34 × 7 | Profile hierarchy, recursion, integer clock inputs and accumulated single-precision timing | [Rust](tests/profile.rs) · [Wasm](tests/profile.mjs) | [Generator](../src/tests/rust/profile.sh) |
| [asset-tree](tests/asset-tree.csv) | 90 × 24 | Nested placements, UV and normal indices and texture references for three visual owners | [Rust](tests/asset_tree.rs) · [Wasm](tests/asset_tree.mjs) | [Generator](../src/tests/rust/asset-tree.sh) |
| [blender-maps](tests/blender-maps.csv) | 4 × 26 | Indexed and per-vertex UVs, portable image paths and animated material settings in a shared Blender scene | [Rust](tests/blender_maps.rs) · [Wasm](tests/blender_maps.mjs) | [Generator](../src/tests/rust/blender-maps.sh) |
| [peri-fragments](tests/peri-fragments.csv) | 195 × 17/26/29/47 | Bond failure, floor rebound and detached fragment impacts in three configurations | [Rust](tests/peri_fragments.rs) · [Wasm](tests/peri_fragments.mjs) | [Generator](../src/tests/rust/peri-fragments.sh) |
| [peri-cloud](tests/peri-cloud.csv) | 72 × 57/84/147/219 | The node mass of ChPeridynamics::Fill (the total mass argument over the sample count) in a turned frame and of the layered FillBox (the box mass from the initial density over the node count, full on shared half-volume nodes), a bond-based and a spring material in one ChPeridynamics, and ChPeridynamics::ForceToRest in the middle of each run | [Rust](tests/peri_cloud.rs) · [Wasm](tests/peri_cloud.mjs) | [Generator](../src/tests/rust/peri-cloud.sh) |
| [peri-composite](tests/peri-composite.csv) | 204 × 30/39/48/54/150 | Two ChMatterPeriBB matters in one ChPeridynamics for 50 steps: one fragment per matter, the first breaking and the second intact, colliding across the matters; the layered FillBox with shared middle nodes, in which only the weaker matter fractures; the fragments with the compiled contact across an intact bond; and two matters filled with horizons of 0.375 and 0.775 m | [Rust](tests/peri_composite.rs) · [Wasm](tests/peri_composite.mjs) | [Generator](../src/tests/rust/peri-composite.sh) |
| [peri-container](tests/peri-container.csv) | 2175 × 11 | The counts of ChPeridynamics (nodes, coordinates, constraints, proximities) and of its matter at nine times with ChMatterPeriBB, ChMatterPeriBBimplicit, ChMatterPeriLiquid, ChMatterPeriLinearElastic and ChMatterPeriSprings, the bond list and the motion of every node, and ChMatterPeri::RemoveNode before the bonds exist and in the middle of four runs, one with broken bonds, where the compiled class leaves the bonds of the node | [Rust](tests/peri_container.rs) · [Wasm](tests/peri_container.mjs) | [Generator](../src/tests/rust/peri-container.sh) |
| [peri-horizons](tests/peri-horizons.csv) | 42 × 51/78/90 | Nodes of horizons 0.6 and 1.2 m in one ChMatterPeriLinearElastic, in both allocation orders: the bond list, which follows the horizon of the lower-address node and the per-axis broadphase boxes (`HorizonRule::Compiled`), and 20 steps of each run | [Rust](tests/peri_horizons.rs) · [Wasm](tests/peri_horizons.mjs) | [Generator](../src/tests/rust/peri-horizons.sh) |
| [peri-horizons-radius](tests/peri-horizons-radius.csv) | 42 × 57/97/121 | The scene of peri-horizons with collision radii above half the horizon (0.4 and 0.7 m) and a sixth node: the broadphase box of a node has the half size max(radius, horizon/2), so a mixed pair at 0.95 m along x bonds when its large-horizon node has the lower address and one at 1.15 m along y never; the bond list and 20 steps of each run | [Rust](tests/peri_horizons_radius.rs) · [Wasm](tests/peri_horizons_radius.mjs) | [Generator](../src/tests/rust/peri-horizons-radius.sh) |
| [peri-implicit](tests/peri-implicit.csv) | 87 × 78/90/152/154/176/178 | ChMatterPeriBBimplicit with Euler implicit linearized and PSOR: alone without damping, with bonds that fracture and then only push for 25 steps; an implicit layer beside an explicit ChMatterPeriBB layer in the layered FillBox, fracturing; and linear elastic, implicit and breakable spring layers, up to the step in which implicit bonds break | [Rust](tests/peri_implicit.rs) · [Wasm](tests/peri_implicit.mjs) | [Generator](../src/tests/rust/peri-implicit.sh) |
| [peri-implicit-break](tests/peri-implicit-break.csv) | 3 × 16 | The step in which a ChMatterPeriBBimplicit bond breaks beside a stiff ChMatterPeriSprings: the compiled C++ keeps the push-only row of the broken bond until the next Setup (`compiled_quirks`); by default the broken bond transmits no force | [Rust](tests/peri_implicit_break.rs) · [Wasm](tests/peri_implicit_break.mjs) | [Generator](../src/tests/rust/peri-implicit-break.sh) |
| [peri-kinds](tests/peri-kinds.csv) | 198 × 24/27/150/151/174/175/318/370 | Matters of different kinds in one ChPeridynamics: ChMatterPeriLinearElastic with ChMatterPeriBB in the layered FillBox; ChMatterPeriSprings with ChMatterPeriSpringsBreakable; a breakable spring that breaks and zeroes the force the plain springs put on its node; a ChMatterPeriLiquid box beside a bond-based box; and three layers of bond-based, linear elastic and spring matters. Nodes are renumbered by the rank of their C++ address, which orders the endpoints of each bond | [Rust](tests/peri_kinds.rs) · [Wasm](tests/peri_kinds.mjs) | [Generator](../src/tests/rust/peri-kinds.sh) |
| [peri-surfaces](tests/peri-surfaces.csv) | 153 × 28/37/40/46/49/52/61/70 | One ChContactMaterialNSC per ChMatterPeriBB matter in one ChPeridynamics for 50 steps with Bullet contact and PSOR: sliding and sticking pairs of two matters, a node shared by two matters that takes the surface of the first one, a node of no matter that never collides, compliant and damped surfaces, and pairs of three matters; per-node collision radii and envelopes max(0, h/2 - r) | [Rust](tests/peri_surfaces.rs) · [Wasm](tests/peri_surfaces.mjs) | [Generator](../src/tests/rust/peri-surfaces.sh) |
| [peri-forces](tests/peri-forces.csv) | 11758 × 10 | The force on every node, the motion and the state of every bond of ChMatterPeriBB, ChMatterPeriBBimplicit, ChMatterPeriSprings, ChMatterPeriSpringsBreakable, ChMatterPeriLinearElastic and ChMatterPeriLiquid over 24 steps with fracture, on 18 nodes of different volume and mass; the Rust test also restarts from the reference state of every step | [Rust](tests/peri_forces.rs) · [Wasm](tests/peri_forces.mjs) | [Generator](../src/tests/rust/peri-forces.sh) |
| [peri-defaults](tests/peri-defaults.csv) | 68 × 9 | Constructor values of ChNodePeri and the six matter classes, SetYoungModulus, SetYoungModulusPoisson, SetYoungModulusShearModulus, VolumeCorrection, InfluenceFunction and IsRequiringCollision | [Rust](tests/peri_defaults.rs) · [Wasm](tests/peri_defaults.mjs) | [Generator](../src/tests/rust/peri-defaults.sh) |
| [peri-visuals](tests/peri-visuals.csv) | 4328 × 21 | The ChGlyphs classes of ChMatterPeriBB, ChMatterPeriBBimplicit, ChMatterPeriLinearElastic, ChMatterPeriLiquid and ChMatterPeriSpringsBreakable with every attached property and draw flag, the ChNodePeri flags and the force density of each bond through fracture and breaks | [Rust](tests/peri_visuals.rs) · [Wasm](tests/peri_visuals.mjs) | [Generator](../src/tests/rust/peri-visuals.sh) |
| [sph-kernels](tests/sph-kernels.csv) | 1593 × 4/5/7/8/9/11/14/18 | The four SPH kernels and gradients, Tait and isothermal states, FerrariCi, periodic distance, grid hashing and rotation from the real SphGeneral.cuh on the host | [Rust](tests/sph_kernels.rs) · [Wasm](tests/sph_kernels.mjs) | [Generator](../src/tests/rust/sph-kernels.sh) |
| [sph-crm](tests/sph-crm.csv) | 2748 × 6/7/8/11/17/18/22/33/34 | Granular SPH rates and stress update on four configurations (mu(I) and Cam-Clay, three viscosity laws, four kernels), 640 stand-alone return-mapping cases and the rheology helpers, from the upstream CrmCalcRHS_D, TauEulerStep and SphGeneral.cuh on the host | [Rust](tests/sph_crm.rs) · [Wasm](tests/sph_crm.mjs) | [Generator](../src/tests/rust/sph-crm.sh) |
| [sph-grid](tests/sph-grid.csv) | 4796 × 4/5/8/12/13/14/15/16/17/18/19/20/21/22/23/24/25/26/27/28/29/30/31/32/33/34/35/36/37/38/39/40/41/42 | Neighbor search of SphCollisionSystem.cu: active list, cell hashes, the stable sort by cell, cell ranges and the neighbor lists on a closed box with walls, a solid, inactive markers and a marker outside the grid, and on a periodic axis | [Rust](tests/sph_grid.rs) · [Wasm](tests/sph_grid.mjs) | [Generator](../src/tests/rust/sph-grid.sh) |
| [sph-boundary](tests/sph-boundary.csv) | 2307 × 5/8/12/16/22 | Adami and Holmes boundary extrapolation for fluid and granular markers, with the kernel support sums, on three configurations with walls, moving solids and a periodic axis, from the upstream kernels of SphForceWCSPH.cu on the host | [Rust](tests/sph_boundary.rs) · [Wasm](tests/sph_boundary.mjs) | [Generator](../src/tests/rust/sph-boundary.sh) |
| [sph-cfd](tests/sph-cfd.csv) | 1934 × 11/13/22/27 | Fluid SPH rates on six configurations (four kernels, laminar and artificial viscosity, delta-SPH, a periodic axis, every combination of the consistency flags, ghost markers) and the correction matrices G and L with singular systems and a flat sheet, from the upstream CfdCalcRHS_D, CfdCalcDvDt_D, calc_G/A/L_Matrix and inv6xdelta_mn on the host | [Rust](tests/sph_cfd.rs) · [Wasm](tests/sph_cfd.mjs) | [Generator](../src/tests/rust/sph-cfd.sh) |
| [sph-shifting](tests/sph-shifting.csv) | 2399 × 5/6/14/22 | PPST, XSPH, PPST_XSPH, DIFFUSION and DIFFUSION_XSPH shifting velocities and the Shepard density re-initialisation on five configurations (four kernels, a periodic axis, limited and unlimited PPST shifts), from the upstream Calc_Shifting_D and calcRho_kernel on the host; the sums of ReCalcDensityD_F1 on a cell grid | [Rust](tests/sph_shifting.rs) · [Wasm](tests/sph_shifting.mjs) | [Generator](../src/tests/rust/sph-shifting.sh) |
| [sph-dynamics](tests/sph-dynamics.csv) | 1449 × 7/8/10/11/15/21/30 | Active domains, Euler and midpoint fluid steps, the inlet and the periodic boundaries on three configurations (Tait with and without base pressure, isothermal, periodic axes, before and after the free-flow time, three inlet positions), from the upstream kernels of SphFluidDynamics.cu on the host | [Rust](tests/sph_dynamics.rs) · [Wasm](tests/sph_dynamics.mjs) | [Generator](../src/tests/rust/sph-dynamics.sh) |
| [sph-fea-markers](tests/sph-fea-markers.csv) | 19662 × 4/5/6/7/8/9/10/16 | The FEA-marker kernels of SphBceManager.cu compiled on the host: CalcNodeDir1D_D and CalcNodeDir2D_D with CombineNodeDirections, UpdateSegmentNormals1D_D (with the get_orthogonal_axes fallback), UpdateMeshMarker1DState_D and UpdateMeshMarker2DState_D with their Unsorted twins, CalcFeaMesh1DBceAcceleration_D and CalcFeaMesh2DBceAcceleration_D, SetMeshForceMap and CalcMeshForces_D (its 256-thread shared-memory tree on host threads with a barrier), for a bent cable with the node directions NONE, AVERAGE and EXACT, a shell fan and two shell triangles with 600 markers each, three steps each, explicit and implicit forces; bit for bit | [Rust](tests/sph_fea_markers.rs) · [Wasm](tests/sph_fea_markers.mjs) | [Generator](../src/tests/rust/sph-fea-markers.sh) |
| [sph-parts](tests/sph-parts.csv) | 13635 × 5/7/8/9/10/12/13/15/16/24/26/27/29/30/35/43 | Single functions of the SPH solver, each called on its own: the kernels of the implicit step (densities, operators, correction tensors G, A and L, non-Newtonian viscosity, UpdateDensity, Initialize_Variables, a relaxed Jacobi sweep, the reductions and functors) on three scenes of 55 markers with singular neighborhoods, ghost, wall and body markers and a periodic axis; the operators for each gradient_type and laplacian_type and in the corrected form; GradientOperator, LaplacianOperator and CrmCalcDvDt_D of random pairs; CubicSolve and CubicEigen; modifyPressure; reorderDataD, CopySortedToOriginalISPH_D for all marker groups and calIndexOfIndex; BCE_Vel_Acc for walls, bodies and FEA meshes. To 4.8e-15 in Rust and Wasm | [Rust](tests/sph_parts.rs) · [Wasm](tests/sph_parts.mjs) | [Generator](../src/tests/rust/sph-parts.sh) |
| [sph-markers](tests/sph-markers.csv) | 634 × 3/4/5/6/7/8/9/13/15/20/25/39 | Marker types, reference arrays and small functions of the SPH module, cut out of the real sources over stand-in headers for thrust: GetMarkerType and GetMarkerCode, ConstructReferenceArray and SetCounters for five marker orders, the node directions of 1-D and 2-D meshes with their printed text, the functors of SphForce.cuh, clearRow, sgn, user_BC_U, conversions of SphUtilsTypeConvert.cuh, the four CopySortedToOriginal functions, GetPositions and GetVelocities by index, and AddSphParticle in fluid, mu(I) and Cam-Clay problems; largest error 0 in Rust and Wasm | [Rust](tests/sph_markers.rs) · [Wasm](tests/sph_markers.mjs) | [Generator](../src/tests/rust/sph-markers.sh) |
| [sph-bce](tests/sph-bce.csv) | 29363 × 5/6/9/11 | BCE marker clouds of the real ChFsiFluidSystemSPH generators: plates, box containers, boxes, spheres, cylinders, truncated cones and annuli (interior and exterior, polar and Cartesian, one to three layers), the points inside three closed meshes (one with a vertex merged by RepairDuplicateVertices), and the cable and shell markers of CreateFeaMesh1DBce and CreateFeaMesh2DBce with mixed ownership, both cross sections, three normal patterns and averaged node directions | [Rust](tests/sph_bce.rs) · [Wasm](tests/sph_bce.mjs) | [Generator](../src/tests/rust/sph-bce.sh) |
| [sph-problem](tests/sph-problem.csv) | 11836 × 3/5/8/10/11/12/13/15/31/32 | Particle and boundary-marker grids of the real ChFsiProblemCartesian and ChFsiProblemCylindrical: box and height-map Construct (uniform and variable depth, a reversed height range), AddBoxContainer on each side, filled and annular cylinders with every wall, ProcessBody with spheres, boxes and cylinders on rotated bodies, Initialize with its offsets, boxes and default or given computational domain, and Snap2Grid and Grid2Point on both grids | [Rust](tests/sph_problem.rs) · [Wasm](tests/sph_problem.mjs) | [Generator](../src/tests/rust/sph-problem.sh) |
| [sph-wavetank](tests/sph-wavetank.csv) | 28830 × 3/5/6/7/8/9/10/11/13/15/16/17/18/19/21/23/28/31/44/83/85/267/317/366/367/388/389/454/509/510/511/891/1427/2839/5593/7119/8012/31179/32322 | The wave tank of the real ChFsiProblemWavetank (piston and flap, bottom profile, periodic sides, end wall) with its real motors in a ChSystemNSC, ProcessBodyMesh on both grids with its NOT watertight errors, bodies with a cavity, heights of both predefined beaches, a body whose center of mass is off its reference frame, FEA surfaces of ProcessFeaMesh1D and ProcessFeaMesh2D, Construct from point files, the files of SaveInitialMarkers and the verbose text | [Rust](tests/sph_wavetank.rs) · [Wasm](tests/sph_wavetank.mjs) | [Generator](../src/tests/rust/sph-wavetank.sh) |
| [crm-terrain](tests/crm-terrain.csv) | 12554 × 7/11/20/32 | The moving patch of the real CRMTerrain (ConstructMovingPatch, Synchronize, UpdateAABBs) on the real ChFsiProblemCartesian, with the functors of SphParticleRelocator.cu: three patches, thirteen synchronizations (holds, up to three moves in a row, a zero shift, a buffer longer than the patch), particles moved into and out of the rear slab with a state to reset | [Rust](tests/crm_terrain.rs) · [Wasm](tests/crm_terrain.mjs) | [Generator](../src/tests/rust/sph-problem.sh) |
| [fsi-coupling](tests/fsi-coupling.csv) | 378 × 34 | ChFsiSystem::DoStepDynamics from the real ChFsiSystem.cpp, ChFsiInterface.cpp and ChFsiFluidSystem.cpp with two free bodies of a ChSystemNSC and a stub fluid: CONCURRENT and SEQUENTIAL schemes, sub-steps of both phases cut at the coupling step, coupling steps below 1e-6 of both step sizes and of one, a fluid step below the smallest step of AdvanceCFD, SetGravitationalAcceleration with a ChFunctionSine frame acceleration (ApplyFrameAcceleration), an MBDCallback with the multibody gravity as the base, and the compiled multibody sub-steps whose first sub-step keeps the previous gravity (case 8, replayed natively with a callback that reproduces it); each row ends with the gravity that the fluid last received (the stub is `fsi::SpringFluid`) | [Rust](tests/fsi_coupling.rs) · [Wasm](tests/fsi_coupling.mjs) | [Generator](../src/tests/rust/fsi-coupling.sh) |
| [fsi-interface](tests/fsi-interface.csv) | 629 × 4/5/6/7/8/10/13/15/16/18/24/34/59/104/169/174 | ChFsiInterface from the real ChFsiInterface.cpp, ChFsiSystem.cpp and ChFsiFluidSystem.cpp, with ExchangeSolidStates and ExchangeSolidForces cut out of ChFsiInterfaceSPH.cpp over host arrays: two bodies and an FEA mesh of nine point nodes with two ChContactSurfaceSegmentSet and one ChContactSurfaceMesh that name the nodes out of order; node numbers, StoreSolidStates for each NodeDirectionsMode and both interfaces, fourteen vectors of other sizes, ten coupled steps with a stub fluid for both interfaces and schemes, AddFeaMesh1D and AddFeaMesh2D of a ChMesh, the text of Initialize, and the texts and answers of ChFsiProblemSPH::AddFeaMesh, AddFeaSurface and IsFsiSolid | [Rust](tests/fsi_interface.rs) · [Wasm](tests/fsi_interface.mjs) | [Generator](../src/tests/rust/fsi-interface.sh) |
| [fsi-benchmark](tests/fsi-benchmark.csv) | 35 × 5/7/11 | ChFsiBenchmarkTest and ChFsiBenchmarkFixture from the real ChFsiBenchmark.h and ChFsiSystem.cpp with a stand-in of the Google benchmark state and a scripted clock: the timers of each step, their sums over each batch (with and without hot start) and the counters of Report | [Rust](tests/fsi_benchmark.rs) · [Wasm](tests/fsi_benchmark.mjs) | [Generator](../src/tests/rust/fsi-benchmark.sh) |
| [sph-fea-run](tests/sph-fea-run.csv) | 10803 × 7/8/9/10/11/12/14/15/17/21/32 | Steps of the SPH solver with FEA meshes, from the driver of sph-run: the real CreateFeaMesh1DBce, CreateFeaMesh2DBce and GetSegmentNormal give the markers of two cables and two shells, and the real kernels of SphBceManager.cu move them, accelerate them and gather their forces on the nodes (CalcNodeDir1D_D, UpdateSegmentNormals1D_D, UpdateMeshMarker1DState_D, UpdateMeshMarker2DState_D, CalcFeaMesh1DBceAcceleration_D, CalcFeaMesh2DBceAcceleration_D, SetMeshForceMap, CalcMeshForces_D); RK2 with averaged node directions, a held sphere and a plate of AddBCEBoundary, the implicit step with given directions, the active boxes of SetActiveDomainMesh1D and SetActiveDomainMesh2D, and a Cam-Clay block with the default box | [Rust](tests/sph_run.rs) · [Wasm](tests/sph_run.mjs) | [Generator](../src/tests/rust/sph-run.sh) |
| [sph-run](tests/sph-run.csv) | 67391 × 6/7/8/9/10/11/12/13/15/17/21/22/24/32 | Steps of the explicit SPH solver composed of the real kernels on the host (proximity search, Adami boundary, CfdCalcRHS_D and CrmCalcRHS_D, XSPH shifting, EulerStep_D with the density and stress steps, CopySortedToOriginal, the body load of CalcRigidForces_D) on scenes of the real ChFsiProblemCartesian, ProcessBody and CreatePointsSphereInterior: the sphere of data/yaml/fsi/sphere_drop held in a tank at three spacings with RK2, a granular block with mu(I) and RK2 and with Cam-Clay and Euler, the SYMPLECTIC scheme (MidpointStep_D after the RK2 half step) on a smaller sphere tank and the mu(I) block, the wheel with a proximity search at every fifth step only (num_proximity_search_steps: the steps between keep the sorted arrays and the neighbor lists), the IMPLICIT_SPH step (SphForceISPH::ForceSPH with the operators, Jacobi iterations, velocity correction and shifting of SphForceISPH.cu and SphGeneral.cu) on that tank with the default tolerance, an early tolerance stop and an iteration limit, with the means of its pressure system and sr_tau_I_mu_i_Original, a wheel rolling and sliding through the block with prescribed accelerations (UpdateBodyMarkerState_D, CalcRigidBceAcceleration_D), and a Cam-Clay block built as the moving patch of CRMTerrain under the wheel, moved twice by the real Synchronize with the relocator functors of SphParticleRelocator.cu, 20 steps each; the implicit step with the moving and rotating wheel (BCE_Vel_Acc), a fluid block periodic along x, y and z (SYMPLECTIC, its lowest layer crossing a side, density_reinit_steps 5) a tank periodic along x and y (density_reinit_steps 0) and that tank with a lateral flow whose particles leave through the maximum x and the minimum y side and re-enter at the opposite one, with the real ApplyPeriodicBoundary kernels (wrapping by the cMin and cMax of SetComputationalDomain), a held, turned sphere with the active box of SetActiveDomain and a free-flow duration (the real UpdateActivityD, TransformAABB and the proximity search over the extended activity: sleeping particles stay, those outside the extended box take no part), computeTimeStep after each step of three cases, a tank read from fluid files with use_variable_time_step whose steps take that size, the Holmes boundary (calcKernelSupport_D, CfdHolmesBC_D and CrmHolmesBC_D) with a held sphere and a moving wheel in the fluid, a granular block and a moving wheel in it, calcRho, and RK2 steps with the consistent gradient and Laplacian (calc_G_Matrix, calc_A_Matrix, calc_L_Matrix) | [Rust](tests/sph_run.rs) · [Wasm](tests/sph_run.mjs) | [Generator](../src/tests/rust/sph-run.sh) |
| [sph-splashsurf](tests/sph-splashsurf.csv) | 25 × 2/5/7/19/24/33/47/57/93/124/145/158 | Text of the real ChFsiSplashsurfSPH: the particle files of writeParticleFileJSON (stream format with rounding ties, a subnormal, extreme magnitudes and a signed zero, helper and ghost markers before the fluid) and the splashsurf command lines of WriteReconstructedSurface, byte for byte | [Rust](tests/sph_splashsurf.rs) · [Wasm](tests/sph_splashsurf.mjs) | [Generator](../src/tests/rust/sph-splashsurf.sh) |
| [sph-view](tests/sph-view.csv) | 1112 × 2/5/8/9/10/11/12/13/14/16/18/19/25/26/27/39/113/140/159/175/180/195/356 | The real ChSphVisualizationVSG.cpp over stand-in headers of VulkanSceneGraph and of the fluid system: nine scenes with 319 markers and 108 wire boxes, the colors of the callbacks, 200 colors of the shader fsiParticleColor.comp compiled as C++, and Settings with PrintInfo of six YAML blocks | [Rust](tests/sph_view.rs) · [Wasm](tests/sph_view.mjs) | [Generator](../src/tests/rust/sph-view.sh) |
| [sph-output](tests/sph-output.csv) | 505 × 1/2/3/4/5/6/7/8/9/10/11/12/13/14/16/17/19/20/21/23/24/29/30/35/37/42/44/45/49/51/94/96/100/106/119/153/160/161/164/208/247/256/312/316/381/418/419/457/488/499/512/559/619/625/626/700/716/793/876/880/902/924/1049/1135/1217/1268/1596/1801 | Data types, definitions, output files and marker getters of the SPH module: enumerators, operator<< and printStruct, the 96 files of SaveAllCFD and SaveAllCRM at every OutputLevel, writeParticleFileCSV, the lines of SaveAllSolid, and GetMarkerRange with the getters of FsiDataManager for each MarkerGroup, explicit and implicit, FindParticlesInBox in 72 boxes, the names of the physics problem and of the integration schemes; texts byte for byte, numbers equal | [Rust](tests/sph_output.rs) · [Wasm](tests/sph_output.mjs) | [Generator](../src/tests/rust/sph-output.sh) |
| [sph-logging](tests/sph-logging.csv) | 232 × 1/3/5/6/7/8/9/10/11/16/17/19/25/28/29/30/31/33/35/56/58/59/64/96/144/176/314/321/330/338/339/340/349/365/370/402/405/410/413/414/418/427/428/429/438/440/441/442/448/468/649/837 | CountLogger and QuantityLogger of the unchanged SphUtilsLogging.cuh, with PrintStats and PrintTimeSteps cut out of ChFsiFluidSystemSPH.cpp: counts, increments, set values, disabled and cleared loggers, statistics as numbers, text and JSON, value files and their messages, and the verbose text of SphForceISPH::ForceSPH from its own statements; texts byte for byte, numbers equal | [Rust](tests/sph_logging.rs) · [Wasm](tests/sph_logging.mjs) | [Generator](../src/tests/rust/sph-logging.sh) |
| [sph-check](tests/sph-check.csv) | 735 × 4/5/10/14/26/45/47/49/50/52/56/60/66/77/78/80/100/102/106/111/129/131/132/136/146/147/148/152/270/273/277/280/296/297/368 | InitParams, CheckSPHParameters, SetContainerDim, GetContainerDim, the default limits of Initialize and AddBoxSPH cut out of ChFsiFluidSystemSPH.cpp: 99 settings with 19 messages of exceptions and 41 warnings byte for byte, six default domains, and the 557 points of eight boxes to 1e-15 m | [Rust](tests/sph_check.rs) · [Wasm](tests/sph_check.mjs) | [Generator](../src/tests/rust/sph-check.sh) |
| [dem-mesh-loads](tests/dem-mesh-loads.csv) | 44 × 16 | Host extraction of both frictionless DEM triangle force laws, including signed contact, exact coincidence, shared edges and per-family torque. The material accumulation now has paired replay evidence. GPU execution and atomic order remain unverified. | [Rust](tests/dem_meshes.rs) · [Wasm](tests/dem_meshes.mjs) | [Generator](../src/tests/rust/dem-contact-check.sh) |
| [dem-mesh-seam](tests/dem-mesh-seam.csv) | 202 × 24/32/40 | Seam crossings and rolling decay on two facets in both input orders | [Rust](tests/dem_mesh_seam.rs) · [Wasm](tests/dem_mesh_seam.mjs) | [Generator](../src/tests/rust/dem-mesh-rolling.sh) |
| [dem-json](tests/dem-json.csv) | 9 × 44 | ParseJSON of ChDemJsonParser.h on the five settings files of data/dem, comments and members of the wrong type, every enumeration name, an unknown name and a negative psi_T, which C++ wraps; the port leaves the parameters unchanged on a rejection | [Rust](tests/dem_json.rs) · [Wasm](tests/dem_json.mjs) | [Generator](../src/tests/rust/dem-json.sh) |
| [dem-sphere-decomp](tests/dem-sphere-decomp.csv) | 464 × 3/6 | MeshSphericalDecomposition<float> of ChDemSphereDecomp.h on five triangles with four scalings, offsets and radii, and on a sliver at radius 0.5, 0.2358 and 0.2853; every centre exact; the sliver at 0.2357, 0.2854 and other radii, whose rows the C++ never finishes, is rejected | [Rust](tests/dem_sphere_decomp.rs) · [Wasm](tests/dem_sphere_decomp.mjs) | [Generator](../src/tests/rust/dem-sphere-decomp.sh) |
| [dem-restitution](tests/dem-restitution.csv) | 207 × 3 | The damping factor beta of the material-based law from the float lines of ChDemSMC.cuh (pair, PI_F) and ChDemBoundaryConditions.cuh (boundary, GPU_PI_F), restitution 0 to 1 with the EPSILON clamp; matched to one float ulp, where the double formula is off by up to 8.5e-8 relative | [Rust](tests/dem_restitution.rs) · [Wasm](tests/dem_restitution.mjs) | [Generator](../src/tests/rust/dem-restitution.sh) |
| [dem-rolling-delay](tests/dem-rolling-delay.csv) | 1512 × 8 | evaluateRollingFriction of ChDemSMC.cuh and EvaluateRollingFriction of ChDemBoundaryConditions.cuh: the delay of material-based rolling resistance before, at and after the collision time and for overdamped laws, with the PI_F and GPU_PI_F of the C++ | [Rust](tests/dem_rolling_delay.rs) · [Wasm](tests/dem_rolling_delay.mjs) | [Generator](../src/tests/rust/dem-rolling-delay.sh) |
| [dem-subdomains](tests/dem-subdomains.csv) | 3244 × 22 | figureOutTouchedSD of ChDemSMC.cuh and SDTripletID of ChDemHelpers.cuh: the eight subdomain slots of a grain at the edges of its owner, at the faces of the grid, and wider than a subdomain, where the compiled kernel skips the owner | [Rust](tests/dem_subdomains.rs) · [Wasm](tests/dem_subdomains.mjs) | [Generator](../src/tests/rust/dem-subdomains.sh) |
| [dem-utilities](tests/dem-utilities.csv) | 457 × 5/7 | materialPropertyCombine and pretty_format_bytes of ChDemUtilities.h, the header compiled as it is: effective moduli of 400 material pairs and the texts of 57 byte counts | [Rust](tests/dem_utilities.rs) · [Wasm](tests/dem_utilities.mjs) | [Generator](../src/tests/rust/dem-utilities.sh) |
| [dem-memory](tests/dem-memory.csv) | 228 × 8 | The bytes that TRACK_VECTOR_RESIZE counts for EstimateMemUsage: four sizes, three friction modes, recording, rolling, Chung and mesh support | [Rust](tests/dem_settings.rs) · [Wasm](tests/dem_settings.mjs) | [Generator](../src/tests/rust/dem-memory.sh) |
| [dem-view](tests/dem-view.csv) | 1181 × 4/6/9/13/15/30 | UpdateNetwork, InRegion and the color callbacks of ChDemVisualizationVSG.cpp: 24 scenes with 373 segments, and 300 color values | [Rust](tests/dem_view.rs) · [Wasm](tests/dem_view.mjs) | [Generator](../src/tests/rust/dem-view.sh) |
| [dem-units](tests/dem-units.csv) | 168 × 7/14/84 | Simulation units, subdomain partition, integer positions and height and abscissa queries of ChSystemDem_impl for both contact laws, meshes and the minimum length unit | [Rust](tests/dem_units.rs) · [Wasm](tests/dem_units.mjs) | [Generator](../src/tests/rust/dem-units.sh) |
| [step-control-policy](tests/step-control-policy.csv) | 40 × 9 | Spring network with adaptive growth, retry factors and fixed-step termination | [Rust](tests/step_policy.rs) · [Wasm](tests/step_policy.mjs) | [Generator](../src/tests/rust/step-control.sh) |
| [slider-control-policy](tests/slider-control-policy.csv) | 137 × 26 | Reduced slider with adaptive growth, retry factors and fixed-step termination | [Rust](tests/step_policy.rs) · [Wasm](tests/step_policy.mjs) | [Generator](../src/tests/rust/slider-control.sh) |
| [slider-assembly-policy](tests/slider-assembly-policy.csv) | 132 × 64 | Full slider assembly with adaptive growth, retry factors and fixed-step termination | [Rust](tests/step_policy.rs) · [Wasm](tests/step_policy.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [track-drive](tests/track-drive.csv) | 48 × 44 | M113 single-pin chains, analytic sprocket engagement, bearing reactions and link tension | [Rust](tests/track_drive.rs) · [Wasm](tests/track_drive.mjs) | [Generator](../src/tests/rust/track-drive.sh) |
| [wheel-carrier](tests/wheel-carrier.csv) | 192 × 17 | Imposed slip with free heave, shaft loads, driver clocks, lift-off and recontact | [Rust](tests/wheel_carrier.rs) · [Wasm](tests/wheel_carrier.mjs) | [Generator](../src/tests/rust/wheel-rig.sh) |
| [wheel-test-rig](tests/wheel-test-rig.csv) | 595 × 5/20/55 | The compiled ChWheelTestRig with the HMMWV Fiala tire on a rigid patch: constant slip with slip angle and camber, given speed functions with settling and no gravity, DROP, SUSPEND and a discarded normal load. The recorded hub states drive the rig logic: masses, terrain placement, drop and measurement phases, motor functions and the 21 output channels. The [headless C++ rack test](../src/tests/unit_tests/vehicle/utest_VEH_wheel_rack.cpp), Rust and Wasm check geometry, material and visibility. The cylinder stays centered on the steerable rack to 1e-12 m. Compiled quirks preserve the old 0.4 m offset (#437) | [Rust](tests/wheel_test_rig.rs) · [Wasm](tests/wheel_test_rig.mjs) | [Generator](../src/tests/rust/wheel-test-rig.sh) |
| [wheel-rig-drop](tests/wheel-rig-drop.csv) | 109 × 12/13/16/17 | The compiled ChWheelTestRig in DROP mode with the HMMWV wheel and rigid tire on a rigid patch, its ChSystemSMC with ChCollisionSystemBullet: the masses, poses and materials of the mechanism and 100 hub states of 1 ms with the contact count. The free fall matches within 2.8e-14 (4.4e-14 in Wasm) and the first contact falls in the same step; afterwards the compound child test of Bullet, which the scalar path lacks for a single primitive, separates one contact from two | [Rust](tests/wheel_rig_drop.rs) · [Wasm](tests/wheel_rig_drop.mjs) | [Generator](../src/tests/rust/wheel-rig-drop.sh) |
| [wheel-rig-model](tests/wheel-rig-model.csv) | 708 × 4/5/8/17/20/40 | The compiled ChWheelTestRig from `Initialize` with the sparse QR solver, in nine free runs of up to 0.6 s: TEST with a TMeasy, TMsimple or mesh tire on a rigid or SCM patch, constant slip, slip angle, steering angle with feedback and steering actuator functions, a double wishbone, a three-link and a multi-link suspension at their loaded travel, DROP with a tilted cylinder tire and with a solid axle, and SUSPEND. Loads inside and outside the range of the suspension, and the first contact of a cylinder that lies flat on the patch. Setup, steering map, hub state, motor loads, tire force, slips and suspension travel; a rotational steering actuator, terrain defaults and the corrected and legacy cylinder centers during steering | [Rust](tests/wheel_rig_model.rs) · [Wasm](tests/wheel_rig_model.mjs) | [Generator](../src/tests/rust/wheel-rig-model.sh) |
| [hht-checkpoint](tests/hht-checkpoint.csv) | 96 × 64 | LinkLock and LinkMate replay from six Chrono ASCII checkpoints with adaptive timestep state | [Rust](tests/hht_checkpoint.rs) · [Wasm](tests/hht_checkpoint.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [coupling-implicit](tests/coupling-implicit.csv) | 270 × 20 | Solid-first implicit drop, participant clocks, relaxation and rollback over 32 accepted windows | [Rust](tests/coupling_implicit.rs) · [Wasm](tests/coupling_implicit.mjs) | [Generator](../src/tests/rust/coupling-buoyancy.sh) |
| [coupling-map](tests/coupling-map.csv) | 4 × 88 | Nearest-neighbor kinematics and conservative loads at four body poses | [Rust](tests/coupling_implicit.rs) · [Wasm](tests/coupling_implicit.mjs) | [Generator](../src/tests/rust/coupling-buoyancy.sh) |
| [multicore-balls](tests/multicore-balls.csv) | 768 × 22 | Sphere contact, impulses and box boundaries on one and eight partitions | [Rust](tests/multicore_balls.rs) · [Wasm](tests/multicore_balls.mjs) | [Generator](../src/tests/rust/multicore-balls.sh) |
| [solver-insertion-archive](tests/solver-insertion-archive.csv) | 6 × 19/65/66/72/73 | The pre-#585 replay uses the explicit legacy Schur option for the six archived insertion cases with a stored mass factor of 1.25. | [Rust](tests/solver_insertion.rs) · [Wasm](tests/solver_insertion.mjs) | [Generator](../src/tests/rust/solver-insertion-archive.sh) |
| [solver-insertion](tests/solver-insertion.csv) | 6 × 19/65/66/72/73 | Six descriptor replacements at mass factor 1.25 with two friction triplets, changing offsets, disabled rows and KRM removal | [Rust](tests/solver_insertion.rs) · [Wasm](tests/solver_insertion.mjs) | [Generator](../src/tests/rust/solver-insertion.sh) |
| [joint-driven-loop](tests/joint-driven-loop.csv) | 256 × 47 | Closed chain with redundant distance links, motor reversals, hold and optional drift recovery | [Rust](tests/joint_driven_loop.rs) · [Wasm](tests/joint_driven_loop.mjs) | [Generator](../src/tests/rust/joint-driven-loop.sh) |
| [m113-components](tests/m113-components.csv) | 6 × 616 | All 154 rigid bodies, hardpoints, suspension loads and inertia at six prescribed M113 poses | [Rust](tests/m113_components.rs) · [Wasm](tests/m113_components.mjs) | [Generator](../src/tests/rust/m113-components.sh) |
| [ros-vehicle](tests/ros-vehicle.csv) | 48 × 12/108/116 | Driver ticks and queue delivery with 31 serialized LaserScan messages over 48 updates | [Rust](tests/ros_vehicle.rs) · [Wasm](tests/ros_vehicle.mjs) | [Generator](../src/tests/rust/ros-vehicle.sh) |
| [fmi-vehicle](tests/fmi-vehicle.csv) | 64 × 106 | Free chassis, kingpins and point loads on four driven spindles over 64 communication periods | [Rust](tests/fmi_vehicle.rs) · [Wasm](tests/fmi_vehicle.mjs) | [Generator](../src/tests/rust/fmi-drive.sh) |
| [fmi-description](tests/fmi-description.csv) | 572 × 2/3/4/6/11/13/14/15 | modelDescription.xml rows (units, variables, outputs, derivatives, initial unknowns) that fmu-forge writes for FMI 2 and FMI 3 probes of FmuChronoComponentBase (vector, quaternion, coordinate-system and moving-frame families, every type) and for the five Chrono::Vehicle FMUs, plus 16 descriptions the C++ refuses; each is built by the Rust exporter and read back from its XML | [Rust](tests/fmi_description.rs) · [Wasm](tests/fmi_description.mjs) | [Generator](../src/tests/rust/fmi-description.sh) |
| [fmi2-visual-shapes](tests/fmi2-visual-shapes.csv) | 335 × 3/4/5/8/10/11/13/14 | ChOutputFMU names, types, flags and values of archived members (root, nested objects, arrays of objects, integer casts), AddFmuVisualShapes variables of 13 shape instances on named, unnamed, custom-named and model-less items with their frames before and after the items move, the archived members of seven real shapes, and the refusals of the compiled class with and without class versions | [Rust](tests/fmi2_visual_shapes.rs) · [Wasm](tests/fmi2_visual_shapes.mjs) | [Generator](../src/tests/rust/fmi2-visual-shapes.sh) |
| [fmi-units](tests/fmi-units.csv) | 442 × 12/22 | The compiled FMU_PathFollowerDriver units through their FMI 2.0 C interface: 240 co-simulation steps with partial intervals, a rising first path segment, and 200 model-exchange derivative evaluations with explicit Euler states | [Rust](tests/fmi_units.rs) · [Wasm](tests/fmi_units.mjs) | [Generator](../src/tests/rust/fmi-units.sh) |
| [fmu-tire](tests/fmu-tire.csv) | 1560 × 35 | The compiled FMU_ForceElementTire through its FMI 2.0 C interface: 1560 DoSteps of a TMeasy tire with steps of 1, 2.5 and 4 ms, camber, yaw, slip of both signs, a lift, creep through standstill, a normal tilted along X and along Y, terrain heights other than 0 and a wheel center at and below the terrain height | [Rust](tests/fmu_tire.rs) · [Wasm](tests/fmu_tire.mjs) | [Generator](../src/tests/rust/fmu-tire.sh) |
| [fmu-tire-plane](tests/fmu-tire-plane.csv) | 1560 × 35 | The inputs of fmu-tire through the real ChTMeasyTire with the glue of FMU_ForceElementTire, a local terrain whose GetPoint passes through terrain_height and SetStepsize(h) before each Advance(h): the reference of the documented unit in every scene | [Rust](tests/fmu_tire.rs) · [Wasm](tests/fmu_tire.mjs) | [Generator](../src/tests/rust/fmu-tire-plane.sh) |
| [fmu-powertrain](tests/fmu-powertrain.csv) | 2960 × 13 | DoSteps of the compiled FMU_Powertrain: its shaft files as compiled (at rest), the same with its ChSystem stepped after each Advance (gears 1 and 2, steps of 1 and 0.4 ms), and the simple HMMWV templates | [Rust](tests/fmu_vehicle_ptrain.rs) · [Wasm](tests/fmu_vehicle_ptrain.mjs) | [Generator](../src/tests/rust/fmu-powertrain.sh) |
| [fmu-vehicle-ptrain](tests/fmu-vehicle-ptrain.csv) | 58 × 76/111 | DoSteps of the compiled FMU_WheeledVehiclePtrain with a direct solver: driver inputs and a point, force and moment on each wheel, at the origin and moved, turned and in tilted gravity | [Rust](tests/fmu_vehicle_ptrain.rs) · [Wasm](tests/fmu_vehicle_ptrain.mjs) | [Generator](../src/tests/rust/fmu-powertrain.sh) |
| [fmi-external](tests/fmi-external.csv) | 1846 × 3/4/5/12 | The real ChExternalFmu loading the Van der Pol model-exchange FMUs of the Chrono::FMI demos (FMI 2.0 and 3.0, built with fmu-forge) in a ChSystemSMC: state, parameter and input lists, the setter checks of ChFmu2Wrapper and ChFmu3Wrapper, 1750 steps with std::function and ChFunctionSine inputs, a variable set between steps and every setter called twice, and the setters refused after Initialize | [Rust](tests/fmi_external.rs) · [Wasm](tests/fmi_external.mjs) | [Generator](../src/tests/rust/fmi-external.sh) |
| [fmi-winch](tests/fmi-winch.csv) | 59 × 4/5/11/14/22/32/35/52/495/531 | The real ChExternalFmu.cpp over a stand-in unit with an integer, a text and a vector (FMI 2.0 and 3.0): the texts of Load and PrintFmuVariables, the name lists, SetDebugLogging, 12 steps with SetIntVariable and SetVecVariable between them, the truncation of SetIntVariable; and the real ChOutputFMU with shared objects | [Rust](tests/fmi_winch.rs) · [Wasm](tests/fmi_winch.mjs) | [Generator](../src/tests/rust/fmi-winch.sh) |
| [archive-frames](tests/archive-frames.csv) | 22 × 25 | Shared moving frames in two named vectors before and after edits through aliases | [Rust](tests/archive_frames.rs) · [Wasm](tests/archive_frames.mjs) | [Generator](../src/tests/rust/archive-frames.sh) |
| [mesh-torque](tests/mesh-torque.csv) | 192 × 62 | Mesh contact under time-varying external torques and non-diagonal inertia in both body orders | [Rust](tests/mesh_torque.rs) · [Wasm](tests/mesh_torque.mjs) | [Generator](../src/tests/rust/mesh-torque.sh) |
| [joint-limited-loop](tests/joint-limited-loop.csv) | 512 × 54 | Force and torque at two low global recovery speeds with tracked and untracked motors | [Rust](tests/joint_driven_loop.rs) · [Wasm](tests/joint_driven_loop.mjs) | [Generator](../src/tests/rust/joint-driven-loop.sh) |
| [vehicle-driver](tests/vehicle-driver.csv) | 29 × 141 | Closed-loop throttle, brake and steering commands on a free split-traction chassis | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_free.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [synchrono-mpi](tests/synchrono-mpi.csv) | 32 × 7/70/112 | Three C++ MPI ranks, 15 SynFlatBuffers packets and 32 ordered deliveries | [Rust](tests/synchrono_mpi.rs) · [Wasm](tests/synchrono_mpi.mjs) | [Generator](../src/tests/rust/synchrono-mpi.sh) |
| [synchrono-exchange](tests/synchrono-exchange.csv) | 224 × 3/4/5/6/8/9/14/45 | SynChronoManager.cpp and SynMPICommunicator.cpp of three ranks, which are threads over a stand-in mpi.h (stand-in headers): agent keys, zombies, heartbeats, added messages, quit, every message that every agent processes and the record of the MPI calls with the bytes of each packet, exact; SynWheeledVehicleAgent::Update of three compiled vehicles within 1.8e-16. `synchrono-exchange.txt` holds PrintStepStatistics, SynDataPath and the enumerations of the schema, `synchrono-schema.txt` 23808 verdicts of the generated FlatBuffers checks on cut and changed buffers, exact | [Rust](tests/synchrono_exchange.rs), [checks](tests/synchrono_schema.rs) · [Wasm](tests/synchrono_exchange.mjs), [checks](tests/synchrono_schema.mjs) | [Generator](../src/tests/rust/synchrono-exchange.sh) |
| [vehicle-cosim-base](tests/vehicle-cosim-base.csv) | 498 × 3/4/5/7/8/9/10/12/14/15/16/22/122 | What every node inherits from `ChVehicleCosimBaseNode`, on 2 to 6 MPI ranks, and the type functions of the tire nodes: node type names, `IsCosimNode`, the ranks of the terrain communicator, output paths and folders, progress bar text, the frame clock of `Render`, the messages of `SendGeometry` for a geometry with every shape kind and the geometry that `RecvGeometry` builds, and the bypass tire node. Text and integers equal; two rotation components of the geometry within the last bit | [Rust](tests/vehicle_cosim_base.rs) · [Wasm](tests/vehicle_cosim_base.mjs) | [Generator](../src/tests/rust/vehicle-cosim-base.sh) |
| [vehicle-cosim-tire-output](tests/vehicle-cosim-tire-output.csv) | 1234 × 2/4/5 | The files that `ChVehicleCosimTireNodeRigid` writes in `OutputData(0)` after the last step of the rigid run: the lines of `results.dat` (time, spindle position and heading, speed, angular speed and longitudinal slip), `mesh_info.dat`, and the mesh state (306 vertices) and terrain force files. The text of `RigidMeshTire::output` is equal, native and Wasm (`tireOutput`) | [Rust](tests/vehicle_cosim.rs) · [Wasm](tests/vehicle_cosim.mjs) | [Generator](../src/tests/rust/vehicle-cosim.sh) |
| [vehicle-cosim-rigid](tests/vehicle-cosim-rigid.csv) | 3333 × 9/10/11/12/14/16/17/21/1844/3680 | MPI traffic of the rig, rigid terrain and rigid tire nodes over 300 steps. Message order, sizes, tags, the tire geometry and conduit are computed and equal byte for byte; the rig filters, computed from the recorded carrier speed and pull, agree to 3.4e-13. With the physics of the rig node (`TestRig`) and the rigid terrain node (`RigidTerrain`), open loop and closed loop on threads and Web Workers: spindle poses within 2e-12 m, speeds within 2e-9 (the C++ BB solve leaves 3.6e-10 in the recording), terrain forces within 1.9e-11 N open loop and 1e-5 N closed loop, drawbar pull within 1e-4 N | [Rust](tests/vehicle_cosim.rs) · [Rust physics](tests/vehicle_cosim_rig.rs) · [Wasm](tests/vehicle_cosim.mjs) · [Wasm physics](tests/vehicle_cosim_rig.mjs) | [Generator](../src/tests/rust/vehicle-cosim.sh) |
| [vehicle-cosim-scm](tests/vehicle-cosim-scm.csv) | 3333 × 9/10/11/12/14/16/17/21/1844/3680 | The same rig on SCM terrain, with the same split between computed messages and recorded motion. With the physics of the SCM terrain node (`ScmTerrain`), open loop the 300 terrain forces within 6.4e-7 of the recorded force (the build stores the soil nodes in single precision); closed loop on threads and Web Workers the spindle stays within 1e-6 m and 1e-4 m/s | [Rust](tests/vehicle_cosim.rs) · [Rust physics](tests/vehicle_cosim_scm.rs) · [Wasm](tests/vehicle_cosim.mjs) · [Wasm physics](tests/vehicle_cosim_rig.mjs) | [Generator](../src/tests/rust/vehicle-cosim.sh) |
| [vehicle-cosim-bypass](tests/vehicle-cosim-bypass.csv) | 3329 × 9/10/11/12/14/16/17/18/21 | The rig on rigid terrain through the bypass tire node: the BODY conduit forwards spindle states and forces, and the tire cylinder and its rotation are computed and equal byte for byte | [Rust](tests/vehicle_cosim.rs) · [Wasm](tests/vehicle_cosim.mjs) | [Generator](../src/tests/rust/vehicle-cosim.sh) |
| [vehicle-cosim-mesh](tests/vehicle-cosim-mesh.csv) | 163 × 8/9/10/11/12/14/16/17/20/21/22/44/47/50/1844/3680 | The rig on rigid terrain through the rigid tire node with the MESH interface: 306 moving vertices per step to the terrain, forces on 12 to 14 of them back, reduced to the spindle | [Rust](tests/vehicle_cosim.rs) · [Wasm](tests/vehicle_cosim.mjs) | [Generator](../src/tests/rust/vehicle-cosim.sh) |
| [vehicle-cosim-other](tests/vehicle-cosim-other.csv) | 3334 × 9/10/11/12/13/14/16/17/21/1844/3680 | The rigid run with `ChVehicleCosimOtherNode` as rank 3: a census of four nodes, two of them TERRAIN, and the same messages | [Rust](tests/vehicle_cosim.rs) · [Wasm](tests/vehicle_cosim.mjs) | [Generator](../src/tests/rust/vehicle-cosim.sh) |
| [vehicle-cosim-dbp](tests/vehicle-cosim-dbp.csv) | 3234 × 4/7/10 | Historical C++ `47d2a9b0d1` with `compiled_quirks` covers 54 slip settings including zero radius, rotated motor clones and 2000 steps with a fixed 0.7 s load delay. Pass the historical checkout as the generator’s third argument. | [Rust](tests/vehicle_cosim_dbp.rs) · [Wasm](tests/vehicle_cosim.mjs) | [Generator](../src/tests/rust/vehicle-cosim-dbp.sh) |
| [vehicle-cosim-dbp-corrected](tests/vehicle-cosim-dbp-corrected.csv) | 3771 × 4/7/10 | #462–464 cover 32 finite slip settings including both sides of slip 1, 735 motor and clone samples and 3000 raw and filtered samples with loading at 0.7, 0.15 and 0.9 s. The early ramp yields 4 N at 0.25 s. Replay tolerance is 1e-11. | [Rust](tests/vehicle_cosim_dbp.rs) · [Wasm](tests/vehicle_cosim.mjs) | [Generator](../src/tests/rust/vehicle-cosim-dbp.sh) |
| [vehicle-cosim-viper](tests/vehicle-cosim-viper.csv) | 108 × 9/11/14/15/16/17/18/20/21 | One exchange of `ChVehicleCosimViperNode` with the rigid terrain node and four bypass tire nodes: initialization and the synchronization of step 0, every rank computed (`RoverNode`) | [Rust](tests/vehicle_cosim_rover.rs) · [Wasm](tests/vehicle_cosim_rover.mjs) | [Generator](../src/tests/rust/vehicle-cosim-rover.sh) |
| [vehicle-cosim-curiosity](tests/vehicle-cosim-curiosity.csv) | 154 × 9/11/14/16/17/18/21/26 | The same exchange of `ChVehicleCosimCuriosityNode` with six bypass tire nodes | [Rust](tests/vehicle_cosim_rover.rs) · [Wasm](tests/vehicle_cosim_rover.mjs) | [Generator](../src/tests/rust/vehicle-cosim-rover.sh) |
| [vehicle-cosim-granular-dem](tests/vehicle-cosim-granular-dem.csv) | 698 × 3/6/20 | Host statements of `ChVehicleCosimTerrainNodeGranularDEM`, which needs a CUDA device: the specification reads (with the misspelled "FRCTIONLESS" of the compiled reader), the `float` sampling of `Construct` in a domain centered at the origin (grid and close packing, in one volume and in layers, 36 to 252 particles), the initial height, the packing density and the coefficients of grain and mesh contacts (the composite with the rigid tire material), cut out of the C++ source and compiled against Chrono_core with a stand-in for the CUDA system; positions, height, depth, counts and coefficients exact (the `float` samplers `sampling::grid_single` and `hcp_single`), packing density within 1.2e-16, native and Wasm. `vehicle_cosim_granular_compare.rs` settles the same bed in the DEM and OMP nodes (floor reactions equal to the weight within 2.1e-6, each overlap within 1.3e-2 of its contact law) and runs the DEM node in the rig (first contact 2 steps before the OMP node's) | [Rust](tests/vehicle_cosim_granular_dem.rs) · [Wasm](tests/vehicle_cosim_granular_dem.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-dem.sh) |
| [vehicle-cosim-granular-omp](tests/vehicle-cosim-granular-omp.csv) | 2815 × 3/4/7/8/9/13/17/18 | `ChVehicleCosimTerrainNodeGranularOMP` (SMC) from four inline specifications (grid and close packing, in one volume and in layers, Hertz, Hooke, Flores and the "PlainCoulomb" that the compiled reader skips, the three tangential models, cohesion): particle count, initial height and packing density after one settling step, then 50 steps of 63 to 135 particles with contact count, kinetic energy, highest particle and container force at every step and every body at five steps, all with zero difference native and Wasm. The checkpoint and the particle file after step 50, and the three settling files and `settling_stats.info` (its wall-clock line aside) of a bed settled for 25 steps, equal the compiled text | [Rust](tests/vehicle_cosim_granular_omp.rs) · [Wasm](tests/vehicle_cosim_granular_omp.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-omp.sh) |
| [vehicle-cosim-granular-mesh](tests/vehicle-cosim-granular-mesh.csv) | 1670 × 3/6/8 | The MESH interface of `ChVehicleCosimTerrainNodeGranularOMP` (`CreateMeshProxy`, `UpdateMeshProxy`, `GetForceMeshProxy`): a moving sheet of 18 faces pressed into a bed of 135 particles over 40 exchanges with SMC and with NSC contact, and with a second sheet, whose faces the compiled node never moves (`compiled_quirks`; by default each object moves its own). Vertex indices and forces, contact count, kinetic energy and height with zero difference native; in Wasm (`openMeshes`, `moveMesh`, `meshForces`) the same but for the last exchange of the jammed NSC bed, 0.3 % in the kinetic energy | [Rust](tests/vehicle_cosim_granular_omp.rs) · [Wasm](tests/vehicle_cosim_granular_omp.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-omp.sh) |
| [vehicle-cosim-granular-nsc](tests/vehicle-cosim-granular-nsc.csv) | 1567 × 3/7/8/13/17/18 | `ChVehicleCosimTerrainNodeGranularOMP` with NSC contact (`ChSystemMulticoreNSC`, 200 sliding iterations of APGD) from two of the specifications of vehicle-cosim-granular-omp: 135 and 72 particles over 50 steps with contact count, kinetic energy, highest particle, container force and body states, then the checkpoint and the particle file; `GranularOmpTerrain` with `ContactMethod::Nsc` gives zero difference native and the same bounds in Wasm (`createGranularTerrain` option `contactMethod`) | [Rust](tests/vehicle_cosim_granular_omp.rs) · [Wasm](tests/vehicle_cosim_granular_omp.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-omp.sh) |
| [vehicle-cosim-granular-nsc-rig](tests/vehicle-cosim-granular-nsc-rig.csv) | 804 × 3/9/10/11/12/14/16/17/21/1844/3680 | MPI traffic of vehicle-cosim-granular-rig with NSC contact and a step of 1 ms in the terrain node, 70 steps; the tire meets the bed at step 41 with up to 119 kN. Open loop every terrain message of `GranularOmpTerrain` equal to the recorded one | [Rust](tests/vehicle_cosim_granular_rig.rs) · [Wasm](tests/vehicle_cosim_granular_rig.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-omp.sh) |
| [vehicle-cosim-granular-nodes](tests/vehicle-cosim-granular-nodes.csv) | 477 × 3/4/7/8/13/17/36/76 | `ChVehicleCosimTerrainNodeGranularOMP` with rigid obstacles behind its terrain interface, 4 scenes: a wedge with products of inertia (SMC) or a box (NSC) falling on the bed, the wedge also on the mesh, beside a sphere and a mesh as bodies, every setting from the setters with fixed proxies and settling by energy, and the wedge beside a mesh object with the MESH interface; each exchange with the forces, the obstacle, the contact count, the height, the density and the energy, then the checkpoint, `settings.info`, `settling_stats.info`, the file of `OutputVisualizationData` and the lines of `PrintMeshProxiesUpdateData`; `CalcBarycentricCoords`. Zero difference native and in Wasm (`createCosimTerrain`), below 82 MiB at the limit of 8000 particles | [Rust](tests/vehicle_cosim_granular_nodes.rs) · [Wasm](tests/vehicle_cosim_granular_nodes.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-nodes.sh) |
| [vehicle-cosim-granular-sph](tests/vehicle-cosim-granular-sph.csv) | 3311 × 3/4/13/15/17/18/52/76 | `ChVehicleCosimTerrainNodeGranularSPH` behind its terrain interface, with the CUDA kernels of Chrono::FSI-SPH compiled for the host through the sequential back end of Thrust with a 64-bit `Real`, 7 scenes of a 0.48 × 0.32 × 0.12 m patch: a cylinder and a box with a sphere as bodies, a free obstacle under a ball with and without a collision system, two bending sheets with the MESH interface in face and vertex order, a patch from particle, marker and path files, and two steps of cohesive soil; the markers and particles of the first output files, the forces of each exchange (for the sheets both the accumulators and the zero of the compiled `GetForceMeshProxy`), the obstacle, the particles at the end and the texts of `settings.info`, `OnOutputData` and `OutputVisualizationData`. Forces within 7.2e-16 and moments within 3.3e-15 of the largest (2.5e-5 once the cohesion acts, where the compiled forces move by 5e-6 with the rounding of the compiler options), the obstacle within 1.0e-15 m and 2.6e-14 m/s, particles within 6.2e-17 m natively; the Wasm bounds are the same (`createCosimTerrain`) | [Rust](tests/vehicle_cosim_granular_sph.rs) · [Wasm](tests/vehicle_cosim_granular_sph.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-sph.sh) |
| [vehicle-cosim-flexible-tire](tests/vehicle-cosim-flexible-tire.csv) | 230 × 3/4/5/8/9/11/12/13/14/16/21/23/32/92/176/224/248/296/440/488/704/776/872/1400/2504 | `ChVehicleCosimTireNodeFlexible` on rank 2 between scripted ranks that roll the spindle over a penalty floor, 5 cases with coarse meshes: the HMMWV tires of ANCF 3423 and ANCF 3833 shells (3 exchanges of one step), the Reissner tire of `cosim/tire`, the same with lugs whose tread collides with itself, and without tire pressure (3 exchanges of three steps of the HHT integrator); every MPI call, the mass, radius, width and type, the files of `OnOutputData` and the lines of `PrintLowestNode` and `PrintContactData`. Contact mesh and connectivity equal; positions within 1.3e-9 m, velocities within 1.0e-6 m/s, the spindle force within 1.5e-7 and its moment within 8.5e-6 of their size, native and Wasm (`createCosimReplay` with `flexibleTire`), below 74 MiB at the limit of 512 elements. The 8-node case replaces the sparse QR of the node by a sparse LU, because the QR drops columns of its matrix | [Rust](tests/vehicle_cosim_flexible_tire.rs) · [Wasm](tests/vehicle_cosim_flexible_tire.mjs) | [Generator](../src/tests/rust/vehicle-cosim-flexible-tire.sh) |
| [vehicle-cosim-granular-rig](tests/vehicle-cosim-granular-rig.csv) | 1684 × 3/9/10/11/12/14/16/17/21/1844/3680 | MPI traffic of the rig, the granular OMP terrain (particles of 4 cm in 2 m x 0.6 m, settled for 0.02 s) and the rigid tire over 150 steps; contact from step 42 up to 0.8 kN with history overflows on the proxy. With `GranularOmpTerrain`, open loop every terrain message equal to the recorded one; closed loop with `TestRig` within 2.1e-13 m, 3.0e-10 m/s and 3.7e-7 N, native and Wasm. The PlainCoulomb spelling keeps the recorded Hertz law only with `compiled_quirks`. `GranularDemTerrain` in the closed loop touches 2 steps earlier, native and Wasm (`granularDemTerrain`) | [Rust](tests/vehicle_cosim_granular_rig.rs) · [Wasm](tests/vehicle_cosim_granular_rig.mjs) | [Generator](../src/tests/rust/vehicle-cosim-granular-omp.sh) |
| [vehicle-cosim-tracked](tests/vehicle-cosim-tracked.csv) | 51 × 2/5/9/11/14/16/17/19/389/770/1659 | The [two-rank C++ checks](../src/tests/rust/vehicle-cosim-regression.sh) cover both substep schedules (#460), the MPI count bound and 381/1651/762 location, state and force values (#459). MPI traffic of `ChVehicleCosimTrackedVehicleNode` with the M113 single-pin vehicle of data/vehicle/M113 (no driver) beside the rigid terrain node, 3 steps of 1 ms. With `TrackedVehicleNode` over `InitialTrackedVehicle`, the initialization (census, 127 shoe locations, the ground contact geometry and mass of a shoe) and step 0 (the states of all shoes and the chassis position) within 1.8e-15, native and Wasm (`replayTrackedVehicle`). The line of `results.dat` (its wall-clock timers aside) and the frame file of `OnOutputData` after the initialization equal the compiled text (`tracked_results_line`, `tracked_frame_file`); `InitialTrackedVehicle` does not step, so the next step is refused; `SteppedTrackedVehicle` steps, see the next row | [Rust](tests/vehicle_cosim_tracked.rs) · [Wasm](tests/vehicle_cosim_tracked.mjs) | [Generator](../src/tests/rust/vehicle-cosim-tracked.sh) |
| [vehicle-cosim-tracked-json](tests/vehicle-cosim-tracked-json.csv) | 1014 × 9/10/16/17 | Three-file constructor of ChVehicleCosimTrackedVehicleNode with the single-pin M113 and its shafts powertrain. Replay four 0.5 ms steps from the C++ states, supplying wheel contacts and shoe forces from the two-rank run. Compare all 154 bodies and 8 shafts. | [Rust](tests/vehicle_cosim_tracked_steps.rs) · [Wasm](tests/vehicle_cosim_tracked_steps.mjs) | [Generator](../src/tests/rust/vehicle-cosim-tracked-steps.sh) |
| [vehicle-cosim-tracked-steps](tests/vehicle-cosim-tracked-steps.csv) | 9898 × 9/10/16/17 | The object constructor now accepts an unattached vehicle (#455). The fixed and free chassis checks (#457) include a loaded step in Rust and Wasm. The reference covers 37 steps of 0.5 ms of `ChVehicleCosimTrackedVehicleNode` with the class `M113_Vehicle_SinglePin` and its shafts powertrain (throttle 0.5) under given shoe forces: the states of the 154 bodies and 8 shafts, and every contact with its force. Each step of `SteppedTrackedVehicle` starts from the compiled state, takes the shoe forces from the table and detects 3552 road wheel and idler contacts and 179 sprocket contacts across the run. A second pass replaces the wheel contacts with the reference inputs. The last step starts with the sprocket gears moved 0.03 m along their axes, so that 13 guide pins touch them. Largest one-step error: 3.0e-9 m, 6.1e-6 m/s, 1.4e-4 rad/s and 1.4e-8 rad/s for the shafts (one unit in the last place of the positions moves the compiled step by up to 1.2e-10 m, 2.4e-7 m/s, 2.5e-6 rad/s and 6.2e-9 rad/s); contact forces 2.9e-11 relative, sprocket contacts 1.4e-15 m, native and Wasm (`createSteppedTrackedVehicle`) | [Rust](tests/vehicle_cosim_tracked_steps.rs) · [Wasm](tests/vehicle_cosim_tracked_steps.mjs) | [Generator](../src/tests/rust/vehicle-cosim-tracked-steps.sh) |
| [vehicle-cosim-wheeled](tests/vehicle-cosim-wheeled.csv) | 7236 × 2/3/5/8/9/10/11/14/15/16/17/20/21/26/80 | Five cases of C, H, M, D, S, B, R, F and P rows. The compiled `ChVehicleCosimWheeledVehicleNode` (JSON HMMWV with a shaft powertrain) as rank 0 of a six-rank MPI co-simulation with `ChVehicleCosimTerrainNodeRigid` and four `ChVehicleCosimTireNodeBypass`: no driver, `SetDriver` with a `ChDataDriver`, and the drawbar-pull rigs ImposedSlip (SET_ANG_VEL, SET_LIN_VEL) and ImposedAngVel; rank 0 replayed open loop through `WheeledMbsNode` (`OpenLoopReplay`): messages, reference frame, speed, spindle motion, gear, engine speed, output torque and rig output; the output files of `OutputData` at steps 150 and 300 (`results.dat` without its wall-clock timer lines, the frame files of `WriteBodyInformation` and `DBP.dat`) equal to the text of `results_frame`, `frame_file` and `dbp_output_line` for the compiled states, 136 lines | [Rust](tests/vehicle_cosim_wheeled.rs) · [Wasm](tests/vehicle_cosim_wheeled.mjs) | [Generator](../src/tests/rust/vehicle-cosim-wheeled.sh) |
| [vehicle-cosim-wheeled-restart](tests/vehicle-cosim-wheeled-restart.csv) | 1463 × 2/9/10/11/14/15/17/20/21/26/314 | The restart state of rank 0 of vehicle-cosim-wheeled after Initialize and every tenth step (X rows: steering ChFunctionSetpoint, gear and time of the last shift, output torque, driver inputs, the motion of the 19 moving bodies, 15 shaft angles and speeds, four brake torques) for case 1 and for case 1 with 4096 Barzilai-Borwein sweeps on rank 0, with the messages, H and S rows of the second run; the node replayed through its recorded receives is restarted from each X row (`WheeledVehicleNode::restart_from`) and compared with the next S row, through braking; the second run also without restarts after the first | [Rust](tests/vehicle_cosim_wheeled.rs) · [Wasm](tests/vehicle_cosim_wheeled.mjs) | [Generator](../src/tests/rust/vehicle-cosim-wheeled.sh) |
| [vehicle-cosim-rig-node](tests/vehicle-cosim-rig-node.csv) | 1468 × 2/3/4/5/6/8/9/11/12/14/15/17/20/21/24/29/68 | `ChVehicleCosimRigNode` and `ChVehicleCosimWheeledVehicleNode` against scripted terrain and tire ranks, 60 exchanges of 1 ms in two substeps: a toe angle, a total mass below 2 kg, both drawbar-pull rigs, a fixed chassis (`SetChassisFixed`) of the rig and of the HMMWV, the path of `GetPath`, the spindle and chassis bodies, `settings.info`, `results.dat` with the reactions of the spindle motor, the frame files and `DBP.dat`. The solver of the node runs to 1e-14 | [Rust](tests/vehicle_cosim_rig_node.rs) · [Wasm](tests/vehicle_cosim_rig_node.mjs) | [Generator](../src/tests/rust/vehicle-cosim-rig-node.sh) |
| [vehicle-cosim-rover-node](tests/vehicle-cosim-rover-node.csv) | 2719 × 2/3/5/8/9/11/14/15/17/20/21/26/68/94 | `ChVehicleCosimViperNode` and `ChVehicleCosimCuriosityNode` against scripted terrain and tire ranks, 40 exchanges of 1 ms in two substeps: a speed driver and DC motors with steering and lift, both drawbar-pull rigs, a fixed chassis, the wheel and chassis bodies, `results.dat`, the frame files and `DBP.dat`. The solver of the node runs to 1e-14 | [Rust](tests/vehicle_cosim_rover.rs) · [Wasm](tests/vehicle_cosim_rover.mjs) | [Generator](../src/tests/rust/vehicle-cosim-rig-node.sh) |
| [vehicle-cosim-terrain-nodes](tests/vehicle-cosim-terrain-nodes.csv) | 1943 × 3/4/8/12/13/15/16/17/20/24/28/32/36/40/44/48/52/76 | `ChVehicleCosimTerrainNodeRigid` and `ChVehicleCosimTerrainNodeSCM` behind their terrain interface, 16 scenes: the MESH interface on rigid terrain (Hertz, Hooke with another radius, Flores, PlainCoulomb, fixed proxies, NSC) and on SCM (face order and vertex order, with and without radius), a sheet, a cylinder and a sphere as bodies (SMC, NSC, SCM), a free obstacle on both, checkpoints written and read, `settings.info` and `GetNumContacts`. The NSC scenes take 2000 APGD iterations, and SCMTerrain.cpp is compiled with double node storage | [Rust](tests/vehicle_cosim_terrain_nodes.rs) · [Wasm](tests/vehicle_cosim_terrain_nodes.mjs) | [Generator](../src/tests/rust/vehicle-cosim-terrain-nodes.sh) |
| [vehicle-cosim-terrain-types](tests/vehicle-cosim-terrain-types.csv) | 34 × 3/5 | Type names both ways and the type and patch size of every terrain specification of data/vehicle/cosim/terrain and of 10 texts (empty, null, not JSON, no size, no type, comments, lower case) from the static readers of `ChVehicleCosimTerrainNodeChrono` | [Rust](tests/vehicle_cosim_terrain_types.rs) · [Wasm](tests/vehicle_cosim_terrain_types.mjs) | [Generator](../src/tests/rust/vehicle-cosim-terrain-types.sh) |
| [synchrono-messages](tests/synchrono-messages.csv) | 28 × 3/8/9/10/12/18/20/21/30/32/33/72/114/264 | Wheeled, tracked, copter, SCM, SPAT, MAP, environment and simulation messages, descriptions with and without JSON, and 25 C++ buffers that Rust writes byte for byte; `synchrono-manager.hex` holds the bytes of one SynFlatBuffersManager through Reset and Finish, and `synchrono-message-types.txt` the GetMessageType of every decoded message | [Rust](tests/synchrono_messages.rs) · [Wasm](tests/synchrono_messages.mjs) | [Generator](../src/tests/rust/synchrono-messages.sh) |
| [synchrono-message-type](tests/synchrono-message-type.csv) | 9 × 2 | GetMessageType of a SynSimulationMessage after its constructor and after SetMessageType with each type | [Rust](tests/synchrono_messages.rs) · [Wasm](tests/synchrono_messages.mjs) | [Generator](../src/tests/rust/synchrono-message-type.sh) |
| [synchrono-controller](tests/synchrono-controller.csv) | 87 × 5/8/9/11/12/16/17 | Lane line distances, strict box, quad and barycentric tests with degenerate shapes, first-match MAP and approach searches, and SPAT colors with the RED fallback | [Rust](tests/synchrono_controller.rs) · [Wasm](tests/synchrono_controller.mjs) | [Generator](../src/tests/rust/synchrono-controller.sh) |
| [synchrono-approach](tests/synchrono-approach.csv) | 5 × 9/27 | A top-level SynApproachMessage alone, empty and in a batch: three C++ buffers that Rust writes byte for byte, the fields of ConvertFromFlatBuffers and the refusal of the compiled factory with compiled_quirks | [Rust](tests/synchrono_approach.rs) · [Wasm](tests/synchrono_approach.mjs) | [Generator](../src/tests/rust/synchrono-approach.sh) |
| [synchrono-agent-keys](tests/synchrono-agent-keys.csv) | 22 × 9 | GetKey, GetID and the message sources of SynAgent and SynEnvironmentAgent before and after SetKey; the AgentKey operators (unique ids), GetFlatbuffersKey and SynPose(position, quaternion) | [Rust](tests/synchrono_agent_keys.rs) · [Wasm](tests/synchrono_agent_keys.mjs) | [Generator](../src/tests/rust/synchrono-agent-keys.sh) |
| [synchrono-environment](tests/synchrono-environment.csv) | 22 × 20/24 | Traffic-light schedules with late, repeated and zero-length changes, manual colors and 22 environment buffers equal to SynFlatBuffersManager | [Rust](tests/synchrono_environment.rs) · [Wasm](tests/synchrono_environment.mjs) | [Generator](../src/tests/rust/synchrono-environment.sh) |
| [synchrono-zombies](tests/synchrono-zombies.csv) | 107 × 4/19 | Factory zombies of wheeled, tracked, copter, SCM and environment agents: mesh names, chassis COM offsets, paired left and right meshes, empty middle entries, partial and wrong-kind states | [Rust](tests/synchrono_zombies.rs) · [Wasm](tests/synchrono_zombies.mjs) | [Generator](../src/tests/rust/synchrono-zombies.sh) |
| [synchrono-run](tests/synchrono-run.csv) | 255 × 20 | Two- and three-node runs: wheeled, tracked and copter agents exchanged for three heartbeats over threads and Web Workers, with the zombies of every node equal to the C++ zombies | [Rust](tests/synchrono_run.rs) · [Wasm](tests/synchrono_run.mjs) | [Generator](../src/tests/rust/synchrono-run.sh) |
| [synchrono-log](tests/synchrono-log.csv) | 6 × 2/7/8/11/16 | The prefix of SynLog before SetLogNodeID and after five node ids, as byte codes | [Rust](tests/synchrono_log.rs) · [Wasm](tests/synchrono_log.mjs) | [Generator](../src/tests/rust/synchrono-log.sh) |
| [synchrono-gps](tests/synchrono-gps.csv) | 67 × 4/5/8/12 | Projected GPS points, radians, antimeridian crossings, spline closure and controls for vectors and two-, three- and nine-column routes | [Rust](tests/synchrono_gps.rs) · [Wasm](tests/synchrono_gps.mjs) | [Generator](../src/tests/rust/synchrono-gps.sh) |
| [synchrono-multipath](tests/synchrono-multipath.csv) | 64 × 21 | Multi-path PID steering over three lanes (one added during the run) with lane changes and a reset along a weaving motion: sentinel, target, output and the shared error state | [Rust](tests/synchrono_multipath.rs) · [Wasm](tests/synchrono_multipath.mjs) | [Generator](../src/tests/rust/synchrono-multipath.sh) |
| [ros-manager](tests/ros-manager.csv) | 395 × 7 | Rate clocks of five handlers through the real ChROSManager::Update and ChROSHandler::Advance (a stand-in ChROSBridge replaces the ROS node process): zero rate, zero steps, steps above two periods and carried remainders; the generator also checks the throw of Update before Initialize and the order of Initialize | [Rust](tests/ros_manager.rs) · [Wasm](tests/ros_manager.mjs) | [Generator](../src/tests/rust/ros-manager.sh) |
| [ros-cdr](tests/ros-cdr.csv) | 130 × 4/5/6/7 | core::CdrWriter and core::CdrReader compiled from their sources: a stream with every scalar type, a string, raw bytes, a blob and an alignment, with and without the encapsulation header, the values with Position and Remaining read back, Skip, every truncated stream, a wrong encapsulation and a string without its NUL | [Rust](tests/ros_cdr.rs) · [Wasm](tests/ros_cdr.mjs) | [Generator](../src/tests/rust/ros-cdr.sh) |
| [ros-message](tests/ros-message.csv) | 989 × 3/4/5 | core::Schema, ChROSMessage and ChROSMessageView compiled from their sources: 6 schemas with their blobs and texts, 13 refused schemas, 268 blobs (every truncation and changed byte of a small one), 16 messages with every kind as a scalar, a fixed array, a bounded sequence and a sequence, the texts of 81 failed calls, and 512 getter calls on 28 messages, one of them cut at every length | [Rust](tests/ros_message.rs) · [Wasm](tests/ros_message.mjs) | [Generator](../src/tests/rust/ros-message.sh) |
| [ros-handlers](tests/ros-handlers.csv) | 24 × 3 | Clock, body, TF, accelerometer, gyroscope, magnetometer, GPS, camera, lidar, robot model, driver input (with header and clutch) and Viper messages as CDR bytes of the chrono_ros core codec | [Rust](tests/ros_handlers.rs) · [Wasm](tests/ros_handlers.mjs) | [Generator](../src/tests/rust/ros-handlers.sh) |
| [ros-tf](tests/ros-tf.csv) | 13 × 10 | The transform of ChROSTFHandler::Tick for two bodies, parent⁻¹ · child of the reference frames of five real ChBody objects, for eight pairs including a body with itself and positions up to 2000 m | [Rust](tests/ros_handlers.rs) · [Wasm](tests/ros_handlers.mjs) | [Generator](../src/tests/rust/ros-tf.sh) |
| [mumps-ordered](tests/mumps-ordered.csv) | 8 × 79/93/100/114 | Two sparse patterns, symmetric indefinite and general solves, refactorization and transpose batches | [Rust](tests/direct_ordered.rs) · [Wasm](tests/direct_ordered.mjs) | [Generator](../src/tests/rust/mumps-ordered.sh) |
| [pardiso-direct](tests/pardiso-direct.csv) | 12 × 34/94 | General, symmetric indefinite and wheel solves with fixed and fresh oneMKL symbolic analysis | [Rust](tests/direct_pardiso.rs) · [Wasm](tests/direct_pardiso.mjs) | [Generator](../src/tests/rust/pardiso-direct.sh) |
| [pardiso-complex](tests/pardiso-complex.csv) | 7 × 13/141/149/157/249 | ChSolverComplexPardisoMKL with oneMKL: seven complex systems of 1 to 12 unknowns on one solver object, also with rows of 1e-6 to 1e6 | [Rust](tests/pardiso_complex.rs) · [Wasm](tests/pardiso_complex.mjs) | [Generator](../src/tests/rust/pardiso-complex.sh) |
| [nurbs-trim](tests/nurbs-trim.csv) | 529 × 9 | Weighted patch positions and normals at shared vertices and triangle centroids | [Rust](tests/nurbs_trim.rs) · [Wasm](tests/nurbs_trim.mjs) | [Generator](../src/tests/rust/nurbs-trim.sh) |
| [cascade-trim](tests/cascade-trim.csv) | 6 × 9 | OpenCascade aperture probes and area checks for a rational surface with a hole | [Rust](tests/nurbs_trim.rs) · [Wasm](tests/nurbs_trim.mjs) | [Generator](../src/tests/rust/nurbs-trim.sh) |
| [newmark-archive](tests/newmark-archive.csv) | 168 × 38 | Clamped coefficients, iteration counts and two slider assemblies after JSON exchange | [Rust](tests/newmark_archive.rs) · [Wasm](tests/newmark_archive.mjs) | [Generator](../src/tests/rust/newmark-archive.sh) |
| [newmark-slider](tests/newmark-slider.csv) | 32 × 21 | Fixed-step constrained Newmark corrections and residuals on a reduced linkage | [Rust](tests/newmark_archive.rs) · [Wasm](tests/newmark_archive.mjs) | [Generator](../src/tests/rust/slider-control.sh) |
| [newmark-linear](tests/newmark-linear.csv) | 256 × 7 | Linear Newmark with configurable weights, including zero beta | [Rust](tests/newmark_archive.rs) · [Wasm](tests/newmark_archive.mjs) | [Generator](../src/tests/rust/newmark-archive.sh) |
| [irrlicht-window](tests/irrlicht-window.csv) | 115 × 20 | Live X11 events and projected markers for 114 Irrlicht frames and a final close event | [Rust](tests/irrlicht_window.rs) · [Wasm](tests/irrlicht_window.mjs) | [Generator](../src/tests/rust/irrlicht-window.sh) |
| [solver-projection](tests/solver-projection.csv) | 72 × 13/22/31/37/46/55 | Locked, unilateral and boxed constraints plus sliding, rolling and spinning cones in both sign conventions | [Rust](tests/solver_projection.rs) · [Wasm](tests/solver_projection.mjs) | [Generator](../src/tests/rust/solver-sweep.sh) |
| [core-rebind](tests/core-rebind.csv) | 15 × 14 | Three scalar function archives with external IDs, shared operands and two edits | [Rust](tests/core_rebind.rs) · [Wasm](tests/core_rebind.mjs) | [Generator](../src/tests/rust/core-rebind.sh) |
| [core-rebind-defaults](tests/core-rebind-defaults.csv) | 36 × 4 | Default construction and sampling of nine named Chrono scalar classes | [Rust](tests/core_rebind.rs) · [Wasm](tests/core_rebind.mjs) | [Generator](../src/tests/rust/core-rebind.sh) |
| [ancf-cable](tests/ancf-cable.csv) | 50 × 54 | Nonlinear gravity sag, damping, a changing tip force and fixed-root reactions | [Rust](tests/ancf_cable.rs) · [Wasm](tests/ancf_cable.mjs) | [Generator](../src/tests/rust/ancf-cable.sh) |
| [archive-pjacobi](tests/archive-pjacobi.csv) | 32 × 32 | Projected Jacobi motor motion, reaction initialization and warm and cold checkpoint continuation | [Rust](tests/archive_pjacobi.rs) · [Wasm](tests/archive_pjacobi.mjs) | [Generator](../src/tests/rust/archive-pjacobi.sh) |
| [core-single](tests/core-single.csv) | 64 × 56 | Single-precision normalization, arithmetic, quaternions and rotation matrices | [Rust](tests/core_single.rs) · [Wasm](tests/core_single.mjs) | [Generator](../src/tests/rust/core-single.sh) |
| [implicit-archive](tests/implicit-archive.csv) | 336 × 45 | Three Euler methods and two trapezoidal methods on slider assemblies after JSON reload | [Rust](tests/implicit_archive.rs) · [Wasm](tests/implicit_archive.mjs) | [Generator](../src/tests/rust/implicit-archive.sh) |
| [mesh-grazing](tests/mesh-grazing.csv) | 36 × 37 | Rotating triangles under load, coarse misses, resolved impacts and a near miss | [Rust](tests/mesh_grazing.rs) · [Wasm](tests/mesh_grazing.mjs) | [Generator](../src/tests/rust/mesh-grazing.sh) |
| [multicore-rectangular](tests/multicore-rectangular.csv) | 28 × 36 | Four rectangular matrix products in float and double | [Rust](tests/multicore_rectangular.rs) · [Wasm](tests/multicore_rectangular.mjs) | [Generator](../src/tests/rust/multicore-rectangular.sh) |
| [multicore-mixed](tests/multicore-mixed.csv) | 10 × 48 | Mixed-precision signed SVD and polar factors against Eigen and Chrono products | [Rust](tests/multicore_rectangular.rs) · [Wasm](tests/multicore_rectangular.mjs) | [Generator](../src/tests/rust/multicore-rectangular.sh) |
| [vsg-offscreen](tests/vsg-offscreen.csv) | 6 × 516 | Visibility, instance transforms and Vulkan color frames across six updates | [Rust](tests/vsg_offscreen.rs) · [Wasm](tests/vsg_offscreen.mjs) | [Generator](../src/tests/rust/vsg-offscreen.sh) |
| [vsg-buffers](tests/vsg-buffers.csv) | 72 × 16 | Indexed and expanded mesh streams used by the VSG draw commands | [Rust](tests/vsg_offscreen.rs) · [Wasm](tests/vsg_offscreen.mjs) | [Generator](../src/tests/rust/vsg-offscreen.sh) |
| [vsg-wave-pixels](tests/vsg-wave-pixels.csv) | 8 × 514 | Eight offscreen Vulkan wave frames including reset | [Rust](tests/vsg_wave.rs) · [Wasm](tests/vsg_wave.mjs) | [Generator](../src/tests/rust/vsg-offscreen.sh) |
| [archive-orbit](tests/archive-orbit.csv) | 88 × 18 | BB, ADMM and APGD motor archives, six round trips and two stalled cases | [Rust](tests/archive_orbit.rs) · [Wasm](tests/archive_orbit.mjs) | [Generator](../src/tests/rust/archive-orbit.sh) |
| [multicore-bin](tests/multicore-bin.csv) | 271 × 36 | ChSystemMulticoreNSC on the bin of demo_MCORE_ballsNSC and a translating bin prescribed by `setBody`, `SystemNsc` from shapes (error 4.4e-16 native, 1.1e-14 Wasm) | [Rust](tests/multicore_bin.rs) · [Wasm](tests/multicore_bin.mjs) | [Generator](../src/tests/rust/multicore-bin.sh) |
| [multicore-smc](tests/multicore-smc.csv) | 508 × 82 | ChIterativeSolverMulticoreSMC contact forces (function_CalcContactForces) of the Hooke, Hertz, plain Coulomb and Flores models with constant, DMT and Perko adhesion, user or material coefficients, no, one-step and multistep tangential displacement, rolling and spinning resistance and a full history | [Rust](tests/multicore_smc.rs) · [Wasm](tests/multicore_smc.mjs) | [Generator](../src/tests/rust/multicore-smc.sh) |
| [multicore-smc-history](tests/multicore-smc-history.csv) | 2235 × 5/10/13/18/23 | ChIterativeSolverMulticoreSMC::ProcessContacts over 12 steps of Hertz, Hooke and Flores multistep histories on 24 bodies: contacts that end and start again, a separated contact, and 21 contacts on one body that overflow, release and refill its 20 slots; per-body totals, overflow counts and every slot in use | [Rust](tests/multicore_smc_history.rs) · [Wasm](tests/multicore_smc_history.mjs) | [Generator](../src/tests/rust/multicore-smc-history.sh) |
| [multicore-solvers](tests/multicore-solvers.csv) | 3669 × 5/6/7/9/10/17/20/37/39/67 | ChSolverMulticoreAPGD, APGDREF, BB, SPGQP, Jacobi, GS, CG and MinRes after 1, 10 and 100 iterations on the Schur problem of one compiled ChSystemMulticoreNSC step (spheres, a box, mixed friction, cohesion and compliance) in the NORMAL, SLIDING and SPINNING layouts and at stages below the layout, with residual histories, and the ChConstraintRigidRigid rows (D^T, M^-1 D, b, E, M_invk, R_full) of the same contacts and bodies with the forces of CalculateContactForces | [Rust](tests/multicore_solvers.rs) · [Wasm](tests/multicore_solvers.mjs) | [Generator](../src/tests/rust/multicore-solvers.sh) |
| [multicore-nsc](tests/multicore-nsc.csv) | 102 × 57/83 | 50 compiled ChSystemMulticoreNSC::DoStepDynamics of a stack of three boxes and two spheres that settles (SLIDING, APGD) and of a sphere with rolling and spinning friction, a spinning box with a full inertia tensor and a second sphere on a slope (SPINNING, BB after ChangeSolverType, three stages): contacts, iterations, residual and every body state | [Rust](tests/multicore_nsc.rs) · [Wasm](tests/multicore_nsc.mjs) | [Generator](../src/tests/rust/multicore-nsc.sh) |
| [multicore-smc-step](tests/multicore-smc-step.csv) | 153 × 61/80/118 | 50 compiled ChSystemMulticoreSMC::DoStepDynamics of a stack of three boxes and two spheres (Hertz, MultiStep, constant adhesion), of a sphere, a spinning box with products of inertia and a second sphere on a slope (Hooke from user coefficients, OneStep, DMT adhesion, diagonal inertia) and of two spheres that bounce off a floor (Flores, MultiStep history freed when the contacts end, Perko adhesion): contacts, history overflows, every body state and GetBodyContactForce and GetBodyContactTorque | [Rust](tests/multicore_smc_step.rs) · [Wasm](tests/multicore_smc_step.mjs) | [Generator](../src/tests/rust/multicore-smc-step.sh) |
| [multicore-bilateral](tests/multicore-bilateral.csv) | 204 × 62/238 | 200 compiled steps of a chain on spherical and revolute ChLinkLock joints (one row on the fixed body, one with the higher body index first, one created with a gap) that swings onto a floor, each replayed from the state before it with the link rows of the system descriptor: ChSystemMulticoreNSC with APGD after a NORMAL stage and 100 MINRES stabilization iterations, BB in SPINNING without stabilization or clamp, Gauss-Seidel with diagonal inertia, and ChSystemMulticoreSMC with 50 stabilization iterations: contacts, iterations, residual, every body state and the Lagrange multipliers; the rows computed by `LinkLock` from the links (error 0), and each scene run from its initial state with its three links alone (error 0, native and Wasm) | [Rust](tests/multicore_bilateral.rs) · [Wasm](tests/multicore_bilateral.mjs) | [Generator](../src/tests/rust/multicore-bilateral.sh) |
| [multicore-shafts](tests/multicore-shafts.csv) | 202 × 74/120/362/408 | 200 compiled steps with ChShaft elements, each replayed from the state before it: ChSystemMulticoreNSC (APGD in SLIDING, 40 MINRES stabilization iterations) with seven shafts joined by ChShaftsGear, ChShaftsPlanetary, ChShaftsGearbox (direction kept unnormalized), two ChShaftsGearboxAngled and ChShaftBodyRotation, a housing box on a floor, a sphere on a ChLinkMotorRotationSpeed (its variable column) and eight particles whose columns follow the shaft and motor columns; ChSystemMulticoreSMC with the same items and an eighth fixed shaft geared to the first (compiled M^-1, compiled_quirks): contacts, rigid-particle contacts, particle pairs, iterations, residual, the rows of the items, every body, shaft, motor and particle state and every multiplier (error 0 native and Wasm) | [Rust](tests/multicore_shafts.rs) · [Wasm](tests/multicore_shafts.mjs) | [Generator](../src/tests/rust/multicore-shafts.sh) |
| [multicore-items](tests/multicore-items.csv) | 320 × 68 | 160 compiled steps with the items of AddOtherPhysicsItem that apply loads and with ChShaftBodyTranslation, in ChSystemMulticoreNSC and ChSystemMulticoreSMC, each replayed from the state before it and followed by a second step: ChShaftsMotorLoad with a ramp, ChShaftsAppliedTorque, ChShaftsTorsionSpring, ChShaftsThermalEngine, ChShaftsTorqueConverter (stall to coupling, reverse flow, wrong direction), and a ChLoadContainer with a ChLoadBodyForce in body and in world axes and a ChLoadBodyTorque; as compiled, where the row of the translation and the loads of the container are ignored (compiled_quirks), and with the real classes made visible to the system: the row, every body and shaft state, the reactions and the multipliers (largest error 1.8e-15 native, 6.8e-17 Wasm) | [Rust](tests/multicore_items.rs) · [Wasm](tests/multicore_items.mjs) | [Generator](../src/tests/rust/multicore-items.sh) |
| [multicore-run](tests/multicore-run.csv) | 1067 × 5/6/7/8/15 | What ChSystemMulticore keeps about its run, in ChSystemMulticoreNSC and ChSystemMulticoreSMC: the runs of every timer in 12 compiled steps with and without a contact and a shaft gear and with SolveSystem, 1040 calls of RecomputeThreads under four pairs of limits, SetNumThreads, the callbacks of SetContactContainer and the values of LoggingLevel; [its text](tests/multicore-run.txt) is PrintStepStats of both systems for given times (counts and texts equal, times within 1e-15 s) | [Rust](tests/multicore_run.rs) · [Wasm](tests/multicore_run.mjs) | [Generator](../src/tests/rust/multicore-run.sh) |
| [multicore-smc-roll](tests/multicore-smc-roll.csv) | 81 × 42 | 80 compiled ChSystemMulticoreSMC::DoStepDynamics of a box spinning on a floor on its four lower corners with rolling and spinning friction (Hertz, MultiStep): the shared history slot whose compiled duration grows a step per contact point, given by compiled_quirks; every state and body force (bit for bit native and Wasm), and the documented growth parts from the second step | [Rust](tests/multicore_smc_step.rs) · [Wasm](tests/multicore_smc_step.mjs) | [Generator](../src/tests/rust/multicore-smc-roll.sh) |
| [multicore-contacts](tests/multicore-contacts.csv) | 316 × 10/29 | ChContactContainerMulticore::ReportAllContacts (bodies, points, contact plane, distance, effective radius, force and torque in the contact frame) and GetContactableForce / GetContactableTorque of every body, every 10 steps of the two ChSystemMulticoreNSC scenes of multicore-nsc and of the stack and slope of multicore-smc-step, whose replays (multicore_smc_step.rs and .mjs) check the SMC rows | [Rust](tests/multicore_nsc.rs) · [Wasm](tests/multicore_nsc.mjs) | [Generator](../src/tests/rust/multicore-contacts.sh) |
| [multicore-settings](tests/multicore-settings.csv) | 459 × 62/75/88 | 50 compiled ChSystemMulticoreNSC steps each, replayed continuously, with cache_step_length (APGD in SLIDING with a NORMAL stage, BB in SPINNING, SPGQP), use_power_iteration (APGD, BB, SPGQP on four spheres that keep their contacts, one process each), update_rhs (APGD, with the constraint pointer the compiled solver never receives) and compute_N (APGD and Gauss-Seidel in SPINNING): contacts, iterations, residual, the four step lengths and lambda_max of the measures, every body state | [Rust](tests/multicore_settings.rs) · [Wasm](tests/multicore_settings.mjs) | [Generator](../src/tests/rust/multicore-settings.sh) |
| [multicore-mesh-proxy](tests/multicore-mesh-proxy.csv) | 122 × 146 | The moving mesh interface of ChVehicleCosimTerrainNodeGranularOMP (CreateMeshProxy, UpdateMeshProxy): 8 triangle proxy bodies of a rising 3 x 3 vertex mesh, moved with their vertices in shape_data.triangle_rigid before each of 60 compiled steps, under three falling spheres; free proxies in ChSystemMulticoreNSC and fixed ones in ChSystemMulticoreSMC; every body state (bit for bit native and Wasm) | [Rust](tests/multicore_mesh_proxy.rs) · [Wasm](tests/multicore_mesh_proxy.mjs) | [Generator](../src/tests/rust/multicore-mesh-proxy.sh) |
| [multicore-particles](tests/multicore-particles.csv) | 373 × 4/5/6/7/8/9/14/39/41/45/48/51/54/57/60/90/93/96/117/159/162/165/183/189/192/196 | Compiled steps of ChSystemMulticoreNSC with a ChParticleContainer of 27 particles: alone with frictionless contacts and a speed limit, alone with friction, cohesion and compliance, on a fixed floor box under a falling sphere with rigid-particle friction, and that scene with a normal stage below SLIDING (compiled_quirks); every body and particle state, the impulses of all rows, and CalculateContactForces with GetBodyContactForce, GetBodyContactTorque and GetPressureForce after every step (error 0, native and Wasm) | [Rust](tests/multicore_particles.rs) · [Wasm](tests/multicore_particles.mjs) | [Generator](../src/tests/rust/multicore-particles.sh) |
| [multicore-measures](tests/multicore-measures.csv) | 207 × 7/8/9/17/18/20/27/29/36/42/48/55/60/62/66/77/147/225 | The settings_container of ChSystemMulticoreNSC and ChSystemMulticoreSMC after the constructor and each of 10 compiled steps (a sphere and a box on a floor, a jointed pendulum, geared shafts and particles), with collision_measures, solver_measures and their histories, GetResidual, ComputeMassMatrix, ChConstraintRigidRigid::Dx and D_Tx, ct_body_map, GetBodyAppliedForce and GetBodyAppliedTorque, CalculateConstraintViolation, the entity counts, SolveSystem, and AssembleSystem of a pendulum (error 8.5e-16 native and Wasm) | [Rust](tests/multicore_measures.rs) · [Wasm](tests/multicore_measures.mjs) | [Generator](../src/tests/rust/multicore-measures.sh) |
| [multicore-callbacks](tests/multicore-callbacks.csv) | 126 × 29/56/76/86/101 | 15 compiled steps each of ChSystemMulticoreNSC and ChSystemMulticoreSMC with SetMaterialCompositionStrategy, with RegisterAddContactCallback and with AddContact from a custom collision callback: the composite materials, the callback arguments and every body state (bit for bit native and Wasm) | [Rust](tests/multicore_callbacks.rs) · [Wasm](tests/multicore_callbacks.mjs) | [Generator](../src/tests/rust/multicore-callbacks.sh) |
| [multicore-export](tests/multicore-export.csv) | 147 × 5/6/13/14/16/18/23/24/27/28/29/39/41/42/46 | The text of ChMulticoreDataManager::OutputEigenVector, OutputEigenMatrix and PrintMatrix for the matrices of a ChSystemMulticoreNSC step and of ChTimerMulticore::PrintReport, line by line (equal bytes native and Wasm) | [Rust](tests/multicore_export.rs) · [Wasm](tests/multicore_export.mjs) | [Generator](../src/tests/rust/multicore-export.sh) |
| [multicore-constraint-utils](tests/multicore-constraint-utils.csv) | 13 × 23/28/37/46/55/61/70/88 | The sparse matrix helpers of ChConstraintUtils.h (AppendRow3, AppendRow6 and their weak forms, SetRow3, SetRow6, SetRow3Weak, SetCol3, SetCol6), every stored entry after each call, and Compute_Jacobian_Rolling (bit for bit native and Wasm) | [Rust](tests/multicore_constraint_utils.rs) · [Wasm](tests/multicore_constraint_utils.mjs) | [Generator](../src/tests/rust/multicore-constraint-utils.sh) |
| [multicore-container](tests/multicore-container.csv) | 44 × 10/97 | The constructor values of the ChParticleContainer and ChFluidContainer fields that no step reads (nu, youngs_modulus, hardening_coefficient, lame_lambda, lame_mu, theta_s, theta_c, alpha_flip), and 20 compiled steps of ChSystemMulticoreNSC with each container beside a resting sphere and a pendulum on a ChLinkLockSpherical: start_row, constraint and contact counts, iterations, residual and every state, with SetPos and SetPosDt between steps (bit for bit native and Wasm) | [Rust](tests/multicore_container.rs) · [Wasm](tests/multicore_container.mjs) | [Generator](../src/tests/rust/multicore-container.sh) |
| [multicore-fluid](tests/multicore-fluid.csv) | 483 × 30/57/60/66/90/96/111/183/196 | 40 compiled steps of ChSystemMulticoreNSC with a ChFluidContainer of 27 particles after demo_MCORE_fluidNSC: alone with artificial pressure, alone with viscous rows, and on a fixed floor box under a falling sphere with rigid-particle friction; every body and particle state, the impulses of all rows (boundary, density, viscous) the densities, and CalculateContactForces with GetBodyContactForce, GetBodyContactTorque and GetFluidForce after every step, with the in-place density normalization of compiled_quirks (largest error 1.4e-17 native; in Wasm bit for bit over the first five steps, then a few ulps, at most 6.8e-13 on densities near 1000; declared tolerance 1e-12) | [Rust](tests/multicore_fluid.rs) · [Wasm](tests/multicore_fluid.mjs) | [Generator](../src/tests/rust/multicore-fluid.sh) |
| [multicore-fluid-kernels](tests/multicore-fluid-kernels.csv) | 81 × 30 | Every function of ChFluidKernels.h (N, cubic spline and gradient, poly6 and gradient, spiky and gradient, unnormalized spiky and gradient, viscosity, its Laplacian, the constraint-fluid kernel, the poly6 Laplacian) at three smoothing lengths, three directions and nine distances from 0.03 h to 2.5 h | [Rust](tests/multicore_fluid_kernels.rs) · [Wasm](tests/multicore_fluid_kernels.mjs) | [Generator](../src/tests/rust/multicore-fluid-kernels.sh) |
| [multicore-cg-restart](tests/multicore-cg-restart.csv) | 5 × 10/787 | ChSolverMulticoreCG from zero for 100, 101, 150 and 400 iterations, past its restart at 100, on the Schur problem (SLIDING) of one compiled ChSystemMulticoreNSC step on a lattice of 100 touching spheres of alternating mass; the replays build the problem with a SystemNsc step of the same scene (CG through ChangeSolverType, compiled_quirks) and compare the impulses and the residual bit for bit | [Rust](tests/multicore_solvers.rs) · [Wasm](tests/multicore_solvers.mjs) | [Generator](../src/tests/rust/multicore-cg-restart.sh) |
| [parser-cable-motion](tests/parser-cable-motion.csv) | 20 × 117 | Gravity, nodal force and release on both cables of the YAML demo | [Rust](tests/parser_cable_motion.rs) · [Wasm](tests/parser_cable_motion.mjs) | [Generator](../src/tests/rust/parser-cable.sh) |
| [vsg-perspective](tests/vsg-perspective.csv) | 9 × 1029 | Perspective clipping, reversed depth and RGBA from a Vulkan render pass | [Rust](tests/vsg_perspective.rs) · [Wasm](tests/vsg_perspective.mjs) | [Generator](../src/tests/rust/vsg-offscreen.sh) |
| [vsg-display](tests/vsg-display.csv) | 2289 × 3/4/5/7/9/11/13/14/15/16 | Vehicle and mouse cameras, point-to-point frames and finite element display meshes with colored values. The defaults of ChVisualSystem::Settings are in [assets-visual-settings.txt](tests/assets-visual-settings.txt): [native replay](tests/assets_visual_settings.rs) · [Wasm replay](tests/assets_visual_settings.mjs) · [generator](../src/tests/rust/assets-visual-settings.sh). The enumerations, the counters of three attached systems and the real-time factor of ChVisualSystem are in [assets-visual-system.txt](tests/assets-visual-system.txt): [native replay](tests/assets_visual_system.rs) · [Wasm replay](tests/assets_visual_system.mjs) · [generator](../src/tests/rust/assets-visual-system.sh). The archives of the 21 serializable classes of chrono/assets and the symbols that ChVisualShapeFEA draws for each glyph type are the 57 texts of [assets-archive.txt](tests/assets-archive.txt), with the symbol inputs in [assets-archive-fea.csv](tests/assets-archive-fea.csv): [native replay](tests/assets_archive.rs) · [Wasm replay](tests/assets_archive.mjs) · [generator](../src/tests/rust/assets-archive.sh) | [Rust](tests/vsg_display.rs) · [Wasm](tests/vsg_display.mjs) | [Generator](../src/tests/rust/vsg-display.sh) |
| [vsg-builder](tests/vsg-builder.csv) | 1050 × 3/5/6/9/15 | The buffers of the real ChShapeBuilderVSG.cpp over stand-in VSG headers: primitive shapes with 24 and 10 divisions, NURBS surfaces, triangle meshes with vertex colors and with materials, frame symbols, lines, paths, the segment, the spring and the grid | [Rust](tests/vsg_builder.rs) · [Wasm](tests/vsg_builder.mjs) | [Generator](../src/tests/rust/vsg-builder.sh) |
| [vsg-plugins](tests/vsg-plugins.csv) | 1043 × 3/4/6/7/8/15/20/25/27/77/154 | Force networks, vibration modes and reduced flexible bodies of the VSG plugins | [Rust](tests/vsg_plugins.rs) · [Wasm](tests/vsg_plugins.mjs) | [Generator](../src/tests/rust/vsg-plugins.sh) |
| [vsg-shapes](tests/vsg-shapes.csv) | 6865 × 5/10 | Vertex and index buffers of ten VSG display shapes and four Irrlicht barrels | [Rust](tests/vsg_shapes.rs) · [Wasm](tests/render_scene.mjs) | [Generator](../src/tests/rust/vsg-shapes.sh) |
| [profile-cursor](tests/profile-cursor.csv) | 14 × 10 | Independent profiler traversal, invalid selection, parent identity and elapsed time | [Rust](tests/profile.rs) · [Wasm](tests/profile.mjs) | [Generator](../src/tests/rust/profile.sh) |
| [explicit-archive](tests/explicit-archive.csv) | 288 × 14 | Six explicit integrators, stage counts, penalty settings and restart from 18 archives | [Rust](tests/explicit_archive.rs) · [Wasm](tests/explicit_archive.mjs) | [Generator](../src/tests/rust/explicit-archive.sh) |
| [mesh-balance](tests/mesh-balance.csv) | 96 × 76 | Rolling and spinning friction, external loads and per-body impulse balance over six insertion orders | [Rust](tests/mesh_balance.rs) · [Wasm](tests/mesh_balance.mjs) | [Generator](../src/tests/rust/mesh-balance.sh) |
| [multicore-resistance](tests/multicore-resistance.csv) | 132 × 39/51/63 | Rotating boundaries prescribed by `setBody`, contact couples and the zero-spinning-coefficient case, `SystemNsc` with PRIMS (error 4.0e-15) | [Rust](tests/multicore_resistance.rs) · [Wasm](tests/multicore_resistance.mjs) | [Generator](../src/tests/rust/multicore-resistance.sh) |
| [parser-cable-spatial](tests/parser-cable-spatial.csv) | 16 × 188 | Oblique cable motion with XYZ loading, eccentric supports and slope constraints | [Rust](tests/parser_cable_spatial.rs) · [Wasm](tests/parser_cable_spatial.mjs) | [Generator](../src/tests/rust/parser-cable.sh) |
| [shaft-sweep](tests/shaft-sweep.csv) | 128 × 50 | PSOR and projected Jacobi with active shaft variables, reversal and warm reactions | [Rust](tests/shaft_sweep.rs) · [Wasm](tests/shaft_sweep.mjs) | [Generator](../src/tests/rust/shaft-sweep.sh) |
| [slider-assembly-jacobian](tests/slider-assembly-jacobian.csv) | 280 × 69 | Retained and automatic HHT tangent updates with rejected attempts and forced setup | [Rust](tests/hht_jacobian.rs) · [Wasm](tests/hht_jacobian.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [thread-team](tests/thread-team.csv) | 44 × 10 | Chrono thread queries and ordered work partitions with and without OpenMP | [Rust](tests/thread_team.rs) · [Wasm](tests/thread_team.mjs) | [Generator](../src/tests/rust/thread-team.sh) |
| [blender-scene](tests/blender-scene.csv) | 4 × 38 | Cameras, point lights, mesh transforms and Blender frame settings | [Rust](tests/blender_scene.rs) · [Wasm](tests/blender_scene.mjs) | [Generator](../src/tests/rust/blender-scene.sh) |
| [blender-names](tests/blender-names.csv) | 16 × 2/3 | ChBlender file names read from the compiled class after each call: a base path, script and picture names, start frame 3, two scripts (the second '/' of the base path), each with the frame script that ExportScript writes, and three frames, then the defaults; the render path line of the assets script; SetShowCOGs members and equal assets with and without COGs | [Rust](tests/blender_names.rs) · [Wasm](tests/blender_names.mjs) | [Generator](../src/tests/rust/blender-names.sh) |
| [core-single-frames](tests/core-single-frames.csv) | 48 × 113 | Planar floats, integer scaling, coordinate composition and single-precision wrench transforms | [Rust](tests/core_single_frames.rs) · [Wasm](tests/core_single_frames.mjs) | [Generator](../src/tests/rust/core-single-frames.sh) |
| [euler-beam](tests/euler-beam.csv) | 30 × 91 | Circular and rectangular corotating beams with reversed tip force and torque | [Rust](tests/euler_beam.rs) · [Wasm](tests/euler_beam.mjs) | [Generator](../src/tests/rust/euler-beam.sh) |
| [mesh-bb-trace](tests/mesh-bb-trace.csv) | 114 × 80 | Loaded mesh solver iteration budgets, retained candidates and mass sensitivity | [Rust](tests/mesh_balance.rs) · [Wasm](tests/mesh_balance.mjs) | [Generator](../src/tests/rust/mesh-bb-trace.sh) |
| [mesh-bb-history](tests/mesh-bb-history.csv) | 2760 × 6 | Running residual and change in contact multiplier after each recorded sweep | [Rust](tests/mesh_balance.rs) · [Wasm](tests/mesh_balance.mjs) | [Generator](../src/tests/rust/mesh-bb-trace.sh) |
| [multicore-inertia](tests/multicore-inertia.csv) | 144 × 31/43/85/97 | Free box with full inertia and sphere contacts, `SystemNsc` with PRIMS (error 8.0e-15) | [Rust](tests/multicore_inertia.rs) · [Wasm](tests/multicore_inertia.mjs) | [Generator](../src/tests/rust/multicore-inertia.sh) |
| [shaft-coupled-sweep](tests/shaft-coupled-sweep.csv) | 128 × 45 | Warm shaft and gearbox sweeps with asymmetric housing, clutch and displaced slider | [Rust](tests/shaft_coupled_sweep.rs) · [Wasm](tests/shaft_coupled_sweep.mjs) | [Generator](../src/tests/rust/shaft-coupled-sweep.sh) |
| [blender-contacts](tests/blender-contacts.csv) | 15 × 40 | Blender contact positions, frames, force vectors and glyph settings for three styles | [Rust](tests/blender_contacts.rs) · [Wasm](tests/blender_contacts.mjs) | [Generator](../src/tests/rust/blender-contacts.sh) |
| [euler-beam-offset](tests/euler-beam-offset.csv) | 30 × 97 | Rotated elasticity, eccentric section centers and force and torque at a clamp | [Rust](tests/euler_beam.rs) · [Wasm](tests/euler_beam.mjs) | [Generator](../src/tests/rust/euler-beam.sh) |
| [explicit-slider](tests/explicit-slider.csv) | 288 × 37 | Direct and diagonal penalty acceleration solves across six explicit methods and two joint types | [Rust](tests/explicit_slider.rs) · [Wasm](tests/explicit_slider.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [explicit-slider-bias](tests/explicit-slider-bias.csv) | 24 × 23 | Symmetric and look-ahead constraint acceleration corrections at moving supports | [Rust](tests/explicit_slider.rs) · [Wasm](tests/explicit_slider.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [shaft-speed-reference](tests/shaft-speed-reference.csv) | 48 × 37 | Independent motor reference motion, gear reactions and restore after every step | [Rust](tests/shaft_speed_reference.rs) · [Wasm](tests/shaft_speed_reference.mjs) | [Generator](../src/tests/rust/shaft-speed-reference.sh) |
| [solver-edit](tests/solver-edit.csv) | 9 × 7/36 | Default descriptor and eight full variable and constraint edits with changes in active sets | [Rust](tests/solver_edit.rs) · [Wasm](tests/solver_edit.mjs) | [Generator](../src/tests/rust/solver-edit.sh) |
| [core-quadrature-report](tests/core-quadrature-report.csv) | 3 × 624/1524/1682 | Bytes of three original Gauss–Legendre table reports with local indexing and classic stream formatting | [Rust](tests/core_quadrature.rs) · [Wasm](tests/core_quadrature.mjs) | [Generator](../src/tests/rust/core-quadrature.sh) |
| [archive-multi](tests/archive-multi.csv) | 52 × 32 | Joint convergence of BB, ADMM and APGD on two rotors and checkpoint continuation | [Rust](tests/archive_multi.rs) · [Wasm](tests/archive_multi.mjs) | [Generator](../src/tests/rust/archive-multi.sh) |
| [joint-power](tests/joint-power.csv) | 256 × 36 | Effort, speed, power and integrated work on moving motor supports | [Rust](tests/joint_power.rs) · [Wasm](tests/joint_power.mjs) | [Generator](../src/tests/rust/joint-power.sh) |
| [multicore-assembly](tests/multicore-assembly.csv) | 192 × 41/59/77/113/129/147/165/185/201/237 | Coupled rotating boxes with sphere impacts and changing contact manifolds, `SystemNsc` with PRIMS (error 3.3e-15) | [Rust](tests/multicore_assembly.rs) · [Wasm](tests/multicore_assembly.mjs) | [Generator](../src/tests/rust/multicore-assembly.sh) |
| [projected-slider](tests/projected-slider.csv) | 288 × 42 | Velocity projection for six explicit predictors with lumped PSOR | [Rust](tests/projected_slider.rs) · [Wasm](tests/projected_slider.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [euler-beam-rayleigh](tests/euler-beam-rayleigh.csv) | 15 × 97 | Rayleigh inertia with a combination of point, distributed and reversing tip loads | [Rust](tests/euler_beam.rs) · [Wasm](tests/euler_beam.mjs) | [Generator](../src/tests/rust/euler-beam.sh) |
| [euler-beam-sections](tests/euler-beam-sections.csv) | 225 × 23 | Section positions, rotations, elastic forces and moments in five transient trajectories | [Rust](tests/euler_beam.rs) · [Wasm](tests/euler_beam.mjs) | [Generator](../src/tests/rust/euler-beam.sh) |
| [core-mapped](tests/core-mapped.csv) | 48 × 49 | Mutable components, assignments from vector expressions and overlapping reads in WXYZ order | [Rust](tests/core_mapped.rs) · [Wasm](tests/core_mapped.mjs) | [Generator](../src/tests/rust/core-mapped.sh) |
| [assembly-analysis](tests/assembly-analysis.csv) | 70 × 54 | Bilateral assembly on drifting sliders with position, velocity and acceleration masks | [Rust](tests/assembly_analysis.rs) · [Wasm](tests/assembly_analysis.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [archive-chain](tests/archive-chain.csv) | 48 × 32 | Motor trees with a moving carrier, four coupled solves and C++ checkpoint continuation | [Rust](tests/archive_multi.rs) · [Wasm](tests/archive_multi.mjs) | [Generator](../src/tests/rust/archive-multi.sh) |
| [blender-deform](tests/blender-deform.csv) | 8 × 54/69/93 | Shared mutable triangle meshes with per-frame geometry and material data | [Rust](tests/blender_deform.rs) · [Wasm](tests/blender_deform.mjs) | [Generator](../src/tests/rust/blender-deform.sh) |
| [blender-list](tests/blender-list.csv) | 12 × 16 | Changing owner membership, empty frames, reselection and shared static assets | [Rust](tests/blender_list.rs) · [Wasm](tests/blender_list.mjs) | [Generator](../src/tests/rust/blender-list.sh) |
| [mesh-power](tests/mesh-power.csv) | 80 × 45/57 | Power and work on a reversing plate and a spinning tip with sliding and direct couples | [Rust](tests/mesh_power.rs) · [Wasm](tests/mesh_power.mjs) | [Generator](../src/tests/rust/mesh-power.sh) |
| [vehicle-lane](tests/vehicle-lane.csv) | 87 × 52 | Feedback lane change, automatic shifting, hub brakes and reacceleration over 3,200 steps | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_lane.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [euler-frame](tests/euler-frame.csv) | 22 × 184/219 | Welded Euler branches and closed frames with joint and clamp reactions | [Rust](tests/euler_frame.rs) · [Wasm](tests/euler_frame.mjs) | [Generator](../src/tests/rust/euler-frame.sh) |
| [core-matrix-single](tests/core-matrix-single.csv) | 32 × 481 | Single-precision 6 by 6 products, transpose and rectangular row-major and column-major block transfers | [Rust](tests/core_matrix_single.rs) · [Wasm](tests/core_matrix_single.mjs) | [Generator](../src/tests/rust/core-matrix-single.sh) |
| [archive-hinge](tests/archive-hinge.csv) | 36 × 37 | Passive Z rotation in a generic mate, driven carriers, signed reactions and C++ restart | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [system-assembly](tests/system-assembly.csv) | 70 × 42 | Assembly accuracy diagnostics, direct and iterative solves, seven masks and moving supports | [Rust](tests/system_assembly.rs) · [Wasm](tests/system_assembly.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [system-kinematics](tests/system-kinematics.csv) | 78 × 40 | Signed kinematic steps, adjusted frame intervals, no-ops, early exits and dynamics continuation | [Rust](tests/system_kinematics.rs) · [Wasm](tests/system_kinematics.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [blender-commands](tests/blender-commands.csv) | 20 × 4 | Custom assets script, frame data and body commands with a removed body and a background that the compiled class never writes | [Rust](tests/blender_commands.rs) · [Wasm](tests/blender_commands.mjs) | [Generator](../src/tests/rust/blender-commands.sh) |
| [blender-links](tests/blender-links.csv) | 8 × 19 | World frames of both local mate anchors under changing owner poses | [Rust](tests/blender_links.rs) · [Wasm](tests/blender_links.mjs) | [Generator](../src/tests/rust/blender-links.sh) |
| [euler-support](tests/euler-support.csv) | 65 × 225 | Translating and rotating supports, including reversals, sudden stops and work rates | [Rust](tests/euler_frame.rs) · [Wasm](tests/euler_frame.mjs) | [Generator](../src/tests/rust/euler-frame.sh) |
| [mesh-power-group](tests/mesh-power-group.csv) | 80 × 81/94/107 | Contact force, moment, direct couples and work during collision mask changes and restarts | [Rust](tests/mesh_power_group.rs) · [Wasm](tests/mesh_power_group.mjs) | [Generator](../src/tests/rust/mesh-power-group.sh) |
| [tire-braking](tests/tire-braking.csv) | 258 × 31 | TMeasy longitudinal and lateral slip, hub brake, loss of contact and landing | [Rust](tests/tire_braking.rs) · [Wasm](tests/tire_braking.mjs) | [Generator](../src/tests/rust/tire-tmeasy.sh) |

For [Blender mate frames](tests/blender_links.rs), the original exporter
refers to two plural names while the importer sets the singular names.
Unmodified playback raised `NameError`. The C++ image comparison supplied
the two missing globals. The Rust and Wasm exports play without that
adjustment. These comparisons used CPU Cycles in Blender 4.3.2.
| [core-casting](tests/core-casting.csv) | 92 × 3 | Direct upcast registrations and shared identity across single and multiple inheritance | [Rust](tests/core_casting.rs) · [Wasm](tests/core_casting.mjs) | [Generator](../src/tests/rust/core-casting.sh) |
| [core-delaunay](tests/core-delaunay.csv) | 16 × 4/10/13/16/22/34/58/61/91/421/1057/1978 | Bowyer–Watson output in insertion order, triangle winding, connected topology and XY attributes | [Rust](tests/core_delaunay.rs) · [Wasm](tests/core_delaunay.mjs) | [Generator](../src/tests/rust/core-delaunay.sh) |
| [body-applied](tests/body-applied.csv) | 64 × 46 | Generalized body loads for moving meshes, springs, gyroscopic moments and accumulator edits | [Rust](tests/body_applied.rs) · [Wasm](tests/body_applied.mjs) | [Generator](../src/tests/rust/body-applied.sh) |
| [system-dynamics](tests/system-dynamics.csv) | 308 × 40 | Step and frame integration with 14 settings, counter resets and fractional last steps | [Rust](tests/system_dynamics.rs) · [Wasm](tests/system_dynamics.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [tire-locking](tests/tire-locking.csv) | 89 × 36 | An HMMWV brake at a locking hub on four grip zones with release and restart | [Rust](tests/tire_locking.rs) · [Wasm](tests/tire_locking.mjs) | [Generator](../src/tests/rust/tire-tmeasy.sh) |
| [euler-hinge](tests/euler-hinge.csv) | 65 × 247 | Revolute release in a beam assembly with hinge kinematics and reactions | [Rust](tests/euler_frame.rs) · [Wasm](tests/euler_frame.mjs) | [Generator](../src/tests/rust/euler-frame.sh) |
| [core-triangle](tests/core-triangle.csv) | 264 × 40 | Plane and closest-point projection plus exhaustive searches over a deforming mesh | [Rust](tests/core_triangle.rs) · [Wasm](tests/core_triangle.mjs) | [Generator](../src/tests/rust/core-triangle.sh) |
| [mesh-vehicle-surfaces](tests/mesh-vehicle-surfaces.csv) | 23 × 7 | Zero-area filtering on 23 vehicle assets with original triangle IDs, indexed attributes and summed area | [Rust](tests/mesh_vehicles.rs) · [Wasm](tests/mesh_vehicles.mjs) | [Generator](../src/tests/rust/mesh-vehicles.sh) |
| [archive-tilted](tests/archive-tilted.csv) | 36 × 43 | Rotor and hinge axes inclined to principal inertia axes, gyroscopic terms and C++ resume | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [hht-frames](tests/hht-frames.csv) | 104 × 46 | Adaptive frame advances with retry counts, step growth, overshoot and termination | [Rust](tests/hht_frames.rs) · [Wasm](tests/hht_frames.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [euler-pivot](tests/euler-pivot.csv) | 65 × 265 | Offset pivots, transported node reactions and marker positions | [Rust](tests/euler_frame.rs) · [Wasm](tests/euler_frame.mjs) | [Generator](../src/tests/rust/euler-frame.sh) |
| [mesh-vehicle-impact](tests/mesh-vehicle-impact.csv) | 92 × 29 | Mesh probes against all 23 original C++ vehicle assets with four configurations per file | [Rust](tests/mesh_vehicle_impact.rs) · [Wasm](tests/mesh_vehicle_impact.mjs) | [Generator](../src/tests/rust/mesh-vehicle-impact.sh) |
| [archive-loads](tests/archive-loads.csv) | 36 × 49 | Body and world forces, moving application points, reversal and direct torque in JSON archives | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [euler-spring](tests/euler-spring.csv) | 65 × 272 | Welded frame with an actuated rotational spring and damper on a pivot | [Rust](tests/euler_frame.rs) · [Wasm](tests/euler_frame.mjs) | [Generator](../src/tests/rust/euler-frame.sh) |
| [euler-winding](tests/euler-winding.csv) | 120 × 6 | Rotational spring winding over multiple turns in both directions | [Rust](tests/euler_frame.rs) · [Wasm](tests/euler_frame.mjs) | [Generator](../src/tests/rust/euler-frame.sh) |
| [euler-stiff](tests/euler-stiff.csv) | 65 × 344 | Stiff rotational spring on an offset joint with the stiffness and damping matrices | [Rust](tests/euler_frame.rs) · [Wasm](tests/euler_frame.mjs) | [Generator](../src/tests/rust/euler-frame.sh) |
| [hydraulic-applied](tests/hydraulic-applied.csv) | 48 × 48 | Force and torque after updating body poses using externally supplied C++ hydraulic states | [Rust](tests/hydraulic_applied.rs) · [Wasm](tests/hydraulic_applied.mjs) | [Generator](../src/tests/rust/hydraulic-applied.sh) |
| [hydraulic-implicit](tests/hydraulic-implicit.csv) | 48 × 49 | Closed-loop implicit Euler update for two hydraulic circuits without supplied states | [Rust](tests/hydraulic_implicit.rs) · [Wasm](tests/hydraulic_implicit.mjs) | [Generator](../src/tests/rust/hydraulic-implicit.sh) |
| [external-dynamics](tests/external-dynamics.csv) | 3261 × 4/5/6/7/8/11/12/13/14 | ChExternalDynamicsODE and ChExternalDynamicsDAE in a ChSystemSMC with SparseLU next to a free body: Van der Pol (plain, stiff with finite-difference and analytic Jacobians), a stiff linear system, a pendulum in explicit and implicit form (stiff, rheonomous, finite-difference and analytic Ct and Jacobians) and a unit-complex rotor, each with EULER_IMPLICIT_LINEARIZED, EULER_EXPLICIT_II, RUNGE_KUTTA, HEUN and LEAPFROG for 80 steps, and the protected hooks of both classes | [Rust](tests/external_dynamics.rs) · [Wasm](tests/external_dynamics.mjs) | [Generator](../src/tests/rust/external-dynamics.sh) |
| [particle-cloud](tests/particle-cloud.csv) | 3008 × 16/19 | ChParticleCloud of spheres in a ChSystemSMC with the Hooke law of ChContactForcePhysicalSMC on a fixed box and exact sphere-plane and sphere-sphere witnesses: a dropped spinning particle and two that collide, products of inertia with a user force and torque and both speed limits, a fixed cloud next to a cloud without collision, ResizeNparticles, SetParticlePositions, ForceToRest, SetMass and SetInertiaXX during the run, 300 steps of 1 ms each, and the getters of each cloud | [Rust](tests/particle_cloud.rs) · [Wasm](tests/particle_cloud.mjs) | [Generator](../src/tests/rust/particle-cloud.sh) |
| [conveyor](tests/conveyor.csv) | 2402 × 16/17 | ChConveyor with a fixed truss turned so that its belt faces up, in a ChSystemSMC with the Hooke law of ChContactForcePhysicalSMC and exact sphere-plane witnesses: a sphere at rest dragged to the belt speed and a dropped spinning sphere, SetPos, SetRot, SetCoordsys and a change of SetConveyorSpeed during the run, 400 steps of 1 ms each, and the getters; the archives and copies of ChParticleCloud and ChConveyor in [15 rows of text](tests/core-cluster-archives.txt): [native replay](tests/core_cluster_archives.rs) · [Wasm replay](tests/core_cluster_archives.mjs) · [generator](../src/tests/rust/core-cluster-archives.sh) | [Rust](tests/conveyor.rs) · [Wasm](tests/conveyor.mjs) | [Generator](../src/tests/rust/conveyor.sh) |
| [core-body-mesh](tests/core-body-mesh.csv) | 56 × 8/11/14/15/16/20/23/27/66/74/110/326 | ChLoadBodyMesh as an object on a free and a fixed body: coordinates, states, Q at two states, K, R and M by differences, residuals, KRM blocks, SetContactMesh and a step; ChLoadBodyForce with its force and point in body and world axes, with and without a modulation | [Rust](tests/core_body_mesh.rs) · [Wasm](tests/core_body_mesh.mjs) | [Generator](../src/tests/rust/core-body-mesh.sh) |
| [core-hydrodynamics](tests/core-hydrodynamics.csv) | 144 × 20/26/41/54/147/226/326/327/432 | ChLoadHydrodynamics in inertial and body axes on bodies with offset reference frames: the residuals and the matrix, 60 steps with ChSolverSparseLU, ChSolverBB and ChSolverAPGD with new blocks and axes at step 31, a revolute joint, a fixed hydrodynamic body as compiled, and a ball that lands and slides on a floor. Scene 31 replays the historical APGD line search on both targets. | [Rust](tests/core_hydrodynamics.rs) · [Wasm](tests/core_hydrodynamics.mjs) | [Generator](../src/tests/rust/core-hydrodynamics.sh) |
| [core-loaders](tests/core-loaders.csv) | 712 × 5/8/9/11/12/14/15/17/18/20/21/24/26/32/33/38/50/56/59/62/66/71/78/79/82/83/89/100/104/133/146/227/578 | Historical C++ at `47d2a9b0d1`. ChLoad with the loaders of ChLoaderU.h, ChLoaderUV.h and ChLoaderUVW.h (distributed with 1 to 10 points, atomic, ChLoaderForceOnSurface, ChLoaderGravity) on an ANCF cable, a hexahedron and its faces, a tetrahedron and its faces, a BST shell, two kinds of nodes and two bodies: Q at two states, the counts and blocks, K and R by differences, the residual and mass hooks, the KRM block and the increment, also behind fixed nodes; the triangle prism as compiled and with its thickness points; two custom loads with a mass matrix behind an inactive block | [Rust](tests/core_loaders.rs) · [Wasm](tests/core_loaders.mjs) | [Generator](../src/tests/rust/core-loaders.sh) |
| [core-node-loads](tests/core-node-loads.csv) | 80 × 8/11/22/25/34/35/38/41/49/55/60/70/119/277 | The load objects of ChLoadsNodeXYZ.h on ChNodeFEAxyz and ChBody: ChLoadNodeXYZ with its loader and Clone, ChLoadNodeXYZForceAbs with four modulations, the spring and bushing classes between two nodes and between a node and a body, and classes derived from ChLoadNodeXYZForce, ChLoadNodeXYZNodeXYZ and ChLoadNodeXYZBody, plain and stiff, with fixed participants, on a ChNodeFEAxyzD and with the default and an own application frame: Q and GetForce after Update and at the state, the frames, K and R by differences, the KRM block and the residual | [Rust](tests/core_node_loads.rs) · [Wasm](tests/core_node_loads.mjs) | [Generator](../src/tests/rust/core-node-loads.sh) |
| [core-load-modulation](tests/core-load-modulation.csv) | 31 × 50 | SetModulationFunction of ChLoadBodyForce, ChLoadBodyTorque and ChLoadBodyBodyTorque with a ChFunctionPoly345, a ChFunctionInterp, a product of a sine and a ramp and a ChFunctionRepeat set between two steps, and on a fixed body: GetForce, GetTorque and the motion of three bodies over 30 steps | [Rust](tests/core_load_modulation.rs) · [Wasm](tests/core_load_modulation.mjs) | [Generator](../src/tests/rust/core-load-modulation.sh) |
| [load-hooks](tests/load-hooks.csv) | 59 × 4/7/9/10/11/15/16/17/39/147 | The hooks of ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia and ChLoadContainer and the ChLoadable of ChBody at one state of a ChSystemNSC with two free bodies and a fixed one: Q, K, R, M (analytic and finite-difference), the residual, Mv, Md and the lumping error, the KRM block and the state increment of an added inertia on a free and on a fixed body, a stiff spring on one body and a spring-damper between two. The regenerated C++ rows check the unperturbed force and accumulated error. Separate compatibility checks retain the behavior at 47d2a9b0d1 (#486, #488, #490, #496) | [Rust](tests/load_hooks.rs) · [Wasm](tests/load_hooks.mjs) | [Generator](../src/tests/rust/load-hooks.sh) |
| [mesh-channel-split](tests/mesh-channel-split.csv) | 10 × 90/106/107/112/126/152/258/387/420/648 | Edge subdivision and marked refinement with corner attributes and seams | [Rust](tests/mesh_channel_split.rs) · [Wasm](tests/mesh_channel_split.mjs) | [Generator](../src/tests/rust/mesh-channel-split.sh) |
| [mesh-repair](tests/mesh-repair.csv) | 7 × 65/71/100/112/130/216 | Weld maps, collapsed and repeated faces and component winding corrections | [Rust](tests/mesh_repair.rs) · [Wasm](tests/mesh_repair.mjs) | [Generator](../src/tests/rust/mesh-repair.sh) |
| [static-relaxing](tests/static-relaxing.csv) | 300 × 41 | Rest resets, retained reactions and time rewind through dynamic relaxation | [Rust](tests/static_relaxing.rs) · [Wasm](tests/static_relaxing.mjs) | [Generator](../src/tests/rust/slider-assembly.sh) |
| [vehicle-stop](tests/vehicle-stop.csv) | 79 × 68 | All four brakes lock and release on split road friction with TMeasy tires and powered restart | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_lane.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [archive-spring](tests/archive-spring.csv) | 36 × 53 | Nonstiff spring and damper on tilted motor and hinge axes, reversal and resumed winding | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [euler-beam-tangent](tests/euler-beam-tangent.csv) | 60 × 241 | Effective member matrices, rotational probes and frame controls through four loaded trajectories | [Rust](tests/euler_beam.rs) · [Wasm](tests/euler_beam.mjs) | [Generator](../src/tests/rust/euler-beam.sh) |
| [euler-section](tests/euler-section.csv) | 121 × 11/13/15/133/237 | ChBeamSectionEuler.h: sectional mass, gyroscopic damping, inertial stiffness and inertial wrench of ten sections with three artificial inertia factors and every switch, setters and defaults of the simple and generic classes, principal moments, and eight free spinning beams | [Rust](tests/euler_section.rs) · [Wasm](tests/euler_section.mjs) | [Generator](../src/tests/rust/euler-section.sh) |
| [hydraulic-crane](tests/hydraulic-crane.csv) | 80 × 61 | Implicit actuator with a pinned boom, spherical payload, lateral loads and joint reactions | [Rust](tests/hydraulic_crane.rs) · [Wasm](tests/hydraulic_crane.mjs) | [Generator](../src/tests/rust/hydraulic-crane.sh) |
| [mesh-hull](tests/mesh-hull.csv) | 46 × 25/31/34/37/40/43/44/46/47/49/52/55/56/58/70/79/115/118/142/148/157/163/184/193 | Support points for 41 vehicle hulls and five reference solids with mass properties | [Rust](tests/mesh_hull.rs) · [Wasm](tests/mesh_hull.mjs) | [Generator](../src/tests/rust/mesh-hull.sh) |
| [mesh-vehicle-edge](tests/mesh-vehicle-edge.csv) | 276 × 32 | Twelve steps per vehicle surface with a swept triangle traversing the edge of a large face | [Rust](tests/mesh_vehicle_impact.rs) · [Wasm](tests/mesh_vehicle_impact.mjs) | [Generator](../src/tests/rust/mesh-vehicle-impact.sh) |
| [static-analysis](tests/static-analysis.csv) | 90 × 28 | Loaded tetrahedron with optional node links under linear and nonlinear static analysis | [Rust](tests/static_analysis.rs) · [Wasm](tests/static_analysis.mjs) | [Generator](../src/tests/rust/static-analysis.sh) |
| [incremental-static](tests/incremental-static.csv) | 52 × 25 | Scaled loads, multiplier history, step reduction and nonconvergence across 52 increments | [Rust](tests/incremental_static.rs) · [Wasm](tests/incremental_static.mjs) | [Generator](../src/tests/rust/static-analysis.sh) |
| [vehicle-ramp](tests/vehicle-ramp.csv) | 47 × 108 | Asymmetric road step, lift-off and tire slip at four wheels through braking and recovery | [Rust](tests/vehicle_free.rs) · [Wasm](tests/vehicle_lane.mjs) | [Generator](../src/tests/rust/vehicle-steering.sh) |
| [archive-torque](tests/archive-torque.csv) | 36 × 56 | Torque motor commands, spindle reactions and checkpointed rotation | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [archive-tsda](tests/archive-tsda.csv) | 36 × 63 | Axial springs between moving body points with archived force and torque loads | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [automatic-static](tests/automatic-static.csv) | 20 × 29 | Velocity and acceleration recovery from prescribed constraint time derivatives | [Rust](tests/automatic_static.rs) · [Wasm](tests/automatic_static.mjs) | [Generator](../src/tests/rust/automatic-static.sh) |
| [rheonomic-static](tests/rheonomic-static.csv) | 90 × 30 | Static equilibrium with imposed motion and inertia on free and linked tetrahedra | [Rust](tests/rheonomic_static.rs) · [Wasm](tests/rheonomic_static.mjs) | [Generator](../src/tests/rust/static-analysis.sh) |
| [bullet-queries](tests/bullet-queries.csv) | 72 × 32 | Point, line and segment tests against box, plane and cylinder features | [Rust](tests/bullet_queries.rs) · [Wasm](tests/bullet_queries.mjs) | [Generator](../src/tests/rust/bullet-queries.sh) |
| [cylinder-floor](tests/cylinder-floor.csv) | 695 × 22 | Bullet contacts of a cylinder on a box floor: 30 static poses, also against the analytic contacts, and two rolling sequences of 120 steps with the persistent manifold, each step to 2e-16 | [Rust](tests/cylinder_floor.rs) · [Wasm](tests/cylinder_floor.mjs) | [Generator](../src/tests/rust/cylinder-floor.sh) |
| [cylinder-drop](tests/cylinder-drop.csv) | 903 × 12 | Free cylinder with a tilted axis dropped onto a box floor: rolling, and toppling onto an end face at 0.3 rad, in the scalar contact mode with the compiled material (equal to 2.7e-15 until step 1000) and in the analytic mode | [Rust](tests/cylinder_drop.rs) · [Wasm](tests/cylinder_drop.mjs) | [Generator](../src/tests/rust/cylinder-drop.sh) |
| [bullet-pairs](tests/bullet-pairs.csv) | 2693 × 23 | ChCollisionSystemBullet with the default envelope 0.03 m and margin 0.01 m on every ordered pair of sphere, box, capsule and cylinder, in both insertion orders: 1,280 static poses (resting, edge, corner and side poses over the middle and the edge of the fixed body, penetrating, inside the margin, inside the envelope and separated), a trajectory of 20 steps per pair with the persistent manifold (up to four points), a tilted thin cylinder whose clamped margin sets the reporting distance, and a sphere that rolls over the fixed sphere, where the cleared sphere manifold reports one point per pass. Count, points, normal and distance equal to 2.2e-16. A plate 0.01 m thick, under twice the margin, gets a negative core in the compiled class; the port clamps its rounding, with the same counts, distances and face height and points up to 6.3e-4 m apart on a flat face | [Rust](tests/bullet_pairs.rs) · [Wasm](tests/bullet_pairs.mjs) | [Generator](../src/tests/rust/bullet-pairs.sh) |
| [bullet-settings](tests/bullet-settings.csv) | 103 × 2/4/10/11 | ChCollisionSystemBullet with a sphere on a box: the boxes and the contact at four contact breaking thresholds, the timers after a reset, a run on two threads, and contact counts after Remove, Add and Clear | [Rust](tests/bullet_settings.rs) · [Wasm](tests/bullet_settings.mjs) | [Generator](../src/tests/rust/bullet-settings.sh) |
| [body-shape-list](tests/body-shape-list.csv) | 18910 × 17 | Bodies with several contact shapes, each with its own frame (ChCollisionModelBullet::Populate and InjectShape): one offset box, two boxes, two convex hulls, and a list with a capsule, a hull, a box, a cylinder, a sphere and a triangle mesh, on a box at REF, an offset box, two tilted boxes and a rough mesh, under single spheres, boxes, cylinders, capsules, hulls and meshes, with families; cones, barrels, rounded boxes and cylinders, ellipsoids, points, segments with a radius and convex meshes without connectivity, alone and in lists; and 2D paths of segments and arcs, convex and concave (InjectPath2D): a half disc in a round hole, a rectangle on a hill, a disc in a cup. NSC and SMC systems. `Body::set_collision_model` takes the model. Each step starts at the compiled state; the contacts have the bodies, the order and the number of ReportAllContacts, the points and normals agree within 2.5e-16, the reactions within 8.6e-12 of their size and the state within 3.3e-14. 1088 rays of ChCollisionSystem::RayHit agree within 3.6e-16. | [Rust](tests/body_shape_list.rs) · [Wasm](tests/body_shape_list.mjs) | [Generator](../src/tests/rust/body-shape-list.sh) |
| [bullet-compound](tests/bullet-compound.csv) | 560 × 9 | ChCollisionSystemBullet with a cylinder carried with a shape frame (a compound of one child) against the same cylinder added centered, over a fixed box, at four tilts: 328 static lifts and 232 steps that go down to touch and up again. `Aabb::overlaps_inclusive` on the world boxes of `System::model_bounds` predicts every framed row without contact; at 3 lifts the centered cylinder has a contact there. The framed cylinder keeps one contact per step, the centered one up to two. Counts and Booleans equal; the physics step does not apply the culling yet | [Rust](tests/bullet_compound.rs) · [Wasm](tests/bullet_compound.mjs) | [Generator](../src/tests/rust/bullet-compound.sh) |
| [wheel-patch](tests/wheel-patch.csv) | 951 × 17 | Rigid HMMWV tire falling 0.01 m onto a box patch with the default ChCollisionSystemBullet, 4 cases of 100 steps of 1 ms (flat, rolling, tilted, tilted with a spin of 50 rad/s): every state, contact and reaction with the compiled default material (restitution 0.4f). The flat, tilted and spinning drops are equal on all 100 steps (points 2.2e-16, force 9.8e-14 relative), the rolling drop until step 89, the contact count on all 400 steps | [Rust](tests/wheel_patch.rs) · [Wasm](tests/wheel_patch.mjs) | [Generator](../src/tests/rust/wheel-patch.sh) |
| [cosserat-section](tests/cosserat-section.csv) | 48 × 98/134 | Section forces and moments with eccentric axes, coupling and damping | [Rust](tests/cosserat_section.rs) · [Wasm](tests/cosserat_section.mjs) | [Generator](../src/tests/rust/cosserat-section.sh) |
| [cosserat-mesh](tests/cosserat-mesh.csv) | 48 × 14 | Cross-sectional stress and stiffness from graded triangular elements | [Rust](tests/cosserat_section.rs) · [Wasm](tests/cosserat_section.mjs) | [Generator](../src/tests/rust/cosserat-section.sh) |
| [fea-sections-shape](tests/fea-sections-shape.csv) | 69 × 7 | ChBeamSectionShapeCircular, ChBeamSectionShapeRectangular and ChBeamSectionShapePolyline: points, normals, line and point counts and GetAABB, and the profile of ChBeamSection after its default, SetDrawThickness and SetDrawCircularRadius | [Rust](tests/fea_sections.rs) · [Wasm](tests/fea_sections.mjs) | [Generator](../src/tests/rust/fea-sections.sh) |
| [fea-sections-builder](tests/fea-sections-builder.csv) | 7 × 41/43/60/61/77 | ChBuilderBeamTaperedTimoshenko from two points, two nodes and a node to a point; ChBuilderBeamTaperedTimoshenkoFPM from two nodes; ChBuilderBeamEuler from a node to a point; ChBuilderCableANCF, both overloads | [Rust](tests/fea_sections.rs) · [Wasm](tests/fea_sections.mjs) | [Generator](../src/tests/rust/fea-sections.sh) |
| [fea-sections-cosserat](tests/fea-sections-cosserat.csv) | 72 × 3/8/10/11/16/50/57 | The Cosserat laws of ChBeamSectionCosserat.h: getters of ChElasticityCosseratSimple after its default, shape setters, SetShearModulusFromPoisson and field setters, the Advanced, Generic, AdvancedGeneric and AdvancedGenericFPM defaults and constructors with their axes getters, stresses and tangents at three strains, ChDampingCosseratLinear and ChDampingCosseratRayleigh (GetBeta), the getters of ChInertiaCosseratSimple, ChInertiaCosseratAdvanced and ChInertiaCosseratMassref (with SetInertiasPerUnitLength), the Easy sections and a ChBeamSectionCosserat with a lumped plasticity, above and below yield (case 24: the documented elastic tangent against the compiled forward differences) | [Rust](tests/fea_sections.rs) · [Wasm](tests/fea_sections.mjs) | [Generator](../src/tests/rust/fea-sections.sh) |
| [fea-sections-misc](tests/fea-sections-misc.csv) | 13 × 6/10/11/15/19/22/29/36/67 | rotutils SerCoeff, SerTrunc and SerThrsh; ChGaussPoint GetCoordinates and SetCoordinates, MatrB, Strain and Stress; ChGaussIntegrationRule::SetIntOnLine; ChMatrixCorotation ComputeCK and ComputeKCt, both overloads; ChElementTetrahedron::GetTetrahedronNode; ChElementCorotational::UpdateRotation of ChElementTetraCorot_10 and ChElementHexaCorot_8; the ChElementSpring and ChElementBar getters | [Rust](tests/fea_sections.rs) · [Wasm](tests/fea_sections.mjs) | [Generator](../src/tests/rust/fea-sections.sh) |
| [fea-sections-tapered](tests/fea-sections-tapered.csv) | 4 × 3/37/73/79 | ChBeamSectionTimoshenkoAdvancedGenericFPM(): unit stiffness and mass laws and the default damping; ChBeamSectionTaperedTimoshenkoAdvancedGenericFPM with two default ends: GetSectionA, GetSectionB, the laws at eta 0.3 and the average FPM | [Rust](tests/fea_sections.rs) · [Wasm](tests/fea_sections.mjs) | [Generator](../src/tests/rust/fea-sections.sh) |
| [hydraulic-linearized](tests/hydraulic-linearized.csv) | 24 × 72 | Two interacting circuits using linearized implicit Euler and delayed valve input | [Rust](tests/hydraulic_linearized.rs) · [Wasm](tests/hydraulic_linearized.mjs) | [Generator](../src/tests/rust/hydraulic-linearized.sh) |
| [mesh-bullet-hull](tests/mesh-bullet-hull.csv) | 46 × 54/60/78/81/84/90/102/114/126/138/150/162/165/186/234/270/414/426/522/546/582/597/690/726 | Bullet order and mass on 41 measured clouds, thin shapes and degenerate inputs | [Rust](tests/mesh_bullet_hull.rs) · [Wasm](tests/mesh_bullet_hull.mjs) | [Generator](../src/tests/rust/mesh-bullet-hull.sh) |
| [mesh-ray](tests/mesh-ray.csv) | 1085 × 18 | Rotated cubes, exact shared edges, envelopes, family masks and individual body selection | [Rust](tests/mesh_ray.rs) · [Wasm](tests/mesh_ray.mjs) | [Generator](../src/tests/rust/mesh-ray.sh) |
| [primitive-ray](tests/primitive-ray.csv) | 528 × 26 | Segment entry into spheres, boxes, cylinders and capsules with scalar interpolation | [Rust](tests/primitive_ray.rs) · [Wasm](tests/primitive_ray.mjs) | [Generator](../src/tests/rust/primitive-ray.sh) |
| [tire-full](tests/tire-full.csv) | 144 × 22 | Measured and fitted TMeasy spring curves and full handling parameters | [Rust](tests/tire_full.rs) · [Wasm](tests/tire_full.mjs) | [Generator](../src/tests/rust/tire-full.sh) |
| [archive-smc](tests/archive-smc.csv) | 36 × 69 | Smooth system archives, rotor checkpoints and a separate force and torque probe with imported settings | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [collision-bounds](tests/collision-bounds.csv) | 24 × 30 | Local and world bounds for rigid models and the fresh broadphase | [Rust](tests/collision_bounds.rs) · [Wasm](tests/collision_bounds.mjs) | [Generator](../src/tests/rust/collision-bounds.sh) |
| [collision-prims](tests/collision-prims.csv) | 1089 × 47/58/69/80/91/102/113/124/135 | Multicore PRIMS narrowphase on every pair of primitive shapes in both orders: separation, exact touch, overlap, coincident centers, parallel capsules and box faces | [Rust](tests/collision_prims.rs) · [Wasm](tests/collision_prims.mjs) | [Generator](../src/tests/rust/collision-prims.sh) |
| [collision-grid](tests/collision-grid.csv) | 1019 × 5/12/16/18/20/22/24/26/32/48/54/62/64/68/76/86/100/112/130/172/554/844 | Multicore uniform-grid broadphase on 31 scenes with the three grid types, family masks, inactive shapes and bodies, non-colliding bodies, flat boxes and a lattice of touching boxes with four bins in z | [Rust](tests/collision_grid.rs) · [Wasm](tests/collision_grid.mjs) | [Generator](../src/tests/rust/collision-grid.sh) |
| [collision-mpr](tests/collision-mpr.csv) | 853 × 47/57/59/62/65/68/69/71/72/74/75/77/78/80/81/83/84/86/87/89/90/93/95/98/99/102/111/114 | Multicore MPR narrowphase on every ordered pair of spheres, ellipsoids, boxes, cylinders, cones, capsules, rounded boxes and cylinders, hulls, triangles and tetrahedra, with coincident centers and envelopes | [Rust](tests/collision_mpr.rs) · [Wasm](tests/collision_mpr.mjs) | [Generator](../src/tests/rust/collision-prims.sh) |
| [collision-system](tests/collision-system.csv) | 780 × 6/9/12/14/15/16/17/18/19/23/27/32/38/449/509 | ChCollisionSystemMulticore in a ChSystemNSC: storage, AABBs, grid, the MPR, PRIMS and hybrid narrowphase and ChRayTest on a 30-shape cluster of every type, fixed bodies, family masks, an active box, a density and a bin-size grid, a turned box on a mesh floor and offset hulls; 311 contacts and 54 rays | [Rust](tests/collision_system.rs) · [Wasm](tests/collision_system.mjs) | [Generator](../src/tests/rust/collision-system.sh) |
| [collision-utils](tests/collision-utils.csv) | 729 × 6/7/8/10/12/13/20/26/27/32/35/38/240/270/400/596/676/880 | Functions of ChCollisionUtils.h: the support function and center of every convex shape and of the plane, disk and rectangle over 22 directions with the axes and the thresholds of cylinder and cone, projections on a triangle and a tetrahedron with their weights, box faces and corners, bin decoding, and the two-level grid functions on six scenes | [Rust](tests/collision_utils.rs) · [Wasm](tests/collision_utils.mjs) | [Generator](../src/tests/rust/collision-utils.sh) |
| [collision-queries](tests/collision-queries.csv) | 572 × 3/4/5/8/9/11/12/13/14/15/20/26 | ChCollisionSystemMulticore around a run of eleven shapes on two bodies: the ConvexShape accessors, the 533 lines of Visualize, the counters of ChRayTest on eight rays, the active box and the model boxes, the contacts after a change of family and after Clear, the timers, and the archives of both collision system classes | [Rust](tests/collision_queries.rs) · [Wasm](tests/collision_queries.mjs) | [Generator](../src/tests/rust/collision-queries.sh) |
| [core-state](tests/core-state.csv) | 18 × 36/146/256 | Position and tangent vector operators on shafts and noncommuting rigid rotations | [Rust](tests/core_state.rs) · [Wasm](tests/core_state.mjs) | [Generator](../src/tests/rust/core-state.sh) |
| [cosserat-inertia](tests/cosserat-inertia.csv) | 40 × 138 | Section inertia, tensor transport and analytic and numerical inertial tangents | [Rust](tests/cosserat_section.rs) · [Wasm](tests/cosserat_section.mjs) | [Generator](../src/tests/rust/cosserat-section.sh) |
| [cosserat-plastic](tests/cosserat-plastic.csv) | 48 × 69 | Lumped plasticity histories and tangents during cyclic loading, unloading and restart | [Rust](tests/cosserat_section.rs) · [Wasm](tests/cosserat_section.mjs) | [Generator](../src/tests/rust/cosserat-section.sh) |
| [hydraulic-crane-linearized](tests/hydraulic-crane-linearized.csv) | 120 × 61 | Linearized crane motion, clamped gap recovery and a separate pressure-supplied comparison | [Rust](tests/hydraulic_crane.rs) · [Wasm](tests/hydraulic_crane.mjs) | [Generator](../src/tests/rust/hydraulic-crane-linearized.sh) |
| [mesh-vehicle-wedge](tests/mesh-vehicle-wedge.csv) | 276 × 38 | Tetrahedron crossing a shared edge on each of 23 connected vehicle meshes | [Rust](tests/mesh_vehicle_impact.rs) · [Wasm](tests/mesh_vehicle_impact.mjs) | [Generator](../src/tests/rust/mesh-vehicle-impact.sh) |
| [tire-obstacle](tests/tire-obstacle.csv) | 216 × 31 | Single-point, four-point and envelope tire sampling on a mound, trench and shortened ramp | [Rust](tests/tire_obstacle.rs) · [Wasm](tests/tire_obstacle.mjs) | [Generator](../src/tests/rust/tire-full.sh) |
| [archive-auxref](tests/archive-auxref.csv) | 36 × 101 | Archived auxiliary reference bodies with offset frames and cached accelerations through restart | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [collision-proximities](tests/collision-proximities.csv) | 66 × 16/18/20/22/24/26/28/30/32/34/36 | Ordered broadphase overlaps across moving mesh, primitive and fixed proxies with changing family masks | [Rust](tests/collision_proximities.rs) · [Wasm](tests/collision_proximities.mjs) | [Generator](../src/tests/rust/collision-proximities.sh) |
| [connected-wavefront](tests/connected-wavefront.csv) | 6 × 5/26/29/41/92 | Connected mesh construction and Wavefront output with normal indices, offsets and reimport | [Rust](tests/connected_wavefront.rs) · [Wasm](tests/connected_wavefront.mjs) | [Generator](../src/tests/rust/connected-wavefront.sh) |
| [iga-beam](tests/iga-beam.csv) | 55 × 57/88/95/131/197 | Forces, stresses and checkpointed plastic histories on five B-spline spans | [Rust](tests/iga_beam.rs) · [Wasm](tests/iga_beam.mjs) | [Generator](../src/tests/rust/iga-beam.sh) |
| [rounded-solids](tests/rounded-solids.csv) | 56 × 28 | Clamped sweeps, bounds, volume and inertia for rounded boxes and cylinders | [Rust](tests/rounded_solids.rs) · [Wasm](tests/rounded_solids.mjs) | [Generator](../src/tests/rust/rounded-solids.sh) |
| [system-residuals](tests/system-residuals.csv) | 48 × 103 | Mass, diagonal and applied and complete force residuals of active rigid bodies | [Rust](tests/system_residuals.rs) · [Wasm](tests/system_residuals.mjs) | [Generator](../src/tests/rust/system-residuals.sh) |
| [body-spin](tests/body-spin.csv) | 18 × 17 | ChSystemNSC spin edit, 16 free steps and sliding contact between spheres. Raw quaternion, COM position, world velocities and tangential slip at the lower pole. Both tests also exchange [checkpoint bytes](tests/body-spin-checkpoints.txt). | [Rust](tests/body_spin.rs) · [Wasm](tests/body_spin.mjs) | [Generator](../src/tests/rust/body-spin.sh) |
| [system-state](tests/system-state.csv) | 28 × 98 | Rigid positions, velocities and acceleration scatter across signed orientation changes and restarts | [Rust](tests/system_state.rs) · [Wasm](tests/system_state.mjs) | [Generator](../src/tests/rust/system-state.sh) |
| [track-belt](tests/track-belt.csv) | 128 × 67 | M113 left and right single-pin loops with per-shoe terrain loads and a moving belt | [Rust](tests/track_belt.rs) · [Wasm](tests/track_belt.mjs) | [Generator](../src/tests/rust/track-drive.sh) |
| [triangle-soup](tests/triangle-soup.csv) | 10 × 2/26/35/53 | Ordered triangle additions, OBJ and STL loading, transformations and JSON exchange | [Rust](tests/triangle_soup.rs) · [Wasm](tests/triangle_soup.mjs) | [Generator](../src/tests/rust/triangle-soup.sh) |
| [archive-marker](tests/archive-marker.csv) | 36 × 177 | Local and world marker kinematics and motion function archives with noncommuting rotations | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [hydraulic-qr](tests/hydraulic-qr.csv) | 3256 × 7 | Sparse descriptors, applied right hand sides, column orders and solutions from five constrained hydraulic assemblies | [Rust](tests/hydraulic_qr.rs) · [Wasm](tests/hydraulic_qr.mjs) | [Generator](../src/tests/rust/hydraulic-qr.sh) |
| [iga-krm](tests/iga-krm.csv) | 6 × 604/1336/2356 | Element mass, gravity and force tangents on six elastic and plastic beam configurations | [Rust](tests/iga_beam.rs) · [Wasm](tests/iga_beam.mjs) | [Generator](../src/tests/rust/iga-beam.sh) |
| [mesh-filter](tests/mesh-filter.csv) | 96 × 37 | Body pair and witness vetoes on two moving edge probes with persistent contacts in both insertion orders | [Rust](tests/mesh_filter.rs) · [Wasm](tests/mesh_filter.mjs) | [Generator](../src/tests/rust/mesh-filter.sh) |
| [quadric-solids](tests/quadric-solids.csv) | 24 × 38 | Cone and ellipsoid getters, physical mass properties, closed tessellations and JSON | [Rust](tests/quadric_solids.rs) · [Wasm](tests/quadric_solids.mjs) | [Generator](../src/tests/rust/quadric-solids.sh) |
| [system-explicit](tests/system-explicit.csv) | 216 × 45 | Active 3D rigid bodies with gravity, springs and speed caps over six explicit integration methods | [Rust](tests/system_explicit.rs) · [Wasm](tests/system_explicit.mjs) | [Generator](../src/tests/rust/system-residuals.sh) |
| [system-solve](tests/system-solve.csv) | 40 × 119 | Mass corrections, accelerations, derivatives and state scatter on free rigid bodies | [Rust](tests/system_solve.rs) · [Wasm](tests/system_solve.mjs) | [Generator](../src/tests/rust/system-residuals.sh) |
| [track-pair](tests/track-pair.csv) | 48 × 75 | Moving planar M113 chassis with independent single-pin loops, belt loads and unequal bearing reactions | [Rust](tests/track_pair.rs) · [Wasm](tests/track_pair.mjs) | [Generator](../src/tests/rust/track-drive.sh) |
| [archive-lock](tests/archive-lock.csv) | 36 × 139 | Lock-revolute constraints, body-owned marker identity and standard masks across restarts | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [archive-revolute](tests/archive-revolute.csv) | 36 × 63 | Direct revolute constraint archives with restored local frames and orthogonality rows | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [distance-constraints](tests/distance-constraints.csv) | 24 × 128 | Off-center rods and distance limits with sparse Jacobian rows, bias terms and transpose products | [Rust](tests/distance_constraints.rs) · [Wasm](tests/distance_constraints.mjs) | [Generator](../src/tests/rust/distance-constraints.sh) |
| [hydraulic-crane-markers](tests/hydraulic-crane-markers.csv) | 8 × 61 | Oblique hydraulic crane with captured marker axes and separate recovery limits | [Rust](tests/hydraulic_crane.rs) · [Wasm](tests/hydraulic_crane.mjs) | [Generator](../src/tests/rust/hydraulic-crane-markers.sh) |
| [iga-curve](tests/iga-curve.csv) | 18 × 88 | Curved beam motion under gravity, point loads and distributed loads | [Rust](tests/iga_motion.rs) · [Wasm](tests/iga_motion.mjs) | [Generator](../src/tests/rust/iga-motion.sh) |
| [iga-motion](tests/iga-motion.csv) | 72 × 62/75/88/94 | Single and multi-span cantilevers with clamp reactions, damping and plastic history | [Rust](tests/iga_motion.rs) · [Wasm](tests/iga_motion.mjs) | [Generator](../src/tests/rust/iga-motion.sh) |
| [iga-project](tests/iga-project.csv) | 45 × 36 | Live curved beam station frames and projection of local loads onto controls | [Rust](tests/iga_motion.rs) · [Wasm](tests/iga_motion.mjs) | [Generator](../src/tests/rust/iga-motion.sh) |
| [irrlicht-surface](tests/irrlicht-surface.csv) | 4 × 423/521/783/2061 | Weighted NURBS solid and isoline buffers, material flags and surface edits on the Irrlicht null device | [Rust](tests/irrlicht_surface.rs) · [Wasm](tests/irrlicht_surface.mjs) | [Generator](../src/tests/rust/irrlicht-surface.sh) |
| [line-poly](tests/line-poly.csv) | 88 × 14 | Open and closed polyline editing, length, interpolation and projection | [Rust](tests/line_poly.rs) · [Wasm](tests/line_poly.mjs) | [Generator](../src/tests/rust/line-poly.sh) |
| [mesh-callback](tests/mesh-callback.csv) | 96 × 37 | Registered contact callbacks shifting witnesses and overriding penetration depth across persistent mesh collisions | [Rust](tests/mesh_filter.rs) · [Wasm](tests/mesh_filter.mjs) | [Generator](../src/tests/rust/mesh-filter.sh) |
| [track-suspension](tests/track-suspension.csv) | 64 × 363 | M113 moving trailing arms, spring and damper loads, sliding idlers and chassis reactions | [Rust](tests/track_pair.rs) · [Wasm](tests/track_pair.mjs) | [Generator](../src/tests/rust/track-drive.sh) |
| [track-wheels](tests/track-wheels.csv) | 48 × 219 | M113 drive and belt contact with ten rotating road wheels and two idlers on prescribed mounts | [Rust](tests/track_pair.rs) · [Wasm](tests/track_pair.mjs) | [Generator](../src/tests/rust/track-drive.sh) |
| [archive-slider](tests/archive-slider.csv) | 36 × 139 | Prismatic lock archives, marker IDs, sliding guide motion and reactions after restart | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [distance-projected](tests/distance-projected.csv) | 180 × 58 | Projected explicit steps on bilateral rods and minimum and maximum distance limits, with solver sweep counts | [Rust](tests/distance_projected.rs) · [Wasm](tests/distance_projected.mjs) | [Generator](../src/tests/rust/distance-constraints.sh) |
| [distance-solve](tests/distance-solve.csv) | 72 × 135 | Rigid acceleration and reaction solves with offset distance links and independent sparse corrections | [Rust](tests/distance_solve.rs) · [Wasm](tests/distance_solve.mjs) | [Generator](../src/tests/rust/distance-constraints.sh) |
| [hydraulic-arm](tests/hydraulic-arm.csv) | 64 × 99 | Two coupled hydraulic cylinders under continuous inputs on revolute linkage assemblies | [Rust](tests/hydraulic_arm.rs) · [Wasm](tests/hydraulic_arm.mjs) | [Generator](../src/tests/rust/hydraulic-arm.sh) |
| [iga-sections](tests/iga-sections.csv) | 18 × 91 | Span-specific stiffness, mass, damping, quadrature and elastic and plastic response | [Rust](tests/iga_motion.rs) · [Wasm](tests/iga_motion.mjs) | [Generator](../src/tests/rust/iga-motion.sh) |
| [iga-supports](tests/iga-supports.csv) | 48 × 100 | Translating and rotating beam supports under both lumped and consistent mass formulations | [Rust](tests/iga_motion.rs) · [Wasm](tests/iga_motion.mjs) | [Generator](../src/tests/rust/iga-motion.sh) |
| [collision-info](tests/collision-info.csv) | 10 × 24 | ChCollisionInfo default record before and after SetDefaultEffectiveCurvatureRadius, copies with and without swap and SwapModels, with signed zeros | [Rust](tests/collision_info.rs) · [Wasm](tests/collision_info.mjs) | [Generator](../src/tests/rust/collision-info.sh) |
| [convex-decomposition](tests/convex-decomposition.csv) | 25405 × 4/6/7/10/11 | ChConvexDecompositionVHACD on an L prism, a torus and a pallet: nine parameter sets, with and without merging, every hull corner; a second call and a call after Reset of three cases, whose kept merge queue changes two of them; .chulls and .obj text | [Rust](tests/convex_decomposition.rs) · [Wasm](tests/convex_decomposition.mjs) | [Generator](../src/tests/rust/convex-decomposition.sh) |
| [convex-decomposition-hacd](tests/convex-decomposition-hacd.csv) | 3806 × 5/6/11/12/13 | ChConvexDecompositionHACDv2 on an L prism, three tori, three star prisms, two loose sets of triangles and two pyramids with gaps between them: 16 parameter sets, with and without merging, every hull vertex and triangle; the counts of a second call and of a call after Reset; .chulls and .obj text | [Rust](tests/convex_decomposition_hacd.rs) · [Wasm](tests/convex_decomposition_hacd.mjs) | [Generator](../src/tests/rust/convex-decomposition-hacd.sh) |
| [collision-shapes](tests/collision-shapes.csv) | 46 × 23 | Every ChCollisionShape class: default and geometry constructors, type, material and contact method, mutable flag, parent link, GetBoundingBox and the class getters | [Rust](tests/collision_shapes.rs) · [Wasm](tests/collision_shapes.mjs) | [Generator](../src/tests/rust/collision-shapes.sh) |
| [collision-model](tests/collision-model.csv) | 11 × 32 | ChCollisionModel: shapes added by frame, end points and from another model, family calls and bits, envelope and safe margin, both GetBoundingBox calls, copy, SetAllShapesMaterial and Clear | [Rust](tests/collision_model.rs) · [Wasm](tests/collision_model.mjs) | [Generator](../src/tests/rust/collision-model.sh) |
| [collision-model-defaults](tests/collision-model-defaults.csv) | 4 × 4 | The suggested envelope and margin of new collision models: initial, after both setters and after a new ChSystemSMC and ChSystemNSC | [Rust](tests/collision_model.rs) · [Wasm](tests/collision_model.mjs) | [Generator](../src/tests/rust/collision-model.sh) |
| [geometry-any](tests/geometry-any.csv) | 77 × 9/17/19/21/24/60 | ChGeometry, ChVolume, ChSurface and ChLine calls of the 24 concrete classes, cam getters and weights, ChPropertyT::SetSize and the B-spline and NURBS surface bases with two derivatives; class archives in [26 documents](tests/geometry-archive.txt), shape and model archives in [26 documents](tests/collision-archive.txt) | [Rust](tests/geometry_any.rs) · [archives](tests/collision_archive.rs) · [Wasm](tests/geometry_any.mjs) | [Generator](../src/tests/rust/geometry-any.sh) |
| [collision-pair](tests/collision-pair.csv) | 10 × 37 | ChCollisionPair constructors, Set with its float distance, SwapGeometries and the reaction cache with and without a cache | [Rust](tests/collision_pair.rs) · [Wasm](tests/collision_pair.mjs) | [Generator](../src/tests/rust/collision-pair.sh) |
| [mesh-viper-box](tests/mesh-viper-box.csv) | 8538 × 25 | Viper wheel collision mesh over a box, Bullet narrow phase: the whole mesh and each of the 2499 triangles alone, with Viper's envelope and margin in both insertion orders and with the ChSystemNSC defaults | [Rust](tests/mesh_viper_box.rs) · [Wasm](tests/mesh_viper_box.mjs) | [Generator](../src/tests/rust/mesh-viper-box.sh) |
| [mesh-manifolds](tests/mesh-manifolds.csv) | 264 × 4/7/10/16/28 | Dispatcher callbacks for individual compound faces and empty slots in both body insertion orders | [Rust](tests/mesh_manifolds.rs) · [Wasm](tests/mesh_manifolds.mjs) | [Generator](../src/tests/rust/mesh-manifolds.sh) |
| [nurbs-adaptive](tests/nurbs-adaptive.csv) | 10 × 33/60/71/98/223/303/330/819/845/985 | Adaptive weighted patches with Rivara longest-edge refinement and trimmed boundaries | [Rust](tests/nurbs_adaptive.rs) · [Wasm](tests/nurbs_adaptive.mjs) | [Generator](../src/tests/rust/nurbs-adaptive.sh) |
| [nurbs-archive](tests/nurbs-archive.csv) | 75 × 18 | Weighted surface control nets, knots and JSON with C++ reload | [Rust](tests/nurbs_archive.rs) · [Wasm](tests/nurbs_archive.mjs) | [Generator](../src/tests/rust/nurbs-archive.sh) |
| [track-brakes](tests/track-brakes.csv) | 64 × 374 | Coupled M113 steering and braking on moving suspension with opposing shaft and chassis torques | [Rust](tests/track_pair.rs) · [Wasm](tests/track_pair.mjs) | [Generator](../src/tests/rust/track-drive.sh) |
| [archive-psor](tests/archive-psor.csv) | 52 × 32 | Archived PSOR controls, custom relaxation and warm and cold starts on linked rotors | [Rust](tests/archive_multi.rs) · [Wasm](tests/archive_multi.mjs) | [Generator](../src/tests/rust/archive-multi.sh) |
| [archive-spherical](tests/archive-spherical.csv) | 36 × 135 | Marker-owned spherical locks with three angular degrees of freedom after restart | [Rust](tests/archive_hinge.rs) · [Wasm](tests/archive_hinge.mjs) | [Generator](../src/tests/rust/archive-hinge.sh) |
| [archive-spindle](tests/archive-spindle.csv) | 240 × 39 | Archived speed, angle and torque motors with CYLINDRICAL, OLDHAM and FREE spindles, and a bob hinged to a sliding rotor: states, GetMotorTorque, GetMotorAngle, GetMotorAngleDt and GetReaction2 before and after a restart; largest error 4.3e-14, reactions 8.3e-11 | [Rust](tests/archive_spindle.rs) · [Wasm](tests/archive_spindle.mjs) | [Generator](../src/tests/rust/archive-spindle.sh) |
| [distance-links](tests/distance-links.csv) | 36 × 51 | Relative and absolute endpoints, length updates, mode changes and distance-link reference frames | [Rust](tests/distance_links.rs) · [Wasm](tests/distance_links.mjs) | [Generator](../src/tests/rust/distance-constraints.sh) |
| [hydraulic-rack](tests/hydraulic-rack.csv) | 128 × 46 | Prismatic hydraulic guide under yaw, initial displacement, clamp recovery and oblique marker rotation | [Rust](tests/hydraulic_rack.rs) · [Wasm](tests/hydraulic_rack.mjs) | [Generator](../src/tests/rust/hydraulic-rack.sh) |
| [irrlicht-line](tests/irrlicht-line.csv) | 8 × 21/41/91/181 | Updated line and retimed path buffers with color, bounds and allocation changes | [Rust](tests/irrlicht_line.rs) · [Wasm](tests/irrlicht_line.mjs) | [Generator](../src/tests/rust/irrlicht-line.sh) |
| [irrlicht-modes](tests/irrlicht-modes.csv) | 102 × 17/21/22/23/28/29/33 | ChModalVisualSystemIrrlicht on the null driver: real and complex modes of two bodies, with the texts of its panel | [Rust](tests/irrlicht_modes.rs) · [Wasm](tests/irrlicht_modes.mjs) | [Generator](../src/tests/rust/irrlicht-modes.sh) |
| [line-bezier](tests/line-bezier.csv) | 27 × 20 | Bézier line intervals, projection, bounds and JSON exchange | [Rust](tests/line_bezier.rs) · [Wasm](tests/line_bezier.mjs) | [Generator](../src/tests/rust/line-bezier.sh) |
| [mesh-debug](tests/mesh-debug.csv) | 30 × 5/23/329/410/428/437/464/491/518 | Registered collision visualization modes on triangle pairs with normal scale and reversed insertion order | [Rust](tests/mesh_manifolds.rs) · [Wasm](tests/mesh_manifolds.mjs) | [Generator](../src/tests/rust/mesh-manifolds.sh) |
| [tapered-fpm](tests/tapered-fpm.csv) | 3 × 1968 | Tapered Timoshenko section laws, local matrices, shape functions and recovered station loads | [Rust](tests/tapered_fpm.rs) · [Wasm](tests/tapered_fpm.mjs) | [Generator](../src/tests/rust/tapered-fpm.sh) |
| [track-bds](tests/track-bds.csv) | 64 × 383 | M113 brake differential steering, gearing and three interacting clutches in stick and slip | [Rust](tests/track_pair.rs) · [Wasm](tests/track_pair.mjs) | [Generator](../src/tests/rust/track-drive.sh) |
| [archive-free](tests/archive-free.csv) | 96 × 23/39/45/64 | Free bodies, spring loads and floating spherical networks after a cold start and a checkpoint | [Rust](tests/archive_free.rs) · [Wasm](tests/archive_free.mjs) | [Generator](../src/tests/rust/archive-free.sh) |
| [archive-moving](tests/archive-moving.csv) | 96 × 23/39/45/64 | Translation, spin, gyroscopic forces and initial damper rates on floating assemblies | [Rust](tests/archive_free.rs) · [Wasm](tests/archive_free.mjs) | [Generator](../src/tests/rust/archive-free.sh) |
| [body-easy-archive](tests/body-easy-archive.csv) | 56 × 76/148 | Motion of bodies of the eight ChBodyEasy classes after reading their archive and after a checkpoint | [Rust](tests/body_easy_archive.rs) · [Wasm](tests/body_easy_archive.mjs) | [Generator](../src/tests/rust/body-easy-archive.sh) |
| [body-mesh-load](tests/body-mesh-load.csv) | 24 × 21 | ChLoadBodyMesh output and replaced vertex force sets on a free cube | [Rust](tests/body_mesh_load.rs) · [Wasm](tests/body_mesh_load.mjs) | [Generator](../src/tests/rust/body-mesh-load.sh) |
| [distance-descriptor](tests/distance-descriptor.csv) | 12 × 162 | Padded descriptor transfer, fixed and active variable blocks, clamp rules and signed distance reactions | [Rust](tests/distance_descriptor.rs) · [Wasm](tests/distance_descriptor.mjs) | [Generator](../src/tests/rust/distance-constraints.sh) |
| [irrlicht-glyphs](tests/irrlicht-glyphs.csv) | 6 × 16/76/106/196/268/520 | Color, orientation and scale of point, vector, frame and tensor geometry | [Rust](tests/irrlicht_glyphs.rs) · [Wasm](tests/irrlicht_glyphs.mjs) | [Generator](../src/tests/rust/irrlicht-glyphs.sh) |
| [irrlicht-mesh](tests/irrlicht-mesh.csv) | 12 × 14/44/56/65/74 | Connected display mesh buffers with partial updates, material splits and texture seams | [Rust](tests/irrlicht_mesh.rs) · [Wasm](tests/irrlicht_mesh.mjs) | [Generator](../src/tests/rust/irrlicht-mesh.sh) |
| [joint-prismatic-limits](tests/joint-prismatic-limits.csv) | 120 × 34 | Upper and lower stops, reversal, release, moving support, a coupled shaft and checkpoint restarts under load at each stop (#430) | [Rust](tests/joint_prismatic_limits.rs) · [Wasm](tests/joint_prismatic_limits.mjs) | [Generator](../src/tests/rust/joint-prismatic-limits.sh) |
| [joint-lin-actuator](tests/joint-lin-actuator.csv) | 153 × 48 | ChLinkLockLinActuator: ramp, sine and constant laws, fixed and free marker 2, aim along +Y, recovery clamp, momentum-balance loads | [Rust](tests/joint_lin_actuator.rs) · [Wasm](tests/joint_lin_actuator.mjs) | [Generator](../src/tests/rust/joint-lin-actuator.sh) |
| [rev-sph-jacobian](tests/rev-sph-jacobian.csv) | 5 × 63 | ChLinkRevoluteSpherical::Update: GetConstraintViolation and the Jacobian of the length and plane rows for five poses of two turned bodies after Initialize(body1, body2, csys, distance), the compiled plane row (ChLinkRevoluteSpherical.cpp:225, the `revolute_spherical_jacobian` compiled quirk) and the default row, the derivative of the documented constraint against a central difference | [Rust](tests/rev_sph_jacobian.rs) · [Wasm](tests/rev_sph_jacobian.mjs) | [Generator](../src/tests/rust/rev-sph-jacobian.sh) |
| [joint-motion-imposed](tests/joint-motion-imposed.csv) | 153 × 47 | ChLinkMotionImposed (ramp, sine and constant position laws with Cardan XYZ angle laws and a start error, two free bodies with different frames, Euler ZXZ with a fixed second body) | [Rust](tests/joint_motion_imposed.rs) · [Wasm](tests/joint_motion_imposed.mjs) | [Generator](../src/tests/rust/joint-motion-imposed.sh) |
| [joint-lock-pulley](tests/joint-lock-pulley.csv) | 153 × 42 | Production ChLinkLockPulley preserves the belt length (#507), matching the historical held-span reference (unequal radii with spin, tilted shafts with a fixed second body, equal radii with offset shaft frames) | [Rust](tests/joint_lock_pulley.rs) · [Wasm](tests/joint_lock_pulley.mjs) | [Generator](../src/tests/rust/joint-lock-pulley.sh) |
| [joint-lock-gear](tests/joint-lock-gear.csv) | 880 × 35 | ChLinkLockGear on two ChLinkLockRevolute hinges under a torque that reverses: external spur gears with an axial shaft offset, an internal gear with pressure and helix angles and an automatic phase, bevel gears with shafts away from and toward the apex, internal bevel gears, shafts on either side of the angle that separates bevel from spur gears, spur gears with an enforced phase (clamped below -45 and above 45 degrees, wrapped above pi), a rotation that crosses pi, a phase error below -pi; rotations, radii, markers, shaft, both bodies and the multiplier | [Rust](tests/joint_lock_gear.rs) · [Wasm](tests/joint_lock_gear.mjs) | [Generator](../src/tests/rust/joint-lock-gear.sh) |
| [system-timers](tests/system-timers.csv) | 25 × 15 | the timers, the step count and the real time factor of ChSystem over steps with a clock that counts its readings, with the factor set by hand and after ResetTimers | [Rust](tests/system_timers.rs) · [Wasm](tests/system_timers.mjs) | [Generator](../src/tests/rust/system-timers.sh) |
| [system-composition-strategy](tests/system-composition-strategy.csv) | 732 × 11/16 | ChSystem::SetMaterialCompositionStrategy: a ball that slides and turns on a box of another material, NSC with compliance, cohesion, rolling and spinning friction, SMC with given coefficients and the DMT adhesion, SMC with material properties; the default laws, the larger value, the sum and the mean, 60 steps each | [Rust](tests/system_composition_strategy.rs) · [Wasm](tests/system_composition_strategy.mjs) | [Generator](../src/tests/rust/system-composition-strategy.sh) |
| [joint-weld-turning](tests/joint-weld-turning.csv) | 1350 × 41 | ChLinkMateFix and ChLinkLockLock at one world point (`Joint::weld_at`) with body 1 moved by 0.54 mm and turned by 0.9 mrad after setup, on a frame-2 body that spins on a ChLinkLockRevolute under gravity or tumbles free from rotated poses: the rows in the axes of marker 2 with the -omega_2 x C term and the quaternion residual; the same with a ball joint (`Joint::lock_spherical`) against ChLinkLockSpherical and ChLinkMateSpherical; three tumbling scenes with ten times the offset exceed the recovery clamp of 0.6 per second (`set_max_penetration_recovery_speed(Some(0.6))`) while body 2 is turned against the marker axes; positions, rotations and velocities of both bodies, and GetReaction1 and GetReaction2 in world axes | [Rust](tests/joint_weld_turning.rs) · [Wasm](tests/joint_weld_turning.mjs) | [Generator](../src/tests/rust/joint-weld-turning.sh) |
| [joint-lock-multipliers](tests/joint-lock-multipliers.csv) | 300 × 20 | ChLinkLockRevolute after each step: the five multipliers of IntStateGatherReactions and GetReaction1 and GetReaction2 in world axes, for a tilted hinge on a truss, a double pendulum, and the pendulum with a residual in its second hinge | [Rust](tests/joint_lock_multipliers.rs) · [Wasm](tests/joint_lock_multipliers.mjs) | [Generator](../src/tests/rust/joint-lock-multipliers.sh) |
| [motor-setpoint-residual](tests/motor-setpoint-residual.csv) | 180 × 18 | ChLinkMotorRotationAngle and ChLinkMotorLinearPosition (FREE guide) driven by a ChFunctionSetpoint that holds, ramps, reverses through zero and holds again, stepped by DoStepDynamics alone: the residual of the last Update (previous setpoint) with the rate of the new one, a first step updated afresh and clamped at 0.6; setpoint, motor coordinate, pose and velocities | [Rust](tests/motor_setpoint_residual.rs) · [Wasm](tests/motor_setpoint_residual.mjs) | [Generator](../src/tests/rust/motor-setpoint-residual.sh) |
| [motor-setpoint-contact](tests/motor-setpoint-contact.csv) | 12 × 6 | Angular and linear setpoints through two NSC sphere passes. Contact or the first step after separation refreshes the residual. The next free step uses the prior command. Both targets restart from a checkpoint after the second contact and compare contact count, coordinate and velocity at each step | [Rust](tests/motor_setpoint_residual.rs) · [Wasm](tests/motor_setpoint_residual.mjs) | [Generator](../src/tests/rust/motor-setpoint-residual.sh) |
| [motor-setpoint-substeps](tests/motor-setpoint-substeps.csv) | 240 × 19 | The same motors with SetSetpoint called before every fourth step only, twice before step 21 (the second call keeps the rate of the first) and not at all after step 48: the rate over the difference of the summed system times since the last call, held through the steps without a call, with the residual of the last Update; a third scene turns the angle motor beyond pi (1.3 to 6 rad), held by the residual of the quaternion; a fourth scene commands before every step from step 3 (first call at x > 0: rate y / x), twice before steps 30 and 50 and not before steps 40 to 44; value and rate of the function (compared exactly), motor coordinate, pose and velocities | [Rust](tests/motor_setpoint_substeps.rs) · [Wasm](tests/motor_setpoint_substeps.mjs) | [Generator](../src/tests/rust/motor-setpoint-substeps.sh) |
| [motor-rotation-speed](tests/motor-rotation-speed.csv) | 120 × 30 | ChLinkMotorRotationSpeed on a tilted frame with angle drift avoidance: a fixed stator with an offset that starts at the recovery clamp, and a free spinning stator; speed 2, zero and -1.5 rad/s; GetMotorAngleDt and both bodies | [Rust](tests/motor_rotation_speed.rs) · [Wasm](tests/motor_rotation_speed.mjs) | [Generator](../src/tests/rust/motor-rotation-speed.sh) |
| [motor-rotation-spindle](tests/motor-rotation-spindle.csv) | 480 × 18 | ChLinkMotorRotationSpeed with each SetSpindleConstraint (REVOLUTE, FREE, CYLINDRICAL, OLDHAM) on a tilted frame, a rotor under gravity with an initial motion in every freedom; GetMotorAngleDt and GetMotorTorque; largest error 2.7e-13, torque 7e-11 relative | [Rust](tests/motor_rotation_spindle.rs) · [Wasm](tests/motor_rotation_spindle.mjs) | [Generator](../src/tests/rust/motor-rotation-spindle.sh) |
| [motor-rotation-spindle-switch](tests/motor-rotation-spindle-switch.csv) | 150 × 18 | ChLinkMotorRotationSpeed whose SetSpindleConstraint changes between steps (REVOLUTE, FREE, CYLINDRICAL, OLDHAM, REVOLUTE), each held axis recovering the gap that the freer spindle left; largest error 7.0e-12, torque 4.2e-11 relative | [Rust](tests/motor_rotation_spindle.rs) · [Wasm](tests/motor_rotation_spindle.mjs) | [Generator](../src/tests/rust/motor-rotation-spindle-switch.sh) |
| [joints-recovery-clamp](tests/joints-recovery-clamp.csv) | 24 × 12 | The default recovery clamp of 0.6 m/s on the rows of ChLinkUniversal, ChLinkRevoluteSpherical, ChLinkLockPrismatic and ChLinkLockRevolute (ChLink::IntLoadConstraint_C with Qc_do_clamp of the linearized implicit Euler): a body 0.01 m off the joint (clamped) and 3.6e-4 m off it (not clamped); largest error 5.6e-17 | [Rust](tests/joints_recovery_clamp.rs) · [Wasm](tests/joints_recovery_clamp.mjs) | [Generator](../src/tests/rust/joints-recovery-clamp.sh) |
| [modal-analysis-hz](tests/modal-analysis-hz.csv) | 5 × 9/16/147/327 | ChModalAnalysisUndamped with ChGeneralizedEigenSolverKrylovSchur on a real assembly (three bodies, six stiff ChLinkTSDA, a lock revolute and a lock spherical joint): the K, M and Cq of LoadMatrices and the modes of two ChFreqSpan requests in Hz; elastic eigenvalues within 3.5e-14 relative | [Rust](tests/modal_analysis_hz.rs) · [Wasm](tests/modal_analysis_hz.mjs) | [Generator](../src/tests/rust/modal-analysis-hz.sh) |
| [motor-rotation-torque](tests/motor-rotation-torque.csv) | 120 × 9 | GetMotorTorque and GetReaction2 of ChLinkMotorRotationSpeed in the two scenes of motor-rotation-speed, with P and the lever at the state after the step as in the compiled EulerImplicitLinearized; largest relative error 7.7e-11 | [Rust](tests/motor_rotation_torque.rs) · [Wasm](tests/motor_rotation_torque.mjs) | [Generator](../src/tests/rust/motor-rotation-torque.sh) |
| [joint-clearance](tests/joint-clearance.csv) | 306 × 44/56 | Frictionless, inelastic ChLinkLockClearance with a centered pin, two bodies striking the wall, a tilted start outside the wall and impact steps from the C++ state. The generator also checks coefficient changes and centered starts on four hole axes (#508, #509, #522). | [Rust](tests/joint_clearance.rs) · [Wasm](tests/joint_clearance.mjs) | [Generator](../src/tests/rust/joint-clearance.sh) |
| [motor-rotation-driveline](tests/motor-rotation-driveline.csv) | 243 × 37 | ChLinkMotorRotationDriveline with a planetary and an outer shaft: 1.7 turns on a fixed base, two free bodies with a start error, an Oldham spindle | [Rust](tests/motor_driveline.rs) · [Wasm](tests/motor_driveline.mjs) | [Generator](../src/tests/rust/motor-driveline.sh) |
| [motor-linear-driveline](tests/motor-linear-driveline.csv) | 243 × 40 | ChLinkMotorLinearDriveline with a rack and pinion: a fixed guide, two free bodies with a start error, a spherical guide | [Rust](tests/motor_driveline.rs) · [Wasm](tests/motor_driveline.mjs) | [Generator](../src/tests/rust/motor-driveline.sh) |
| [motor-driveline-queries](tests/motor-driveline-queries.csv) | 7 × 8 | GetNumCoordsPosLevel, GetNumConstraints, GetNumConstraintsBilateral and GetInnerShaft2RotDirection of both driveline motors for every spindle and guide | [Rust](tests/motor_driveline.rs) · [Wasm](tests/motor_driveline.mjs) | [Generator](../src/tests/rust/motor-driveline.sh) |
| [motor-angle-parts](tests/motor-angle-parts.csv) | 121 × 4 | GetMotorAngle, GetMotorNumTurns and GetMotorAngleWrapped of a rotation motor turning through -9 to 9 rad | [Rust](tests/motor_angle_parts.rs) · [Wasm](tests/motor_angle_parts.mjs) | [Generator](../src/tests/rust/motor-angle-parts.sh) |
| [joint-marker-lines](tests/joint-marker-lines.csv) | 306 × 43/44 | ChLinkLockTrajectory (ramp with start error, sine with a free body, wrapped ramp) and ChLinkLockPointSpline (sloped fixed line, two free bodies, start beyond the end) on segment lines | [Rust](tests/joint_marker_lines.rs) · [Wasm](tests/joint_marker_lines.mjs) | [Generator](../src/tests/rust/joint-marker-lines.sh) |
| [link-force](tests/link-force.csv) | 1836 × 9/18 | ChLinkForce terms and the ChLinkLimit cushion, violation and conical force over a grid, with setter-order clamping | [Rust](tests/link_force.rs) · [Wasm](tests/link_force.mjs) | [Generator](../src/tests/rust/link-force.sh) |
| [link-bushing](tests/link-bushing.csv) | 5 × 27 | ChLinkBushing GetForce, GetTorque, accumulated force and torque, constraint count and IntLoadResidual_F of the Mount and Spherical types, with coupling terms in the matrices and at rest | [Rust](tests/link_bushing.rs) · [Wasm](tests/link_bushing.mjs) | [Generator](../src/tests/rust/link-bushing.sh) |
| [link-tsda](tests/link-tsda.csv) | 43 × 54/66/73/146/198 | ChLinkTSDA between two moving bodies in 11 cases: the linear law, a force functor and internal states with an ODE, stiff and not, points that coincide, a fixed body and a disabled link: every getter, the generalized force, the state and residual terms, dQ/dx, dQ/dv and LoadKRMMatrices | [Rust](tests/link_tsda.rs) · [Wasm](tests/link_tsda.mjs) | [Generator](../src/tests/rust/link-tsda.sh) |
| [spring-ode](tests/spring-ode.csv) | 402 × 34 | Two bodies in a ChSystemNSC between a ChLinkTSDA with a force functor and an ODE of two states, 200 steps of two scenes, and the [ChCheckpointASCII file](tests/spring-ode.txt) of the second one after 100 steps | [Rust](tests/spring_ode.rs) · [Wasm](tests/spring_ode.mjs) | [Generator](../src/tests/rust/spring-ode.sh) |
| [link-rsda](tests/link-rsda.csv) | 204 × 11/51/67/146 | ChLinkRSDA between two turning bodies in 6 cases of 25 updates through several full turns of both signs: the linear law and a torque functor, stiff and not, one frame, frames on the bodies and in world axes, a fixed body, a disabled link: every getter, the frames, the internal state, the residual, dQ/dx, dQ/dv and LoadKRMMatrices; and three quarter turns whose compiled angle is not a number | [Rust](tests/link_rsda.rs) · [Wasm](tests/link_rsda.mjs) | [Generator](../src/tests/rust/link-rsda.sh) |
| [link-lock](tests/link-lock.csv) | 466 × 7/17/23/32/34/54 | ChLinkLock::Update of every lock type and of ChLinkLockLock with motion functions and angle sets, force and limit terms of each degree of freedom (each limit below, in both cushions and above), a locked E0 row, a FREE joint with limits, markers at one pose, SetDisabled and ChangeType on two moving bodies, and Lock(true) and Lock(false) of the 13 subclasses: relative coordinates, residuals, Jacobians, Ct, Qc, accumulated loads and the solver terms | [Rust](tests/link_lock.rs) · [Wasm](tests/link_lock.mjs) | [Generator](../src/tests/rust/link-lock.sh) |
| [link-lock-law](tests/link-lock-law.csv) | 273 × 26/122/135/170/178 | Historical C++ `47d2a9b0d1` with the case 2 HeldPulley control preserving the belt length and refreshing geometry on all five nonvisual steps (#507) for ChLinkLockPulley, ChLinkLockGear, ChLinkLockClearance and ChLinkLockBrake as standalone joints in 13 cases of 20 updates: belts with an enforced phase, the belt length held and lost, a limit; spur, internal and bevel gears with rigid and compliant teeth; a pin with friction and with a locked X row; a brake torque and a brake force, also disabled: every getter, residual, Jacobian, solver term and the values of the C++ checkpoint | [Rust](tests/link_lock_law.rs) · [Wasm](tests/link_lock_law.mjs) | [Generator](../src/tests/rust/link-lock-law.sh) |
| [link-direct](tests/link-direct.csv) | 109 × 14/20/114/144/159 | ChLinkRevolute, ChLinkRevoluteSpherical, ChLinkRevoluteTranslational and ChLinkUniversal as standalone joints: each form of Initialize, then eight poses of two turned bodies, the last with the joint disabled: counts, link frames, points and directions, the imposed and the current distance, the reactions on both bodies, and the violation, Jacobian and solver terms of each row; a ChLinkDistance that is not initialized | [Rust](tests/link_direct.rs) · [Wasm](tests/link_direct.mjs) | [Generator](../src/tests/rust/link-direct.sh) |
| [link-mate](tests/link-mate.csv) | 108 × 56/73/265/297/313 | ChLinkMateGeneric, ChLinkMateRevolute and ChLinkMotionImposed as standalone joints: each form of Initialize, flipped hinges, and laws of position and angle in four sequences, at eight poses of two turned bodies, the last with the joint disabled: the link frames with the moving frame, the reactions on both bodies, the violation, rate, Jacobian and solver terms of each row, and the tangent stiffness | [Rust](tests/link_mate.rs) · [Wasm](tests/link_mate.mjs) | [Generator](../src/tests/rust/link-mate.sh) |
| [link-joint](tests/link-joint.csv) | 84 × 19/36/37/38/39/40/41/42 | ChJoint: the eight kinematic joints and the four bushings between two moving bodies at six poses: the joint point, the force and the constraint violation | [Rust](tests/link_joint.rs) · [Wasm](tests/link_joint.mjs) | [Generator](../src/tests/rust/link-joint.sh) |
| [link-motor](tests/link-motor.csv) | 160 × 29/76/236/252/268/284/300/316 | ChLinkMotorRotationAngle, -Speed, -Torque and ChLinkMotorLinearPosition, -Speed, -Force as standalone joints: spindles and guides, offsets, drift avoidance and three laws at nine poses over more than one turn, the last with the motor disabled: the angle or position with two derivatives, the torque or force, the reactions, the loads, the rows and the tangent stiffness | [Rust](tests/link_motor.rs) · [Wasm](tests/link_motor.mjs) | [Generator](../src/tests/rust/link-motor.sh) |
| [shaft-couplings](tests/shaft-couplings.csv) | 122 × 5/17/26 | The sizes that six shaft couplings report; the row of ChShaftsFreewheel with VI, iterative and direct solvers over fourteen steps of eight cases: engaged or free, record, reaction, Jacobian, compliance and violation; ChShaftsLoad with a law of its own, its load and matrices | [Rust](tests/shaft_couplings.rs) · [Wasm](tests/shaft_couplings.mjs) | [Generator](../src/tests/rust/shaft-couplings.sh) |
| [hydraulic-cylinder](tests/hydraulic-cylinder.csv) | 9 × 15 | ChHydraulicCylinder: areas, chamber lengths and volumes and the rod force of three cylinders at three strokes | [Rust](tests/hydraulic_cylinder.rs) · [Wasm](tests/hydraulic_cylinder.mjs) | [Generator](../src/tests/rust/hydraulic-cylinder.sh) |
| [link-force-prismatic](tests/link-force-prismatic.csv) | 96 × 31 | ForceZ and LimitZ cushions on a prismatic guide: fixed and moving guide, with and without hard stops | [Rust](tests/link_force_prismatic.rs) · [Wasm](tests/link_force_prismatic.mjs) | [Generator](../src/tests/rust/link-force-prismatic.sh) |
| [motor-linear](tests/motor-linear.csv) | 96 × 31 | ChLinkMotorLinearForce and ChLinkMotorLinearPosition on a prismatic guide, fixed and moving | [Rust](tests/motor_linear.rs) · [Wasm](tests/motor_linear.mjs) | [Generator](../src/tests/rust/motor-linear.sh) |
| [joint-revolute-translational](tests/joint-revolute-translational.csv) | 153 × 45 | ChLinkRevoluteTranslational: four multipliers, free and fixed pivot body, recovery clamp, momentum-balance loads | [Rust](tests/joint_revolute_translational.rs) · [Wasm](tests/joint_revolute_translational.mjs) | [Generator](../src/tests/rust/joint-revolute-translational.sh) |
| [primitive-debug](tests/primitive-debug.csv) | 8 × 111/759/1299/1407 | All 792 edges in four primitive line walks with identity or rotated poses and collision envelopes | [Rust](tests/primitive_debug.rs) · [Wasm](tests/primitive_debug.mjs) | [Generator](../src/tests/rust/primitive-debug.sh) |
| [tapered-frames](tests/tapered-frames.csv) | 8 × 125 | Corotating end loads, section offsets, fixed axes, sign changes and local rates | [Rust](tests/tapered_fpm.rs) · [Wasm](tests/tapered_fpm.mjs) | [Generator](../src/tests/rust/tapered-fpm.sh) |
| [tapered-lumped](tests/tapered-lumped.csv) | 3 × 573 | Mass centers, section inertia, averaged stiffness and geometric matrices | [Rust](tests/tapered_fpm.rs) · [Wasm](tests/tapered_fpm.mjs) | [Generator](../src/tests/rust/tapered-fpm.sh) |
| [track-powertrain](tests/track-powertrain.csv) | 64 × 392 | M113 engine, shifts, neutral, reverse and differential disconnection on a moving track pair | [Rust](tests/track_pair.rs) · [Wasm](tests/track_pair.mjs) | [Generator](../src/tests/rust/track-drive.sh) |

## P0 verification

1. **Standalone build.** From a full checkout, extract the output of `sh rust/package-source.sh` into a clean directory. Install the Rust Wasm target, then run the commands below there with a native linker, Node.js 20+ and a POSIX shell. On Linux also run `sh rust/check-portable.sh` to check offline compilation without the C++ toolchain and inspect runtime dependencies.
2. **Distribution.** Run `runtime-browser.cjs` against the runtime and `viewer.cjs` against the full package as described in the [build guide](README.md#build-and-verify). Exercise both lazy imports and reset the viewer. Record browser and graphics backend. A skipped GPU test leaves GPU behavior unverified.
3. **Independent reference.** In the full checkout, select the matching C++ unit test under `src/tests/unit_tests` or demo under `src/demos`. Save the revision, inputs, units, frame conventions, solver settings, timestep, sample times and expected outputs with each fixture. Keep the Rust regression runnable from those files without linking C++. Use an analytic result where available as a third check.
4. **Comparison.** For each quantity declare absolute and relative tolerances before running the comparison. Require finite samples and `abs(actual - reference) <= atol + rtol * abs(reference)`. Set absolute tolerances in physical units near zero. For impacts compare event times and integrated impulses separately from smooth trajectories. Check convergence after halving the timestep. Record any different constitutive law or integration rule explicitly.
5. **State exchange.** For systems with checkpoints, save halfway through a driven run and resume on the other target in both directions. Compare the remaining samples with an uninterrupted run. Reject truncated data and invalid IDs without changing the live system. This tests Rust checkpoint compatibility only.
6. **Regeneration.** The file [regen-map.tsv](../src/tests/rust/regen-map.tsv) lists, for each table in `rust/tests`, the generator, its options and its output file. Run `bash src/tests/rust/<generator>.sh BUILD OUT <options>` and compare `OUT/<output file>` with the table. Four generators (`archive-free`, `archive-hinge`, `archive-multi`, `archive-restart`) take the option before `BUILD`. A line with `?` and `-` has no recorded output. Most committed tables come from a Linux build. A build for Windows (Eigen 5, no FMA) gives the same table to 1e-9 for most of them. Scenes with an iteration limit, a numerical derivative, an exact-zero cancellation or a switching event amplify one rounding step to 1e-8 or more. The random draws of `core-matrix` depend on the libc and the Eigen version of the build: the Rust test takes them as inputs. The Rust replays compare with the committed tables and keep their tolerances. Two tables do not regenerate on every platform. Rows 12 and 13 of `core-matrix` hold draws of the C library function `rand`, here from glibc. `sequence-fillet` can differ from run to run, because `ChFunctionFillet3::Setup` leaves seven matrix entries unassigned.

```sh
rustup target add wasm32-unknown-unknown
cargo test --locked --offline
sh rust/package.sh --runtime dist-runtime
sh rust/check-wasm.sh dist-runtime
sh rust/package.sh dist
node dist/periodic.mjs > periodic.csv
cargo run --locked --offline --example periodic -- periodic.csv
```

Use `sh rust/check-wasm.sh --list dist-runtime` to inspect which commands the replay runner will execute, including the runtime smoke test and both boundary checks. The native checkpoint and grains exchanges run separately in the package job. Compare the reported completed count with the command list and check the separate artifact consumers. A matching count alone does not establish numerical agreement or change the parity percentage.

## Core library

Each row refers to a directory under `src/chrono`. Cross-cutting areas have multiple rows so that a working solver does not hide a missing model.

| C++ area | Status | Track | Existing Rust evidence | Next gap and acceptance check |
| --- | --- | --- | --- | --- |
| core, functions | Complete P0 | Core | `math`, `kinematics`, `functions`, `composite`, [core math and sampling](#core-math-and-sampling) and `core_inertia.rs` (rotated components with an offset force), [motion functions](#motion-functions), [core numerics](#core-numerics), [moving frames](#composition-of-moving-frames) and [auxiliary frames](#auxiliary-body-reference-frames), `sequence_edit.rs`, `sequence_motion.rs`, `sequence_splice.rs`, `core_planar.rs`, `core_vector3.rs`, `core_quaternion_ops.rs`, `core_frame.rs`, `core_moving.rs`, `core_coordsys.rs`, `core_rotation_rates.rs`, `core_quadrature_values.rs`, `core_values.rs`, `core_matrix33_raw.rs`, `core_cubic_live.rs`, `core_random_parameters.rs`, `core_bezier.rs`, `core_stream.rs`, `core_matrix.rs`, `core_sparse_archive.rs`, `core_sequence_live.rs`, `core_factory.rs`, `core_members.rs`, `core_timer.rs`, `core_calculus.rs`, `core_data_path.rs`, `core_sequence_splice.rs`, `core_mbd.rs`, `core_tensor_ops.rs`, `core_function.rs`, `core_matrix33.rs`, `sequence_xyz.rs` | The audits of the 62 headers have no open entry. Read and write whole systems through the class factory (`class_factory.rs`) and the function archives (`archive_functions.rs`) in place of the typed readers of `chrono_archive`, and archive the knots of the rotation curves, which C++ leaves out. |
| physics, bodies and joints | Partial P0 | Dynamics | `physics`, `joints`, `loads`, `core_contact_material.rs`, `core_mass_properties.rs`, `core_body_identity.rs`, `core_inactive_body.rs`, `core_sleeping_joints.rs`, `core_link_mask.rs`, `core_body_frame.rs`, [revolute comparisons](#direct-and-lock-revolute-joints), `joint_prismatic.rs`, `joint_screw.rs`, `joint_universal.rs`, `universal_swing.rs`, `vehicle_steering.rs`, `joint_loop.rs` | the hooks of ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia and ChLoadContainer (`loads/custom.rs`) evaluate a load at a state, and `loads/step.rs` steps one with the bodies in the linearized implicit Euler step only (the other steppers and the mass matrix refuse a system with one); ChConveyor (`conveyor.rs`) supports a fixed truss only, as a free one needs the moving lock of ChLinkLockLock; ChParticleCloud (`particle_cloud.rs`) keeps its particles as bodies of the system and is compared with the default stepper only; the ChExternalDynamicsODE and DAE items (`external_dynamics.rs`) follow the bodies with EULER_IMPLICIT_LINEARIZED and the explicit types and wait for the nonlinear implicit types of the system. The load objects of ChLoadsNodeXYZ (`loads/node_load.rs`) evaluate at a state; a `System` holds no FEA node to step one with. Give ChForce a programmable API beside the archive evaluator in `chrono_archive/force.rs`. Compare the compliant teeth of ChLinkLockGear, then body variable loading. Visit the links of a sleeping world in the order they were added (the port visits joints, then springs, then torsion links), compare waking through torsion links and contacts with a table, and store the reaction of a joint left out of the solve. Carry the added mass of ChLoadHydrodynamics in the steppers other than the linearized implicit Euler. Setpoint drives load the residual of the last Update by default (`Drive::set_stale_residual`); a step with NSC contacts updates afresh, but the port does not yet count the contacts of the previous step (ncontacts_old). Move the ChLinkLockSpherical users of `Joint::spherical` (world-axis rows: suspensions, the first track shoe) to `Joint::lock_spherical` ([joint-weld-turning](tests/joint-weld-turning.csv)). The rigid world `physics::System` lacks a per-body collision switch (ChBody.h:72), markers and ChForce on bodies (ChBody.h:159-197), the inertia tensor and product getters (ChBody.h:223-226, 255), the collision system choice (ChSystem.h:106), shafts and FEA meshes in the system (ChSystem.h:379, 386), removal (ChSystem.h:414-444), counters and timers (ChSystem.h:481-627), system matrices (ChSystem.h:665-679), and the system archive (ChSystem.h:689-692); the standalone joints `joints::LinkLock`, `DirectLink`, `MateLink`, `MotorLink` and `WrapperJoint` ([link-lock](tests/link-lock.csv), [link-mate](tests/link-mate.csv), [link-motor](tests/link-motor.csv), [link-joint](tests/link-joint.csv)) evaluate a joint at two body states with markers fixed on their bodies, but a `System` does not step one yet, and a marker with a motion of its own is not ported. A new `System` is a ChSystemNSC with ChSolverPSOR; connect the nonlinear implicit timesteppers (EULER_IMPLICIT, PROJECTED, TRAPEZOIDAL, NEWMARK, HHT) to it. `addRevolutePrismatic` has no test. |
| collision, physics contact | Complete P0 | Geometry | [Mesh pairs](#mesh-pair-reference-check), [sliding and release](#rigid-mesh-slide-and-release), [free meshes](#moving-meshes-at-a-shared-edge), `fea_smc`, `fea_smc_laws`, `mesh_contact.rs`, `nsc.rs`, [rotating impact](#impact-at-a-shared-vertex), `triangle_sweep.rs`, `mesh_sweep.rs`, `rotating_sweep.rs`, `rotating_mesh_sweep.rs`, `mesh_impact.rs`, `mesh_response.rs`, `mesh_group.rs`, `mesh_connected.rs`, `mesh_edit.rs`, `mesh_refine.rs`, [multicore PRIMS](tests/collision_prims.rs), [MPR](tests/collision_mpr.rs), [multicore system and rays](tests/collision_system.rs), [collision pair records](tests/collision_pair.rs), [collision info records](tests/collision_info.rs), [collision shapes](tests/collision_shapes.rs), [collision models](tests/collision_model.rs), [their archives](tests/collision_archive.rs), [lists of shapes](tests/body_shape_list.rs), [convex decomposition](tests/convex_decomposition.rs), [HACDv2](tests/convex_decomposition_hacd.rs) | None open in the audits. In a list of shapes, add the static mesh without connectivity (cbtBvhTriangleMeshShape as a child) and the one that C++ decomposes (`Body::set_collision_model` refuses both), and a binary checkpoint; check debug contacts retained by the scalar detector outside the reporting threshold. Regenerate nsc-default with `CH_USE_BULLET_DOUBLE`: with zero margin the C++ misses sphere-floor contacts that overlap by 1.1 to 3.3 mm (slide step 13, drop step 27), and the single-precision normal and depth part the drop by 3.65e-7 and the stack at step 19 ([nsc-default-envelope](tests/nsc-default-envelope.csv) replays the same scenes with the suggested envelope and margin for 100 steps within 1.4e-14). |
| solver | Complete P0 | Solvers | `solver`, `linear`, `solver_descriptor.rs`, `solver_schur.rs`, `solver_lumped_archive.rs`, `sparsity`, sparse LU and QR, [PSOR stacks](#sequential-projected-sor-in-a-spinning-mesh-stack), [Jacobi](#projected-jacobi-with-a-spinning-mesh-stack), [APGD](#sequential-apgd-rigid-contacts), `solver_stack.rs`, `solver_admm.rs`, `solver_admm_direct.rs`, `solver_mixed.rs`, `solver_precondition.rs`, `solver_blocks.rs`, `solver_steps.rs`, `solver_remap.rs`, `solver_history.rs`, `solver_archive.rs`, `solver_bb.rs`, `solver_bb_archive.rs`, `solver_apgd_archive.rs`, `solver_krylov.rs` | Replay the VI solvers (PSOR, PJacobi, APGD, BB, ADMM) on the redundant loop, stack and KRM descriptors of `solver_krylov.rs` at 1, 5, 50 and 500 iterations with warm start; broaden direct sparse solver coverage to rank and pattern changes. Match ChSolverAPGD on the Pitman arm of pitman-solvers.csv: Chrono stalls at its first iterate (0.5718 rad/s), Rust APGD reaches 0.9568 rad/s on joint rows of another scale and sign (the motor row is -2 times the Chrono row). |
| timestepper | Complete P0 | Solvers | [Constrained HHT](#constrained-hht-refinement), `step_control.rs`, `slider_control.rs`, `slider_assembly.rs`, `newmark`, `hht.rs`, `transient_accuracy.rs` and implicit Euler for coupled mesh systems. Standalone `physics::System` chooses its timestepper by `set_timestepper_type`. | Compare descriptor exchange on coupled distance and rotational constraints. `physics::System::set_timestepper_type` (ChSystem.h:94) steps EULER_IMPLICIT_LINEARIZED (the default) and the four explicit types; connect EULER_IMPLICIT, EULER_IMPLICIT_PROJECTED, TRAPEZOIDAL, TRAPEZOIDAL_LINEARIZED, NEWMARK and HHT to the rigid world (the constrained HHT steppers are written for additive-coordinate models of fixed size). |
| input_output, serialization | Complete P0 | Exchange | [JSON motor archives and restarts](#system-archive-exchange), [ASCII component exchange](#component-checkpoint-exchange), `system_checkpoint.rs`, `system_checkpoint.mjs`, [XML, binary, CSV and PovRay text](#archive-formats-and-text-writers), `archive`, `checkpoint.rs` example, `checkpoint.mjs`, `grains.mjs` and `archive_anchor.rs`, `archive_anchor_restart.rs`, `archive_profiles.rs`, `archive_math.rs`, `archive_xml.rs`, `archive_binary.rs`, `exchange_text.rs` | None open in the audits. A system checkpoint covers bodies, springs, torsion links and the common joints and refuses other content by name; the multipliers of rods and of the fixed, spherical and revolute lock joints are written, and those of the other joints are zero. ChUtilsHDF5, ChOutputASCII and ChOutputHDF5 read and write through the library-free `hdf5` module. |
| physics, shafts and hydraulics | Complete P1 | Core | `shaft`, `coupled`, `hydraulic`, `shaft_chain.rs`, `shaft_drive.rs`, `shaft_body.rs`, `shaft_power.rs`, `shaft_branch.rs`, `shaft_clutch.rs`, `shaft_gearbox.rs`, `shaft_motion.rs`, `shaft_phase.rs`, `shaft_torque.rs`, `shaft_gear.rs`, `gearbox.rs`, `hydraulic.rs`, `shaft_couplings.rs`, `hydraulic_cylinder.rs` | The audits of the 21 headers have no open entry. The train solves a freewheel as a one-sided row; `SystemFreewheel` holds the engaged or free row of a linear solver for a system that assembles it. Step ChShaftsTorsionSpringDamper against the C++ stiff load, then compare a sliding rack with compliant stops and hydraulic pressure. |
| geometry | Complete P1 | Geometry | `geometry`, `curve`, `mesh_inertia.rs`, [splines and surfaces](#core-source-map), `nurbs_projection.rs` and `curve_distance.rs`, `nurbs_split.rs`, [geometry values and archives](tests/geometry_any.rs) | The audits of the 30 headers have no open entry. Accept NURBS, Bezier and cam sub-lines in LinePath. |
| fea, structures | Complete P1 | Continuum | `gauss_rule` and `core_gauss.rs`, `beam`, `beam_sections.rs`, `beam_spin.rs`, `beam_transient.rs`, `shell`, `tetra`, `tetra10`, `hexa`, `hexa_ancf`, `shell_reissner`, `ancf_core`, `shell_ancf`, `shell_ancf_3443`, `shell_ancf_3833`, `beam_ancf`, `beam_ancf_3243`, `beam_ancf_3333`, `hexa_ancf_3843`, `hexa_ancf_3813`, `hexa_ancf_3813_9`, `spring`, `truss`, `fea::polar` and `fea_polar.rs`, `fea_bar_element.rs`, `fea_tetra10_corot.rs`, `beam::ancf` and `fea_cable_element.rs`, `fea_hexa.rs`, `fea_reissner.rs`, `fea_reissner_plastic.rs`, `fea_ancf_shell.rs`, `fea_ancf_3443.rs`, `fea_ancf_3833.rs`, `fea_ancf_beam.rs`, `fea_ancf_3843.rs`, `fea_ancf_3813.rs`, `fea_ancf_3813_9_plastic.rs`, `fea_spring.rs`, `fea_static_bodies`, `fea_dynamic_bodies`, `fea_gravity` and [triangle contact loads](#triangle-contact-loads) | Check moving-frame tangent operators and loaded beam trajectories. A ChMesh steps with the bodies, joints, shafts and contacts of a ChSystem (`physics::System::add_mesh`, `system_mesh.rs`, `system_mesh_beam.rs`); open there: the timesteppers other than the linearized Euler, checkpoints and static analyses of a system with a mesh. ChBeamSection, ChBeamSectionShape, ChBeamSectionCosserat, ChBeamSectionTaperedTimoshenkoFPM, ChRotUtils, ChGaussPoint, ChGaussIntegrationRule, ChMatrixCorotation, ChElementTetrahedron, ChElementCorotational, ChElementSpring and ChElementBar have no open row; of ChBuilderBeam only the motor of the extruders in a stepped mesh remains (`BeamExtruder` gives their nodes, elements, motor frames and contact nodes, `fea_extruder.rs`) (`fea::sections`, `fea::corotation`, `fea::element_traits`, `gauss_rule`, `fea_sections.rs`). Step the ChLinkMotorLinearSpeed of the extruders with the Euler and IGA beams of a system mesh, and port the contact node cloud, collision models and checkpoints of ChFfrfBody, ChLinkBeamIGAFrame, ChLoadContactSurfaceMesh, ChContactSurfaceMesh on rigid shapes, NSC and free bodies for the node clouds of the mixed mesh (which replays a ChContactSurfaceNodeCloud on a fixed box in ChSystemSMC, `fea_mesh_contact.rs`, within single-precision ulps of Bullet's witness points), contact on rotating and field nodes, node loads inside mesh steps with their Jacobian, and the bar meshes of `truss` moved onto the mixed mesh of `fea::step` (which steps every node type with bodies, ChLinkNodeFrame, ChLinkNodeSlopeFrame, ChLinkMateFix, ChLoaderPressure on shells, node-to-body springs and bushings (ChLoadNodeXYZBodyBushing included), ChLoaderPressure on tetrahedron and hexahedron faces, ChLoaderForceOnSurface, densely below 1024 unknowns and by the sparse LU after its approximate minimum degree order above; the hexahedra of `hexa` step on it); the headers of `src/chrono/fea` outside the continua are audited. ChLoadsNodeXYZRot (`fea::node_load`), ChRotUtils (`fea::rotutils`), ChUtilsFEA (`fea::lu`), ChFfrfRotation and the node classes ChNodeFEAxyz, ChNodeFEAxyzD, ChNodeFEAxyzDD, ChNodeFEAxyzDDD, ChNodeFEAxyzP and ChNodeFEAcurv (`fea::elements::node`) and ChNodeFEAxyzrot (`fea::elements::node_rot`), with their JSON archives, are replayed ChMaterialShellKirchhoff (`shell_material` Kirchhoff types) and ChElementShellBST (`fea::elements::shell_bst`) are replayed; so are the continuum materials of ChContinuumMaterial.h (`fea::elements::continuum`, with the P-wave modulus of ChContinuumMaterial.h:100 behind the compiled quirks); ChElementBar, ChElementCableANCF, ChElementTetraCorot_10 and ChPolarDecomposition are done. Chrono has no concrete Reissner plasticity model to port. ChBeamSectionEuler.h is done (`beam::SectionMass`, `beam::euler::SimpleSection`, `euler_section.rs`), and so is ChFfrfReduction.h with its mesh paths (`ffrf::reduction::SourceMesh`, `fea_ffrf_mesh.rs`). |
| fea, materials and fields | Complete P1 | Continuum | `plasticity`, `field`, `field::stress` and `field_materials.rs`, `field::heat` and `field_heat.rs`, `field::deformation` and `field_deformation.rs`, `field::model` and `field_model.rs`, `field_newton.rs`, `field::stress::plastic` and `field_point_data.rs`, `field::builder` and `field_builder.rs`, `TemperatureLink` and `field_links.rs`, `field::thermal_model` and `field_thermo_model.rs`, `field_faces.rs`, `field_pressure.rs`, `field::generic_model` and `field_generic_model.rs`, `field::glyph_model` and `field_glyphs.rs`, `mesh_io`, `field_thermal.rs`, `field_plasticity.rs`, `field_boundary.rs`, `field_curved.rs`, `thermal_prescribed.rs`, `thermal_implicit.rs`, `thermal_element.rs`, [electrode comparison](#electrode-comparison) | The audits of the 48 headers have no open entry. The displacement and coupled models accept ChLoaderPressure on field faces (#550). Remaining integration work includes a moving-body field constraint (#548) and sharing `field::thermal_model` with `thermoelastic` and `ThermalMesh` (#549). |
| particlefactory | Complete P1 | Core | `particle`, `emission.mjs`, `moving_emitter.rs` and `mixed_emitter.rs`, `particle::creator`, `particle::source` and `particle::processor` with `particle_factory.rs`, [per-scan margins and Wasm limits](reviews/360.md) | The audits of the nine headers have no open entry. Custom C++ subclasses have no counterpart except the creation callbacks, and the random creators are not wired into `Emitter`. Compare dense piles, persistent manifolds and recycling of mixed nonspherical families. |
| utils | Complete P1 | Core | `controller`, `driver`, `sampling`, `driving.rs`, `controller_steering.rs` and `controller_loop.rs`, `vehicle_feedback.rs`, `core_planar.rs`, `filters`, `shock`, `control_filters.rs`, `control_steering.rs` for the XT, SR, Stanley and pure-pursuit controllers and the adaptive speed controller, `control_drivers.rs` for the ACC, closed-loop, AI and human drivers, `utils_validation.rs` for ChValidation, `utils::body_geometry`, `utils::creators`, `utils::generators` and `utils::benchmark` for ChBodyGeometry, ChUtilsCreators, ChUtilsGenerators and ChBenchmark, `math::utils` for ChConstants and the helpers of ChUtils.h, `force_functors` and `torque_functors` for the translational and rotational functors of ChForceFunctors | The audits of the 18 headers have no open entry. Check scheduling inside nested regions and parallel solver reductions. Audit ChPathFollowerDriver.h and AIDriver.h. Export the throttle threshold of the ACC and closed-loop drivers to Wasm. |
| assets | Complete P2 | Geometry | `assets::VisualModel`, `assets::record::Asset`, `assets::glyph_shape`, `asset_instances.rs`, `assets_archive.rs`, `render::visual_system`, `color`, `image`, `camera`, `viewer.cjs` | The audits of the 27 headers have no open entry. Load texture image data and verify full animated material and light trees. |
| gpu, multicore_math | Complete P2 | Solvers | [26 compact operations](tests/multicore_compact.rs), [54 scalar and vector operations](tests/multicore_vectors.rs), [27 matrix operations](tests/multicore_matrix.rs), signed SVD and polar factors, [four rectangular products](tests/multicore_rectangular.rs) on CPU, [native GPUs](gpu/tests/matrix.rs) and browser WebGPU. | Check mixed decompositions against CUDA if its missing header is recovered. |

## Simulation modules and models

Paths in this and the following table are under `src`.

| C++ area | Status | Track | Existing Rust evidence | Next gap and acceptance check |
| --- | --- | --- | --- | --- |
| chrono_vehicle, wheeled assembly and driver | Partial P0 | Dynamics | `wheeled`, `axle`, `steering`, `axle_replay.rs` with the suspension families of the replay tables against the real chrono_vehicle classes, `suspension_rig_model.rs` with the suspension test rigs on a vehicle, `wheel_rig_model.rs` with the wheel test rig on rigid and SCM soil (its CRM and granular patches remain), `steering_replay.rs` with the rack, Pitman, rotary and steering column models against the real classes, the trailer cases of `axle_replay.rs` for ChWheeledTrailer with a hitch and a fifth wheel, `vehicle_files.mjs`, `hmmwv_full.rs`, `vehicle_steering.rs` for a fixed front assembly and `vehicle_free.rs` for two moving axles, Fiala contact and a powered rear differential with a modulated lock; `tire_handling_model.rs` for the Pac89, Pac02 and TMsimple tire force elements and `tire_rigid_model.rs` for the rigid cylinder and mesh tire; `powertrain_queries.rs` with the queries of three engine and four transmission classes against the compiled ones (shaft classes within 3.4e-9 over 260 steps); `vehicle_core` with the base classes of src/chrono_vehicle (tags, ChPart inertia, ChWorldFrame, ChTerrain, ChTransmission gears, ChChassis and ChVehicle kinematic queries, ChDriver inputs) | Restart the coupled body and shaft state of [wheeled-simple-map](tests/wheeled-simple-map.csv) from each row (its rows carry them; the TMeasy bristle deflections, the effective radius and the lagged tire force of ChWheel::Synchronize are not in them, and `wheel` has no setter for them), so that the vehicle step and not only the powertrain is compared from the compiled state. The synced HMMWV restarts from each row of the compiled restart state ([wheeled-sync-state](tests/wheeled-sync-state.csv)) within the spread of the 150-iteration solver, with the compiled brake lag of ChLinkLockBrake (`set_brake_lag`). The co-simulation node restarts from the compiled state of rank 0 ([vehicle-cosim-wheeled-restart](tests/vehicle-cosim-wheeled-restart.csv)) within 3.2e-10 m over 10 steps from converged states, braking included; in the steering step of wheeled-sync at 1.65 s it is the compiled solver, which stops after 4096 sweeps. Find why the bushed wishbone drifts from Chrono after the first step, then give the Balancer its Bushing Data pins with the same bushing. Connect the steering column of ChPitmanArmShafts to a chassis that turns, replay ChBrakeShafts on a wheel against the compiled class, port the mechanism of ChWheelTestRig (its logic is in `wheel::WheelTestRig`; the steering actuators, `WheelAssembly` and the steering map need the suspension assembly; the carrier, slip body, motors and the suspension assembly analyses are not), the revolute-spherical joint has the compiled body-1 Jacobian of its plane row (ChLinkRevoluteSpherical.cpp:225) as the `revolute_spherical_jacobian` compiled quirk ([rev-sph-jacobian](tests/rev-sph-jacobian.csv)); match the Pitman motor row next, compare a nonzero camber and toe, and check force recovery on a moving chassis after a curved obstacle. Then port the tire parameter sets of the other vehicle models. Built from prismatic joints, a weld and a lock revolute in `physics::System`, the DROP rig with the rigid HMMWV tire follows the compiled rig to 1e-10 m/s until the tire touches the patch; there Bullet makes one cylinder-box contact and `Cylinder::cuboid_manifold` two, so the hub speed differs by 1.6e-3 m/s after the first contact step. The scalar contact mode gives the Bullet contacts ([wheel-patch](tests/wheel_patch.rs) replays a free tire on a box patch with them, NSC); replay the SMC rig in that mode next. TEST mode also needs `ChLinkLockLock::SetMotionAng1`, the guide rows of `ChLinkMotorLinearSpeed` and the two-shaft wheel drive in the contact system. The deformable tires ([tire-fea](tests/tire_fea.rs)) build their meshes, masses, pressure loads and shell forces; next attach the rim nodes to a spindle, add the contact surface and press a small tire on a plane. [SolidFEATire](tests/solid_tire.rs) uses `mesh_io` for the Abaqus mesh, the pressure surface and the connected nodes. For the base classes, add the ChVehicleOutput database once an assembly exposes its components (the vehicle data prefix is in `DataPaths`). Audited gaps: checkpoints of body records only (ChVehicle.h:315). Also: no wheel entry point applies a supplied tire force (ChWheel.h:85); the ChDrivelineWV rows are checked only against hand-written values. |
| chrono_vehicle, tires and terrain | Partial P1 | Dynamics | `wheel`, `tire`, `terrain`, `scm`, `tire_tmeasy.rs`, `tire_methods.rs`, `tire_handling.rs`, `tire_rigid.rs`, `tire_sweep.rs`, `tire_visual.rs`, `scm_frame.rs` | Run the vehicle JSON Template dispatch for the four handling and rigid tires (the spindle visualization assets of the JSON force-element tires and wheel are compared in `tire_visual.rs`), then compare the tire parameter sets of the other vehicle models with the compiled classes. Terrain: replay SCM bulldozing with raises clamped by a ray hit (RemoveMaterialFromNode, the hit level of unloaded hits) and the Bullet ray path of SCM meshes and primitives against the compiled class; drive the SPH step from CRMTerrain (its moving patch and the particle relocator replay in `terrain::crm` and `sph::relocator`); the smoothed POV-Ray export of a mesh without vertex normals. FlatTerrain, RigidTerrain boxes, meshes, height maps, point clouds, patch records and ground bodies, RandomSurfaceTerrain, the SCMTerrain height, normal and point queries, the SCM contact forces, active domains, bulldozing raise, test height, boundary, ray-cast and recorded node counts, node lists, co-simulation and visualization mesh with its plot types, colour maps, WriteMesh, back-end settings, step statistics and node forces are replayed. CRGTerrain and the OpenCRG reader and evaluators it calls are ported and replayed against the compiled library on all 41 roads of data/vehicle/terrain/crg_roads. FEATerrain builds its ANCF brick box and steps it; the elastic steps are replayed. GranularTerrain fills its container with spheres of `physics::System`, whose boundary contacts and moving patch are replayed. The toroidal ANCF and Reissner tires carry no contact material (ANCFToroidalTire.h:55, ReissnerToroidalTire.h:56); the Fiala omega differs out of contact (ChFialaTire.h:75). Also: the flexible tire node exchanges mesh state with C++ (ChDeformableTire.h:82,87) and requires separate spindle restoration; no tire step size (ChTire.h:64); no tire-level ReportTireForce of the rigid tire (ChRigidTire.h:63); CRMTerrain only moves its patch, without Advance, RegisterVehicle, active domain or free-flow setters (CRMTerrain.h:51, CRMTerrain.h:64, CRMTerrain.h:82). |
| chrono_vehicle, tracked assembly | Partial P1 | Dynamics | `driveline`, `track.rs`, `track_single_pin.rs`, `track_sprocket.rs`, `track_double_sprocket.rs`, `track_double_pin.rs`, `track_damper_suspension.rs`, `track_idler.rs`, `track_wheel.rs` and `track_parts.rs`, `track_band.rs`, `track_ancf.rs` and `track_rig.rs` | The single-pin and double-pin rigs are solved in physics::System and match the compiled steps to the rounding of the compiled rig (four single-pin steps in a row to 1.4e-10 m/s, three double-pin steps at 60 solver iterations to 4.5e-7 m/s, two connectors with bushings to 4.3e-5 m/s at 15 m/s, three Marder steps at 30 iterations to 7.6e-10 m/s); step 3 of the single-pin rig needs the minimum bounce speed that the compiled container leaves uninitialized (0 there, 0.15 m/s documented). ChSolverBB at the 150 iterations of ChVehicle amplifies rounding: one unit in the last place moves the compiled Marder step 2 by 0.58 m/s and the rig without shoes by 1e-2 m/s after step 2, so longer runs need a comparison by energy, speed and tension. Then: Bullet-equivalent shoe, wheel and post contacts, the run, and the vehicle of a file (`TrackedVehicle`) in a System, which only the M113 and Marder wrappers have. The band bushing track lays its belt and steps its 210 bushings (four compiled steps), and the band sprocket contacts match the compiled callback. The belt of ANCF band shoes is built around the wheels and moves without them (ten compiled steps); a run of it with the wheels needs one solve of the rigid joints, the contacts and the shells. Rollers turn on the chassis in the single-pin assembly (three compiled steps with roller contacts); the distance idler turns its carrier on a revolute and drives it with the linear actuator from the last arm (three compiled steps; the compiled actuator keeps the default offset of 0.1 m, which `compiled_quirks` reproduces); rotational damper suspensions add their ChLinkRSDA shock about the arm axis, and a locked arm is held by a ChLinkLockLock (three compiled steps each). The parts report their inertia properties (the compiled ChTrackAssembly inertia subtracts M² S(c) in place of M S(c), which `compiled_quirks` reproduces). |
| chrono_models/vehicle | Partial P1 | Dynamics | `hmmwv`, [gator.rs](tests/gator.rs), the UAZ leaf spring axles of [axle_replay.rs](tests/axle_replay.rs), `wheeled::walking`, [M113 components](tests/m113_components.rs) and `vehicle_models` with the tire, engine, transmission, chassis, wheel, brake, driveline, steering and double wishbone classes of the ARTcar, BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee, Sedan, MAN, mrole and UAZBUS models, the Generic and Sedan multi-links, the CityBus and UAZBUS leaf spring and toe-bar axles, the UAZBUS SAE leaf spring axle and the HMMWV, mrole and Generic reduced double wishbones, the parts, tube axles, FMTV anti-roll bar and MTV balancer of the Duro, Kraz, MTV (FMTV, LMTV, MTV) and Unimog U401 models, and the vehicles Duro_Vehicle, U401_Vehicle, Kraz_tractor with Kraz_trailer, MTV_Vehicle (walking beam), CityBus_Vehicle, HMMWV_VehicleFull and HMMWV_VehicleReduced, mrole_VehicleReduced, UAZBUS_Vehicle, Sedan_Vehicle, BMW_E90_Vehicle, ARTcar_Vehicle, G500_Vehicle, Gator_Vehicle, Cherokee_Vehicle, FEDA_Vehicle and Generic_Vehicle, assembled from class descriptions and compared after Initialize, read from the compiled C++ ([models-tires](tests/models_tires.rs), [models-powertrain](tests/models_powertrain.rs), [models-parts](tests/models_parts.rs), [models-drivelines](tests/models_drivelines.rs), [models-steering](tests/models_steering.rs), [models-wishbones](tests/models_wishbones.rs), [models-multilink](tests/models_multilink.rs), [models-leafsprings](tests/models_leafsprings.rs), [models-subsystems](tests/models_subsystems.rs), [models-reduced](tests/models_reduced.rs), [models-generic-suspension](tests/models_generic_suspension.rs), [models-feda-suspension](tests/models_feda_suspension.rs), [models-tire-visual](tests/models_tire_visual.rs), [models-two-axle](tests/models_two_axle.rs), [models-vehicles](tests/models_vehicles.rs), [models-tracked](tests/models_tracked.rs) and [models-tracked-powertrain](tests/models_tracked_powertrain.rs) for the M113 and Marder tracked parts, assemblies, vehicles, engines and transmissions) | Lay out the band-bushing shoes and web segments of M113_Vehicle_BandBushing ([models-tracked-bodies](tests/models-tracked-bodies.csv) compares every other body), then step the assembled M113 on flat ground against C++ (it needs shoe, wheel, sprocket and ground contact in physics::System and a free tracked vehicle), where the contacts of the M113 and Marder wrappers come from the caller: `physics::System` does not detect the shapes of the track or of the chassis (`InstalledTracked::chassis_collision`), and no smooth-contact run is compared yet; the M113 with ANCF bands is built and compared after Initialize but not stepped with its belts. Export the suspensions that no table holds yet (the `mrole_DoubleWishbone` classes are in `trucks.tsv` and the MAN axles in `man.tsv`; `CityBus_SolidAxle` is abstract in C++ and its table, `citybus.tsv`, has no trackbar for `SolidSpec`); a Generic_Vehicle with a mixed powertrain (shaft engine with a map transmission or the reverse) needs an assembly of the two; the vehicles above are assembled from class descriptions only and match C++ at rest ([models-vehicles](tests/models_vehicles.rs)); the HMMWV_Full with TMeasy tires, built by the shared wrapper `vehicle_models::wrapper::VehicleModel`, follows the compiled wrapper through a settle, a throttle ramp and a steer ([models-wrapper](tests/models_wrapper.rs)); the Sedan, BMW_E90, ARTcar, G500, Gator and Cherokee follow their compiled wrappers from every recorded state ([models-cars3-wrappers](tests/models_cars3_wrappers.rs)); the G500 is refused with a simple powertrain, and the CityBus too, whose replay needs more solver iterations than the port accepts; MAN_5t, MAN_7t and MAN_10t follow theirs in restarted windows ([models-man-wrapper](tests/models_man_wrapper.rs)) and show the same shapes ([models-man-visual](tests/models_man_visual.rs)), without the contact shapes of their chassis (`SetChassisCollisionType`); compare such a run of the others with C++ (FEDA), then assemble the other vehicles, and moving track contact. HMMWV_ShockForce, the linear stops of Sedan_DoubleWishbone and the stop curve of CityBus_LeafspringAxle have no C++ JSON template key; they take port keys of `tsda` ([models-wishbones](tests/models_wishbones.rs), [models-leafsprings](tests/models_leafsprings.rs)). LMTV_Vehicle, UAZBUS_SAEVehicle, mrole_VehicleFull and MTV_Vehicle with shaft brakes are descriptions of `vehicle_models` that `truck_vehicle::install` places, with the hardpoint and debug logs of the truck classes ([models-truck-logs](tests/models_truck_logs.rs)); the [FEDA wrapper](tests/models_feda_wrapper.rs) and its [Wasm replay](tests/models_feda_wrapper.mjs) cover configuration, a single step and prescribed transmission inputs, with a rolling C++ comparison still open; Duro, U401, UAZBUS, UAZBUS_SAE, LMTV, MTV, mrole_Full, mrole_Reduced and Kraz are data of the shared wrapper (`trucks::WRAPPERS`), which follows every compiled one ([models-fleet-wrappers](tests/models_fleet_wrappers.rs)) (the roll stabilizer of Duro_Vehicle and the spring and shock getters of Duro_Vehicle, U401_Vehicle, Kraz_tractor, Kraz_trailer and MTV_Vehicle are in `vehicle_models::trucks`, [models-trucks](tests/models_trucks.rs)). Duro_Vehicle, U401_Vehicle and UAZBUS_Vehicle drive the suspension indexes [1, 1] as compiled, Duro_Vehicle, U401_Vehicle and mrole_VehicleReduced return a wheelbase that is not their axle distance, and UAZBUS_Vehicle has the front brake classes on its rear axle; the descriptions hold the documented values and `vehicle_models::compiled_json` gives the compiled ones through the two-axle shaft reader, including both rear differentials. Both ports [replay Duro and U401](tests/models-vehicles-run.md) at 150 and 4096 sweeps. The direct JSON installation and the stepped model wrappers have distinct coverage ([#552](https://github.com/danielsimonjr/chrono-rs/issues/552)). The other vehicles follow; ChShaftsDriveline6WD/8WD, ChDrivelineWV and ChWheeledTrailer have no port. The HMMWV ANCF, ANCF4 lumped and Reissner tire meshes are [ported](tests/tire_fea.rs); they do not run in a vehicle yet.
| chrono_models/robot | Complete P1 | Dynamics | [Industrial robot comparisons](#industrial-robot-comparisons) cover trajectories, forward and inverse kinematics, SCARA gravity loads and six-axis torques under reversal and tool loading. Generic RoboSimian URDF tests use `robot_dynamics.rs`, `robot.mjs` and `landing.mjs`. | The data-file robot driver is replayed in [robot-actuation](tests/robot-actuation.csv). Compare loaded moving-base arms. Curiosity and Viper are replayed as assemblies and drivers in [robot-curiosity](tests/robot-curiosity.csv) and [robot-viper](tests/robot-viper.csv); Viper and Curiosity step with Update in the loop in [robot-viper-step](tests/robot-viper-step.csv) and [robot-curiosity-step](tests/robot-curiosity-step.csv) (in the air; Curiosity with the stalled ChSolverBB solve of 2000 iterations; the replays run with `set_compiled_quirks`, which gives the angle motors one step late as compiled). Contacts, a drive on a floor, locks and external loads are in [robot-rover](tests/robot-rover.csv). The Viper drives on SCM terrain in [robot-viper-scm](tests/robot-viper-scm.csv). The wheel mesh against a box follows Bullet in [mesh-viper-box](tests/mesh-viper-box.csv) (266 contacts, every triangle alone too; Viper's envelope of 0.01 m and margin of 0.005 m hold only when set after the ChSystemNSC constructor, which resets both defaults to 0.03 m and 0.01 m). RoboSimian's assembly, driver and free flight are replayed in [robot-robosimian](tests/robot-robosimian.csv). The driven flight holds to 1e-11 except near the fastest swing of the pose phase and the change from Hold to Start (7.0e-10, the tilt of the hinge, which the row of `Drive` leaves out). The welds use the ChLinkLock rows of `lock_revolute` and a held angle; `Joint::weld_at` now has the same frame-2 rows and could replace them. Motor torques, contacts and steps on a floor, wheel angles over several turns, the direct-drive wheel and the output lines are in [robot-robosimian-rig](tests/robot-robosimian-rig.csv). The industrial robots step with their motors, setpoints, SetPoseTCP and attached bodies in [robot-industrial](tests/robot-industrial.csv): with the tilt of the hinge in the motor row they agree to 1e-13, and the present row of `Drive` keeps second-order errors (3.0e-8 rad). `set_compiled_quirks` welds the screw of the SCARA as compiled. RoboSimianURDF with its checkpoint and steps on a floor is replayed in [robot-robosimian-urdf](tests/robot-robosimian-urdf.csv). It takes smooth contacts only, reads the states of a checkpoint and not the optional block of accelerations and multipliers after them, and has no visual meshes. |
| chrono_parsers | Partial P1 | Exchange | `mbs_yaml`, `opensim`, `adams`, `parser_yaml.rs`, `parser_opensim.rs`, `parser_adams.rs`, `urdf`, `parser_urdf.rs`, `xml`, `urdf_mesh.rs`, `robot_dynamics.rs` | Build YAML models with HHT and the full implicit Euler integrators, whose steps do not take ChLinkLock joints, and with NSC contact, mesh or hull files, or more than one material per body; create SPH wrappers with FEA meshes, motors or controllers; write the joint reactions of a potential-flow wrapper after its first step; step a wheel rig on the granular or CRM terrain of its file; create the band track of ANCF shells of an M113 file. Read the Adams RACKPIN joint (ChLinkMateRackPinion, default radius 0.1 m; the deck PD is ignored) of test_RackPinion_Case01.adm and the OpenSim PrescribedController records of the actuator demos. Audited gaps: ChParserPython::ImportSolidWorksSystem needs an embedded PyChrono. |
| chrono_modal | Complete P1 | Solvers | `modal`, `cms`, `ffrf`, `components.rs`, `modal_ffrf.rs`, `modal_eigen` ([problem scaling and rigid-body modes](tests/modal_rigid.rs), [Krylov-Schur modes](tests/modal_krylov.rs), [damped modes](tests/modal_damped.rs), [Lanczos modes](tests/modal_lanczos.rs), [generic problems](tests/modal_generic.rs), [component mode synthesis](tests/modal_cms.rs), [item lists and a stepped reduced assembly](tests/modal_cms_system.rs)) | Couple the boundary items of `CmsSystem` to links other than mates (`ChLinkLock`, motors) and to bodies outside the assembly; read the timers of the reduction in JavaScript; read and write Chrono's archive classes (the reduced model and the item lists use the crate's checkpoint envelope); Eigen's order of the principal axes of the mass-center frame. |
| chrono_fsi/sph | Complete P1 | Continuum | `fsi`, `sph`, `sph_kernels.rs`, `sph_crm.rs`, `sph_boundary.rs`, `sph_cfd.rs`, `sph_shifting.rs`, `sph_dynamics.rs`, `sph_run.rs` | The audits of the 48 headers and device sources have no open entry. Compare full-size waves and flexible coupling against CUDA. Check incompressible flow and impulse conservation. The fluid right-hand side with its corrected operators (`sph::cfd`), Calc_Shifting_D and the density re-initialisation (`sph::shifting`) replay the upstream kernels. Upstream, DIFFUSION_XSPH drops its XSPH term and ForceSPH never lets calcRho_kernel write; `compiled_quirks` and the documentation of `sph::shifting` cover both. The fluid rates and the shifting also run in WGSL (`rust/gpu/shaders/sph.wgsl`, native and browser) against the f64 kernels; the Adami and Holmes boundary kernels with the kernel support sums run in WGSL too (`chrono_gpu::sph::SphBoundary`, `gpuSphBoundary`); the GPU still lacks the hash grid and neighbor lists (the CPU search follows the upstream order), the corrected operators, CRM and the integration steps. The per-marker kernels of SphFluidDynamics.cu (active domains, Euler and midpoint steps, inlet and periodic boundaries) replay in `sph::dynamics`. The BCE generators (`bce`: every CreatePoints method, CreateFeaMesh1DBce and CreateFeaMesh2DBce) replay the real member functions. The particle and wall grids of ChFsiProblemCartesian and ChFsiProblemCylindrical (`sph::problem`: box, height map, cylinder, containers, ProcessBody for primitive shapes, Initialize) replay the real member functions, and `Problem::from_description` builds them from the fluid files of `data/yaml/fsi`; `Problem::build_fsi` hands the grids and the rigid bodies to the explicit step of `sph::run` (with shifting, periodic axes and the density re-initialisation; `Config::from_description` reads the fluid files) coupled to the multibody system by `fsi::FsiSystem` (ChFsiSystem::DoStepDynamics with the CONCURRENT and SEQUENTIAL schemes, the sub-steps of both phases, a set gravity, a frame acceleration and an MBD callback, against the real ChFsiSystem.cpp with a stub fluid to 4.7e-12, fsi-coupling; the phase timers and RTF take a caller clock, in Wasm between the stages of a step): sphere_drop of `data/yaml/fsi` runs 20 steps with the sphere in the fluid, and the first body force and its torque about the center of mass match the Adami state and CfdCalcRHS_D of `sph::boundary` and `sph::cfd` to 1e-9. The explicit step itself (`sph::run::System`, `createSphRun`) composes those kernels as SphFluidDynamics::DoStepDynamics does (Euler, RK2, symplectic and implicit (`sph::isph`), CFD and CRM, the proximity search at every `num_proximity_search_steps`-th step, Adami or Holmes walls, moving rigid-body markers and their loads) on scenes of the real ChFsiProblemCartesian, and its states, rates and loads over 20 steps match the real kernels compiled on the host to 7.3e-13 relative (sph-run; bit for bit for the still granular block, the rolling wheel and the implicit step with that wheel; periodic boxes with density re-initialisation to 4.3e-14). Held in the tank, the sphere of sphere_drop feels a first-step vertical load of -5.8, 57.2 and 24.6 N at d0 = 0.04, 0.02 and 0.01 m, and 27.6 N at its own 0.025 m, against its Archimedes load of 70.9 N, in the compiled C++ as in the port, and the load does not settle within 20 steps: ProcessBody removes the fluid within one spacing of the sphere, which leaves a gap of one to two spacings that the support of 2h with h = d0 hardly bridges. The rates of the last (half-step) evaluation, which OnExchangeSolidForces hands on, give 28.1 N; the step starts from the depth pressure of DepthPressurePropertiesCallback. The CRM terrain runs with a wheel and its moving patch (`CrmTerrain::system`, `synchronize_system`). The wave tank, ProcessBodyMesh and the FEA pruning run in `sph::problem` (sph-wavetank, sph-problem, sph-fea-run). The splashsurf particle file and command line (`sph::splashsurf`) replay ChFsiSplashsurfSPH byte for byte; the reconstruction itself runs outside Chrono. The neighbor search of SphCollisionSystem.cu (hash, stable sort, cell ranges, neighbor lists) replays in `sph::grid::neighbor_search`; the copies between the original and the sorted arrays are `sph::grid::reorder_data` and `copy_sorted_to_original`. Implicit SPH runs in `sph::isph` with the Jacobi iteration or, by choice, BiCGStab or GMRES of `linear::krylov` (upstream, SphLinearSolverBiCGStab and SphLinearSolverGMRES are excluded from the build and such a choice calls a solver that was never created, SphForceISPH.cu:1122); its kernels, with those that no compiled step launches, replay one by one (`sph::isph::kernels`, sph-parts); the marker types, the reference arrays and AddSphParticle replay in `sph::markers` and `System::set_particle` (sph-markers); its Shifting adds the self entry of each neighbor list at the replaced separation (eps h, 0, 0) despite its d > 0 guard (SphForceISPH.cu:831), which drifts every moving particle along +X, so the port leaves it out unless `compiled_quirks`. The FEA marker kernels of SphBceManager.cu run in `sph::fea` (node directions, segment normals, marker states and accelerations, the node forces in the device's block order, bit for bit, sph-fea-markers) and inside the step of `sph::run` (sph-fea-run; `fsi::Interface` hands over the node states and forces, fsi-interface); the array sizes of CheckActivityArrayResize have no counterpart (the rigid-body marker kernels and CopySortedToOriginal run in `sph::run`); `IntegrationScheme::VERLET` is documented as velocity Verlet, but `SphFluidDynamics::DoStepDynamics` has no case for it, so the compiled step leaves the fluid unchanged; the schemes that run are Euler, RK2 and symplectic, built from the Euler and midpoint kernels, and the implicit step. The fluid solver builds its wall ghosts from the same weighted sums as the Adami kernels (`sph::boundary::AdamiSums`). Differences: the VERLET scheme has no step in either (ChFsiDefinitionsSPH.h:42); the Krylov residual is relative where C++ reports the absolute recursive residual (SphLinearSolver.h:67). Active domains (sph-run case 17) are refused with the implicit step and with a proximity search that skips steps. The kernels of the FEA meshes have no WGSL. |
| chrono_fsi/tdpf | Complete P2 | Continuum | `tdpf::hydro` (six-axis loads on several bodies, `tdpf_hydro.rs`), `tdpf::floating` (free bodies with coupled added mass, `tdpf_floating.rs`), `tdpf::constraints` (ChLinkLock joints and ChLinkTSDA springs with the added mass, `tdpf_joints.rs`), `tdpf::state_space` (state-space radiation, `tdpf_state_space.rs`), `tdpf::Heave`, `tdpf::bemio` | The audits of its 6 headers have no open entry. `tdpf::view` draws the waves. Port nonlinear hydrostatics on OBJ meshes. |
| chrono_dem | Complete P1 | Continuum | `dem`, `dem_units.rs`, `dem_history.rs`, `dem_meshes.rs`, `dem_mesh_rolling.rs`, `dem_mesh_seam.rs`, `dem_view.rs`, `webgpu.cjs`, [native GPU](gpu/tests/dem.rs) | All audited declarations have portable evidence. The 44-case host replay covers material and coefficient force accumulation. The maximum speed query has a host lifecycle test. CUDA execution, device allocation measurements (#410) and atomic ordering remain unverified. The binary checkpoint and the particle and contact history files do the work of WriteCheckpointFile; its text format is not read. The WebGPU path refuses the settings that its kernels lack (`Dem::device_support`). |
| chrono_peridynamics | Complete P1 | Continuum | `peridynamics`, `bond_energy.rs`, `peri_linear.rs`, `fragment_contact.rs`, `peri_fracture.rs`, `peri_fill.rs`, `peri_materials.rs`, `peri_springs_breakable.rs`, `peri_bb_implicit.rs`, `peri_fill_layers.rs`, `peri_composite.rs` (several micro-brittle matters on one cloud), `peri_kinds.rs` (matters of different kinds on one cloud), `peri_implicit.rs` (implicit bond-based matters alone and among others), `peri_cloud.rs` (Fill and FillBox node masses, ForceToRest), `peri_horizons.rs` (nodes of different horizons in one matter) `peri_surfaces.rs` (one contact surface per matter, one collision radius per node) `peri_container.rs` (counts, proximities, removed nodes, horizon of a mixed pair) `peri_checkpoint.rs` (restart of every matter bit for bit with broken bonds, contact and obstacles) `peri_forces.rs` (node forces and bond states of every matter through fracture) `peri_visuals.rs` (glyphs of nodes and bonds, node flags, force density of each bond) and `peri_defaults.rs` (constructor values, moduli, damping and breaking of linear elastic bonds) | The audits of the nine headers have no open entry. The cloud steps on its own and meets moving spheres and fixed boxes: it does not join the bodies and joints of `physics::System`. Compare the full fracture demo with friction and persistent manifolds on a floor. |
| chrono_sensor | Complete P1 | Geometry | `sensor`, [dynamic sensors](tests/sensor_dynamics.rs), [lag queues and image conversion review](reviews/360.md), [the sensor manager](tests/sensor_manager.rs), [the filter graph](tests/sensor_graph.rs), [SPH sprites](tests/fsi_sph_render.rs), `camera`, `lidar`, `radar`, `depth_camera.rs`, `radar_process.rs`, `lidar_window.rs`, [the CUDA filters](tests/sensor_cuda.rs), [`rays`](tests/optix_sensors.rs) on the CPU, [native GPUs](gpu/tests/rays.rs) and [browser WebGPU](tests/webgpu-rays.cjs) | The audits of its 124 headers have no open entry. The body of CameraVolumetricShader is not ported: it does not compile with NanoVDB and is empty without it, so a VDBVOL material ends a camera ray dark (optix-volume.csv); SchlickPhase is ported. The audits of optix/*, vulkan/*, metal/* and cuda/*.cuh map each header to the CPU and WGSL tracers. The C++ shaders dispatch none of the integrators VOLUMETRIC, TRANSIENT, TIMEGATED and MITRANSIENT (optix-integrators.csv); the Rust estimators are checked against closed forms by [camera_integrators.rs](tests/camera_integrators.rs). The OptiX AI denoiser is a trained network outside the tree; [camera_denoise.rs](tests/camera_denoise.rs) measures the port's edge-avoiding à-trous filter in its place. The despeckle pass `denoiseMain` of the Metal back-end matches its host-compiled MSL source bit for bit ([metal_despeckle.rs](tests/metal_despeckle.rs)). |

## Backends, tools and external integrations

These rows track the named C++ interface. A different solver or browser renderer may already serve an application that does not require that interface. Do not make optional native SDKs prerequisites of the standalone Wasm build.

| C++ area | Status | Track | Closest portable functionality | First acceptance check |
| --- | --- | --- | --- | --- |
| chrono_multicore | Complete P2 | Solvers | [Free box assembly](tests/multicore_assembly.rs) and [rotating boundaries](tests/multicore_resistance.rs) include full inertia and direct contact couples; [SMC contact forces](tests/multicore_smc.rs) cover every force, adhesion and displacement model, and [SMC steps](tests/multicore_smc_history.rs) release the history of contacts that end; [every iterative solver](tests/multicore_solvers.rs) matches the compiled one bit for bit, [the NSC time step](tests/multicore_nsc.rs) of ChSystemMulticoreNSC replays 100 compiled steps of a settling stack and a slope bit for bit, [the SMC time step](tests/multicore_smc_step.rs) of ChSystemMulticoreSMC replays 150 compiled steps of a stack, a slope and a bounce bit for bit, and [link rows](tests/multicore_bilateral.rs) of ChConstraintBilateral computed from ChLinkLock links, with the MINRES stabilization, replay 200 compiled steps of a jointed chain with contacts bit for bit from its initial state, and [particle](tests/multicore_particles.rs) and [fluid](tests/multicore_fluid.rs) containers with the particle passes of the narrowphase replay seven compiled scenes, [their other fields and state setters](tests/multicore_container.rs) match 40 more steps, and [shafts](tests/multicore_shafts.rs) with every shaft item, a motor variable and particles replay 200 compiled steps bit for bit, and [items that load shafts and bodies](tests/multicore_items.rs) replay 160 more. | None in the audits of src/chrono_multicore. |
| chrono_mumps | Complete P2 | Solvers | [Ordered direct solves](tests/direct_ordered.rs) and [diagnostics](#direct-solver-diagnostics) use portable sparse LU. | The audits of the three headers have no open entry: the solver calls name `DirectSolver`, and the raw MUMPS controls, statistics, threads and handles are marked as a replaced back-end. Keep the ordered and diagnostics replays passing. |
| chrono_pardisomkl | Complete P2 | Solvers | [Refined solves](tests/direct_pardiso.rs) compare portable sparse LU to real LP64 PARDISO. | The [complex adapter](tests/pardiso_complex.rs) gives the same solutions. Check internal permutations and diagnostics on ill-conditioned systems. |
| chrono_cascade | Complete P2 | Geometry | `step::parse` and `cascade_step.rs` compare analytic solid measures and mapped placements; `step::find_named` and `step::dump` replay ChCascadeDoc lookups; `cascade_mass.rs` measures the robot's trimmed B-spline solids; `step::tessellate` meshes every face type with ChCascadeTriangulate settings (`cascade_mesh.rs`); `step::StepBody`, `step::ProfileBody` and `step::FaceMeshes` replay the bodies, the extruded profiles and the mesh and OBJ text of each face (`cascade_body.rs`). | Tessellation is closed and bounded on every face type of the data files, but its triangles differ from BRepMesh's. |
| chrono_irrlicht | Complete P2 | Geometry | [Irrlicht window](tests/irrlicht_window.rs), [browser events](tests/irrlicht-window.cjs) and RGBA marker frames. [Mouse camera](tests/vsg_display.rs), contact and link symbols and labels. | Check the property tree and shadow maps of the window. |
| chrono_vsg | Complete P2 | Geometry | [Draw buffers](tests/vsg_offscreen.rs), [wave](tests/vsg_wave.rs) and [perspective frames](tests/vsg_perspective.rs) with depth. [Display shapes](tests/vsg_shapes.rs), [meshes, lines and symbols of ShapeBuilder](tests/vsg_builder.rs) and [packed scenes](tests/render_scene.rs). [Cameras, symbols and element meshes](tests/vsg_display.rs). [Force networks, modes and flexible bodies](tests/vsg_plugins.rs). [WebGPU and WebGL2 images](tests/render-gpu.cjs) and [native images](gpu/tests/render.rs) with materials, lights and shadow maps. [Panels, keys and mouse input](tests/controls.cjs). | The audits of its 20 headers have no open entry. Check the page controls against a live VSG window. |
| chrono_postprocess, importer_blender | Complete P2 | Exchange | `assets::BlenderExport`, `blender_export.rs` supply shared mesh and frame files for the existing Blender add-on. `chrono_postprocess::gnuplot` builds the ChGnuPlot script text and its destructor run, `exchange_povray` the ChPovRay files, `chrono_postprocess::OutputNames` the file names of both exporters and `PostProcess` the ChPostProcessBase interface. | The audits of the five headers have no open entry. Keep the PovRay, Blender, gnuplot and file name replays passing; check unsupported link types and material changes during repeated playback. |
| chrono_fmi, chrono_vehicle/fmi | Complete P2 | Exchange | The [Linux FMUs](fmi2/README.md) wrap Rust dynamometer and rolling chassis models. `fmi3` writes and reads FMI 2 and FMI 3 model descriptions (`fmi_description.rs`); `fmi2::driver` holds both path-follower units (`fmi_units.rs`); `fmi3::external` is ChExternalFmu over Rust model-exchange units such as `fmi3::vdp` (`fmi_external.rs`) and `fmi3::winch` (`fmi_winch.rs`); `fmi2::tire` is FMU_ForceElementTire with a TMeasy tire (`fmu_tire.rs`); `fmi2::powertrain` and `fmi2::vehicle_ptrain` are FMU_Powertrain and FMU_WheeledVehiclePtrain (`fmu_vehicle_ptrain.rs`); `fmi_output` holds ChOutputFMU and AddFmuVisualShapes of FMI 2 (`fmi2_visual_shapes.rs`). | The audits of its 12 headers have no open entry. Package the new units in the native adapter; the shape-specific archive members that AddFmuVisualShapes adds after the frame, type and owner variables, which need an archive of each visual shape class. |
| chrono_precice | Complete P2 | Continuum | `precice::Adapter` replays ChPreciceAdapter (configuration, interfaces, read time, checkpoints, added mass, frame acceleration, verbose messages, output frames and file) against a caller-supplied `precice::Participant`; `precice::Mbs` is ChPreciceAdapterMbs for rigid bodies, with the added mass of ChLoadHydrodynamics, for ANCF cables and for the meshes of its system; `precice::Tdpf` is ChPreciceAdapterTdpf on `tdpf::HydroModel`; `precice::Sph` is ChPreciceAdapterSph on any `precice::SphFluid`, of which `precice::SphProblem` is the SPH driver; each has its YAML constructor; `coupling::SphereDrop`, `coupling_buoyancy.rs` cover serial explicit participant exchange in process. | Roll the cables of a YAML model back in `precice::Mbs`, give `precice::SphProblem` the cable markers and the variable gravity of the SPH solver, then carry a `precice::Participant` over the group transport of `net` so independently hosted participants negotiate windows and rollback. |
| chrono_vehicle/cosim | Partial P2 | Dynamics | `vehicle_cosim` runs the base, wheeled and tracked MBS, tire, terrain and other nodes and the DBP rig in one loop and over threads; Web Workers run the replay nodes of a recorded rig run, the rig and rigid terrain physics, and both ranks of the tracked vehicle run (`createCosimTrackedRank`). One tire on the rig over rigid terrain runs without a recording (`TestRig`, `RigidMeshTire`, `RigidTerrain`) and gives the [forces and motions](tests/vehicle_cosim_rig.rs) of the C++ run; over SCM terrain (`ScmTerrain`) it [follows the C++ run](tests/vehicle_cosim_scm.rs) within 1e-6 m. The messages of [real MPI traces](tests/vehicle_cosim.rs) on rigid and SCM terrain, through the bypass tire node and with an other node on rank 3 are reproduced byte for byte, with the rig motion and terrain forces taken from the trace and the rigid tire node computed from its files. `wheel::SlipRig` and `wheel_rig.rs` compare fixed-height imposed slip in process. | `OnOutputData` of the SCM node (empty in the C++); compiled roller coverage and continuous trajectory comparisons for the stepped tracked vehicle; the JSON constructor of the tracked vehicle node, which needs the engine and transmission files. The [flexible tire node](tests/vehicle_cosim_flexible_tire.rs) follows the compiled one on the ANCF and Reissner tires (`FlexibleTire`); it is not run in a closed loop with a terrain node yet. The granular OMP node runs with SMC and NSC contact, rigid and mesh proxies (`GranularOmpTerrain`), the granular DEM node on the CPU DEM with mesh proxies (`GranularDemTerrain`, checked against its host statements and the OMP node), and the tracked vehicle node through initialization and step 0 (`TrackedVehicleNode`). `SteppedTrackedVehicle` follows [37 steps of the compiled node](tests/vehicle_cosim_tracked_steps.rs), each from the compiled state. The [JSON wheeled vehicle node](tests/vehicle_cosim_wheeled.rs) with a converged solver follows the compiled one for 290 steps, through braking, within 7.6e-10 m. The Viper and Curiosity nodes [step](tests/vehicle_cosim_rover.rs) against scripted ranks. The granular SPH (CRM) node is `GranularSphTerrain`. |
| chrono_ros | Complete P2 | Exchange | [Every handler](tests/ros_handlers.rs) builds its ROS 2 message as CDR bytes equal to the chrono_ros core codec, publishes by topic through `net::Node` with the ChROSQoS presets, and `ros::VehicleBridge` schedules driver commands locally. Every schema matches its public `.msg` file (`common_interfaces`, `rcl_interfaces`, `geometry2`, `chrono_ros_interfaces`). | Check the message types against a ROS 2 installation and a WebRTC peer on a robot. `ros::RosManager` has no SetChannelCapacity: the group transport bounds its queues. |
| chrono_synchrono | Complete P2 | Exchange | [Every SynMessage class](tests/synchrono_messages.rs) as FlatBuffers bytes equal to the C++ builder, [wheeled broadcast packets](tests/synchrono_mpi.rs), local heartbeat, remote pose interpolation and shutdown, the manager (agents, zombies from descriptions, heartbeat, quit) over any communicator against [three compiled ranks](tests/synchrono_exchange.rs), in a page [over a NetRunner](tests/synchrono_exchange.mjs), the [checks of the generated schema](tests/synchrono_schema.rs), [zombie bodies](tests/synchrono_zombies.rs) of every agent kind, [two- and three-node runs](tests/synchrono_run.rs) on threads and [Web Workers](tests/synchrono_run.mjs), the [environment agent](tests/synchrono_environment.rs), [top-level approach messages](tests/synchrono_approach.rs), [agent keys](tests/synchrono_agent_keys.rs), the [controller functions](tests/synchrono_controller.rs), [SynGPSTools](tests/synchrono_gps.rs), the [multi-path steering controller and ACC driver](tests/synchrono_multipath.rs), the [agents](tests/synchrono_agents.rs) and the FlatBuffers manager. | Check the group transport ([relay](tests/net_relay.rs), [threads](tests/net_group.rs), [Web Workers](tests/net_workers.mjs)) against live MPI and DDS ranks. Compare ChMultiPathFollowerACCDriver with a compiled driver once the C++ reset no longer dereferences a null path; driver::acc has no compiled distance scaling to give its C++ results. |
| chrono_swig | Complete P2 | Exchange | `native`, [Python](bindings/chrono_native.py), [C#](bindings/ChronoWorld.cs), `binding_pendulum.rs` and `binding_mesh.rs` cover direct rigid-body calls. | [Timesteppers, solvers and collision callbacks](bindings/test_stepper.py) in Python and C#. GMRES, BiCGSTAB and MINRES solve bilateral rigid rows in linearized implicit Euler. Compare their iteration histories on larger systems. Compare additional constraint and archive bindings. Extend managed replay beyond rigid contacts. |
| chrono_thirdparty | External | Exchange | No third-party Cargo dependencies. See the [distribution notices](LICENSES.md) for libccd, SEA-Stack, Eigen and COLAMD. | Track each vendored library through its consuming module. Verify the standalone archive builds offline without submodules. Recheck redistribution terms before bundling external assets or adapters. |

## Maintaining the inventory

When changing a row, record the supported subset, a runnable regression and the next failing or unimplemented case. Keep the public [coverage table](README.md#coverage) and package fixtures in sync. For a reference comparison, record results separately for C++, native Rust, Wasm and any optional GPU implementation. Mark untested targets explicitly. Reserve a claim of full parity for a named scope with reviewed fixtures and documented limitations.

Run `node rust/check-parity.mjs` to check the summary, reference CSV
dimensions, finite samples and replay links. In a full checkout it also
checks generator paths and coverage of top-level C++ source directories.
When adding or moving an area, edit its row in the inventory and keep its
evidence and next gap current. Run `node rust/check-parity.mjs --write` to
refresh the counts. These checks validate the inventory structure and file
paths. The numerical comparisons run separately in Cargo and Node.js.

`node rust/check-parity.mjs --files > files.csv` groups the versioned C,
C++, CUDA and interface files under `src/chrono*` of a full Git checkout by
their work queue. It omits demos, tests and build products. The area status
in a row applies to the queue as a whole. The module and replay columns list
explicit links in the core and industrial robot tables.

`node rust/check-parity.mjs --declarations > declarations.csv` combines the
header audits of [rust/audits](audits/README.md). Each row gives a name, a
one-based header line, the Rust and JavaScript equivalents and the evidence
or limitation. A missing binding, storage interface or overload still counts
as reviewed but stays open until the port has it. The checker verifies
declaration locations in a full checkout and the referenced Rust and test
paths in both full and portable builds.

A cell of an audit is open when it starts with `missing`, names an absent
item, or (in the evidence column) names no test that names the item. The
cell `missing — n/a: REASON` marks an entry without meaning outside C++. Valid
reasons: a destructor without an observable effect, a copy or assignment of
a value type, a header guard or export macro, a solver hook whose work a
named Rust item does, and the handle of a replaced back-end, with the item of
the port that replaces it. The checker rejects an empty reason and the reasons
"not ported", "no port" and "no getter": port such an entry instead. An entry
is open when one column is open, not applicable when all three are, and
closed otherwise. `node rust/check-parity.mjs --open [FOLDER]` lists the open
entries by C++ folder and header. An area of the inventory reads Complete
exactly when each header that it routes has an audit without an open entry;
the checker fails in both directions. The Bullet sources of
`src/chrono/collision/bullet` have one folder audit, `bullet.folder.tsv`,
with an entry for each Bullet class that Chrono reaches; it stands for the
headers of that folder without an audit of their own. Each visible header (`.h`, `.hh`, `.hpp`, `.hxx`) and CUDA file
(`.cu`, `.cuh`) under `src/chrono*` outside the Bullet header rule and
`chrono_thirdparty` needs an individual audit. Hidden ROS test stubs
(`.stubs`) are excluded.
The full checkout checks source lines and file coverage. The standalone
package checks the same registry and mappings without reading the originals.

The counts describe the registered declarations. C++ and Objective-C++
implementation files (`.cpp`, `.cxx`, `.mm`) are reviewed through their
owning headers. Generated configuration templates, SWIG interfaces and
message schemas are outside the declaration count. The sensor Vulkan
shader stages (`.rgen`, `.rchit`, `.rahit`, `.rmiss`) belong to the replaced
[render filter](audits/ChFilterVulkanRTRender.h.tsv). Its replacement uses
`rust/gpu/src/rays.rs`. File coverage does not establish numerical agreement
of those shader paths or of the SIMD backends.

## Transfer, moving assemblies and hard stops

The [distance descriptor replay](tests/distance_descriptor.rs) checks
12 transfers, including the distinction between the legacy symmetric
clamp and unilateral bias. Use `distance-constraints.sh BUILD OUT --descriptor`.
[External distance archives](tests/distance_archive.rs) use six JSON
documents produced with `distance-archive.sh BUILD OUT`. Rebinding
requires a map of external IDs to existing bodies. These individual
link documents omit the body graph and visualization objects.

[Free and moving assemblies](tests/archive_free.rs) cover 192 frames.
Nonzero initial rates require PSOR and either spherical constraints
or no constraint links. C++ reimport differed by at most 1.22e-10
in the moving cases. The [hard stop comparison](tests/joint_prismatic_limits.rs)
checks 120 steps of rigid and shaft-coupled sliders, including impacts
and re-enabling stops. A limited guide cannot use the hydraulic marker solver.

The [powered track replay](tests/track_pair.rs) uses
`track-drive.sh BUILD OUT --powertrain`. The engine and gearbox exchange
lagged signals. The last reported differential torque persists when the
transmission disconnects, while transmitted torque drops to zero. The
chassis is planar. Display mesh and glyph comparisons cover CPU buffers
captured on a null device. They do not test graphics drivers.

## Collision display and mechanism comparisons

The [collision display replay](tests/mesh_manifolds.rs) records 832 lines
over 30 calls to the C++ visualization callback. It covers mesh wireframes,
world bounds and scaled contact normals. Use `mesh-manifolds.sh BUILD OUT --debug`.
Debug flags accumulate in the registered drawer. Zero skips a frame.
The [primitive replay](tests/primitive_debug.rs) compares all 792 lines
for spheres, boxes, capsules and cylinders with zero and positive NSC
envelopes. The sphere meridians retain the REF orientation.
Contact lines use reported
witnesses, without the positive-gap cache points that a Bullet debug
drawer can also display. The [proximity comparison](tests/collision_proximities.rs)
checks per-pair insertion notifications, early exit and filtering.

[Prismatic hydraulics](tests/hydraulic_rack.rs) compare 128 actuator
samples against a C++ rack and guide. The marker path accepts free
travel. Hard stops are a separate solver problem. [Steering and
braking](tests/track_pair.rs) compare a planar M113 with three clutches.
During triple lock the three constraint rows are dependent. Individual
clutch torques differ by up to 0.000384 N·m. The peak error in net
moments is below 0.000000059 N·m.

The [archive replay](tests/archive_multi.rs) covers custom PSOR controls
and both warm and cold starts. The [hinge replay](tests/archive_hinge.rs)
also checks marker-based spherical locks. The [distance link tests](tests/distance_links.rs)
compare frames and parameter updates over 36 samples. The
[tapered beam replay](tests/tapered_fpm.rs) checks three Timoshenko
sections with fully populated laws, local matrices and recovered loads.
The [line visualization replay](tests/irrlicht_line.rs) compares updates
on the Irrlicht null device. The [Bézier replay](tests/line_bezier.rs)
checks the geometry wrapper and C++ JSON exchange.

## Manifold dispatch, projection and coupled drives

The [dispatcher replay](tests/mesh_manifolds.rs) checks 264 poses of
single-face and compound meshes and sphere probes in both insertion
orders. The 626 callbacks include 442 empty slots and 282 individual
witnesses in occupied slots. Rejection runs per manifold. A separate
mixed case checks that sorting rolling contacts for the solver preserves
the mapping to original witnesses.

[Distance solves](tests/distance_solve.rs) cover 72 bilateral steps.
[Projection](tests/distance_projected.rs) covers 36 initial states,
144 steps and 2,311 PSOR sweeps. Use `distance-constraints.sh BUILD OUT`
with `--solve` or `--projected`. The C++ penalty predictor can read
uninitialized temporary multipliers. The projected fixture initializes
those temporary values to zero to avoid allocator-dependent results.
The actual projections and their retained multipliers use the upstream
solver. Singular or redundant bilateral systems remain outside this test.

[Hydraulic arms](tests/hydraulic_arm.rs) couple two independently driven
cylinders in a single descriptor. On 128 actuator samples, spool positions,
pressures, endpoints and applied wrenches matched the C++ reference.
[Beam motion](tests/iga_motion.rs) also checks span-specific section
parameters, translating supports and rotating supports. The [tracked
drive](tests/track_pair.rs) checks steering and braking over 64 steps on
a planar suspended M113. Differential chain speeds do not produce yaw
in this fixture. Generate this series with `track-drive.sh BUILD OUT --brakes`.

[Weighted patch archives](tests/nurbs_archive.rs) cover control points,
weights and knots. The [adaptive replay](tests/nurbs_adaptive.rs) checks
ten buffers and triangle order. Refinement estimates the deviation at
seven points per triangle. Features between these samples can be missed.

## Marker frames, joint archives and suspension

The optional [hydraulic marker replay](tests/hydraulic_crane.rs) uses
the original absolute joint frames to recover local bases and initial
actuator lengths. It checks 120 autonomous pressure and spool samples
and eight additional oblique recovery steps. These match the C++ values
exactly on the tested native and Wasm targets. The prior figures below
refer to the separate reduced and unframed QR paths. Marker setup must
be retained alongside a checkpoint.

Hydraulic spherical and prismatic markers use the same
[lock Jacobians](src/joints/lock.rs) as archive and multicore links.
[The eight active rows](src/physics/hydraulic_implicit/anchors/markers.rs)
use cases 1 and 5 of [the C++ probe](../src/tests/rust/link-lock.sh).
Moving the first attachment onto the second isolates the extra moment
on body 2. On the original separated pair the separate hydraulic product
changed the second row's local X rate coefficient by 5.55e-17 (two ULPs)
in each joint. See #563 and #371 items 15, 21 and 22.

[Registered callbacks](tests/mesh_filter.rs) repeat the 96-step edge
comparison with shifted witness points and replacement depth. Generate
the second series with `mesh-filter.sh BUILD OUT --edit`. The solver
sees the edited contacts. The next detection uses original manifold
geometry. The dispatcher replay above covers empty and compound slots. The [distance constraint comparison](tests/distance_constraints.rs)
checks signs, bounds, Jacobian products and bias terms on 24 samples.

[Revolute exchange](tests/archive_hinge.rs) uses `archive-hinge.sh`
with `--revolute` or `--lock` before the build and output paths. The
direct C++ link requires rebinding its variables after import. The
reference uses the restored relative frames. The lock case checks
the standard mask and marker identities.

The [beam motion replay](tests/iga_motion.rs) checks individual load
projections and station frames in addition to cantilever states and
clamp reactions. The [suspension replay](tests/track_pair.rs) uses
`track-drive.sh BUILD OUT --wheels` for prescribed axle locations and
`--suspension` for moving arms, dampers and sliding idlers. The latter
runs 64 steps on a planar assembly with 154 bodies. These tests do not
establish unrestricted 3D track motion.

The [Irrlicht surface replay](tests/irrlicht_surface.rs) compares four
updated buffers using the C++ null device. The Rust API produces
geometry and display data. No graphics driver is required for the port.

## Filtered contacts and coupled solves

The [mesh filter comparison](tests/mesh_filter.rs) switches pair and
point vetoes every three steps on two edge contacts. Across 96 steps
the callbacks saw 192 body pairs and 288 individual witnesses. The
solver received 216 contacts. The tests compare each probe's position,
velocity, angular rate, contact force and torque. Only contact-bearing
pairs invoke callbacks. This first series uses per-step vetoes. The registered series above
adds contact edits.

The [ordered QR replay](tests/hydraulic_qr.rs) compares column
permutations and solutions on 20 original systems, with all matrix
blocks supplied by C++. Reproducing those linear solves does not
resolve the entire nonlinear trajectory. In the separate sparse QR
crane run the open-valve pressure error can reach 42.9 kPa. The
closed-valve comparison stays below 0.000031 Pa. The default reduced
path is unchanged. See [distribution notices](LICENSES.md).

The [acceleration comparison](tests/system_solve.rs) covers 120
unconstrained solves. The [explicit replay](tests/system_explicit.rs)
checks 24 initial states and 192 endpoints across 320 stage solves.
Generate these with `system-residuals.sh BUILD OUT --solve` and
`--explicit` respectively. The [element replay](tests/iga_beam.rs)
also checks mass, gravity, damping and stiffness. Forward differences
at the C++ default increment of 1e-10 amplify rounding errors, with
entry differences up to 0.000427. The [paired tracks](tests/track_pair.rs)
compare a planar moving chassis over 48 steps. See the suspension replay above for moving supports.

[Marker exchange](tests/archive_hinge.rs) covers function-driven
markers, local and absolute derivatives, and the orientation change
on a noncommuting C++ restart. The [cone and ellipsoid tests](tests/quadric_solids.rs)
check the ellipsoid getter and static full-axis formula against the
physical tensor. The historical `chrono_gyration` and `chronoGyration`
fields retain the old quarter-scale result (#602). The cone still uses
the axis midpoint for the compiled getter. The [capsule tests](tests/core_solids.rs)
and [generator replay](tests/utils_generators.rs) use the hemisphere
coefficient 83/320 about its centroid (#603), including the sphere limit.

## Proximity, state and element comparisons

The [proximity replay](tests/collision_proximities.rs) compares every
ordered body pair with `ChCollisionSystemBullet::ReportProximities` at
33 poses. The fresh tree emitted 418 pairs. Reusing the tree produced
434. Both include overlapping fixed models and exclude a body with no
shape. Reports use explicit sampling and have their own history. They
do not replace solver contacts or run application callbacks inside a step.

[Spin edits](https://github.com/danielsimonjr/chrono-rs/issues/562) preserve
the unnormalized orientation used by `ChBody::IntStateIncrement`. With a
one-ulp initial offset, the first raw x component is 0.9999984204773295
in [C++](tests/body-spin.csv), compared with 0.9999984204773293 after early
normalization. The checkpoint stores that pose in `QP01` until a free step
can compute a fresh derivative. A pose edit discards the old rotation. The
[replay](tests/body_spin.rs) checks the raw first product exactly and compares
pose, spin, velocity and slip within 2e-14 in flight and 5e-12 at impact.

[State transfer](tests/system_state.rs) checks 28 snapshots and the
[residual comparison](tests/system_residuals.rs) checks 48 rows. An
optional `QD02` checkpoint record stores the previous quaternion second
derivative when a pose scatter changes its interpretation. Use an updated
reader for these records. The test systems use rigid bodies with diagonal
principal inertia and exclude mixed shaft and FEA states. Auxiliary-body
archives preserve the cached reference acceleration at scatter. The
ordinary reference query computes it from current data.

The [beam span](tests/iga_beam.rs) covers 55 configurations with signed
section rotations, linear through cubic basis functions, damping and
material history. This is an element force comparison. Whole-structure
integration remains open. The [track replay](tests/track_belt.rs) covers
128 fixed-chassis samples with gravity, per-shoe forces and a moving belt.
The C++ generator refreshes loads before sampling to avoid a one-step lag.

[Triangle soup](tests/triangle_soup.rs) preserves ordered faces across
OBJ, STL and JSON exchange. Bounds use the union of the triangles. The
upstream implementation can return inverted bounds with an upper limit
of `-DBL_MAX`. The [Wavefront writer](tests/connected_wavefront.rs)
compares output and reimport, including normal offsets. The
[rounded solids](tests/rounded_solids.rs) cover volume, unit-mass gyration
and JSON, with no new collision dispatch for those solids.

## Hydraulic, beam and mesh comparisons

The [closed probe](tests/mesh_vehicle_impact.rs) places a tetrahedron
near an edge on each vehicle surface. In 276 frames C++ reported 234
contacts. Twelve frames had five simultaneous contacts each. The largest
torque discrepancy on the probe was 1.59 × 10⁻¹⁵ N·m.

The [linearized crane](tests/hydraulic_crane.rs) has larger errors than
the free-body simulations. A run with a reversing valve reached chamber
pressure differences of 29,686 Pa in native Rust and 20,576 Pa in Wasm.
Changes in the QR column order affect low bits of the spool update and
then the finite-difference pressure Jacobian. A separate test supplies
pressure states to isolate the mechanical response. The latter does
not measure autonomous pressure evolution.

[Section plasticity](tests/cosserat_section.rs) compares 48 load states
including unloading and restart. The original ChPlasticityCosseratLumped
Y-shear condition leaves that channel elastic. This port preserves that
behavior. The material point supports constant limits and linear
isotropic and kinematic hardening.

[Obstacle tire tests](tests/tire_obstacle.rs) cover 118 loaded and
98 airborne samples. The reported nominal slip preserves the previous
forward direction as in C++, including in flight. The contact-only
longitudinal slip still returns zero for a separated tire.


[Mesh rays](tests/mesh_ray.rs) reproduce the original rotated cube
and 201 diagonal shared-edge casts. In 1,085 cases there are 783 hits,
including envelope, family and model selection tests. Traversal visits
the second child first. Reversing that priority can change the selected
normal at a shared edge. The scalar slab test also determines which faces
are candidates at an exact vertex. [Primitive rays](tests/primitive_ray.rs)
exercise 528 segments including 411 hits. Their convex casts use Bullet's
finite convergence threshold. All comparisons use fresh bounds.

The [linearized step](tests/hydraulic_linearized.rs) replays both original
24-step circuits and a third 24-step case with two circuits sharing a
moving body. Only the commands are supplied. Spool, pressure, position,
linear velocity and angular velocity matched across all 72 reference
steps on the tested builds. The pressure Jacobian uses a 10⁻⁸ increment,
so this result can depend on the floating-point operation order.

The [rotating equilibrium](tests/automatic_static.rs) reference uses a
subclass that supplies only the constraint time derivative. Chrono
computes the velocity, acceleration and equilibrium updates. Of 20
endpoints 12 converged and eight reached their iteration limit.

For [graded sections](tests/cosserat_section.rs) the reference tangent
uses six unit strains through the original stress routine. This avoids
a dimension mismatch in the C++ base class finite differences. These
tests cover constitutive behavior without a beam time integrator.

The [full tire comparison](tests/tire_full.rs) normalizes the VW file's
vertical damping key before C++ import. Both spellings are accepted by
Rust. Six airborne records retain C++ nominal slip from a previous contact
frame. The Rust contact kinematics query defines that slip as zero.


The [edge traversal](tests/mesh_vehicle_impact.rs) starts one small
swept triangle near the midpoint of the first edge of the largest face
on each of 23 vehicle assets. It advances 12 times without resetting
the state. Across 276 frames the raw C++ surfaces produced 124 contacts.
The same steps on filtered surfaces matched contact counts and forces
to within 1.73 × 10⁻¹² N. The comparison uses scalar contacts and PSOR.
It does not establish agreement for other edges or solver settings.

The [hull comparison](tests/mesh_hull.rs) checks support points and
bounds on 46 clouds. Mass, center of mass and inertia are compared on
five solids. The f64 triangulation can differ from Bullet, especially
for nearly coplanar points.

The [crane](tests/hydraulic_crane.rs) advances 80 steps with an absolute
tolerance of 10⁻⁴. The Rust constraint solve factors the reduced positive
definite system. The C++ comparison uses sparse QR. At this tolerance
correction counts can differ and the largest observed joint force
difference was 0.000406 N. The [beam tangent](tests/euler_beam.rs)
compares all 144 entries at each of 60 checkpoints across four settings.
The largest observed entry difference was 5.10 × 10⁻¹².

For [incremental statics](tests/incremental_static.rs) the C++ line
search can still reduce damping after disabling adaptive Newton updates.
The replay checks all 32 reductions, including 16 with the flag off.
Only 24 of the 52 increments converge within the requested iterations.
The remaining 28 compare the last finite state and convergence flag.


[Hydraulic force reporting](tests/hydraulic_applied.rs) supplies the
linearized C++ pressure and spool states at each step to isolate load
timing. Over 24 steps the default RK4 force differed by up to 49.05 N
from the linearized reference without those updates. The separate
[fully implicit comparison](tests/hydraulic_implicit.rs) advances two
circuits freely over 48 total steps. All correction counts match the
fully implicit C++ run. No state corrections are supplied there.

The beam tests use a fixture adapter to connect the original rotational
spring to beam nodes. The stiff reference uses matching body frames and
the nodes' solver variables for the C++ finite differences. The separate
winding comparison uses unmodified C++ rigid bodies. The maximum observed
stiffness entry difference was 1.99 × 10⁻⁶.

Mesh subdivision deliberately preserves UV seams and face material IDs
where the C++ path leaves stale values. In the repair comparison the
original C++ weld is followed by explicit expected removals and flips.
The automatic orientation policy has separate Rust and Wasm tests.

## Constrained HHT refinement

[Static relaxation](tests/static_relaxing.rs) compares 300 checkpoints
and 899 dynamics steps across 15 settings. Each outer cycle starts at
rest, advances a frame and rewinds the clock. A retained spring load
can still reflect the end of the preceding frame until the next state
update. Leapfrog updates its predictor early.


[Adaptive frames](tests/hht_frames.rs) retain the controller state
across 104 requests, 542 internal steps and 26 retries. As in Chrono,
some non-dividing steps overshoot the target. Generate with
`slider-assembly.sh BUILD OUT --hht-frames`.


[Frame dynamics](tests/system_dynamics.rs) checks 308 C++ calls
and 448 outer steps. The planar slider assembly supports 14 settings
across explicit, penalty, projected, implicit and Newmark methods.
The C++ timing rule can increase or decrease the last interval.


`slider-assembly.sh BUILD OUT --system-assembly` compares the
[system wrapper](tests/system_assembly.rs) with sparse LU and two PSOR
budgets. All 70 planar residual ratios agree. Four full C++ velocity
ratios reach one when discarded out-of-plane components around 10⁻³⁷
dominate both numerator and denominator. The remaining 66 full ratios
agree within 5 × 10⁻⁸. The `--kinematics` reference covers 102 assemblies,
34 adjusted final intervals, two early stops and eight dynamics restarts.
The slider cases use independent planar bilateral constraints.


The [assembly analysis](tests/assembly_analysis.rs) compares combinations
of position, velocity and acceleration corrections on independent
bilateral rows. Generate the reference with `slider-assembly.sh BUILD OUT --assembly`.
A failed position convergence test can leave a usable position iterate
and the higher levels still run. The original residual and update getters
retain their initial values. The returned exit code records the outcome.


The [projected slider](tests/projected_slider.rs) replays 288 C++
endpoints. Predictor velocity is corrected by lumped PSOR with one,
three or eight sweeps. Position, acceleration and physical reactions
keep their predictor values. The original wrapper archives serialize
only the wrapper penalty. Regenerate with `slider-assembly.sh BUILD OUT
--projected`. C++ reloaded four Rust and Wasm rewrites with identical
trajectory output.


The [explicit slider comparison](tests/explicit_slider.rs) uses
`slider-assembly.sh BUILD OUT --explicit`. The two link types, six
methods and two acceleration solves give 288 endpoints. All time,
solve and lumping error counters matched. The largest difference
among the 48 bias vectors was below 5.34 × 10⁻¹².


[Retained factor tests](tests/hht_jacobian.rs) compare 280 accepted
endpoints, 25 retries, 1,252 solves, 61 setups and 26 terminations.
Using AUTOMATIC can trigger a fresh factorization at the same step
size before reducing the interval. This path applies to the slider
assemblies with diagonal mass and independent bilateral constraints.
The [explicit comparisons](tests/explicit_archive.rs) also cover 288
frames of a two-coordinate model. All 36 Rust and Wasm settings exports
resumed in the original C++ driver with identical CSV output.


`bash src/tests/rust/slider-hht.sh BUILD OUT` runs both models directly from
`utest_CH_slider_pend.cpp` with sparse LU, α = −0.2, fixed steps from
1/128 to 1/1024 s, and spring constants of 10 and 1,000 N/m. Compare
the first step and 64 common times over two seconds. The Rust equations
match the planar LinkMate case to within 2e−9 in SI units for position,
speed, angular state and energy. Joint drift is below 2e−13 m.
The LinkLock comparison has a different error profile. The bob position
RMS difference drops from about 2.2e−5 to 3.4e−7 m for the original spring
and from 2.4e−5 to 3.7e−7 m for the stiffer spring. Tests require a
reduction by a factor between 3.8 and 4.2 on each refinement.
The RMS values measure differences between the two formulations.

## Core numerics

The [ChMatrix66f comparison](tests/core_matrix_single.rs) reads,
transposes and writes blocks of rectangular float matrices in both
storage orders. Copies and unchanged neighbors agree exactly across
32 cases. Products allow 2 × 10⁻⁶ for different addition orders.

[Mapped vectors](tests/core_mapped.rs) compare 48 double-precision
expressions against Chrono with Eigen. Rust borrows scalar slices.
JavaScript exposes typed views of a private Wasm allocation. Neither
requires Eigen or depends on object layout.

The [core reference tables](#reference-replays) contain 24728 samples from
the repository C++ implementation. Each has a native Rust test and a
JavaScript test using the compiled Wasm module. See the
[public API](README.md#core-numerics) for limits. These checks use finite inputs. The 64 [single-precision cases](tests/core_single.rs)
compare f32 results bit for bit, including underflow during normalization.

- `ChBasisToolsBSpline` supplies exact local tables through degree three,
  including repeated knots. `ChFunctionBSpline` and `ChLineNurbs` both
  use the same Rust basis. For interpolation the Rust code places each
  constraint on its actual span and uses sparse QR. Unordered constraints,
  rank failure and rows above the degree have independent checks.
- `ChCubicSpline` uses the left boundary parameter when the right
  condition specifies a second derivative. Both builds preserve this
  behavior by default and offer independent endpoint values explicitly.
- `ChQuadrature` checks orders through 16 on intervals and selected
  multidimensional rules. High orders also have polynomial moment tests.
  The NURBS arc length calculation integrates speed on each nonempty
  span and compares it with a dense C++ chord sum within 3e-9. Tests
  check the rational circle against its analytic length separately.
- `ChRotation` comparisons check the signs and principal values returned
  for four Euler and Cardan conventions. A zero scalar quaternion
  component has no finite Rodrigues representation.

The planar trace includes the strict componentwise comparisons of
`ChVector2d`. The same generator also calls
[ChConvexHull2D](../src/chrono/utils/ChConvexHull.cpp) for 53 point sets.
For collinear inputs this traversal can omit extreme points. The replay
checks Chrono’s order, including its choice of the first candidate.

The subdivision test compares each piece to the original `ChLineNurbs`,
evaluating one-sided limits at repeated knots. All 189 sample positions
and first derivatives agreed within 1e-13 on both targets.

`core-vector3.sh` records the negative-Y selection in
`ChVector3::GetMaxComponent` and the resulting orthogonal direction.
`core-matrix33.sh` includes half turns, zero trace, nonorthogonal
columns, four angle sequences, tensor products and rotated inertia.
The largest Wasm matrix difference was below 2.23e-15.

The [quaternion declaration audit](audits/ChQuaternion.h.tsv) distinguishes
value operations from C++ memory and type interfaces. The constants replay
includes all eleven named quaternions. The [vector](audits/ChVector3.h.tsv)
and [planar vector](audits/ChVector2.h.tsv) audits use the same format.

The [quadrature generator](../src/tests/rust/core-quadrature-values.sh)
compares matrix-valued integrals through order 20 on tensor domains and
through order 5 on simplices. Higher-order line tables differ materially.
For the integral of 1 from −1 to 1, the C++ generator on this build produced
1.9999992755966622 at order 32, 1.7696962466755581 at 48 and
6.278290600205333 at 64. The Rust recurrence retains the mathematical
answer of 2 within 1e−13. High-order tests use analytic moments.
The generator prints both the order and the upstream result.

The [Bézier replay](tests/core-bezier.csv) loads six control polygons.
The original C++ `ChBezierCurve::ArchiveIn` crashed when reading its own
JSON on the tested Linux build. The comparison reads the exported fields
with `ChArchiveInJSON` into writable storage before constructing each
curve. It verifies the fields and evaluated geometry. Direct deserialization
by that C++ method remains unverified.

The [component stream test](tests/core_stream.rs) compares the 180 lines
of [original text](tests/core-stream.txt) as bytes, including negative
zero, exponent selection after rounding and subnormal values. The
[function sample test](tests/core_function.rs) checks the same formatter
at eight significant digits against [134 records](tests/core-function.txt).

The values-only tensor formula in the C++ source can produce nonfinite
results at hydrostatic states. The [tensor comparison](tests/core_tensor_ops.rs)
checks the symmetric eigenproblem in those cases and compares principal
directions by subspace when an eigenvalue is repeated.

[Matrix output](tests/core-matrix-stream.txt) covers classic-locale
formatting at 1, 6, 8 and 17 significant digits for both dense rows and
sparse triplets. The [sparse comparison](tests/core_sparse_archive.rs)
preserves explicit zeros and checks real row-major and complex column-major
storage. The test generator can re-read archives emitted by each port.

The [live sequence replay](tests/core_sequence_live.rs) checks 144 samples
from the C++ sequence, including negative clock starts, cached offsets,
zero-width ordinary nodes and adjacent cubic transitions.

[Clock tests](tests/core_timer.rs) replace only the C++ high-resolution clock
with a scripted source. Both builds check the accumulated and instantaneous
time and all clock reads up to and including the start of the next step.
[Class lookup](tests/core_factory.rs) covers 44 registered tags and a
shared function round trip. The [declaration audit](audits/ChClassFactory.h.tsv)
identifies unimplemented construction and casting operations.
[Class views](tests/core_casting.rs) check all 77 direct registrations
of the core build and 15 actual conversions. The C++ generator checks
shared ownership and adjusted subobject pointers. Rust and JS preserve
the handle and check its tag path. They do not emulate the C++ ABI.

[Mesh import](tests/mesh_import.rs) covers ten cases with embedded input
and C++ output. The [vehicle replay](tests/mesh_vehicles.rs) checks 23
[collision assets](tests/mesh-vehicles.txt) against Chrono, using six
ordered checksums per file for positions, triangle indices, normals,
UVs and their corner indices. Raw inspection covers 41,433 triangles.
Five files contain 30 zero-area triangles in total. The strict collision
loader accepts 18 files with 32,330 triangles and rejects MAN 10t,
FEDA, HMMWV, Jeep Cherokee and U401. Strict mode remains unchanged.

The [opt-in surface replay](tests/mesh_vehicles.rs) builds collision
meshes for all 23 files from the nonzero-area triangles emitted by
Chrono. C++ `ChTriangle::CalcArea` over the original 41,433 faces
gives 41,403 retained faces. Original face IDs, discarded IDs, vertex
indices and normal and UV corner indices are checked by ordered
checksums. The tests also compare summed areas. The HMMWV asset has
17 incomplete polygon lines and the Jeep has two crossing lines.
The resulting triangle soups can contain holes or intersections.
[Mesh probes](tests/mesh_vehicle_impact.rs) compare the filtered
Rust meshes against the original unfiltered C++ assets. Each trial places
a small swept triangle near the centroid of the largest vehicle face.
The four cases per file vary the side, offset and insertion order.
All 92 single PSOR steps check the contact count and the moving
probe's position, velocity, spin and contact force. The C++ baseline
contains 49 contacts and 43 misses. These probes do not test sustained
contact across seams or collisions along missing polygon edges.

[Triangle queries](tests/core_triangle.rs) compare 24 standalone cases
and 240 exhaustive C++ scans of 96 faces under deformation and reset.
Row 150 has a shared-edge tie. Chrono selects face 27 and Rust selects
26. The nearest point agrees on both sides of the edge.

The [mesh archive](tests/mesh_archive.rs) and [Wasm replay](tests/mesh_archive.mjs)
check a [C++ value archive](tests/mesh-archive.json) generated by
[mesh-archive.sh](../src/tests/rust/mesh-archive.sh). C++ read and
re-exported both portable rewrites with identical output.

The [declaration reviews](audits/README.md) now include all 28
headers in `src/chrono/core`. Coverage varies by declaration. The allocator
and platform headers describe C++ memory and build conventions. They do
not imply ABI compatibility. [Member tests](tests/core_members.rs) check
tag edits without changing object identity, including both signed 32-bit limits.

[Assembly replay](tests/slider_assembly.rs) checks 856 accepted adaptive
HHT endpoints, 20 retries and 3,509 Newton corrections on two slider
formulations. The planar model uses prescribed spring motion and a specific
redundant guide. [Beam replay](tests/beam_spin.rs) compares support
reactions and work over prescribed motion. It does not integrate flexible
motion. [Vehicle feedback](tests/vehicle_feedback.rs) checks the reduced
HMMWV over 640 half-millisecond steps with a one-step steering delay.
A full lane change at road speed remains open.

[Derivative composition](tests/core_calculus.rs) compares nine stages
of callback changes to the C++ integral and derivative implementations.
[Data paths](tests/core_data_path.rs) cover the raw string behavior
and load embedded copies of an OBJ facet and a Bézier curve.

A direct Wasm comparison against Chrono's OBJ reader matched all
382,180 numeric fields of the 23 raw assets. The committed regression
uses compact checksums of the six ordered buffers. The geometric
validation rules for collision input remain unchanged.

[Scalar Schur products](tests/solver_schur.rs) cover six cases. They
check the right-hand side, inverse diagonal and state after each increment.
An external inverse changes the C++ state side effects. The comparison
covers zero constraints and disabled variables and rows. Averaging of
friction triplets remains outside the scalar descriptor.

[Adaptive HHT](tests/slider_assembly.rs) now compares reuse within
a trial step against reassembly on every Newton correction. In the reuse
case the 384 intervals required 784 setups and 2,866 solves.
[Full-order beam rotation](tests/modal_slew.rs) compares 2,501 samples
to the original 40-element C++ model with a 10 ms step. Maximum
transverse error was below 6.52 × 10⁻⁹ m and maximum torque error
below 7.19 × 10⁻⁵ N m. This test does not establish modal reduction accuracy.

[Heat and deformation](tests/field_thermoelastic.rs) compare two
tetrahedra with and without thermal expansion. Prescribed temperature,
heat flux, displacement, reactions and stresses cover 64 time steps.
The constitutive model uses St Venant–Kirchhoff elasticity with heat
conduction in the reference configuration.

[Descriptor file replay](tests/solver_descriptor.rs) compares the bytes
of both index bases for six systems, including a case without constraints.
Chrono's version-only descriptor JSON carries no state. Separately, the
[HHT archive](tests/hht_archive.rs) replay checks six settings records.
After native and Wasm export, C++ reconstructed the same 48 result rows.

The [cable parser](tests/parser_cable.rs) reads the original demo files.
It compares the first vertical gravity step of an initially horizontal
cable with the C++ MINRES solution. The restricted model omits tiny
horizontal drift and does not advance a nonlinear trajectory.
[Two-body heave](tests/tdpf_rm3.rs) compares 186 samples from 3,400
steps. The maximum relative stroke difference was below 2.9 × 10⁻¹² m.
Only vertical motion is retained.

[STEP shape tests](tests/cascade_step.rs) cover two parts, their assembly
inertia and 11 OpenCascade line intersection references. At a deflection
of 10 µm the two solid meshes are within 3 × 10⁻⁴ of the volume and area
of BRepMesh's fine mesh and meet the same line intersections.
[STEP tessellation tests](tests/cascade_mesh.rs) replay 129 settings of
ChCascadeMeshTools on every occurrence of both data files, the robot
included: every mesh is closed (each edge in two triangles, in opposite
directions) and its volume is within 0.17 of area × deflection of the
BRepGProp volume (Chrono's own meshes: 0.16; 87 of its 129 are open after
merging coincident vertices). On a can and a dome written in metres,
millimetres and inches, the largest distance of seven probes per triangle
from the exact faces stays below the deflection. Hand-written STEP texts,
each checked as a valid solid in OpenCascade, cover a void under every
orientation flag, an exact bicubic face, a half ball whose trim runs
through both poles and the seam, a pocket that touches its outer wire, a
0.1 mm wedge and a face of revolution.

A second [slewing beam](tests/modal_slew.rs) comparison used the original
2 ms grid and default HHT settings. Across 12,501 samples the peak motion
and rotation differences were below 6.33 × 10⁻¹⁰. The maximum absolute
torque difference was 0.002033 N m, or 0.0298% of the transient peak.
From 15 to 25 seconds, the difference reached 15.04% of the much smaller
steady torque peak. This remains a numerical discrepancy. The committed
10 ms fixture uses a different step and solver tolerances.

[Profiling](tests/profile.rs) replays a deterministic microsecond clock
through the original C++ profiler, with 34 entries over seven snapshots.
The [cursor](tests/profile-cursor.csv) covers 14 navigation states.
The [text comparison](tests/profile-report.txt) includes a whole tree,
an indented subtree and the Linux C++ spellings of zero-frame averages.
Name comparison in Rust uses string content. Chrono compares pointers to
static strings. [Step policy tests](tests/step_policy.rs) replay 309 rows
including fixed-step failures and growth and reduction factors of 1.5
and 0.375.

The [text files of Chrono::DEM](tests/dem-files.txt) hold what WriteMesh,
WriteMeshes, WriteContactInfoFile, WriteHstHistory and ShowJSONUsage write
when their C++ text is compiled on plain structures, and what
ReadHstHistory reads back. The [native](tests/dem_files.rs) and
[Wasm](tests/dem_files.mjs) replays compare every byte.

[Asset hierarchy](tests/asset_tree.rs) covers independent parent motion
and shared texture metadata. The [Blender comparison](tests/blender_maps.rs)
used Blender 4.3.2 with Chrono’s 4.4 importer to check C++, Rust and Wasm
exports for both UV layouts. The [granular](tests/dem_mesh_seam.rs)
comparison uses host-side calculations from Chrono kernels. It does not test GPU execution or CUDA scheduling.

[Adaptive restart](tests/hht_checkpoint.rs) compares six ASCII checkpoints
from the two slider assemblies. C++ replay after native and WebAssembly
read and re-export matched the original 96 rows byte for byte. Independent
exports from both builds matched the reference counters and time. The
largest state difference after C++ restart was 3.42 × 10⁻¹⁰.

The [managed checkpoint replay](bindings/checkpoint-exchange.sh) uses
the Rust binary format. It starts 12 contact trajectories in Python, hands
off to Wasm, and restores the results in Python and optionally C# or Rust.
Each backend checks 384 steps against C++ motion and reaction data.
SWIG declarations and remaining gaps are in the
[interface review](audits/ChSystem.i.tsv).

[Parallel sphere tests](tests/multicore_balls.rs) cover 768 steps in a
frictionless bin. The C++ reference uses OpenMP, collision predicates and
the Chrono Jacobi iteration in a dedicated harness. One and eight workers
agree. Wasm processes both partition counts serially.
[Implicit buoyancy](tests/coupling_implicit.rs) checks 270 attempts and 32
accepted windows. The local harness controls the iteration and mapping.
The preCICE runtime was unavailable. [Wheel carrier](tests/wheel_carrier.rs)
uses separate chassis, tire and terrain clocks without MPI.

The [Newmark comparisons](tests/newmark_archive.rs) cover 456 frames.
All step and iteration counts matched. The constrained case at β = 1/6
amplifies high frequencies. The tests allow a scaled tolerance of 10⁻⁸
for velocity, acceleration and reactions in that case. Only the linear
test uses β = 0. Regenerate the reduced test with `slider-control.sh`
and `--newmark` after the output directory.

The [HHT convergence checks](tests/hht_convergence.rs) and
[Wasm replay](tests/hht_convergence.mjs) cover 60 C++ reports. Regenerate
them by passing `--convergence` to the step-control, slider-control and
slider-assembly generators after the build and output directories.
All residual and update decisions match. Two slider constraint norms
below 10⁻¹⁵ differ in the printed digits. The tests use 10⁻¹⁴ absolute
tolerance for those norms and check the text with the original inputs.

The [descriptor comparison](tests/solver_descriptor.rs) covers six
systems, including overlapping nonsymmetric blocks. The
[header audit](audits/ChSystemDescriptor.h.tsv) tracks remaining
inverse, Schur, feasibility and archive operations. The two lumped
solvers have the same C++ type code but distinct archive layouts.
[History replay](tests/lumped.rs) compares 58 traces through the
last sweep.

### Core source map

Each row connects one or more C++ implementations to a Rust module, its JavaScript
entry point and a paired reference table. A row covers the tested operations
only. The standalone archive omits C++ sources. The inventory check verifies
the C++ links when run in a full checkout.

| C++ source | Rust module | JavaScript entry point | Reference |
| --- | --- | --- | --- |
| [ChBasisToolsBSpline.h](../src/chrono/geometry/ChBasisToolsBSpline.h) | [bspline](src/bspline.rs) | `createBSplineBasis` | [core-basis](tests/core-basis.csv) |
| [ChBox.cpp](../src/chrono/geometry/ChBox.cpp) · [ChSphere.cpp](../src/chrono/geometry/ChSphere.cpp) · [ChCylinder.cpp](../src/chrono/geometry/ChCylinder.cpp) · [ChCapsule.cpp](../src/chrono/geometry/ChCapsule.cpp) · [ChAABB.cpp](../src/chrono/geometry/ChAABB.cpp) · [ChGeometry.cpp](../src/chrono/geometry/ChGeometry.cpp) | [geometry](src/geometry.rs) | `solidProperties` · `createAabbTools` | [core-solids](tests/core-solids.csv) |
| [ChFunctionBSpline.cpp](../src/chrono/functions/ChFunctionBSpline.cpp) | [spline_function](src/spline_function.rs) | `createBSplineFunction` | [core-bspline](tests/core-bspline.csv) |
| [ChCubicSpline.cpp](../src/chrono/core/ChCubicSpline.cpp) | [cubic_spline](src/cubic_spline.rs) | `createCubicSpline` | [core-cubic](tests/core-cubic.csv) |
| [ChQuadrature.cpp](../src/chrono/core/ChQuadrature.cpp) | [quadrature](src/quadrature.rs) | `createQuadrature` | [core-quadrature-report](tests/core-quadrature-report.csv) |
| [ChQuadrature.cpp](../src/chrono/core/ChQuadrature.cpp) | [quadrature](src/quadrature.rs) | `createQuadrature` | [core-quadrature](tests/core-quadrature.csv) |
| [ChRotation.cpp](../src/chrono/core/ChRotation.cpp) | [rotation](src/rotation.rs) | `createRotation` | [core-rotation](tests/core-rotation.csv) |
| [ChLineNurbs.cpp](../src/chrono/geometry/ChLineNurbs.cpp) | [nurbs](src/nurbs.rs) | `createNurbs` | [core-nurbs](tests/core-nurbs.csv) |
| [ChLineBSpline.cpp](../src/chrono/geometry/ChLineBSpline.cpp) | [line_spline](src/line_spline.rs) | `createLineBSpline` | [core-line](tests/core-line.csv) |
| [ChFunctionRotation.cpp](../src/chrono/functions/ChFunctionRotation.cpp) · [ChFunctionRotationBSpline.cpp](../src/chrono/functions/ChFunctionRotationBSpline.cpp) | [rotation_spline](src/rotation_spline.rs) | `createRotationSpline` | [core-orientation](tests/core-orientation.csv) |
| [ChSurfaceNurbs.cpp](../src/chrono/geometry/ChSurfaceNurbs.cpp) | [nurbs_surface](src/nurbs_surface.rs) | `createNurbsSurface` | [core-surface](tests/core-surface.csv) |
| [ChGaussIntegrationRule.cpp](../src/chrono/fea/ChGaussIntegrationRule.cpp) | [gauss_rule](src/gauss_rule.rs) | `gaussPoints` | [core-gauss](tests/core-gauss.csv) |
| [ChSparsityPatternLearner.h](../src/chrono/core/ChSparsityPatternLearner.h) | [sparsity](src/sparsity.rs) | `createSparsity` | [core-sparsity](tests/core-sparsity.csv) |
| [ChMassProperties.cpp](../src/chrono/physics/ChMassProperties.cpp) | [composite](src/composite.rs) | `compositeInertia` | [core-inertia](tests/core-inertia.csv) |
| [ChMassProperties.h](../src/chrono/physics/ChMassProperties.h) | [composite](src/composite.rs) | `inertiaFromCluster` | [core-mass-properties](tests/core-mass-properties.csv) |
| [ChObject.cpp](../src/chrono/physics/ChObject.cpp) | [physics](src/physics.rs) | `createSystem` | [core-body-identity](tests/core-body-identity.csv) |
| [ChBody.cpp](../src/chrono/physics/ChBody.cpp) · [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) | [physics](src/physics.rs) | `createSystem` | [core-inactive-body](tests/core-inactive-body.csv) |
| [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) · [ChLinkBase.h](../src/chrono/physics/ChLinkBase.h) | [physics](src/physics.rs) | `createSystem` | [core-sleeping-joints](tests/core-sleeping-joints.csv) |
| [ChAssembly.cpp](../src/chrono/physics/ChAssembly.cpp) · [ChLinkRSDA.h](../src/chrono/physics/ChLinkRSDA.h) | [physics](src/physics.rs) | `createSystem` | [core-sleeping-order](tests/core-sleeping-order.csv) |
| [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) | [physics](src/physics.rs) | `createSystem` | [core-system-timestepper](tests/core-system-timestepper.csv) |
| [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) · [ChTimestepperImplicit.cpp](../src/chrono/timestepper/ChTimestepperImplicit.cpp) · [ChTimestepperHHT.cpp](../src/chrono/timestepper/ChTimestepperHHT.cpp) | [physics](src/physics.rs) | `createSystem` | [core-system-implicit](tests/core-system-implicit.csv) |
| [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) | [physics](src/physics.rs) | `createSystem` | [core-system-matrices](tests/core-system-matrices.csv) |
| [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) | [physics](src/physics.rs) | `createSystem` | [core-system-settings](tests/core-system-settings.csv) |
| [ChAssembly.cpp](../src/chrono/physics/ChAssembly.cpp) | [physics](src/physics.rs) | `createSystem` | [core-system-shafts](tests/core-system-shafts.csv) |
| [ChMarker.cpp](../src/chrono/physics/ChMarker.cpp) · [ChForce.cpp](../src/chrono/physics/ChForce.cpp) · [ChBody.cpp](../src/chrono/physics/ChBody.cpp) | [physics](src/physics.rs) | `createSystem` | [core-marker-force](tests/core-marker-force.csv) |
| [ChBody.cpp](../src/chrono/physics/ChBody.cpp) | [physics](src/physics.rs) | `createSystem` | [core-body-update](tests/core-body-update.csv) |
| [ChBodyEasy.cpp](../src/chrono/physics/ChBodyEasy.cpp) | [physics](src/physics.rs) | `clusterOfSpheres` | [core-cluster-spheres](tests/core-cluster-spheres.csv) |
| [ChUpdateFlags.h](../src/chrono/physics/ChUpdateFlags.h) | [physics](src/physics.rs) | `updateFlags` | [core-update-flags](tests/core-update-flags.csv) |
| [ChBody.cpp](../src/chrono/physics/ChBody.cpp) · [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) | [physics](src/physics.rs) | `createSystem` | [core-gravity-update](tests/core-gravity-update.csv) |
| [ChBody.cpp](../src/chrono/physics/ChBody.cpp) · [ChCollisionSystemBullet.cpp](../src/chrono/collision/bullet/ChCollisionSystemBullet.cpp) | [physics](src/physics.rs) | `createSystem` | [core-collision-switch](tests/core-collision-switch.csv) |
| [ChBody.cpp](../src/chrono/physics/ChBody.cpp) | [physics](src/physics.rs) | `createSystem` | [core-body-inertia](tests/core-body-inertia.csv) |
| [ChAssembly.cpp](../src/chrono/physics/ChAssembly.cpp) · [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) | [physics](src/physics.rs) | `createSystem` | [core-remove](tests/core-remove.csv) |
| [ChAssembly.cpp](../src/chrono/physics/ChAssembly.cpp) | [physics](src/physics.rs) | `createSystem` | [core-remove-all](tests/core-remove-all.csv) |
| [ChAssembly.cpp](../src/chrono/physics/ChAssembly.cpp) · [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) | [physics](src/physics.rs) | `createSystem` | [core-remove-index](tests/core-remove-index.csv) |
| [ChLoadsBody.cpp](../src/chrono/physics/ChLoadsBody.cpp) · [ChAssembly.cpp](../src/chrono/physics/ChAssembly.cpp) | [physics](src/physics.rs) | `createSystem` | [core-inactive-load](tests/core-inactive-load.csv) |
| [ChFeeder.cpp](../src/chrono/physics/ChFeeder.cpp) | [physics](src/physics.rs) | `createSystem` | [core-feeder](tests/core-feeder.csv) |
| [ChBody.cpp](../src/chrono/physics/ChBody.cpp) · [ChContactable.cpp](../src/chrono/physics/ChContactable.cpp) | [physics](src/physics.rs) | `createSystem` | [core-contactable](tests/core-contactable.csv) |
| [ChLoadBodyMesh.cpp](../src/chrono/physics/ChLoadBodyMesh.cpp) · [ChLoadsBody.cpp](../src/chrono/physics/ChLoadsBody.cpp) | [loads](src/loads.rs) | `createSystem` | [core-body-mesh](tests/core-body-mesh.csv) |
| [ChLoadHydrodynamics.cpp](../src/chrono/physics/ChLoadHydrodynamics.cpp) | [loads](src/loads.rs) | `createSystem` | [core-hydrodynamics](tests/core-hydrodynamics.csv) |
| [ChLoader.h](../src/chrono/physics/ChLoader.h) · [ChLoaderU.cpp](../src/chrono/physics/ChLoaderU.cpp) · [ChLoaderUV.cpp](../src/chrono/physics/ChLoaderUV.cpp) · [ChLoaderUVW.cpp](../src/chrono/physics/ChLoaderUVW.cpp) · [ChLoad.cpp](../src/chrono/physics/ChLoad.cpp) | [loads](src/loads.rs) | `createSystem` | [core-loaders](tests/core-loaders.csv) |
| [ChLoadsNodeXYZ.h](../src/chrono/physics/ChLoadsNodeXYZ.h) · [ChLoadsNodeXYZ.cpp](../src/chrono/physics/ChLoadsNodeXYZ.cpp) | [loads](src/loads.rs) | `createNodeLoad` | [core-node-loads](tests/core-node-loads.csv) |
| [ChLoadsBody.h](../src/chrono/physics/ChLoadsBody.h) · [ChLoadsBody.cpp](../src/chrono/physics/ChLoadsBody.cpp) | [loads](src/loads.rs) | `createSystem` | [core-load-modulation](tests/core-load-modulation.csv) |
| [ChContactNSC.cpp](../src/chrono/physics/ChContactNSC.cpp) · [ChContactNSCrolling.cpp](../src/chrono/physics/ChContactNSCrolling.cpp) · [ChContactSMC.cpp](../src/chrono/physics/ChContactSMC.cpp) · [ChContactContainer.cpp](../src/chrono/physics/ChContactContainer.cpp) · [ChContactContainerNSC.cpp](../src/chrono/physics/ChContactContainerNSC.cpp) · [ChContactContainerSMC.cpp](../src/chrono/physics/ChContactContainerSMC.cpp) | [physics](src/physics.rs) | `createSystem` | [core-contact-objects](tests/core-contact-objects.csv) |
| [ChContactNSC.cpp](../src/chrono/physics/ChContactNSC.cpp) | [physics](src/physics.rs) | `createSystem` | [core-nsc-restitution](tests/core-nsc-restitution.csv) |
| [ChLinkMask.cpp](../src/chrono/physics/ChLinkMask.cpp) | [physics](src/physics.rs) | `createLinkMasks` | [core-link-mask](tests/core-link-mask.csv) |
| [ChBodyFrame.cpp](../src/chrono/physics/ChBodyFrame.cpp) | [physics](src/physics.rs) | `createSystem` | [core-body-frame](tests/core-body-frame.csv) |
| [ChBodyAuxRef.cpp](../src/chrono/physics/ChBodyAuxRef.cpp) · [ChBodyFrame.h](../src/chrono/physics/ChBodyFrame.h) | [physics](src/physics.rs) | `createSystem` | [core-body-motion](tests/core-body-motion.csv) |
| [ChContactMaterial.cpp](../src/chrono/physics/ChContactMaterial.cpp) · [ChContactMaterialNSC.cpp](../src/chrono/physics/ChContactMaterialNSC.cpp) · [ChContactMaterialSMC.cpp](../src/chrono/physics/ChContactMaterialSMC.cpp) | [physics](src/physics.rs) | `combineContactMaterials` | [core-contact-material](tests/core-contact-material.csv) |
| [ChCheckpointASCII.cpp](../src/chrono/input_output/ChCheckpointASCII.cpp) · [ChCheckpointBlock.cpp](../src/chrono/input_output/ChCheckpointBlock.cpp) | [chrono_checkpoint](src/chrono_checkpoint.rs) | `readChronoCheckpoint` · `createCheckpointFile` · `createCheckpointWriter` · `createCheckpointReader` | [core-checkpoint](tests/core-checkpoint.csv) |
| [ChFunctionIntegral.cpp](../src/chrono/functions/ChFunctionIntegral.cpp) | [integral](src/integral.rs) | `createIntegral` | [core-integral](tests/core-integral.csv) |
| [ChFunctionConstAcc.cpp](../src/chrono/functions/ChFunctionConstAcc.cpp) · [ChFunctionFillet3.cpp](../src/chrono/functions/ChFunctionFillet3.cpp) | [motion_profile](src/motion_profile.rs) | `createMotionProfiles` | [core-profile](tests/core-profile.csv) |
| [ChFunctionConstJerk.cpp](../src/chrono/functions/ChFunctionConstJerk.cpp) | [constant_jerk](src/constant_jerk.rs) | `createConstantJerk` | [core-jerk](tests/core-jerk.csv) |
| [ChLinePath.cpp](../src/chrono/geometry/ChLinePath.cpp) | [line_path](src/line_path.rs) | `createLinePath` | [core-path](tests/core-path.csv) |
| [ChLineArc.cpp](../src/chrono/geometry/ChLineArc.cpp) · [ChLineSegment.cpp](../src/chrono/geometry/ChLineSegment.cpp) | [line_path](src/line_path.rs) | `createLinePath` · `lineSegmentFrame` | [core-line-pieces](tests/core-line-pieces.csv) |
| [ChLineNurbs.cpp](../src/chrono/geometry/ChLineNurbs.cpp) | [line_spline](src/line_spline.rs) | `createLineBSpline` · `createNurbs` | [core-line-spline](tests/core-line-spline.csv) |
| [ChBasisToolsBSpline.h](../src/chrono/geometry/ChBasisToolsBSpline.h) · [ChBasisToolsNurbs.h](../src/chrono/geometry/ChBasisToolsNurbs.h) | [bspline](src/bspline.rs) | `uniformKnots` · `createBSplineBasis` | [core-basis-tools](tests/core-basis-tools.csv) |
| [ChFunctionRotationSQUAD.cpp](../src/chrono/functions/ChFunctionRotationSQUAD.cpp) | [squad](src/squad.rs) | `createSquad` | [core-squad](tests/core-squad.csv) |
| [ChFunctionRotationABCFunctions.cpp](../src/chrono/functions/ChFunctionRotationABCFunctions.cpp) · [ChFunctionRotationAxis.cpp](../src/chrono/functions/ChFunctionRotationAxis.cpp) | [rotation_law](src/rotation_law.rs) | `createRotationAngles` · `createRotationAxis` | [core-angles](tests/core-angles.csv) |
| [ChFunctionSetpoint.cpp](../src/chrono/functions/ChFunctionSetpoint.cpp) · [ChFunctionPositionSetpoint.cpp](../src/chrono/functions/ChFunctionPositionSetpoint.cpp) · [ChFunctionRotationSetpoint.cpp](../src/chrono/functions/ChFunctionRotationSetpoint.cpp) | [setpoint](src/setpoint.rs) | `createSetpoint` | [core-setpoint](tests/core-setpoint.csv) |
| [ChFunctionConst.cpp](../src/chrono/functions/ChFunctionConst.cpp) · [ChFunctionRamp.cpp](../src/chrono/functions/ChFunctionRamp.cpp) · [ChFunctionSine.cpp](../src/chrono/functions/ChFunctionSine.cpp) · [ChFunctionPoly.cpp](../src/chrono/functions/ChFunctionPoly.cpp) · [ChFunctionPoly23.cpp](../src/chrono/functions/ChFunctionPoly23.cpp) · [ChFunctionPoly345.cpp](../src/chrono/functions/ChFunctionPoly345.cpp) · [ChFunctionCycloidal.cpp](../src/chrono/functions/ChFunctionCycloidal.cpp) · [ChFunctionSineStep.cpp](../src/chrono/functions/ChFunctionSineStep.cpp) · [ChFunctionInterp.cpp](../src/chrono/functions/ChFunctionInterp.cpp) | [functions](src/functions.rs) | `createScalarFunctions` | [core-scalar](tests/core-scalar.csv) |
| [ChFunctionBase.h](../src/chrono/functions/ChFunctionBase.h) · [ChFunctionConst.h](../src/chrono/functions/ChFunctionConst.h) · [ChFunctionRamp.h](../src/chrono/functions/ChFunctionRamp.h) · [ChFunctionSine.h](../src/chrono/functions/ChFunctionSine.h) · [ChFunctionPoly.h](../src/chrono/functions/ChFunctionPoly.h) · [ChFunctionPoly23.h](../src/chrono/functions/ChFunctionPoly23.h) · [ChFunctionPoly345.h](../src/chrono/functions/ChFunctionPoly345.h) · [ChFunctionCycloidal.h](../src/chrono/functions/ChFunctionCycloidal.h) · [ChFunctionConstAcc.h](../src/chrono/functions/ChFunctionConstAcc.h) · [ChFunctionFillet3.h](../src/chrono/functions/ChFunctionFillet3.h) · [ChFunctionSineStep.h](../src/chrono/functions/ChFunctionSineStep.h) · [ChFunctionLambda.h](../src/chrono/functions/ChFunctionLambda.h) · [ChFunctionInterp.h](../src/chrono/functions/ChFunctionInterp.h) · [ChFunctionMirror.h](../src/chrono/functions/ChFunctionMirror.h) · [ChFunctionRepeat.h](../src/chrono/functions/ChFunctionRepeat.h) · [ChFunctionOperator.h](../src/chrono/functions/ChFunctionOperator.h) | [function_law](src/function_law.rs) | `createFunctionLaw` | [core-function-law](tests/core-function-law.csv) |
| [ChConstants.h](../src/chrono/utils/ChConstants.h) · [ChUtils.h](../src/chrono/utils/ChUtils.h) · [ChUtilsGeometry.h](../src/chrono/utils/ChUtilsGeometry.h) | [math](src/math.rs) | `createMathUtils` | [core-utils](tests/core-utils.csv) |
| [ChFunctionLambda.h](../src/chrono/functions/ChFunctionLambda.h) | [functions](src/functions.rs) | `createFunctionLambda` | [core-lambda](tests/core-lambda.csv) |
| [ChFunctionOperator.cpp](../src/chrono/functions/ChFunctionOperator.cpp) · [ChFunctionRepeat.cpp](../src/chrono/functions/ChFunctionRepeat.cpp) · [ChFunctionMirror.cpp](../src/chrono/functions/ChFunctionMirror.cpp) · [ChFunctionDerivative.cpp](../src/chrono/functions/ChFunctionDerivative.cpp) | [function_operator](src/function_operator.rs) | `createFunctionOperator` | [core-operator](tests/core-operator.csv) |
| [ChFunctionBase.cpp](../src/chrono/functions/ChFunctionBase.cpp) | [function_analysis](src/function_analysis.rs) | `createFunctionAnalysis` | [core-analysis](tests/core-analysis.csv) |
| [ChFunctionSequence.cpp](../src/chrono/functions/ChFunctionSequence.cpp) | [sequence](src/sequence.rs) | `createSequence` | [core-sequence](tests/core-sequence.csv) |
| [ChFunctionPosition.cpp](../src/chrono/functions/ChFunctionPosition.cpp) · [ChFunctionPositionXYZFunctions.cpp](../src/chrono/functions/ChFunctionPositionXYZFunctions.cpp) · [ChFunctionPositionLine.cpp](../src/chrono/functions/ChFunctionPositionLine.cpp) | [position_law](src/position_law.rs) | `createPositionFunction` · `createPositionXYZ` · `createPositionLine` | [core-position](tests/core-position.csv) |
| [ChLineCam.cpp](../src/chrono/geometry/ChLineCam.cpp) | [cam](src/cam.rs) | `createCam` | [core-cam](tests/core-cam.csv) |
| [ChState.h](../src/chrono/timestepper/ChState.h) · [ChIntegrable.h](../src/chrono/timestepper/ChIntegrable.h) | [timestepper](src/timestepper.rs) | `createStateLayout` | [core-state](tests/core-state.csv) |
| [ChVector2.h](../src/chrono/core/ChVector2.h) · [ChVector3.h](../src/chrono/core/ChVector3.h) · [ChQuaternion.h](../src/chrono/core/ChQuaternion.h) | [math](src/math.rs) | `createMappedMath` | [core-mapped](tests/core-mapped.csv) |
| [ChVector2.h](../src/chrono/core/ChVector2.h) · [ChVector3.h](../src/chrono/core/ChVector3.h) · [ChFrame.h](../src/chrono/core/ChFrame.h) · [ChCoordsys.h](../src/chrono/core/ChCoordsys.h) | [math](src/math.rs) | `createSingleMath` | [core-single-frames](tests/core-single-frames.csv) |
| [ChVector3.h](../src/chrono/core/ChVector3.h) | [math](src/math.rs) | `createVector3Math` | [core-vector3](tests/core-vector3.csv) |
| [ChMatrix33.h](../src/chrono/core/ChMatrix33.h) | [mbd_matrix](src/mbd_matrix.rs) | `createMbdMatrices` | [core-matrix33](tests/core-matrix33.csv) |
| [ChQuaternion.h](../src/chrono/core/ChQuaternion.h) | [quaternion_rate](src/quaternion_rate.rs) | `createQuaternionOps` · `createQuaternionRates` | [core-quaternion-ops](tests/core-quaternion-ops.csv) |
| [ChQuaternion.cpp](../src/chrono/core/ChQuaternion.cpp) | [quaternion_rate](src/quaternion_rate.rs) | `createQuaternionOps` | [core-quaternion-constants](tests/core-quaternion-constants.csv) |
| [ChFrame.h](../src/chrono/core/ChFrame.h) | [math](src/math.rs) | `createFrameOps` | [core-frame](tests/core-frame.csv) |
| [ChFrameMoving.h](../src/chrono/core/ChFrameMoving.h) | [kinematics](src/kinematics.rs) | `createMovingFrames` | [core-moving](tests/core-moving.csv) |
| [ChCoordsys.h](../src/chrono/core/ChCoordsys.h) · [ChCoordsys.cpp](../src/chrono/core/ChCoordsys.cpp) | [math](src/math.rs) | `createCoordsysOps` | [core-coordsys](tests/core-coordsys.csv) |
| [ChRotation.h](../src/chrono/core/ChRotation.h) · [ChRotation.cpp](../src/chrono/core/ChRotation.cpp) | [rotation](src/rotation.rs) | `createRotation` | [core-rotation-rates](tests/core-rotation-rates.csv) |
| [ChQuadrature.h](../src/chrono/core/ChQuadrature.h) · [ChQuadrature.cpp](../src/chrono/core/ChQuadrature.cpp) | [quadrature](src/quadrature.rs) | `createQuadrature` | [core-quadrature-points](tests/core-quadrature-points.csv) |
| [ChQuadrature.h](../src/chrono/core/ChQuadrature.h) | [quadrature](src/quadrature.rs) | `createQuadrature` | [core-quadrature-values](tests/core-quadrature-values.csv) |
| [ChBezierCurve.h](../src/chrono/core/ChBezierCurve.h) · [ChBezierCurve.cpp](../src/chrono/core/ChBezierCurve.cpp) | [curve](src/curve.rs) | `loadBezierArchive` · `parsePath` | [core-bezier](tests/core-bezier.csv) |
| [ChMatrixMBD.h](../src/chrono/core/ChMatrixMBD.h) | [mbd_matrix](src/mbd_matrix.rs) | `createMbdMatrices` | [core-mbd-products](tests/core-mbd-products.csv) |
| [ChTensors.h](../src/chrono/core/ChTensors.h) | [tensor](src/tensor.rs) | `createTensorTools` | [core-tensor-ops](tests/core-tensor-ops.csv) |
| [ChFunctionBase.h](../src/chrono/functions/ChFunctionBase.h) · [ChFunctionBase.cpp](../src/chrono/functions/ChFunctionBase.cpp) | [function_analysis](src/function_analysis.rs) | `createFunctionLambda` · `createFunctionAnalysis` · `createIntegral` | [core-function](tests/core-function.csv) |
| [ChMatrix.h](../src/chrono/core/ChMatrix.h) | [matrix](src/matrix.rs) | `createSingleMath` | [core-matrix-single](tests/core-matrix-single.csv) |
| [ChMatrix.h](../src/chrono/core/ChMatrix.h) · [ChMatrixEigenExtensions.h](../src/chrono/core/ChMatrixEigenExtensions.h) | [matrix](src/matrix.rs) | `createDenseMatrices` · `createSparsity` | [core-matrix](tests/core-matrix.csv) |
| [ChSparseMatrixEigenExtensions.h](../src/chrono/core/ChSparseMatrixEigenExtensions.h) · [ChSparsityPatternLearner.h](../src/chrono/core/ChSparsityPatternLearner.h) | [sparsity](src/sparsity.rs) | `createSparseMatrix` | [core-sparse-archive](tests/core-sparse-archive.csv) |
| [ChFunctionSequence.h](../src/chrono/functions/ChFunctionSequence.h) · [ChFunctionSequence.cpp](../src/chrono/functions/ChFunctionSequence.cpp) | [sequence](src/sequence.rs) | `createSequence` | [core-sequence-live](tests/core-sequence-live.csv) |
| [ChClassFactory.h](../src/chrono/core/ChClassFactory.h) · [ChClassFactory.cpp](../src/chrono/core/ChClassFactory.cpp) | [chrono_archive](src/chrono_archive.rs) | `createArchiveRegistry` | [core-casting](tests/core-casting.csv) |
| [ChTriangle.h](../src/chrono/geometry/ChTriangle.h) · [ChTriangle.cpp](../src/chrono/geometry/ChTriangle.cpp) · [ChUtilsGeometry.cpp](../src/chrono/utils/ChUtilsGeometry.cpp) | [surface](src/surface.rs) | `triangleQuery` · `createSurfaceIndex` | [core-triangle](tests/core-triangle.csv) |
| [ChDelaunay2D.h](../src/chrono/geometry/ChDelaunay2D.h) · [ChDelaunay2D.cpp](../src/chrono/geometry/ChDelaunay2D.cpp) | [surface](src/surface.rs) | `bowyerWatson` · `delaunay2D` | [core-delaunay](tests/core-delaunay.csv) |
| [ChClassFactory.h](../src/chrono/core/ChClassFactory.h) · [ChClassFactory.cpp](../src/chrono/core/ChClassFactory.cpp) | [chrono_archive](src/chrono_archive.rs) | `createArchiveRegistry` | [core-factory](tests/core-factory.csv) |
| [ChClassFactory.cpp](../src/chrono/core/ChClassFactory.cpp) | [chrono_archive](src/chrono_archive.rs) | `createFunctionLibrary` | [core-rebind](tests/core-rebind.csv) |
| [ChClassFactory.h](../src/chrono/core/ChClassFactory.h) | [chrono_archive](src/chrono_archive.rs) | `createFunctionLibrary` | [core-rebind-defaults](tests/core-rebind-defaults.csv) |
| [ChClassFactory.cpp](../src/chrono/core/ChClassFactory.cpp) · [ChFunctionSequence.cpp](../src/chrono/functions/ChFunctionSequence.cpp) | [chrono_archive](src/chrono_archive.rs) | `createArchiveRegistry` · `loadSequenceArchive` | [core-factory-samples](tests/core-factory-samples.csv) |
| [ChFunctionSequence.h](../src/chrono/functions/ChFunctionSequence.h) · [ChFunctionSequence.cpp](../src/chrono/functions/ChFunctionSequence.cpp) | [sequence](src/sequence.rs) | `createSequence` | [core-sequence-splice](tests/core-sequence-splice.csv) |
| [ChTimer.h](../src/chrono/core/ChTimer.h) · [ChRealtimeStep.h](../src/chrono/core/ChRealtimeStep.h) | [timer](src/timer.rs) | `createTimer` | [core-timer](tests/core-timer.csv) |
| [ChDataPath.h](../src/chrono/core/ChDataPath.h) · [ChDataPath.cpp](../src/chrono/core/ChDataPath.cpp) | [data_path](src/data_path.rs) | `createDataPaths` | [core-data-path](tests/core-data-path.csv) |
| [ChDataPath.cpp](../src/chrono/core/ChDataPath.cpp) · [ChBezierCurve.cpp](../src/chrono/core/ChBezierCurve.cpp) · [ChTriangleMeshConnected.cpp](../src/chrono/geometry/ChTriangleMeshConnected.cpp) | [data_path](src/data_path.rs) | `createDataPaths` | [core-data-samples](tests/core-data-samples.csv) |
| [ChFunctionIntegral.h](../src/chrono/functions/ChFunctionIntegral.h) · [ChFunctionIntegral.cpp](../src/chrono/functions/ChFunctionIntegral.cpp) · [ChFunctionDerivative.h](../src/chrono/functions/ChFunctionDerivative.h) · [ChFunctionDerivative.cpp](../src/chrono/functions/ChFunctionDerivative.cpp) | [function_operator](src/function_operator.rs) | `createDerivative` · `createIntegral` | [core-calculus](tests/core-calculus.csv) |
| [ChTemplateExpressions.h](../src/chrono/core/ChTemplateExpressions.h) · [ChTypes.h](../src/chrono/core/ChTypes.h) · [ChArchive.h](../src/chrono/serialization/ChArchive.h) | [chrono_archive](src/chrono_archive.rs) | `loadSystemArchive` | [core-members](tests/core-members.csv) |
| [ChVector3.h](../src/chrono/core/ChVector3.h) · [ChQuaternion.h](../src/chrono/core/ChQuaternion.h) · [ChMatrix33.h](../src/chrono/core/ChMatrix33.h) | [math](src/math.rs) | `createSingleMath` | [core-single](tests/core-single.csv) |
| [ChVector2.h](../src/chrono/core/ChVector2.h) · [ChVector3.h](../src/chrono/core/ChVector3.h) · [ChQuaternion.h](../src/chrono/core/ChQuaternion.h) · [ChCoordsys.h](../src/chrono/core/ChCoordsys.h) · [ChFrame.h](../src/chrono/core/ChFrame.h) | [math](src/math.rs) | `formatMathValue` | [core-stream](tests/core-stream.csv) |
| [ChVector2.h](../src/chrono/core/ChVector2.h) · [ChVector3.h](../src/chrono/core/ChVector3.h) · [ChFrame.h](../src/chrono/core/ChFrame.h) · [ChFrameMoving.h](../src/chrono/core/ChFrameMoving.h) | [math](src/math.rs) | `createPlanarMath` · `createVector3Math` · `createFrameOps` · `createMovingFrames` | [core-values](tests/core-values.csv) |
| [ChMatrix33.h](../src/chrono/core/ChMatrix33.h) | [mbd_matrix](src/mbd_matrix.rs) | `createMbdMatrices` | [core-matrix33-raw](tests/core-matrix33-raw.csv) |
| [ChCubicSpline.h](../src/chrono/core/ChCubicSpline.h) · [ChCubicSpline.cpp](../src/chrono/core/ChCubicSpline.cpp) | [cubic_spline](src/cubic_spline.rs) | `createCubicSpline` | [core-cubic-live](tests/core-cubic-live.csv) |
| [ChRandom.h](../src/chrono/core/ChRandom.h) · [ChRandom.cpp](../src/chrono/core/ChRandom.cpp) | [distribution](src/distribution.rs) | `createRandom` | [core-random-parameters](tests/core-random-parameters.csv) |
| [ChVector2.h](../src/chrono/core/ChVector2.h) | [math](src/math.rs) | `createPlanarMath` | [core-planar](tests/core-planar.csv) |
| [ChVector3.h](../src/chrono/core/ChVector3.h) · [ChMatrix33.h](../src/chrono/core/ChMatrix33.h) | [basis](src/basis.rs) | `createBasis` | [core-basis3](tests/core-basis3.csv) |
| [ChQuaternion.cpp](../src/chrono/core/ChQuaternion.cpp) · [ChQuaternion.h](../src/chrono/core/ChQuaternion.h) · [ChFrameMoving.h](../src/chrono/core/ChFrameMoving.h) | [quaternion_rate](src/quaternion_rate.rs) | `createQuaternionRates` | [core-quaternion](tests/core-quaternion.csv) |
| [ChMatrixMBD.h](../src/chrono/core/ChMatrixMBD.h) | [mbd_matrix](src/mbd_matrix.rs) | `createMbdMatrices` | [core-mbd](tests/core-mbd.csv) |
| [ChMatrix33.h](../src/chrono/core/ChMatrix33.h) | [eigen3](src/eigen3.rs) | `symmetricEigen` | [core-eigen](tests/core-eigen.csv) |
| [ChTensors.h](../src/chrono/core/ChTensors.h) | [tensor](src/tensor.rs) | `createTensorTools` | [core-tensor](tests/core-tensor.csv) |
| [ChRandom.cpp](../src/chrono/core/ChRandom.cpp) · [ChRandom.h](../src/chrono/core/ChRandom.h) | [distribution](src/distribution.rs) | `createRandom` | [core-random](tests/core-random.csv) |
| [ChLinePath.cpp](../src/chrono/geometry/ChLinePath.cpp) · [ChLineBSpline.cpp](../src/chrono/geometry/ChLineBSpline.cpp) · [ChLine.cpp](../src/chrono/geometry/ChLine.cpp) | [line_path](src/line_path.rs) | `createLinePath` | [core-edits](tests/core-edits.csv) |
| [ChArchiveJSON.cpp](../src/chrono/serialization/ChArchiveJSON.cpp) · [ChSystem.cpp](../src/chrono/physics/ChSystem.cpp) · [ChAssembly.cpp](../src/chrono/physics/ChAssembly.cpp) · [ChBody.cpp](../src/chrono/physics/ChBody.cpp) · [ChLinkMotorRotationSpeed.cpp](../src/chrono/physics/ChLinkMotorRotationSpeed.cpp) | [chrono_archive](src/chrono_archive.rs) | `loadSystemArchive` · `loadSystemCheckpoint` | [core-archive](tests/core-archive.csv) |

- The position and rotation splines use the same knot construction and
  signed remainder on closed paths. The position tests check projection
  convergence and chord lengths. Rotation tests compare signed quaternions
  and local rates using absolute tolerances of 1e-14, 1e-10 and 1e-6
  for orientation, angular velocity and angular acceleration respectively.
- The surface tests compare C++ positions and normals directly. The C++
  derivative helper indexes vector storage as a matrix. Seven-point
  differences of C++ positions provide an independent reference for
  the Rust partials instead. The patches include a quarter cylinder.
- The FEA table preserves the legacy triangle weight of 4. The separate
  simplex quadrature rule integrates a constant of one to an area of 0.5.
  Sparse assembly tests cover empty rows, duplicate contributions and an
  axial spring system under both additive and overwrite policies.
- Composite inertia checks cover one and two rotated solids and an offset
  void. An offset force drives each body for 16 steps at 1/128 s.
  The tests compare signed tensor entries, principal moments, angular
  velocity, acceleration and the evolving inertia in world axes.

### Motion functions

The [motion API](README.md#motion-profiles-and-paths) shares the same
quaternion rate calculation between B-splines, SQUAD and angle functions.
The tests retain signed quaternion paths. They cover a sign change where
the forward velocity aligns signs and the centered acceleration does not.
Fixed-axis rotation uses the supplied scalar derivatives. Uniform SQUAD
also works with two or three controls in Rust. The C++ comparisons use
explicit knots in those small cases.

For `ChFunctionFillet3`, the original solver assigns only some entries
of its coefficient matrix. The [profile generator](../src/tests/rust/core-profile.sh)
compiles that implementation with Eigen zero-initialization so it can
serve as a reproducible reference for Hermite endpoint conditions.
This comparison excludes undefined values from an uninitialized matrix.
The Rust code evaluates the cubic directly. The constant-acceleration
comparisons use the standard shared C++ library.

The jerk tests cover prescribed and bounded motion, including a rejected
infeasible request. Overlapping phases are rejected. The integral tests
check the original one-pass table, including the zero value outside its
domain and forward differences through order three. Setpoint checks
include repeated and reversed times, scalar callbacks and local angular
rates. The path tests cover global rescaling and unequal joins. Insertion,
deletion and individual duration edits remain open.

### Function composition

All 31 implementation files in `src/chrono/functions` have at least
one operation represented in the source map. The base rotation entry
refers to its finite-difference rates used by several derived functions.
The header-only lambda wrapper also has a direct comparison. This
measures the reach of the tests.

`FunctionLaw` archives 27 classes with shared operands. Not ported there:
trajectories other than ChLineSegment, and ChFunctionSequence as an
operand (`SequenceArchive` reads a sequence). An archive with another
class version is refused, where the compiled readers ignore the number.

- In the polynomial cancellation test, C++ reports zero for the third
  derivative of x³ + 10¹²x². The three samples of the second derivative
  round to the same number. `chrono_polynomial` reproduces the forward
  difference. `polynomial` gives the analytic result of six.
- The analysis comparison preserves C++'s positive initial maximum,
  even for all-negative values. Statistics sample through the upper
  endpoint when the step reaches it. The table API uses a truncated count.
- Sequence tests cover automatic fillets with the same Eigen
  initialization as the standalone profile test. They check the
  right side of joins and the clamped final value.
- For `ChFunctionPositionLine`, the space law affects position and
  velocity. Chrono takes the acceleration difference directly on
  the original line at the given time; the port gives the derivative of
  the motion by default and the compiled value with `compiled_quirks`.
  Tests exercise this distinction against a closed-form cubic.
  Cam samples compare position, pressure angle and curvature radius.

### Core math and sampling

- The basis check compares signed quaternions as well as axes. At zero
  trace Chrono chooses the scalar component as pivot. This affects the
  sign of a rotation used in an interpolated sequence. Three C++ cases
  produce nonorthogonal matrices after cancellation. Rust rejects them.
- Principal moments of inertia and principal stresses use one symmetric
  eigensolver. Tests check residuals and eigenspaces, allowing sign changes
  and arbitrary orthonormal bases in repeated eigenspaces.
  [The composition test](tests/core_composition.mjs) recovers local and
  world angular velocities from quaternion derivatives and checks stress
  invariants and work after a change of basis.
- The [sampling generator](../src/tests/rust/core-random.sh) uses the public
  global seed setter and a test-only seed hook on the six distribution
  engines initialized by `random_device`. The C++ sampling code is unchanged.
  The test checks selected draws through draw 1025 with Linux libstdc++.
  Other C++ standard libraries can use different transformations.
- The path test records the original total and last piece duration before
  rebuilding the edited path by appending its pieces. In this checkout
  `InsertSubLine` appends a zero duration and `SetSubLineDurationN` writes
  the same end-time index repeatedly. Inserting into a path of duration
  1 can leave its reported duration at 0. Rust keeps every interval positive
  and recomputes cumulative times. Position, length and projection are
  compared with the rebuilt C++ schedule in both open and closed paths.

### Archive formats and text writers

- The `archive-xml` and `archive-binary` fixtures use the twelve values of
  `archive-math`. C++ writes each value, reads it back and prints the CSV. The
  CSV equals `archive-math.csv`. Rust reads the C++ file and compares every
  component with zero tolerance. The Rust writer output is read by C++ again.
  Binary streams are also re-encoded and compared byte for byte.
- `archive-math-3.json` names its value `tool frame`. A space is not valid in
  an XML name, so the XML scene uses `tool_frame`. C++ also writes the space,
  and rapidxml then misreads the element.
- The `exchange-text` generator writes ChWriterCSV, `WriteMeshPovray`,
  `WriteCurvePovray` and `WriteBodyShapesCheckpoint` text with the real C++
  classes. The text is compared byte for byte, except for the curve. The
  reference core uses fused multiply-add, which moves two numbers of the curve
  text by one unit in the sixth digit. The 17-digit samples agree to 1e-15.
- C++ defects: `WriteCurvePovray` writes the first point as `<x, z, x>`
  (`ChUtilsInputOutput.cpp`, the first `ofile` line after `linear_spline`). Every
  other point is `<x, z, y>`. `ReadBodyShapesCheckpoint` reads `radius, height`
  where the writer wrote `radius, radius, height`, so a cylinder, cone or
  capsule loses its height. `ChGnuPlot::SetColorSequence(2)` sets linetype 6
  twice and never sets linetype 7. `ChGnuPlot::StartSubplot` with a skipped
  index leaves a gap in the plot map, and `FlushPlots` throws.
  `ChArchiveInXML::in(bool)` compares with `strncmp(value, "true", value_size)`,
  so an empty value and `t` read as true. `ChArchiveInBinary` reads an array
  size without a bound.
- C++ defects of the generic heads (archive-heads and archive-in-binary):
  `ChArchiveOutJSON` writes strings and names without escapes
  (`ChArchiveJSON.cpp:117`; `a"b` gives a document that `ChArchiveInJSON` refuses) and
  infinite numbers as `inf` (`ChArchiveJSON.cpp:77`). `ChArchiveOutBinary` cuts a
  string at its first NUL (`ChArchiveBinary.cpp:107`). `ChArchiveInBinary` does not
  look at the state of its stream, so a stream two bytes short is read without an
  error; a string size is not checked (`ChArchiveBinary.cpp:311`), and after an
  unknown pointer tag it goes on (`ChArchiveBinary.cpp:262`) and crashes. Rust writes
  text that reads back and refuses the damaged streams.
- C++ defects of the class factory (class-factory): `ClassUnregister` reads through a
  null pointer for a name that is not registered (`ChClassFactory.h:305`), and after the
  last class the freed factory is used again (`ChClassFactory.cpp:29`, both found by
  AddressSanitizer). A name registered again for another type leaves the first type
  registered for good (`ChClassFactory.h:300`), and unregistering one of two names of a
  type takes the type from the other (`ChClassFactory.h:305`). `ChCastingMap::Convert`
  returns the pointer unchanged and no error for a class that is no base
  (`ChClassFactory.cpp:61`). Rust refuses the unknown name and the conversion, and a type
  is registered exactly while a name is; `compiled_quirks` keeps the compiled types.
- C++ defects of the function archives (archive-laws and its three companions):
  `ChFunctionPositionLine::ArchiveOut` (`ChFunctionPositionLine.cpp:79`) and
  `ChFunctionPositionXYZFunctions::ArchiveOut` (`ChFunctionPositionXYZFunctions.cpp:52`)
  leave out the version of the class that `ArchiveIn` asks for, so neither reads its own
  archive (`Cannot find '_version_ChFunctionPositionLine'`, `std::bad_alloc` for a
  stream). `ChFunctionSineStep` and `ChFunctionBSpline` have no default constructor and
  cannot be read. `ChFunctionRotationSQUAD()` throws for its own two rotations, so that
  no archive of it can be read, and archives the member `p` that no constructor sets
  (`ChFunctionRotationSQUAD.h:117`). `ChFunctionRotationBSpline` does not archive its
  knots: the reader keeps the four of the default constructor and reads past their end.
  `ChFunctionPositionSetpoint.cpp:112` and `ChFunctionRotationSetpoint.cpp:110` both
  define a class `eChSetpointMode_mapper`, of which the linker keeps one, so that the
  rotation mode OVERRIDE is written as `SOH`. `ChFunctionDerivative()` has a null
  operand, which `GetVal` calls (signal 11). Rust writes archives that read back,
  rebuilds uniform knots and refuses others; `compiled_quirks` writes the compiled bytes.
- The `exchange-output` generator steps a system with a COM-offset body, a
  revolute joint, a distance constraint, a gear couple, a bushing, TSDA, RSDA,
  two motors and FEA nodes of four types, and prints the 17-digit state that
  ChOutputASCII reads beside its FRAMES and SERIES text. `chrono_io::output_ascii`
  rebuilds both texts from the state, byte for byte. C++ quirks kept as
  compiled: the series block of a joint has no space after `Joint`, and the
  time stamp ignores the frame number. A series write with other item counts
  than the first indexes past the C++ buffers (`ChOutput.cpp`, the
  `m_body_buf[i_body++]` loop) or aborts (`ChAssertAlways` on the channel
  count); Rust rejects it with the buffers unchanged.
- The `exchange-povray` generator builds a scene with every shape kind that
  ChPovRay writes and runs ExportScript and two ExportData calls. Object
  addresses in macro names become the ids of the program, and the items are
  listed in the iteration order of the exporter's `unordered_set` (a mirror
  set with the same insertions). `exchange_povray` writes the same files byte
  for byte. C++ defects: `ExportScript` reads the template with `operator>>`
  on `char`, which drops all white space and repeats the last character, so
  the Chrono template becomes one comment line (`ChPovRay.cpp`, the
  `templatefile >> m` loop; any template starting with `//`). The default
  copies the template; `compiled_quirks` gives the C++ text. When the template
  cannot be opened the same loop never ends. A shared shape keeps the frame of
  its first instance, the cylinder ignores the position of its frame, the
  ellipsoid scales its centre and ignores its rotation, and the mesh ignores
  its frame (`ChPovRay.cpp`, ExportShapes). By default each call places the
  shape at its own frame; `compiled_quirks` gives the C++ files.
- The `exchange-povray-names` generator opens the private file names of
  ChPovRay to list each file at the path where the class writes it. C++
  defects: `ExportScript` appends `/` to the base path on each call, so a
  second script goes to `base//` and data exported before the first script to
  `baseoutput/` (`ChPovRay.cpp`, `base_path = base_path + "/"`; ChBlender.cpp
  does the same); `SetPictureFilebase` documents the default `pic` while the
  constructor sets `picture`. `OutputNames` gives one `/` and `pic` by default,
  the compiled names with `compiled_quirks`.
- Remaining: binary shapes for system classes, ChArchiveOutASCII,
  ChObjectExplorer and the ChPovRay FEA shapes.

### System archive exchange

For angle commands, run `bash src/tests/rust/archive-angle.sh BUILD OUT [WASM]`.
The four initial systems cover a constant with a phase offset, a tilted
rotor with a ramp shifted by 2π, a reversing sine shared by angle and
speed motors, and two offset angles sharing an operator. At each of 12
steps of 1/128 s the native and Wasm tests compare poses, velocities
and signed torque within 1e−10. The optional Wasm argument checks that
C++ produces identical trajectories after reading the rewritten archives.

Run `bash src/tests/rust/archive-restart.sh BUILD OUT [WASM]` to save
those four systems after 112 steps. Correct the missing speed phase
with the measured angle while preserving every angle command offset.
The 120 samples compare the next 12 steps. Reusing the raw speed
offset in the mixed case would change the first resumed torque by
230.43 N·m. The optional Wasm comparison reloads both a rewritten
C++ save and two generations of live exports in C++.

#### Speed command reference

The [motor archive API](README.md#json-motor-archives) implements a subset
of [the C++ demo](../src/demos/core/demo_CH_archive.cpp). The reference
generator serializes six initial systems and reloads them in C++ before
stepping. The [demo](tests/core-archive-0.json) fixes the first body.
The [rotated case](tests/core-archive-1.json) fixes the second body and
places the spin axis along world X. The [shared case](tests/core-archive-2.json)
has two links to the same ground body and one constant command.
The remaining systems reuse those layouts with time-varying commands.
The [ramp](tests/core-archive-3.json) reverses two rotors together.
The [shifted sine](tests/core-archive-4.json) drives the rotated assembly.
The [product](tests/core-archive-5.json) multiplies a ramp by a constant.

The tests compare eight steps of 1/128 second. Each row contains a body
pose, world velocities and signed motor torques. The absolute tolerance
is 1e-10 in SI units and for quaternion components. At the first step the
shared constant-speed motors produce 216 and 432 N·m with different
rotor inertias. The edit test changes their one command and reloads the
result. The shared ramp starts at 1 rad/s and falls by 32 rad/s².
With commands sampled at the start of each step, the rotors stop on step
five and reverse on step six. After the first step the torques stay at
−24 and −48 N·m. A separate pole in a division tests rollback when a
command becomes undefined. The parser rejects malformed identities,
unsupported versions and opposite signs for coincident joint quaternions.

To verify both export paths with a shared Chrono core build, set `build`
to its directory and `out` to a scratch directory. From the repository root
run the following commands after building `dist-runtime`.

```sh
mkdir -p "$out/native"
cargo build --locked --offline --example system_archive
for i in 0 1 2 3 4 5; do
    target/debug/examples/system_archive < "rust/tests/core-archive-$i.json" > "$out/native/core-archive-$i.json"
    target/debug/examples/system_archive --resume < "rust/tests/core-resume-$i.json" > "$out/native/core-resume-$i.json"
    target/debug/examples/system_archive --save 4 0.0078125 < "rust/tests/core-archive-$i.json" > "$out/native/core-live-$i.json"
    target/debug/examples/system_archive --resume --save 2 0.0078125 < "$out/native/core-live-$i.json" > "$out/native/core-again-$i.json"
done
target/debug/examples/system_archive --save 772 0.0078125 < rust/tests/core-archive-0.json > "$out/native/core-turns.json"
target/debug/examples/system_archive 1000000005 -3 < rust/tests/core-archive-2.json > "$out/native/edited.json"
bash src/tests/rust/core-archive.sh "$build" "$out/native-check" "$out/native"
bash src/tests/rust/core-archive.sh "$build" "$out/wasm-check" dist-runtime/chrono_rs.wasm
```

Each invocation runs C++ again on the rewritten initial JSON and compares
its output with the original C++ trajectory byte for byte. It also compares
the edited shared command with a fresh C++ model set to −3 rad/s.
CI can replay the stored cases without compiling Chrono.

**Mixed motion commands.** `sequence-xyz.sh BUILD OUT WASM` exercises
three XYZ commands and two rotations through five phases. In this
revision the C++ XYZ writer emits the base version twice. The C++ reader
expects the concrete version as well. Rust restores the missing
`_version_ChFunctionPositionXYZFunctions` field with value zero on the
first definition. C++ reloads the corrected initial and retimed Wasm
exports, checks pointer identities and reproduces the 32 comparison
rows byte for byte.

**Mid-run restart.** The generator saves all six assemblies after four
steps. Its `restart.csv` compares the fifth step of the
[shared ramp](tests/core-resume-3.json) in two C++ runs.
The uninterrupted first rotor stops with −24 N·m of motor
torque. After reloading the JSON, its speed is about 1.20006 rad/s and
the torque is −139.21034 N·m. The
[C++ motor serializer](../src/chrono/physics/ChLinkMotorRotationSpeed.cpp)
omits the auxiliary angle used for drift correction.

For these centered rotors, the signed motor angle `mrot` supplies the
missing rotation. The [checkpoint reader](README.md#resuming-a-motor-checkpoint)
validates the pose, spin, timestamps and forces. It preserves the
incoming velocities and sets `rot_offset` to `mrot` on export. Both
the original and corrected records can be read again. Reactions start
at zero because the JSON omits the previous constraint multipliers.

The native and Wasm tests each compare the restored motion at step four
and the 56 body records from steps five through eight with the same
uninterrupted reference. The generator also loads each corrected file
into C++ and checks the resulting `resume.csv` against these 56 records.
They are a subset of the 112 rows above. In the local C++ run, the largest
absolute difference after loading either the Rust or the Wasm rewrites
was 1.365 × 10⁻¹².

**Saving a running system.** Both targets also write new checkpoints
at step four. Each one resumes from its own output and saves again at
step six. The C++ reader checks the motor angles, offsets, clocks and
body states before continuing. Compare `live.csv` (56 body records) and
`again.csv` (28 records) with the corresponding rows of `cpp.csv`.
The writer integrates the commanded speed over accepted steps to track
complete turns. It takes the final phase from the relative joint frames,
so accumulated rounding error does not introduce a false angle correction
on restart.

**Three complete turns.** In the constant π rad/s case, the generator
checks the live checkpoint at step 772 against uninterrupted C++. It
compares the eight body records at steps 773–776 in `turns.csv` with
`turns-cpp.csv` using the same 1e-10 limit. For checkpoints created by
either native Rust or Wasm, the largest C++ torque differences were
4.274 × 10⁻¹² N·m after the first save, 2.054 × 10⁻¹² N·m after saving
again and 8.402 × 10⁻¹¹ N·m after three turns. The native and Wasm tests
also run the motor in reverse.

**Limits of the C++ input.** A separate development check used the
original C++ writer to save at step 772. With the constant π rad/s drive,
the signed torque in C++ after reloading the corrected C++ checkpoint
differed from uninterrupted C++ by 1.174 × 10⁻¹⁰ N·m
on step 774. This exceeds the short test's tolerance. Resuming directly
in Wasm kept the torque difference below 2.65 × 10⁻¹¹ N·m for this case.
In the ramp case both C++ rotor centers had already left their anchors by
step 772, so the centered-rotor reader rejected that record. These longer
runs are outside the stored regression cases.

### Component checkpoint exchange

`chrono_checkpoint` accepts the unversioned ASCII `COMPONENT` layout
with no joints. The [C++ input](tests/core-checkpoint.txt) preserves
the quaternion derivative as well as the position and velocity fields.
The standard tests replay the data on both targets. To verify that C++ can
load a Wasm rewrite, run the following from the repository root with an
existing shared Chrono_core build and packaged runtime.

```sh
bash src/tests/rust/core-checkpoint.sh "$build" "$out" dist-runtime/chrono_rs.wasm
```

The script writes the original file, reads and rewrites it in Wasm, then
loads the result with C++ and compares both telemetry files byte for byte.
This test does not exercise a full system archive, joint history or a GPU.

## Industrial robot comparisons

[Torque-drive replay](tests/robot_torque.rs) uses six passive hinges
with independent motor torques and a 2.75 kg rigid payload. Across
128 feedback steps the peak reaction force difference from SparseQR was
below 1.43 × 10⁻¹⁰ N. The measured hinge gap reached 0.2463 mm.

The [robot reference tables](#reference-replays) contain 17576 samples.
Use the [JavaScript example](README.md#industrial-robots) to feed a joint
trajectory into both the six-axis model and its kinematics solver.

| C++ source | Rust module | JavaScript entry point | Reference |
| --- | --- | --- | --- |
| [IndustrialRobot.cpp](../src/chrono_models/robot/industrial/IndustrialRobot.cpp) · [IndustrialRobot6dof.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dof.cpp) | [industrial_arm](src/industrial_arm.rs) | `createIndustrialArm` | [robot-arm](tests/robot-arm.csv) |
| [IndustrialRobot.cpp](../src/chrono_models/robot/industrial/IndustrialRobot.cpp) · [IndustrialRobot6dof.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dof.cpp) | [industrial_arm](src/industrial_arm.rs) | `createIndustrialArm` | [robot-reversal](tests/robot-reversal.csv) |
| [IndustrialRobot.cpp](../src/chrono_models/robot/industrial/IndustrialRobot.cpp) · [IndustrialRobot6dof.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dof.cpp) | [industrial_arm](src/industrial_arm.rs) | `createIndustrialArm` | [robot-torque](tests/robot-torque.csv) |
| [IndustrialRobot.cpp](../src/chrono_models/robot/industrial/IndustrialRobot.cpp) · [IndustrialRobot6dof.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dof.cpp) · [IndustrialRobot6dofCAD.cpp](../src/chrono_models/robot/industrial/IndustrialRobot6dofCAD.cpp) · [IndustrialRobotSCARA.cpp](../src/chrono_models/robot/industrial/IndustrialRobotSCARA.cpp) · [IndustrialRobotSCARA_CAD.cpp](../src/chrono_models/robot/industrial/IndustrialRobotSCARA_CAD.cpp) | [robot](src/robot.rs) | `createIndustrialRobot` | [robot-industrial](tests/robot-industrial.csv) |
| [IndustrialKinematics.cpp](../src/chrono_models/robot/industrial/IndustrialKinematics.cpp) · [IndustrialKinematics6dofSpherical.cpp](../src/chrono_models/robot/industrial/IndustrialKinematics6dofSpherical.cpp) | [spherical_arm](src/spherical_arm.rs) | `createSphericalArm` | [robot-spherical](tests/robot-spherical.csv) |
| [IndustrialKinematicsSCARA.cpp](../src/chrono_models/robot/industrial/IndustrialKinematicsSCARA.cpp) | [scara](src/scara.rs) | `createScara` | [robot-scara](tests/robot-scara.csv) |
| [IndustrialRobotSCARA.cpp](../src/chrono_models/robot/industrial/IndustrialRobotSCARA.cpp) | [scara_model](src/scara_model.rs) | `createScaraModel` | [robot-gravity](tests/robot-gravity.csv) |
| [IndustrialKinematicsNdofNumerical.cpp](../src/chrono_models/robot/industrial/IndustrialKinematicsNdofNumerical.cpp) | [numerical_arm](src/numerical_arm.rs) | `createNumericalArm` | [robot-numerical](tests/robot-numerical.csv) |
| [TrajectoryInterpolator.cpp](../src/chrono_models/robot/industrial/TrajectoryInterpolator.cpp) | [joint_trajectory](src/joint_trajectory.rs) | `createJointTrajectory` | [robot-joints](tests/robot-joints.csv) |
| [TrajectoryInterpolator.cpp](../src/chrono_models/robot/industrial/TrajectoryInterpolator.cpp) | [pose_trajectory](src/pose_trajectory.rs) | `createPoseTrajectory` | [robot-pose](tests/robot-pose.csv) |
| [IndustrialKinematics.h](../src/chrono_models/robot/industrial/IndustrialKinematics.h) and [TrajectoryInterpolator.h](../src/chrono_models/robot/industrial/TrajectoryInterpolator.h) setters | [industrial_kinematics](src/industrial_kinematics.rs) · [joint_trajectory](src/joint_trajectory.rs) | `createSphericalArm` · `createJointTrajectory` | [robot-setup](tests/robot-setup.csv) |
| [ChRobotActuation.cpp](../src/chrono_models/robot/ChRobotActuation.cpp) | [robot](src/robot.rs) | `createRobotActuation` | [robot-actuation](tests/robot-actuation.csv) |
| [Turtlebot.cpp](../src/chrono_models/robot/turtlebot/Turtlebot.cpp) | [robot](src/robot.rs) | `createTurtlebot` | [robot-turtlebot](tests/robot-turtlebot.csv) |
| [Curiosity.cpp](../src/chrono_models/robot/curiosity/Curiosity.cpp) | [robot](src/robot.rs) | `createCuriosity` | [robot-curiosity](tests/robot-curiosity.csv) |
| [Curiosity.cpp](../src/chrono_models/robot/curiosity/Curiosity.cpp) | [robot](src/robot.rs) | `createCuriosity` | [robot-curiosity-step](tests/robot-curiosity-step.csv) |
| [Viper.cpp](../src/chrono_models/robot/viper/Viper.cpp) | [robot](src/robot.rs) | `createViper` | [robot-viper](tests/robot-viper.csv) |
| [Viper.cpp](../src/chrono_models/robot/viper/Viper.cpp) · [Curiosity.cpp](../src/chrono_models/robot/curiosity/Curiosity.cpp) | [robot](src/robot.rs) | `createViper` · `createCuriosity` | [robot-rover](tests/robot-rover.csv) |
| [Viper.cpp](../src/chrono_models/robot/viper/Viper.cpp) | [robot](src/robot.rs) | `createViper` | [robot-viper-scm](tests/robot-viper-scm.csv) |
| [Viper.cpp](../src/chrono_models/robot/viper/Viper.cpp) | [robot](src/robot.rs) | `createViper` | [robot-viper-step](tests/robot-viper-step.csv) |
| [Little_Hexy.cpp](../src/chrono_models/robot/copters/Little_Hexy.cpp) | [robot](src/robot.rs) | `createCopter` | [robot-copter](tests/robot-copter.csv) |
| [Little_Hexy.cpp](../src/chrono_models/robot/copters/Little_Hexy.cpp) | [robot](src/robot.rs) | `createCopter` | [robot-shapes](tests/robot-shapes.csv) |
| [RoboSimian.cpp](../src/chrono_models/robot/robosimian/RoboSimian.cpp) | [robot](src/robot.rs) | `createRoboSimian` | [robot-robosimian](tests/robot-robosimian.csv) |
| [RoboSimian.cpp](../src/chrono_models/robot/robosimian/RoboSimian.cpp) | [robot](src/robot.rs) | `createRoboSimian` | [robot-robosimian-rig](tests/robot-robosimian-rig.csv) |
| [RoboSimianURDF.cpp](../src/chrono_models/robot/robosimian/RoboSimianURDF.cpp) | [robot](src/robot.rs) | `createRoboSimianUrdf` | [robot-robosimian-urdf](tests/robot-robosimian-urdf.csv) |

- The six-axis test uses the dimensions from `demo_ROBOT_Industrial.cpp`.
  It assembles the original C++ model with zero joint rates and accelerations
  at 25 configurations on each of two bases. The Rust model adds downstream
  moments and projects them onto joint axes. The replays check every motor
  torque, body center and tool pose within 1e-10. A second native test checks
  the potential gradient under unequal masses and oblique gravity.
- The reversal test prescribes two frequencies on two bases. It compares
  3,168 motor torque readings under an offset force, a pure moment,
  their signed combination and no external load. Half the poses include a
  separate 2.75 kg body welded to the tool in C++. Rust uses Newton–Euler
  inverse dynamics. The largest Wasm torque difference was below 1e-7 N·m.
  This checks instantaneous dynamics at prescribed poses.
- The SCARA test moves the C++ bodies around their marker axes, checks
  the tool against forward kinematics and differentiates potential energy
  with a five-point stencil. The resulting gravity loads exclude constraint
  reactions. Neither test advances a loaded robot through time.
- Run the generator under `src/tests/rust/robot-<name>.sh` for each row with a shared Chrono core build
  and an empty output directory. It compiles the corresponding model
  sources and writes `cpp.csv`. The Rust and Wasm builds need no C++ library.

### Electrode comparison

`bash src/tests/rust/field-electrostatics.sh BUILD OUT [WASM]` uses the
complete electrostatics demo. Both replays compare all 4,572 active
corner nodes, the connectivity of all 23,745 tetrahedra, electric field
samples in 93 elements, net charges and total energy. With unit
permittivity and 0 and 21 V electrodes, C++ gives ±3.91345120694 C and
41.0912376728 J.

The C++ generator converts CRLF to LF in a temporary input copy. On
Linux the original loader skips node-set tokens ending in CR. This
loses 50 active electrode nodes (628 and 139 instead of 669 and 148)
and gives 40.9417181731 J. Rust accepts either form. The tests compare
the node sets to guard against platform-dependent boundary conditions.

## Collision pairs of ChCollisionSystemBullet

ChCollisionSystemBullet builds a cbtCollisionDispatcher on
cbtDefaultCollisionConfiguration (penetration solver cbtGjkEpaPenetrationDepthSolver, no perturbation iterations,
so one convex-convex query adds at most one point) and registers its own algorithms for capsule-box, arc-segment,
arc-arc, segment-segment and ChTriangle-ChTriangle (`ChCollisionSystemBullet.cpp:55-96`; the sphere-cylinder
algorithm is commented out, `USE_BUGGY_SPHERE_BOX_ALGORITHM` is off). Every algorithm writes into the persistent
manifold of its pair (`geometry/manifold.rs`, cbtPersistentManifold: at most four points, breaking distance 0.3
times the smaller full margin, replacement of the nearest point within that distance, else of the point whose
removal keeps the largest area while protecting the deepest one, refresh of every point each pass, Chrono's
reporting margin, slot order). ChCollisionModelBullet maps a sphere to cbtSphereShape, a box to cbtBoxShape, a
cylinder to cbtCylinderShapeZ, a capsule to cbtCapsuleShapeZ, an ellipsoid to cbtMultiSphereShape, a rounded box
and cylinder to cbtRoundedBoxShape and cbtRoundedCylinderShape, a barrel to cbtBarrelShape, a cone to
cbtConeShapeZ, a hull to cbtConvexHullShape and a triangle mesh to a compound of ChTriangle shapes; a body with
several shapes becomes a cbtCompoundShape. This Chrono version has no cylinder shell shape and no custom
cylinder shell-box algorithm. The envelope enlarges every shape; the safe margin rounds boxes and cylinders. Bullet
rounds them by the whole suggested margin, while ChCollisionSystemBullet reports a distance only below the sum of the
clamped margins (`ChCollisionSystemBullet.cpp:252`: a tenth of the shortest box side, a fifth of the smaller of
cylinder radius and half-height, the radius of a sphere).

`physics::System` bodies carry one of five shapes: sphere, box, capsule, cylinder and triangle mesh. Its scalar
contact mode (`MeshContactMode::Scalar`, the default) takes the Bullet path below under NSC with a coupled solver
and under SMC; the other modes keep the analytic feature manifolds, which the multicore collision system
(ChNarrowphasePRIMS) also uses. With the spring-damper law of a new System or the uncoupled `Solver::Psor`,
primitive pairs keep those analytic manifolds in every mode (the gate of `physics/contact.rs:239` and
`broadphase.rs:66`). On 1,000 boxes of 0.2 m falling onto a floor under NSC and Chrono PSOR
(`examples/falling_boxes.rs`, release build, one thread), a step of 10 ms costs 9.2 ms on the Bullet path and
3.1 ms on the analytic path over the first 20 steps of free fall (the persistent manifolds and the tree), and
36.4 ms and 42.7 ms over 300 steps, when the boxes rest in about 8,000 and 7,200 contacts. In Wasm the 300 steps
cost 48.8 ms and 54.2 ms per step. The Bullet stack stands at a mean height of 1.008 m; the analytic boxes
collapse to 0.41 m.

| Pair | ChCollisionSystemBullet | Port, scalar mode (Bullet path) | Port, other modes (PRIMS-like) | Replay |
|---|---|---|---|---|
| sphere-sphere | cbtSphereSphereCollisionAlgorithm, manifold cleared each pass | `mesh/rounded.rs` `spheres` | `sphere_sphere` | [mesh-direct-rounded](tests/mesh_direct_rounded.rs), [bullet-pairs](tests/bullet_pairs.rs) |
| sphere-box | convex-convex: cbtGjkPairDetector, cbtGjkEpa2 | `separated.rs` `detect_pair` | `Cuboid::contact_sphere` | [mesh-direct-rounded](tests/mesh_direct_rounded.rs), [bullet-pairs](tests/bullet_pairs.rs) |
| sphere-capsule, capsule-capsule | convex-convex, `capsuleCapsuleDistance` branch | `mesh/rounded.rs` `capsules` | `Capsule::contact_sphere`, `capsule_pair.rs` | [mesh-direct-rounded](tests/mesh_direct_rounded.rs), [bullet-pairs](tests/bullet_pairs.rs) |
| sphere-cylinder | convex-convex (GJK, EPA) | `separated.rs` `detect_pair` | `Cylinder::contact_sphere` | [mesh-direct-rounded](tests/mesh_direct_rounded.rs), [bullet-pairs](tests/bullet_pairs.rs) |
| box-box | cbtBoxBoxCollisionAlgorithm (cbtBoxBoxDetector, up to 4 points per pass) | `box_detector.rs` | `convex/box_pair.rs` | [mesh-mixed-direct](tests/mesh_mixed_direct.rs) (two boxes), [bullet-pairs](tests/bullet_pairs.rs) |
| capsule-box | Chrono cbtCapsuleBoxCollisionAlgorithm, capsule first in both orders | `mesh/capsule_box.rs` | `capsule_box.rs` | [mesh-direct-rounded](tests/mesh_direct_rounded.rs), [bullet-pairs](tests/bullet_pairs.rs) |
| cylinder-box | convex-convex (GJK, EPA), one point per pass | `separated.rs` `detect_pair` | `Cylinder::cuboid_manifold`, one point per rim corner | [cylinder-floor](tests/cylinder_floor.rs), [wheel-patch](tests/wheel_patch.rs), [mesh-mixed-direct](tests/mesh_mixed_direct.rs), [bullet-pairs](tests/bullet_pairs.rs) |
| cylinder-cylinder, cylinder-capsule | convex-convex (GJK, EPA) | `separated.rs` `detect_pair` | `Cylinder::cylinder_manifold`, `Cylinder::capsule_manifold` | [mesh-mixed-direct](tests/mesh_mixed_direct.rs) (two cylinders), [mesh-direct-rounded](tests/mesh_direct_rounded.rs) (capsule), [bullet-pairs](tests/bullet_pairs.rs) |
| mesh-primitive | compound of ChTriangle shapes, convex-convex per triangle, manifold cleared each pass | `mesh/scalar_query.rs` | `mesh/sphere.rs`, `cuboid.rs`, `capsule.rs`, `cylinder.rs` patches | [mesh-box](tests/mesh_box_envelope.rs), [mesh-cylinder](tests/mesh_cylinder_envelope.rs) |
| mesh-mesh | cbtChTriangleShapeCollisionAlgorithm per triangle pair | `mesh/mesh_pair.rs` | `mesh/mesh_pair.rs` | [mesh-impact](tests/mesh_impact.rs) |
| ellipsoid, rounded box, rounded cylinder, barrel, cone, hull, point, segment, 2D path, compound of several shapes | the algorithms above by child shape type | not a `physics::System` body shape; the geometry queries exist in `geometry` (`hull.rs`, `rounded.rs`, `quadric.rs`) | the same | none |

The collision uses each body quaternion as ChBody stores it, like ChCollisionModelBullet::SyncPosition, which
builds the Bullet basis from the stored ChFrame rotation: as set, and after a coupled NSC step the product
q_old * rel_q of ChBody::IntStateIncrement without a normalization. On the flat side of a cylinder one unit in the
last place of a component moves the GJK witness by millimetres. A body with a reference offset, or with a quaternion
farther than 1e-12 from a unit one, collides at the normalized frame.

## Mesh-pair reference check

The [loaded three-body stack](tests/mesh_balance.rs) compares
16 steps in each of six body orders. It includes two active interfaces,
changing off-center forces and a compound middle body. Peak Wasm force
and torque errors were below 3.2 × 10⁻¹³ N and 9.2 × 10⁻¹⁴ N m.
A 24-step diagnostic exposed a limitation. BB sometimes exhausts 300
iterations before reaching its residual tolerance. Angular velocity
began to differ at step 21, by up to 9.68 × 10⁻⁶ rad/s, and the contact
couple differed by 0.02084 N m at step 22. Ordinary discrete stepping
shows the same sensitivity.

[Per-sweep diagnostics](tests/mesh-bb-history.csv) identify different
retained candidates at step 21. C++ retains sweep 153 with nominal mass
and sweep 9 if the middle mass is increased from 4 to the next larger
representable double. Rust retains sweep 9 in both cases. The respective
C++ relative residuals are 0.1699034013 and 0.1699034269. The [trajectory
checks](tests/mesh_balance.rs) keep the two outcomes distinct. With
budgets of 50 and 20 sweeps, the ports match the corresponding C++ runs
for 24 and 48 steps. Neither run satisfies the 10⁻¹¹ convergence target.


From the full checkout, build the runtime with `sh rust/package.sh --runtime`, then run `bash src/tests/rust/mesh-pair.sh dist-runtime` with Python 3, Node.js 20+, a C++17 compiler and Eigen 3 headers. Set `EIGEN_INCLUDE_DIR` if they are outside `/usr/include/eigen3`. These tools are only needed to compare with the original sources.

The reference extracts the connected triangle algorithm from Chrono's Bullet backend in double precision with a zero envelope. It checks both body orders, strict distance cutoffs, winding, edge ownership and shared features. Compare the reduced contacts per triangle pair, including distinct seam contacts. Track solver impulses and multi-step trajectories separately.

In 31,782 ordered placements, 39,490 candidates produced 34,874 retained contacts after 1,540 proximity merges and 3,076 slot replacements. The maximum depth difference was below 1.6 × 10⁻¹⁵ m. At a positive cache tolerance the reference includes the Bullet refresh. At zero tolerance it measures before refresh. When one sweep is zero, even floating-point roundoff in the transformed tangential displacement can make Bullet discard a valid contact during refresh. This happened to 4,547 contacts in 2,932 placements. The double-precision Rust query retains those contacts. Use positive sweep radii on both surfaces when comparing trajectories.

### Connectivity before collision

The [connected mesh replay](tests/mesh-connected.csv) covers ten meshes and
compares the edge map, boundary neighbors, normals, welding, vertex offsets
and signed mass properties where defined. For an edge with more than two
faces, the C++ wing routine keeps the first two entries. Inspect the separate
edge-manifold flag before relying on this representation.

On the asymmetric octahedron in case 7, six offset coordinates at two
vertices differ from the C++ QR result by up to 8.64e−4. Those vertices have
inconsistent plane offsets. Both ports require a normal-equation residual
below 1e−11 and a least-squares fit at least as good as the reference.
The other compared components agree within 1e−13.

### Response of an isolated pair

The [response comparison](tests/mesh-response.csv) schedules the original
`ChSystemNSC` at the analytic arrival time, then takes discrete steps of
1/1024 s. Each Rust build predicts the arrival and splits the step with
`step_mesh_pair`. In 28 cases covering both insertion orders, 20 impacts
produced one loaded step each. The eight misses or endpoint touches had
zero impulse during the tested interval. The largest absolute difference
among the compared pose, velocity and impulse components was below 7e-15.
The C++ reference checks the response on this schedule. It does not provide
a continuous collision solver. See [scene limits](README.md#stepping-an-isolated-mesh-pair).

### Secondary impacts

The [three-mesh replay](tests/mesh-group.csv) checks a ricochet between
plates, a momentum transfer chain, simultaneous hits and a collision mask
that excludes the nearest plate. All six insertion orders give 24 scenes
and 48 impulse records. Both targets matched the original NSC trajectories
and impulses at the sampled times. The C++ reference uses an analytic
first split at 1/16 s and discrete steps of 1/2048 s. Later contacts are
sampled within the surface travel limit. Other step schedules can change
the result. The tests also reject a step on the second bounce and compare
a retry to an uninterrupted simulation.

### Rigid mesh slide and release

Run `bash src/tests/rust/mesh-slide-release.sh BUILD OUT` against a shared
Chrono_core build with float Bullet. A tip displaced from the center of a
3 kg triangle slides on a fixed triangle with no gravity. At step five
replace the vertical speed with 1 m/s. The sixteen runs vary body order,
both sweep radii together (1/64 or 1/32 m), step size (1/512 or 1/1024 s)
and law (default Hertz or NSC with Barzilai–Borwein and friction 0.25).
The Rust replays use scalar mesh contact.

Compare contact counts exactly, including contacts with zero force during
release. Compare positions, orientations, velocities, spins and linear
impulses to 1e−12 and forces and moments on both bodies to 1e−10 in SI
units. The C++ report uses each updated center of mass. The tests query
`contact_load_at` at that position. The offset tip and tangential speed
make the starting and ending moments measurably different.

### Moving meshes at a shared edge

`bash src/tests/rust/mesh-free-slide.sh BUILD OUT` creates both
[the crossing](tests/mesh-free-slide.csv) and a supplemental
[exact seam start](tests/mesh-free-seam.csv). Both triangles on both
bodies are mobile. The same Rust and JS tests run both orders with
Hertz and coupled NSC. Across 256 steps they compare 162 contacts,
witnesses, normals, impulses, loads and post-step state. At the seam
both adjacent faces initially report the same witness. For this
geometry the starting Hertz force doubles from about 5.492 to 10.984 N.
The second step has one contact. The bodies then separate. This checks
discrete steps, with no continuous collision detection.

### Impact at a shared vertex

The spinning tests place a two-face tip at the vertex of a three-face
fan. Both meshes move. `mesh-vertex-spin.sh` uses Bullet and the Chrono
contact callback, testing both insertion orders with Hertz and NSC.
The concave fan initially produces three distinct witnesses, then two,
then one. The flat fan initially reports the same witness three times.
Across 256 steps the tests compare all 260 witnesses, including geometry,
force, direct couple, net load and motion through separation.

The generator option `--resistance` adds two NSC traces over 128 more
steps. Both bodies use rolling and spinning lengths of 1/32 and 1/64 m.
Of the 168 contacts, 90 carry both rolling and spinning couples. The
C++ body getter reports force moments about the updated mass center.
The generator adds the signed couples from `ReportAllContacts` once.
Rust and Wasm already include them in the total. For angular impulse
use the starting center. The largest observed Wasm component difference
from C++ in the new traces was below 1.2e-15.

The high-speed regression in `triangle_sweep.rs` has clear endpoints
and first touches at 15/32 of the step. The generator uses Chrono point
and line distance routines, minimizes separation and bisects in time.
It provides an independent geometric reference. The query neither
rotates the triangles nor applies contact response.

### Self-contact within one surface

The same `mesh-pair.sh` command compares `world.meshSelfContacts` with the
original connected triangle narrow phase using a single collision model
for both faces. Chrono rejects all 128 pairs sharing a vertex. Moving that
corner off the first triangle and assigning it a separate vertex produces
128 contacts. The largest absolute component difference in depth,
witnesses or normals is below 1.4e−17. This comparison uses positive
sweeps and zero envelope.

Rust's `CollisionMesh::self_contacts` operates on the welded mesh. Raw C++
triangle data can keep identical positions under separate vertex IDs.
The native and Wasm tests in `mesh_self_contact.rs` and
`mesh_self_contact.mjs` check the welded convention, seam ownership and
3,000 contacts on 6,000 faces. This is a local geometric query. Deformable
self-contact forces and time integration remain outside this comparison.

### Triangle contact loads

The standalone shell accepts prescribed forces and interpolates contact
velocity using the current triangle. Rust and Wasm check 36 projections
on a tilted face against the original `ChContactTriangleXYZ` methods
`ComputeUVfromP`, `ContactForceLoadResidual_F` and `GetContactPointSpeed`.
The reference extracts those methods from `ChContactSurfaceMesh.cpp`
and links Chrono_core for the plane projection. Simple node storage
and a unit-mass Euler update isolate the transfer from FEA integration.
The tests compare nodal forces within 1e−12 N and updated velocities
within 1e−12 m/s. Rust rejects triangles with cross-product length
below 1e−10 instead of using the projection routine's sentinel weights.

```sh
bash src/tests/rust/shell-contact.sh build out/shell-contact
cmp rust/tests/shell-contact.csv out/shell-contact/shell-contact.csv
cargo test --locked --test shell_contact
node rust/tests/shell_contact.mjs dist-runtime/chrono_rs.wasm
```

The Wasm test also feeds equal and opposite forces from a self-contact
pair to two free triangles and checks linear momentum. The automatic
response is checked separately below.

### Automatic shell self-contact

`shell::Mesh::step_with_self_contact` and `shell.stepWithSelfContact`
apply smooth forces at both swept witnesses, using projected velocities
and preserving the identity of distinct coincident nodes. The contact
mass is 1 kg on each side as in `ChContactTriangleXYZ::GetContactableMass`.
The shell integrator uses the actual lumped masses.

The C++ force comparison covers 24 combinations of Hooke, Hertz,
Plain Coulomb and Flores, direct and material-based coefficients, and
three prescribed relative velocities. Both runtimes recover the force
from the lower panel's momentum change within 1e−9 N. The C++ fixture
uses the original material and force laws with prescribed witnesses.

The trajectory fixtures use Chrono at `67cb0b6` with FEA enabled.
Two disconnected BST triangles separate under Hooke contact in zero
gravity with a lumped mass solver and semi-implicit Euler. The upper
panel starts at rest or moves at (0.25, 0, −0.125) m/s. Each CSV row
contains the zero-based step, contact count and all six nodes' world
positions and velocities (x, y, z in m and m/s) after a 1/1024 s step.

Both native Rust and Wasm match ChSystemSMC contact counts at every
step of both 256-step runs (93 active steps from rest, 108 with sliding).
Maximum absolute component differences were below 3.13e−10 m and
5.62e−9 m/s. Tests require 1e−9 m and 1e−8 m/s and track linear momentum
within 1e−12 kg·m/s.

The folded strip fixture at `dbd0f45` connects four triangles across
three hinges. Only the end faces can contact. With the Chrono bending
model the same tolerances apply to all 256 steps, including 176 with
contact. The default exact gradient uses current edge projections and
individual face heights. Chrono uses reference projections and assumes
equal heights when distributing the hinge moment. On this strip the
maximum position component difference from C++ falls from 1.44e−5 m
to below 1.81e−10 m with Chrono bending. The fixtures do not exercise
persistent friction history or implicit contact Jacobians.

The parallel sliding panels at `a105cfb` exercise three simultaneous
contacts between the same two faces with direct Hooke coefficients
kn=128, kt=4096, gn=2 and gt=1. Each initial force on the upper panel
is (−1.125, 0, 4.125) N. The read-only contact report can be replayed
as opposing loads at both witnesses. ChSystemSMC reports three contacts
for steps 0–79 and zero for steps 80–255. The largest observed component
differences were below 1.534e−9 m and 9.76e−9 m/s. This fixture allows
2e−9 m and 1e−8 m/s, with exact counts at every step.

### Separate deformable meshes

The pair fixture uses two ChMesh objects at `869e442`, each with its
own ChContactSurfaceMesh. Self-collision is disabled on each side.
The parallel panels use separate sweep radii of 1/64 m and 3/64 m.
Local triangle 0 on A contacts local triangle 0 on B at three points
for 80 steps, followed by 176 steps without contact. The largest
observed component differences were below 2.012e−9 m and 1.132e−8 m/s.
After measuring this case, the paired tests set limits of 3e−9 m and
1.5e−8 m/s. They check exact contact counts and equal and opposite
momentum transfers within 1e−12 kg·m/s on every step. The ordinary pair step
excludes self-contact.

The distinct-material fixture at `2913dbb` keeps the same geometry and
changes the second surface to kn=256, kt=2048, gn=6, gt=3, friction
0.125 and restitution 0.25. Direct Hooke contact averages the four
coefficients and limits friction to 0.125 times the normal load.
Each contact initially applies (−0.78125, 0, 6.25) N to the upper
triangle. All three contacts persist for 67 steps. Tests use the same
limits as the shared-material case and check reversed surface order.
This direct-coefficient fixture does not exercise restitution-dependent
damping.

### Scalar shell contacts

The self-contact and pair trajectories above also run with scalar
geometry enabled on every participating shell. The four self-contact
cases and two shell pairs cover 1,536 steps and 1,058 contact points.
Native Rust and WebAssembly compare every contact count and each
node position and velocity with the C++ traces. Scalar state tolerances
are 1e-11 per component in Rust and 1e-13 in Wasm. The two rounded contact points and signed depth
are checked for consistency within 3e-9 m.

The triangle algorithm preserves face order for self-contact and mesh
input order for shell pairs. Reversing the calculation before rounding
changed velocities by up to 1.09e-8 m/s in these traces. Separate tests
cover mixed precision groups, collision masks and changes to individual
shell settings. Default double-precision trajectories retain their
original tolerances.

### Combined shell contacts

The combined case at `d113319` places two triangles on mesh A and one
on mesh B. A stationary tip on A and a sliding tip on B both press on
the same base triangle on A. The initial normal loads are 4 N and
4.125 N. Both contacts persist for 66 steps. One remains for six more
steps, then the meshes separate. The trace records all nine nodes for
256 steps. The tests require exact counts and component errors within
3e−9 m and 1.5e−8 m/s. The self-contact flags control each surface independently.
The scalar replay checks every position and velocity component within
1e-13 and verifies the impulse on each of the three triangles separately.

### Groups of deformable meshes

The group fixture at `e66efb3` assigns the three triangles above to
separate ChMesh instances. The moving tip uses the alternate material
from the distinct-material case. The base initially receives a combined
force of (0.78125, 0, −10.25) N. Two contacts persist for 60 steps,
then one for six more. Tests compare all nine nodes over 256 steps in
both mesh orders with tolerances of 3e−9 m and 1.5e−8 m/s. They also
check momentum conservation and rollback on a massless node in the
final mesh. The implementation allows 256 shells. The C++ trajectory
comparison covers three.

The C++ group probe at `fee65bb` also calls `ReportAllContacts`.
It writes one row per contact with the zero-based step, ordered mesh
IDs, both world witness points, the world force on the higher
numbered mesh, the A-to-B normal, signed separation and effective
radius. Tests require unit normals, component errors within 1e−7 for
the normals, signed distance errors within 5e−8 m and exact agreement
on the 0.1 m geometric radius. The 126 records compare against pre-step Rust and Wasm
queries with component tolerances of 5e−8 m and 2e−6 N. The simulation
tests check the impulse on each mesh independently for both mesh orders
and with a one-sided collision mask.

### Scalar contact order in groups of three shells

Run `bash src/tests/rust/shell-self-contact.sh BUILD OUT --group-reverse`
with the FEA-enabled C++ sources at `b47091e`. Compare `OUT/cpp.csv` and
`OUT/forces.csv` with `rust/tests/shell-group-reverse.csv` and
`rust/tests/shell-group-reverse-forces.csv`. Repeat with
`--filtered-reverse` for `rust/tests/shell-filtered-reverse.csv`.
The generator reverses insertion into the system while preserving
the original node columns and mesh IDs in the reports.

Both orders produce 126 contacts without filtering and 61 with the
one-sided mask. In the unfiltered C++ traces, reversing insertion changes
individual velocity components by up to 1.42e-8 m/s and force components
by up to 2.43e-7 N. Each scalar replay uses the trace for its own order.
Compare both witnesses, the force on the higher numbered original mesh,
normal, depth and effective radius before stepping. After stepping check
the impulse on each shell and the positions and velocities of all nine
nodes for 256 steps.

### Rigid sphere on a swept shell

To replay against the C++ sources from `6854c74`, run
`bash src/tests/rust/shell-sphere.sh BUILD OUT` using an FEA-enabled build.
Compare `OUT/cpp.csv` with `rust/tests/shell-sphere.csv`. The sphere slides
across a free BST triangle and spins up under friction. The native and Wasm
tests replay 256 steps of 1/1024 s, checking one contact for the first 168
steps and none for the remaining 88. Absolute tolerances per component are
1e-8 m for positions, 1e-7 m/s for velocities and 1e-7 rad/s for sphere spin.
This covers a direct Hooke law and one face.

For the two-face case, append `--seam` to the generator command and compare
with `rust/tests/shell-seam.csv`. Both faces report a contact at the same
initial witness. Steps 0–114 have two contacts, step 115 retains only face 1,
and steps 116–255 have none. The 231 contacts include 16 with zero force.
The last seven fields record each face's force on the sphere in world
coordinates and a bit mask of contacting faces. Tests use the same position
and velocity tolerances, 2e-7 rad/s for spin and 1e-5 N per force component.

### Simultaneous sphere and shell self-contact

Run `bash src/tests/rust/shell-sphere.sh BUILD OUT --self` with an FEA-enabled
build of the C++ sources at `02db506` and compare `OUT/cpp.csv` with
`rust/tests/shell-mixed.csv`. A second triangle presses against the base
away from the sliding sphere. Both contacts act for steps 0–65. Only the
sphere touches for steps 66–165. The last 90 steps have no contact.
The last seven fields report forces on the sphere and the second triangle,
then a mask with bit 0 for the sphere and bit 1 for self-contact.

Native and Wasm tests compare all six nodes, sphere motion and both forces
after each step. Absolute component tolerances are 1e-8 m, 1e-7 m/s,
1e-7 rad/s and 1e-5 N. This tests a single shell with disconnected triangles
under smooth Hooke contact.

### Multiple shells sharing one rigid sphere

Run `bash src/tests/rust/shell-sphere.sh BUILD OUT --group` with an FEA-enabled
build of the C++ sources at `59fc34b`. Compare `OUT/cpp.csv` with
`rust/tests/shell-sphere-group.csv`. Two independent triangles at z = 0 and
z = 0.5 m contact the same sliding sphere throughout 256 steps. The final
seven columns give each panel's force on the sphere and the contact mask
(lower bit 0, upper bit 1). Both tangential forces initially point along
negative x and their torques cancel. The 512 contacts test smooth Hooke
contact with one sphere. Native and Wasm replays check positions within
1e-8 m, velocities within 1e-7 m/s and spin within 1e-7 rad/s per component.
The lower force tolerance is 1e-5 N. The upper tolerance is 1.5e-5 N.
At steps 209 and 215 Bullet's reported depth differs from the analytical
plane distance computed from the C++ pre-step state by 8.85e-8 and 1.03e-7 m.
At 128 N/m this accounts for 1.13e-5 and 1.32e-5 N of the observed force
differences of 1.18e-5 and 1.36e-5 N.

The group tests also split the disconnected tip in `shell-mixed.csv` into a
second mesh and check all 232 contacts against the original trajectory.
The sphere-only group API ignores rigid meshes for shell contact.

### Scalar sphere contact on deforming triangles

The single-face, shared-edge, mixed and opposing-panel trajectories
above also run with scalar world geometry on native Rust and Wasm.
The mixed case enables scalar contact on the shell itself or on both
shells when the moving tip and base have separate meshes. The combined
rigid mesh and sphere fixture below exercises both rigid shapes in
the same step. Default analytical comparisons retain their tolerances.

The scalar tests compare state and recorded force components to C++
within 1e-11. Check the signed gap reconstructed from the rounded
witnesses within 5e-9 m for the single-shell sphere trajectories.
The sphere's orientation matters when Bullet transforms a contact
point into local coordinates and back. Discarding the rotation of a
centered sphere changed the mixed trajectory's normal force by up to
1.08e-5 N. Keeping it reduced that difference below 6e-14 N.

### Rigid triangle mesh against a deformable shell

Run `bash src/tests/rust/shell-rigid-mesh.sh BUILD OUT` with an FEA-enabled
build of the C++ sources at `84eddc7`. Compare `OUT/cpp.csv` with
`rust/tests/shell-rigid-mesh.csv`. A rigid triangle slides and rotates
against a free BST triangle. Each has a sweep radius of 1/32 m. The
first 130 steps have one contact each and the final 126 have none.
The initial force on the body is (−1.125, 0, 4.125) N. Its offset from
the centre of mass generates torque (0.515625, −0.19921875, 0.140625) N·m.

Native and Wasm tests check all three nodes and the moving body at
1/1024 s intervals. Component tolerances are 1e-8 m for position, 1e-7 m/s
for velocity, 2e-7 rad/s for spin, 1e-8 for quaternion components and
1e-5 N for force. The comparison covers smooth Hooke contact on one shell.

### Two rigid mesh tips on a bending shell

Run `bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT --mesh` using
the FEA-enabled sources at `98c17c1`. Compare `OUT/cpp.csv` with
`rust/tests/shell-mesh-seam.csv`. The 52 columns follow the two-face
panel layout. Two disconnected triangles on one body have tips at
(0.25, −0.25, −0.25) and (−0.25, 0.25, −0.25) m in body coordinates.
The body starts at (0, 0, 9/32) m with velocity (0.25, 0, −0.125) m/s.
Each tip initially receives (−1.125, 0, 4.125) N.

Over 256 steps of 1/1024 s, face 012 unloads at step 115 and separates
at 123. Face 023 unloads at 101 and separates at 109. Of 232 contacts,
216 carry force. Replay with both orders of the rigid triangles to
check that changing rigid indices preserves shell IDs and loads.

Scalar mode computes each pair with the rigid triangle first and
reconstructs the rigid witness from the shell point and signed gap.
The order affects rounding and therefore the torque. These comparisons
cover two separated tips on a bending panel. The tips stay on their
respective faces throughout contact.

Both targets replay this fixture and the single-tip trajectory in
default and scalar modes. For the two-tip scene, the default path
differs from Bullet by up to 8.59e-6 N in force and 8.18e-8 m in
rigid contact position. Scalar mode matches every recorded rigid
contact point exactly. Both scalar trajectories use a 1e-11 absolute
component tolerance against the CSV data. The signed gap reconstructed
from independently rounded witnesses uses a 3e-9 m tolerance.

### Combined sphere and rigid mesh contact

Run `bash src/tests/rust/shell-rigid-mesh.sh BUILD OUT --sphere` against
the FEA-enabled C++ tree at `6a6852e`. Compare `OUT/cpp.csv` with
`rust/tests/shell-rigid-combined.csv`. The first 36 fields follow the
rigid mesh fixture. The next 16 record sphere position, velocity, world
spin, quaternion and force. The last field marks the rigid triangle in
bit 0 and sphere in bit 1. Steps 0–126 have both contacts, 127–162 only
the sphere, and 163–255 neither. Each initial load on the rigid bodies
is (−1.125, 0, 4.125) N.

The single-shell and group tests replay the same 290 contacts. They use
the rigid triangle tolerances above with a quaternion component tolerance
of 2e-8 for this scene. A separate Rust test checks the impulse on every
triangle when self-contact, a second shell and both rigid shapes load the
same base. The two rigid bodies stay apart in the C++ fixture. Coupling
shells to other rigid shapes and non-smooth contact remains open.

### Capsule against a deformable shell

Run `bash src/tests/rust/shell-rigid-mesh.sh BUILD OUT --capsule` with an
FEA-enabled build of the C++ sources at `32f4b18`. Compare `OUT/cpp.csv`
with `rust/tests/shell-capsule.csv`. The 36 fields follow the rigid triangle
fixture above. A sliding capsule of radius 0.125 m and cylindrical length
0.25 m starts upright over a swept BST triangle. Contact lasts for steps
0–166. The remaining 89 steps have no contact. The initial force on the
capsule is (−1.125, 0, 4.125) N and the torque is (0, 0.28125, 0) N·m.

Rust and Wasm check each component within 1e-8 m for position, 1e-7 m/s
for velocity, 2e-7 rad/s for spin, 2e-8 for quaternion components and
1e-5 N for force. The largest measured force difference was 5.46e-6 N.
The tilted test checks geometry separately.

### Upright capsule crossing a flexible seam

Run `bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT --capsule` with
the FEA-enabled C++ sources at `e040e05`. Compare `OUT/cpp.csv` with
`rust/tests/shell-capsule-seam.csv`. The 52 columns use the same layout
as the two-face cylinder test. A 1 kg capsule starts at (−1/64, 0, 1/4) m
and moves at (1/4, 0, −1/8) m/s. Its lower cap initially presses on
the diagonal edge of face 012 and the interior of face 023.

The center crosses the original diagonal in plan view at the end of
step 81. Both faces carry load through step 107. Steps 108–115 still
have two geometric contacts each, with zero force. From step 116 through
255 both contacts are absent. Native Rust and Wasm use scalar mode and
compare each of the 232 capsule witnesses and forces, the four moving
nodes and the capsule state. Check linear and angular impulse about
the pre-step center and total momentum including the panel. This covers
smooth Hooke contact on a bending panel with a shared diagonal.

### Horizontal capsule sliding on a shell

Run `bash src/tests/rust/shell-rigid-mesh.sh BUILD OUT --horizontal`
against the FEA-enabled C++ tree at `382772e`. Compare `OUT/cpp.csv` with
`rust/tests/shell-horizontal.csv`. The capsule starts along world Y with
its centre at z = 0.125 m. The last three fields record the pre-step
contact point on the capsule, or zeros when separated.

The default analytical path matches the count but picks an endpoint
on step 1 when Chrono still uses the middle. With scalar mode, the
contact moves toward negative Y at step 40, back near the middle at
41 and toward positive Y at 56. Of 168 contact steps, the final eight
carry zero force. Steps 168–255 have no contact. Native and Wasm tests
use a 1e-10 absolute tolerance for each replayed component. Independently
rounded scalar witnesses and reported depth agree on the projected gap
within 7e-9 m. Processing the rigid primitive first reproduces Chrono's
contact points more closely than the original shell-first implementation.

### Tilted box on a deformable shell

Run `bash src/tests/rust/shell-rigid-mesh.sh BUILD OUT --box` against the
FEA-enabled sources at `f0b99b0`. Compare `OUT/cpp.csv` with
`rust/tests/shell-box.csv`. The 39 fields follow the horizontal capsule
layout. A 0.25 m cube slides on one corner with a 1/128 m rounding margin.
The first 153 steps have one contact each. The final eight contacts are
unloaded. Steps 153–255 have no contact.

Bullet processes the rigid box first in this fixture. Tests check the
pre-step box contact point, forces and post-step motion with absolute
component tolerances of 1e-10. Separate tests exercise sharp corners,
face IDs and collision masks.

### Flat and tilted boxes across a bending shell seam

Run `bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT --box` with
the FEA-enabled C++ sources at `fb2240c`. Compare `OUT/cpp.csv` with
`rust/tests/shell-box-flat-seam.csv`. Repeat with `--box-tilted` for
`rust/tests/shell-box-tilted-seam.csv`. Both use the two-face panel's
52-column layout and a 1 kg cube with 0.25 m sides and a 1/128 m margin.
The initial velocity is (0.25, 0, −0.125) m/s. Each trace spans 256 steps
of 1/1024 s.

- The flat cube starts at (0, 0, 1/8) m. The contact on face 012 moves
  from near the positive X, negative Y corner at step 17 to near the
  negative X, negative Y corner at step 21 in box coordinates. Both
  faces carry load through step 108 and remain in contact through
  step 116, giving 234 contacts.
- The tilted cube starts at (9/128, 0, 13/64) m with normalized
  quaternion (2, 1, 1, 0) in wxyz order. Face 012 unloads at step 95
  and separates at 103. Face 023 unloads at 100 and separates at 108,
  giving 211 contacts.

Compare each box witness and force before integration, then the four
nodes and rigid motion after integration. Sum the moments about the
pre-step box center to check angular impulse. These tests cover rounded
corners with smooth Hooke contact.

### Tilted cylinder on a deformable shell

Run `bash src/tests/rust/shell-rigid-mesh.sh BUILD OUT --cylinder` against
the FEA-enabled sources at `7b5470d`. Compare `OUT/cpp.csv` with
`rust/tests/shell-cylinder.csv`. The cylinder has radius 0.125 m, full
height 0.25 m, rim rounding 1/128 m and initial axis (0.8, 0, 0.6).
The lower rim slides on the panel. Steps 0–153 transmit force, steps
154–161 retain a contact at zero force and steps 162–255 are separated.

The 39 fields use the same layout and 1e-10 component tolerance as the
box replay. Bullet approximates the rim with a chord, so the initial
contact point lies about 0.154 mm inside the analytical rounded surface.
The generator checks the initial Hooke force using the reported gap and
normal. Native and Wasm tests check the reported cylinder point, force,
motion and impulse balance.

### Cylinder cap and side contact on a deformable shell

Run the same script with `--cylinder-cap` and `--cylinder-side` against
the FEA-enabled sources at `2731f5a`. Compare each output with the matching
`rust/tests/shell-cylinder-{cap,side}.csv`. Both cylinders start 0.125 m
above the panel. The upright cylinder starts along Z and the horizontal
one along X. Each replay has 160 loaded steps, eight contacts at zero
force and 88 steps after separation.

Classify the contact point in the cylinder frame **before** stepping.
The core radius and half-height are both 15/128 m. The upright case
stays on the lower cap. The horizontal case has 153 side contacts and
15 points beyond both core dimensions on the rounded rim. The first
switch occurs at step 12 and reverses at step 13. Comparing the world
point at every step catches changes in torque even at similar depths.

The sharp cylinder has a separate geometric test at 33 orientations
from vertical to horizontal.

### Tipping cylinder and two-face support

Use the FEA-enabled sources at `94a282b` for both commands below. Compare
each generated `OUT/cpp.csv` with the corresponding 256-step fixture.

* `bash src/tests/rust/shell-rigid-mesh.sh BUILD OUT --cylinder-tip`
  generates `rust/tests/shell-cylinder-tip.csv`. The upright cylinder
  starts with angular velocity (0, 1, 0) rad/s. Its point of contact
  reaches the rim at steps 4–133, crosses the cap and touches the
  opposite rim at steps 156–159. Steps 154–161 have zero force. The
  generator checks the initial Hooke load using the velocity at the
  contact point, including rotation.
* `bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT` generates
  `rust/tests/shell-cylinder-pair.csv`. The horizontal cylinder rests
  across the diagonal of a square panel. The two BST triangles share
  nodes 0 and 2 and use Chrono bending. Both faces touch at steps 0–115.
  Face 1 unloads at step 108 and face 0 at step 109. Only face 0 still
  touches at step 116. The cylinder separates at step 117.

The 52 fields in each two-face row start with the step, contact count,
four node positions and velocities, then cylinder position, velocity,
world angular velocity and quaternion (w, x, y, z). The next field is a
bit mask of faces in contact. Each face then has its own force and
cylinder point in world coordinates. A set bit with zero force denotes
an unloaded contact. Native and Wasm tests compare each face separately
and sum the moments about the pre-step center to check angular impulse.

### Two cylinders on one flexible seam

Generate `rust/tests/shell-cylinder-two.csv` with
`bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT --two` using the
FEA-enabled sources at `71fb3fb`. Compare `OUT/cpp.csv` with the fixture.
The 78 fields retain the step, count and four nodes above and repeat the
26 fields for each cylinder in body order. The centers start at
(−0.25, −0.25, 0.125) m and (0.25, 0.25, 0.125) m. Their initial X
velocities are +0.25 and −0.25 m/s respectively.

Steps 0–112 have four contacts. At step 113 only face 0 touches body 0
and only face 1 touches body 1. Neither touches the shell after that.
The 454 contacts include 32 at zero force. Check the impulses on each
cylinder separately and the combined momentum of both cylinders and the
panel. This case uses a direct Hooke law. The cylinders stay clear of one
another in this case.

### Cylinder impact while loading a flexible seam

Run `bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT --impact`
against the FEA-enabled sources at `95eb51e`. Compare `OUT/cpp.csv` with
`rust/tests/shell-cylinder-impact.csv`. The horizontal cylinders start
at (−17/128, −14/128, 1/8) and (17/128, 14/128, 1/8) m. Their velocities
are (1/4, 0, −1/8) and (−1/4, 0, −1/8) m/s. Both rims have a 1/128 m
rounding margin. The first 78 fields use the two-cylinder format above.
The next field counts rigid contact points. Each cylinder then contributes
three force and three torque components from the rigid collision alone.
Torques use the pre-step centers of mass.

Native Rust and Wasm use scalar mode and direct Hooke contact. The
256 steps include 454 shell contacts and 268 rigid contacts. The rigid
pair has one to four penetrating points on steps 38–139. The last eight
steps of contact carry zero rigid load. The tests combine rigid and shell
loads to check each cylinder's linear and angular impulse and compare
the entire trajectory with C++. Both targets restore the rigid world
at step 80 while retaining the current panel state.

### Box impact while loading a flexible seam

Run `bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT --box-impact`
with the FEA-enabled sources at `032147c`. Compare `OUT/cpp.csv` with
`rust/tests/shell-box-impact.csv`. The two 0.25 m cubes start flat, with
the same centers, velocities, masses, margins and diagonal inertia as
the cylinders above. The trace uses the same 91 fields.

The panel receives four contacts through step 112 and three at step
113. Both cubes clear the panel at step 114. Their mutual collision
continues, with four contact points on steps 38–124 and two at step
125. Rigid contact forces fall to zero at step 118. Native Rust and
Wasm replay all 455 shell and 350 rigid contacts, checking the four
node trajectories, both rigid states, the shell witnesses and forces,
and the net rigid forces and torques. At step 80 both targets restore
the rigid checkpoint with four active points. The Wasm test compares
the contact list before reset and after restore.

### Mesh-to-mesh impact on a flexible panel

Run `bash src/tests/rust/shell-cylinder-pair.sh BUILD OUT --mesh-impact`
against the FEA-enabled sources at `bed23f3`. Compare `OUT/cpp.csv` with
`rust/tests/shell-mesh-impact.csv` using the same 91 fields as the box
impact. The two rigid bodies start at (±5/128, 0, 9/32) m with the same
velocities as the boxes. Each carries two disconnected triangles with
a 1/32 m sweep radius. One tip loads the panel while the other triangle
faces the approaching body.

The C++ run records 304 panel contacts. The left tip touches face 023
through step 142 and the right touches face 012 through step 160.
The rigid meshes touch at one point on steps 24–28, three on 29–118,
two on 119–121 and one on 122–130. Of these 290 contacts, the final
eight carry no force. Step 80 exercises a rigid checkpoint during
three-point impact while both panel faces still carry load.
Native Rust and Wasm in scalar mode reproduce the contact counts and
face masks exactly. The largest absolute difference across all sampled
state components was 1.52 × 10⁻¹³, within the 10⁻¹¹ tolerance.

### Shell collision families

The filtered group at `d018d8e` uses families 1, 2 and 3. Only the
stationary tip in family 2 excludes family 1. Its mask of 0xfffd
removes the stationary contact while the moving tip presses on the
base for 61 steps. The remaining 195 steps have no contacts. Compare
both mesh orders with the group tolerances. A separate combined-step
test changes family 15's mask between steps and checks the individual
panel impulses as self-contact gives way to cross-mesh contact.
Filters apply uniformly to the whole shell.

To regenerate, set `BUILD` to a shared Chrono_core build with FEA.

```sh
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/rest
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/slide --slide
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/fold --fold
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/multi --multi
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/pair --pair
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/materials --materials
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/combined --combined
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/group --group
bash src/tests/rust/shell-self-contact.sh "$BUILD" out/filtered --filtered
cp out/filtered/cpp.csv rust/tests/shell-filtered.csv
cp out/group/forces.csv rust/tests/shell-group-forces.csv
cp out/group/cpp.csv rust/tests/shell-group.csv
cp out/combined/cpp.csv rust/tests/shell-combined.csv
cp out/materials/cpp.csv rust/tests/shell-contact-materials.csv
cp out/pair/cpp.csv rust/tests/shell-contact-pair.csv
cp out/multi/cpp.csv rust/tests/shell-self-contact-multi.csv
cp out/fold/cpp.csv rust/tests/shell-self-contact-fold.csv
cp out/rest/cpp.csv rust/tests/shell-self-contact.csv
cp out/slide/cpp.csv rust/tests/shell-self-contact-slide.csv
bash src/tests/rust/smc.sh --shell-fixture > shell-smc.csv
cmp rust/tests/shell-smc.csv shell-smc.csv
cargo test --locked --test shell_self_contact --test shell_pair --test shell_combined --test shell_group
node rust/tests/shell_group.mjs dist-runtime/chrono_rs.wasm
node rust/tests/shell_combined.mjs dist-runtime/chrono_rs.wasm
node rust/tests/shell_pair.mjs dist-runtime/chrono_rs.wasm
node rust/tests/shell_self_contact.mjs dist-runtime/chrono_rs.wasm
```

### Continuous mesh-pair impacts

The scalar rigid path uses Bullet's rounded collision transforms with
double-precision mesh vertices. It builds the second witness first, then
reconstructs the first from the scalar normal and signed distance. A
four-slot manifold per triangle pair handles merging, replacement, refresh
and the strict reporting margin. The public witnesses follow the solver's
body order.

The full-system reference drops a moving triangle onto a fixed triangle
under gravity. Both meshes have a 1/32 m sweep radius and zero envelope.
The moving body starts with a horizontal velocity of 0.25 m/s. Each run
uses the coupled BB solver at 256 Hz for one second.

| Friction | First body added | Active steps | Contacts | Steps at 300 iterations |
|---|---|---:|---:|---:|
| 0 | Floor | 97 | 291 | 0 |
| 0 | Moving | 97 | 291 | 0 |
| 0.5 | Floor | 162 | 336 | 60 |
| 0.5 | Moving | 155 | 323 | 39 |

Across 1,024 uninterrupted steps, the two ports matched the C++ positions,
linear and angular velocities, ordered witness points, depths, normals and
active iteration counts exactly. Quaternion components differed by less
than 9e-16 after normalization. All four runs first touched on step 29.
With friction 0.5, one contact at step 69 has depth zero in floor-first
order and about −1.86e-9 m in moving-first order. Step 70 then has two
contacts and one respectively. Both orders occur in the regression suite.

The `--seam` variant drops the triangle across a square floor's diagonal.
Bullet dispatches the compound floor first in either body order. Its
two-leaf tree visits face 1 before face 0, so the first impact reports
moving vertices 1, 2, 0. Reordering these contacts changes the frictional
trajectory. Without friction each order produces 291 contacts over 97
active steps. At friction 0.5 each order produces 354 contacts over 163
active steps, including 49 solves at the iteration limit. A single contact
at step 30 has exactly zero gap. Both ports match C++ on all 1,290 ordered
contacts, 520 active iteration counts and 1,024 steps of position and
velocity. Quaternion components differ by less than 5e-16.

The `--square` variant splits the moving plate into two triangles as well.
The first impact reports moving vertices 3, 2, 0, 1. In the floor-first
run at friction 0.5, step 153 has no contacts but two child pairs still
overlap. Bullet removes the other two pairs by moving the last slot into
each vacancy. This changes the vertex order to 0, 1, 2, 3 on steps 154
and 155. After full separation at step 156, step 157 returns to the
initial order. The scalar solver keeps these slots per body pair across
accepted steps and checkpoints. Each dispatched triangle pair rebuilds its contact points.

| Friction | First body added | Active steps | Contacts | Steps at 300 iterations |
|---|---|---:|---:|---:|
| 0 | Floor | 97 | 388 | 0 |
| 0 | Moving | 97 | 388 | 0 |
| 0.5 | Floor | 165 | 440 | 37 |
| 0.5 | Moving | 152 | 422 | 38 |

Across these 1,024 steps both ports match all 1,638 ordered contacts,
511 active iteration counts, positions and velocities exactly. Quaternion
components differ from C++ by less than 1.2e-15. Restarting after step
153 yields byte-identical final checkpoints in both frictional runs.

The `--tilt` run starts the same plate rotated 0.08 radians around Y.
Two vertices hit on step 24. The coupled three-row solver updates rotation
through the local angular velocity and quaternion derivative even at zero
friction. This keeps the subsequent flight consistent with Chrono.

| Friction | First body added | Active steps | Contacts |
|---|---|---:|---:|
| 0 | Floor | 129 | 270 |
| 0 | Moving | 136 | 334 |
| 0.5 | Floor | 68 | 142 |
| 0.5 | Moving | 73 | 152 |

On step 198 in the frictionless moving-first run, the local tree test
skips both meshes' children while their world bounds still overlap.
Bullet refreshes four previous contacts. Recomputing the collision from
scratch gives different points. The two-face scalar path stores the local
witnesses and normal so a checkpoint before that step can reproduce the
same contact order and relative displacement. Both ports match C++ on
all 898 ordered contacts, 406 active iteration counts and 1,024 steps of
position, velocity and spin. The largest quaternion component difference
is below 3.5e-15. No tilted run reaches the solver iteration limit.

The `--fan` and `--offset-fan` runs drop a single triangle onto four
triangles sharing an interior vertex. The scalar path builds Bullet's
local bounding-volume tree in face insertion order. At each branch it
chooses the closer child using the sum of absolute coordinate differences
between box centers. Ties choose child 1. Traversal visits child 1 first
and checks each candidate in world space. The centered fan first reports
faces 3, 2, 1, 0. Moving the center 1/64 m along X and swapping the final
two faces changes that order to 1, 3, 2, 0.

| Floor | Friction | Active steps per order | Contacts per order | Steps at 300 iterations per order |
|---|---|---:|---:|---:|
| Centered | 0 | 163 | 395 | 2 |
| Centered | 0.5 | 163 | 399 | 54 |
| Offset | 0 | 156 | 414 | 2 |
| Offset | 0.5 | 158 | 407 | 63 |

Both ports reproduce 3,230 ordered contacts, 1,280 active iteration
counts and 2,048 steps of position, velocity and spin across the fans.
Quaternion components differ from C++ by less than 2.5e-15.
The replay compares the X axis of Chrono's contact plane, which normalizes
the collision normal again. On centered frictionless step 69, the coupled
solver takes 38 iterations. Matching that result requires the six-component
rigid-body dot product even when the friction coefficient is zero.

The `--crossing` variant starts the triangle at (0.5, 1, 0.125) m with
a horizontal speed of 1 m/s. In the frictionless run the triangle crosses
the fan. At step 64 two adjacent faces report the same seam witness.
At step 209 the triangle clears face 3. Bullet fills its vacant slot with
the last child, changing the order from 3, 2, 1, 0 to 0, 2, 1. Only faces
0 and 1 report contacts on this step. Restoring the checkpoint immediately
before this transition reproduces both witnesses and the final checkpoint
bytes in both insertion orders.

| Friction | Active steps per order | Contacts per order | Steps at 300 iterations per order |
|---|---:|---:|---:|
| 0 | 161 | 378 | 1 |
| 0.5 | 164 | 351 | 46 |

The two ports match C++ on 1,458 ordered contacts, 650 active iteration
counts and 1,024 steps of position, velocity and spin across the four
crossing runs. Quaternion components differ by less than 2.3e-15.

The `--plate-crossing` variant replaces the single triangle with a two-face
plate moving across the same four-face floor. The solver traverses both
trees in the first body's frame and checks the leaf bounds again in world
space. It records only overlapping face pairs, including pairs with no
reported points. Newly dispatched pairs take slots before the solver
removes separated pairs in the previous slot order.

| Friction | First body added | Active steps | Contacts | Steps at 300 iterations |
|---|---|---:|---:|---:|
| 0 | Floor | 161 | 516 | 2 |
| 0 | Plate | 159 | 561 | 0 |
| 0.5 | Floor | 160 | 452 | 28 |
| 0.5 | Plate | 159 | 442 | 29 |

In the frictionless runs, two pairs separate together on step 209.
Step 211 reports plate corners 0, 3, 2, 1 with the floor added first and
0, 3, 1, 2 with the plate added first. At friction 0.5 with the plate added
first, step 233 retains three pairs without a reported contact. The next
step adds three more. The replay checks all 1,971 ordered contacts, 639
active iteration counts and 1,024 steps of motion.

Four further crossings compare both body orders at friction coefficients
0 and 0.5. Each row covers four 256-step runs. The last column counts
solves that reach the iteration limit in C++ and both ports.

| Replay | Active steps | Ordered contacts | At limit |
| --- | ---: | ---: | ---: |
| `--double-fan` | 635 | 2,177 | 92 |
| `--tilted-fan` | 397 | 406 | 0 |
| `--edge-crossing` | 511 | 1,638 | 57 |
| `--edge-envelope` | 924 | 3,696 | 0 |

The first two split the moving plate into four triangles meeting at
its center. The level plate first touches at step 29. Tilting it by
0.12 radians about X followed by 0.08 about Y brings a corner into
contact at step 19. The narrow floor in the third replay places all
four initial contacts at crossings of outer edges. Scalar mode follows
Chrono’s dot-product calculation of the closest points on each line
and derives the normal from their difference. A change as small as
3.55 × 10⁻¹⁵ in a normal component altered the subsequent friction solve
and eventually changed contact counts in both body orders.

With a 1/128 m envelope on each mesh, the narrow floor first reports
four contacts at step 25 with a positive gap of 0.013851165771484375 m.
The first normal impulse occurs at step 28 without friction and step 27
with friction. Across the four runs, 256 reported gaps are positive,
3,424 are zero and 16 are slightly negative. The contact points remain
on the physical swept surfaces after removing the envelopes.

The same narrow strip also tests zero sweep radii. A bare surface has
zero sweep. A swept surface has radius 1/32 m. Only the envelope case
uses nonzero envelopes (1/128 m per body).

| Replay | Bare surface | First contact step | Active steps | Contacts | At limit |
| --- | --- | ---: | ---: | ---: | ---: |
| `--bare-floor` | Floor | 35 | 463 | 1,537 | 48 |
| `--bare-plate` | Plate | 35 | 563 | 1,771 | 60 |
| `--bare-envelope` | Both | 38 | 466 | 1,864 | 0 |
| `--bare-crossing` | Both | None | 0 | 0 | 0 |

With one swept surface the first gap is −0.0005538947880268097 m in
both configurations. Moving the sweep from one surface to the other
changes the contact height and thus the moment arm for friction.
With only envelopes the plate stays near Z = 0 without friction.
At friction 0.5 it loses all four contacts after step 52 and falls
to Z = −3.10281 m in both insertion orders. Native and Wasm checkpoint
tests resume just before the last contact. Without sweeps or envelopes
the plate follows free fall for all 256 steps in each run.

Three more replays widen the strip to the plate’s full width of 0.25 m.
They rotate the plate about Z before release. The first impact is at
step 29 with friction 0 and 0.5 in both body orders.

| Replay | Initial yaw (rad) | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: | ---: |
| `--shallow-crossing` | 2⁻¹⁰ | 675 | 2,060 | 202 |
| `--micro-crossing` | 2⁻²⁰ | 454 | 1,841 | 41 |
| `--parallel-crossing` | 0 | 394 | 796 | 7 |

Both yawed plates produce six initial contacts, including two crossings
of nearly parallel edges. At zero yaw five contacts include the same
corner in two different face pairs. Scalar mode follows Chrono’s strict
barycentric inclusion test on projected vertices. In the frictionless
runs, adding a tolerance admits an extra point at step 83 with the floor
first and step 85 with the plate first. The standalone double-precision
query retains its edge tolerance.

With the plate first and friction 0.5, the micro and parallel runs both
rebound above 1 m after a deep overlap. This also occurs in C++. Matching
these trajectories does not guarantee stable support for aligned edges.

Two three-body replays separate the two triangles of the seam floor
into independent fixed bodies. Each owns its diagonal edge. The first
impact at step 29 reports seven points, including both seam crossings
on each triangle. The connected seam reports only three.

| Fixed body insertion order | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: |
| Lower then upper (`--split-floor`) | 630 | 2,896 | 229 |
| Upper then lower (`--split-reversed`) | 648 | 2,887 | 247 |

With the moving triangle inserted last, Bullet reports the newer fixed
body first. With the moving triangle inserted first, it reports the
fixed bodies in insertion order. Both ports reproduce this order under
both friction settings. Checkpoint tests restore just before the first impact.

Six further replays vary the upper triangle’s bounds. Each row gives
counts for one floor insertion order. Swapping the two floor bodies
produced byte-identical C++ trajectory files for each geometry.

| Upper triangle change | Modes | Active steps | Contacts | At limit |
| --- | --- | ---: | ---: | ---: |
| Outer corner at (3, 2.5, 0) | `--wide-floor`, `--wide-reversed` | 639 | 2,888 | 237 |
| Outer corner at (2.25, 2, 0) | `--offset-floor`, `--offset-reversed` | 639 | 2,888 | 237 |
| Raise all vertices by 1/64 m | `--raised-floor`, `--raised-reversed` | 494 | 597 | 16 |

In both coplanar variants the lower triangle reports first. The raised
triangle touches first at step 25 and stays first when the lower triangle
joins at step 97 without friction or step 72 with friction. The offset
case restores the ports at step 248 and compares with uninterrupted C++.
By then the frictionless moving body is nearer the upper bounds center,
yet the lower triangle still reports first.

Splitting the fan into four independent bodies gives 15 contacts at
step 29 in the slow drops, including four copies of the shared center.
Each row combines both body orders and both friction settings.

| Mode | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: |
| `--fan-bodies` | 644 | 5,696 | 306 |
| `--fan-bodies-reversed` | 639 | 5,906 | 311 |
| `--fan-bodies-crossing` | 629 | 2,548 | 176 |
| `--fan-bodies-crossing-reversed` | 639 | 2,612 | 169 |

With one moving and at least two fixed single-triangle bodies, scalar
coupled contact tracks a dynamic bounding volume tree. It reinserts
one leaf per step even in free flight, visits the newest child first,
and applies a 0.05 m margin to overlapping proxy updates. This margin
affects dispatch order only. Cleanup checks a rotating subset of the
pair cache. In the frictionless floor-first crossing, a separated pair
keeps its slot past step 222 until cleanup at step 235.

The optional `MP01` checkpoint section records pair order. `MT01` stores
tree topology, leaf bounds, optimization path and cleanup cursor.
The slow drops resume at steps 24 and 100, the crossings at 12 and 100.

Two moving triangles can also share the tree with at least one fixed
triangle. Each
mover queries the tree before the next mover updates its leaf. Pair
order uses both body IDs. In the simultaneous split-floor drop, each
mover reports the lower floor first when the floors are inserted first.
Inserting the movers first reverses the floor order for both. The first
impact has 14 contacts at step 29. Raising the second mover by 1/32 m
delays its first contact to step 35. Both ports resume at steps 24 and
100, comparing both body states, pair IDs, ordered geometry and the
shared solve against uninterrupted C++.

| Mode | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: |
| `--dual` | 551 | 2,463 | 138 |
| `--dual-late` | 622 | 2,582 | 178 |
| `--dual-split` | 726 | 5,799 | 391 |
| `--dual-split-late` | 815 | 6,019 | 438 |

The two movers stay more than 1.06 m apart in these tests. The stack
tests below cover direct impacts and the addition and removal of
manifolds in the same step. These drops leave fixed geometry unchanged.

### Direct impact between two moving triangles

With gravity off and no floor, two 2 kg triangles start 1/8 m apart
and approach each other along Z at 0.375 m/s each. The spinning cases
start at opposite angular velocities of 0.5 rad/s. All four modes first
touch at step 22 with a signed gap of −1/512 m. Both body orders give
the following initial contact counts and BB iterations.

| Mode | Contacts | Iterations at μ = 0 | Iterations at μ = 0.5 |
| --- | ---: | ---: | ---: |
| `--impact` | 3 | 2 | 2 |
| `--impact-spin` | 3 | 6 | 43 |
| `--impact-edge` | 4 | 104 | 125 |
| `--impact-edge-spin` | 4 | 13 | 89 |

The ports restore before steps 22, 23 and 100. They check both bodies,
the ordered contact points, normals and gaps, and the impulse on each
body against its momentum change. The edge tests also exercise contact
reduction with reversed insertion. These isolated impacts do not test
a simultaneous third-body collision.

The coupled BB free-flight path initializes the quaternion derivative
for a spinning mesh before contact. Without this step, a spin of 0.5
rad/s stays exactly 0.5 after the first step instead of rounding to
0.49999999999999994. The difference changed the frictional solve from
43 to 46 iterations for face contact and from 89 to 91 for edge contact.

### Simultaneous contacts on both sides of a moving triangle

The stack adds an upward-facing fixed triangle below two approaching
2 kg triangles. The middle and upper bodies start at heights 3/32 and
3/16 m and descend at 0.375 and 0.75 m/s. In both insertion orders,
C++ allocates the upper pair before the lower pair at step 1. Without
gravity or spin, each pair reports three contacts at step 22. The
vertical impulses on the floor, middle and upper bodies are −3.75,
+1.25 and +2.5 N·s respectively, within 1e−9 N·s.

| Mode | Active steps | Contacts | Both interfaces loaded | At limit |
| --- | ---: | ---: | ---: | ---: |
| `--stack` | 4 | 24 | 4 | 0 |
| `--stack-spin` | 8 | 30 | 4 | 2 |
| `--stack-gravity` | 514 | 1,734 | 60 | 0 |
| `--stack-gravity-spin` | 795 | 1,645 | 246 | 86 |

When the cache includes a pair of moving bodies, the optional `MP02`
checkpoint section replaces `MP01`. It stores both types of pair in
dispatch order, with the higher ID first for two movers. Both ports
resume at steps 10, 22 and 100. The stack comparator checks the C++
quaternion norm drift separately (at most 1.2e−14) and compares unit
quaternions within 1e−15 per component. Positions, velocities, spins,
ordered contacts and iteration counts must match exactly.

### Three independently moving triangles

The lowest triangle in the stack now moves freely with a mass of 2 kg
and zero initial velocity. Raising the top triangle another 1/32 m
delays its first impact. Without spin or gravity the lower pair touches
at step 22, the upper pair at 34 and the lower pair again at 43. The
floor modes add gravity and a fixed fourth triangle at z = −3/32 m.

| Mode | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: |
| `--trio` | 4 | 24 | 0 |
| `--trio-spin` | 8 | 34 | 2 |
| `--trio-late` | 12 | 36 | 0 |
| `--trio-late-spin` | 22 | 44 | 2 |
| `--trio-floor` | 530 | 2,232 | 0 |
| `--trio-floor-spin` | 623 | 1,397 | 59 |

In the frictionless floor replay with the top body inserted first,
Bullet dispatches the upper pair first at step 22. Removing that pair
at step 44 brings the floor pair to the front. The upper pair returns
at step 124 and reports last when all three pairs touch at step 137.
Both ports restore before steps 10, 45 and 125. The checks compare
the three body states, ordered contacts and iteration counts. The
orientation check uses unit quaternions within 1e−15 and bounds raw
C++ norm drift separately at 1.25e−14.

The global tree runs in scalar `bb-contact` scenes with at least two
colliders, even if all are fixed. Bodies without collision geometry do not
occupy leaves. Each mesh collider has a nonempty collision mesh. Scenes made entirely of spheres, capsules, boxes and
cylinders also use this tree. Older readers reject primitive-only tree
records. [Mixed scenes](#a-box-and-cylinder-sharing-one-mesh) can also include boxes and cylinders. Face counts can differ. A zero collision mask excludes
the mesh from contact generation while retaining its tree leaf.

In `mesh-proxies.sh`, two fixed unit triangles sit at x = 0 and 1/8 m,
and the mover starts at x = 1/16 m and z = 1/64 m. With 1/32 m sweeps
and zero envelope, Bullet reports one contact on the right followed by
one on the left. Inserting a zero-mask copy of the right triangle first
reverses that order. Both ports verify the two contacts and the saved
`MP01` order. Native tests also restore fully masked trees with a pending
append. Older readers reject tree records containing a zero-mask body.
Changing a bound filter removes and reinserts the Bullet object. In
`mesh-proxies.sh`, a moving triangle at z = 1/16 m starts tangent to
supports 0 and 1. Disabling support 1 then restoring its mask changes
the support order from 1, 0 to 0, 1. Lowering the mover to 3/64 m
then reports three points per support. Both ports reproduce that order
after saving and restoring each pending edit. The optional `MF01` record
stores the previous family and mask only for changed leaves. Older
readers cannot load a checkpoint containing it.

For multiple edits, `System::set_collision_filter` and
`world.setCollisionFilter` replay bound proxy changes in call order.
Setting both support masks to 1 before lowering the mover produces six
contacts. Editing 0 then 1 reports supports 0, 0, 0, 1, 1, 1. Reversing
the calls reports 1, 1, 1, 0, 0, 0. Disabling and restoring support 1
without an intervening step also puts support 0 first. Native Rust and
Wasm check all three C++ sequences, including a checkpoint between
calls. The optional `MF02` section records each setter invocation on a
bound proxy. Direct Rust field edits only provide final values and are
reconciled by body ID after the recorded setters. Rebinding uses the pose
at query time. Changing a proxy’s pose
between calls still needs C++ comparison.

For two fixed unit squares at z = 0 and 1/64 m, setting body 0’s mask
to 1 makes body 1 the older proxy. Bullet dispatches it first. In
ascending body ID coordinates the face order changes from 11, 01, 10,
00 to 11, 10, 01, 00. The corresponding point counts change from
1, 0, 2, 3 to 1, 2, 0, 3. Both ports retain this order after restoring
and releasing body 1. They report the six XY positions from
`mesh-proxies.sh` in order. The optional `MB01` checkpoint section
stores the relative proxy creation ranks when they differ from body ID
order. Older readers reject this section. Without it, the reader assumes
body ID order.

The same probe pairs the two-face square with a four-face fan, swapping
which body carries the fan. Rebinding body 0 moves it behind body 1.
The eight `MD03` slots still encode face IDs by ascending body ID.
Both ports verify the reordered slots and eight contacts when body 1
is released. The square below the fan gives three empty slots. The
opposite arrangement gives two. Saving after rebinding and restoring
before release preserves the contact sequence.

On initial insertion, each mesh proxy queries the tree before the next
leaf enters it. For three identical triangle bounds at heights 0, 1/64
and 2/64 m with a 1/32 m sweep, Chrono’s single-precision
`cbtDbvtBroadphase` reports pairs 0–1, 1–2, 0–2 in that order.
The native test `initial_proxy_pairs_follow_each_insertion_query` and
`rust/tests/mesh_contact_mode.mjs` check this sequence with a moving
or fixed last body. The Wasm test also checks the saved `MP02` order.

A second probe starts two movers at 0 and 3/32 m, then repositions
the fixed triangle from 2 m to 3/64 m between steps. Bullet finds
0–2 then 1–2 during the update. The native test
`moved_fixed_proxy_queries_earlier_movers_on_the_same_step` checks
both pairs immediately. The Wasm test repositions the body through
`setReferenceToWorld` and restores the resulting `MP01` checkpoint.
Run `bash src/tests/rust/mesh-proxies.sh BUILD OUT` with a shared
single-precision Chrono build to verify both pair sequences directly.
The same script uses `ChSystemNSC::ComputeCollisions` to check a
moving triangle and two fixed triangles, all initially coincident.
Moving the first body away triggers partial cleanup. The fixed pair
occupies slot 1 throughout, even though it contributes no solver rows.

| Mover height (m) | C++ cache in slot order | Moving pairs in Rust and Wasm |
| --- | --- | --- |
| 0 | 0–1, 1–2, 0–2 | 0–1, 0–2 |
| 2 | 0–2, 1–2 | 0–2 |
| 0 | 0–2, 1–2, 0–1 | 0–2, 0–1 |

The native test `fixed_pair_keeps_its_slot_while_the_mover_leaves_and_returns`
checks both streams. The Wasm test restores between transitions.
These probes check broadphase order only. A retained pair can be
separated and report no contacts.

With fixed pairs in the cache, `MT02` extends the `MT01` tree data
with the count and each fixed pair’s global slot and two body IDs.
Fixed pairs are limited to 1,048,576 cached entries and also consume
the tree traversal budget. Older `MT01` checkpoints remain readable.
They cannot reconstruct historical fixed slots that were never saved.

### Adding a moving mesh after the first collision pass

The second three-body run in `mesh-proxies.sh` adds another coincident
moving triangle (ID 3) after the first query. Chrono registers the new
body with `BindItem`. The new leaf visits bodies 0, 2 and 1 in the
existing optimized tree. Rebuilding the tree would change that order.

| Stage | Bullet cache | Rust and Wasm moving pairs |
| --- | --- | --- |
| After adding 3 | 0–1, 1–2, 0–2, 0–3, 2–3, 1–3 | 0–1, 0–2, 3–0, 3–2, 3–1 |
| Body 0 at 2 m | 1–3, 1–2, 0–2, 0–3, 2–3 | 3–1, 0–2, 3–0, 3–2 |
| Body 0 returns | 1–3, 1–2, 0–2, 0–3, 2–3, 0–1 | 3–1, 0–2, 3–0, 3–2, 0–1 |

The native test `appended_mover_keeps_prior_topology_and_fixed_slot`
checks the sequence without interruption. The Wasm test saves and
restores before registering the new proxy and after each step. The
optional `MT03` section preserves the old tree, including any fixed
slots, when the body list has grown since the last collision pass.
Its leaf count identifies the original bodies. Pending bodies enter in
ID order on the next pass, using their poses at that time. This checks
pair order only for the coincident triangles.

For a four-body motion comparison, `mesh-drop.sh` starts one moving
triangle above two independent floor triangles. After 32 steps at
1/256 s, the first triangle has already hit the floor. Chrono adds
and binds a second moving triangle. Both ports restore an `MT03`
checkpoint immediately after adding it, then restore again before
recorded steps 24 and 100. Step 0 is the first step after insertion.
Each mode covers 256 recorded steps for each combination of friction
(0 or 0.5) and initial insertion order (floors first or mover first).

| Mode | New height (m) | Active steps | Contacts | Both movers touching | At 300 iterations |
| --- | ---: | ---: | ---: | ---: | ---: |
| `--dual-append` | 0.125 | 861 | 6,314 | 530 | 479 |
| `--dual-append-late` | 0.15625 | 863 | 6,422 | 572 | 477 |

The original mover returns to the floor at recorded step 32. The new
one first contacts it at step 29 or 35. Starting higher makes the
second impact coincide with the first mover’s contact at step 35 in
all four scenes. The floor-first, frictionless solve has 14 contacts
and takes 29 iterations. The native regression
`appended_triangle_replays_the_first_shared_solve_and_final_motion`
checks their order, the final positions against C++, and byte-identical
final checkpoints with and without the restart. The full replays check
both moving bodies, ordered witnesses and iteration counts against C++.
The two movers contact separate regions of the same floor.

### Adding the first mover to fixed meshes

Chrono optimizes its tree during collision passes with only fixed
bodies. After one pass with two coincident fixed triangles, a new
mover visits leaves 0 then 1. With three fixed triangles it visits
0, 2, 1. The `mesh-proxies.sh` probe checks both sequences against
Bullet. The Wasm test restores before and after adding the mover.
The old fixed pairs retain their slots and produce no solver rows.

In `mesh-drop.sh --fixed-append`, two independent triangles form a
square floor. After one fixed-only step, a triangle starts at
(0.875, 1, 0.0625) m and moves along X at 0.25 m/s under gravity.
The two sweep radii are each 1/32 m. At exact tangency, recorded
step 0 has no contacts. Step 1 has six, three from each floor body.
Reversing the floor insertion order reverses the two witness groups.

The ports restore the fixed-only `MT02` checkpoint, the pending
insertion `MT03` checkpoint and the state before recorded step 100.
Across both floor orders and friction coefficients 0 and 0.5, the
1,024 recorded steps include 851 active solves, 3,431 contacts and
264 solves at the 300-iteration limit. Older readers that required a
moving body cannot restore a tree saved during the fixed-only phase.

### Releasing fixed mesh bodies

In `mesh-proxies.sh`, three coincident fixed triangles enter the Bullet
pair cache in order 0–1, 1–2, 0–2. Releasing bodies 2, 0 and 1 in turn
with `SetFixed(false)` preserves all three slots. Rust updates the lookup
keys in place when it splits fixed and moving pairs. After the first
release the active keys are (2, 1), (2, 0). A fresh tree query would
reverse them. Native tests checkpoint each transition before stepping,
and the Wasm test verifies the first release and restore. The single-face
probe checks proxy order only.

The compound probe uses three fixed unit squares with two faces each,
spaced 1/64 m apart with a 1/32 m sweep and no envelope. Bullet retains
12 child manifolds across all three releases. Each pair holds 1, 0, 2
and 3 points in face-pair order (1,1), (0,1), (1,0), (0,0). The empty
slot matters for later dispatch. Native Rust checks the cached point
counts and both ports check the slots through the first release.
Wasm also checks all three releases at unchanged poses, reporting
12 contacts on the first release and 18 on each subsequent release.
Fixed pairs contribute no solver hits. In scalar BB scenes with compound
meshes, `MD01` can now reference fixed pairs in `MT02` or `MT03`.
Readers that require every dispatcher pair in a moving proxy section
reject those checkpoints.

### Starting with two mesh bodies

The two-body tree preserves the order needed by a future third body.
In `mesh-proxies.sh`, Chrono starts with two coincident movers and
performs one collision pass. Inserting a third coincident mover then
produces 0–1, 0–2, 1–2. Inserting all three before the first pass
produces 0–1, 1–2, 0–2. The Wasm test checks the first sequence
across a two-leaf `MT01` checkpoint and a pending `MT03` insertion.
Readers that require three leaves cannot read these new records.
Older checkpoints without a tree can still be loaded, but they lack
the original optimization history.

The motion replays start a middle triangle above a fixed floor under
gravity. After 32 steps, the upper triangle enters at 3/16 m with
vertical velocity −0.75 m/s. Both ports restart immediately after
insertion and before recorded steps 10, 22 and 100. Each mode runs
both initial body orders with friction coefficients 0 and 0.5.

| Mode | Active steps | Contacts | Both pairs touching | At 300 iterations |
| --- | ---: | ---: | ---: | ---: |
| `--stack-append` | 384 | 1,188 | 12 | 0 |
| `--stack-append-spin` | 743 | 1,535 | 215 | 59 |

The middle triangle touches the floor on the first recorded step.
The newly inserted upper mesh is still in flight. Its spin update
uses the quaternion derivative even while the other bodies solve
contacts. In the spinning replay that changes the first angular
speed from 0.5 to 0.49999999999999994 rad/s. Both pairs touch at
step 16. In the frictionless floor-first spinning run the solver
takes 46 iterations. The native regression
`appended_spinning_mesh_keeps_its_rate_during_a_floor_solve` also
checks both final heights and exact checkpoint continuity.

### Direct impact after adding a third moving triangle

In the appended stack, the fixed floor and two moving triangles advance
for 32 steps under gravity. The third moving triangle enters at a height
of 3/16 m with a downward speed of 0.75 m/s. In the spinning variant,
the middle triangle starts the warm-up at 0.5 rad/s about Z and the
new triangle enters at −0.5 rad/s. The two insertion orders reverse only
the initial three bodies. Each mode covers both orders and friction
coefficients 0 and 0.5. The ports restore immediately after adding the
body, then before recorded steps 10, 45 and 125.

| Mode | Active steps | Contacts | Top pair touching | All three pairs touching | At 300 iterations |
| --- | ---: | ---: | ---: | ---: | ---: |
| `--trio-append` | 710 | 3,144 | 144 | 34 | 0 |
| `--trio-append-spin` | 876 | 2,322 | 272 | 133 | 136 |

In all eight scenes, the new triangle hits the middle triangle at
recorded step 13. The middle and base touch at 14, then the base and
floor at 23. Without spin, the first impact takes two BB iterations.
With spin, the same impact takes six iterations without friction and
reaches the 300-iteration limit with friction. Matching that limit
does not establish convergence.

The native test `appended_triangle_hits_a_moving_stack_after_restart`
checks the first impact velocities and all nine ordered contacts when
the three interfaces first engage together at step 135 in the
frictionless, floor-first run without spin. It checks the final heights
against C++ and compares the uninterrupted and restored checkpoints
byte for byte.

The tree supports [boxes and cylinders](#a-box-and-cylinder-sharing-one-mesh) and
[spheres and capsules](#direct-contacts-with-spheres-and-capsules).
Other mixed scenes use approximate global order. The 2²⁴
work budget covers face counts, insertion descents and overlap traversal.
The moving-body replays exercise up to three movers and up to four faces
per body. Larger groups and larger meshes have no equivalent trajectory
comparison here.

### Impacts between two moving two-face plates

Both 2 kg plates move toward each other at 0.375 m/s in zero gravity.
The lower rectangle measures 1 × 0.5 m and the upper 0.5 × 0.25 m.
Their diagonals slope in opposite directions. Without spin or offset,
two upper corners lie on the lower diagonal at step 22. Each corner
appears in two child manifolds. Both insertion orders produce six
contacts, with different witness sequences. Shifting the upper plate
by 0.125 m along X moves those corners off the seam and leaves four
contacts at first impact.

| Mode | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: |
| `--plates` | 4 | 24 | 0 |
| `--plates-spin` | 4 | 16 | 2 |
| `--plates-offset` | 6 | 24 | 0 |
| `--plates-offset-spin` | 8 | 28 | 4 |

Both ports resume before steps 22, 23 and 100. The offset cases
include separating contacts at step 23 with no additional impulse.
The spinning cases start with opposite angular velocities of 0.5 rad/s
about Z. Six solves reach the 300-iteration limit in C++ and both ports.
The comparison checks the ordered geometry and iterations exactly,
with a separate tolerance of 1e−15 on normalized quaternion components.

### Two moving triangles over a two-face floor

These runs replace the stack’s fixed triangle with a 2.5 × 1.25 m
rectangle split along a diagonal. The moving pair gets a manifold
when its proxy bounds overlap. The floor gets manifolds only when
individual faces become active. The optional checkpoint section
`MP03` records proxy order for pairs involving a two-face mesh.
`MD01` preserves dispatch order separately, including direct pairs
with no contact points. The solver keeps each pair’s child order.

With the upper triangle starting at 0.1875 m, the moving pair gets
its slot at step 1 and reports first on all 560 steps with both
interfaces touching. The ports restore before steps 10, 22 and 100.
The late cases raise the upper triangle to 0.5 m and restore before
steps 10, 45 and 100. With gravity, the floor gets slots at step 13
and the moving pair at step 44. Both interfaces report at step 54,
floor first. After the floor releases both children, the moving pair
takes the first slot. In the frictionless run without spin this
change is visible at step 159.

| Mode | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: |
| `--mixed` | 8 | 38 | 0 |
| `--mixed-spin` | 8 | 32 | 2 |
| `--mixed-gravity` | 772 | 1,579 | 61 |
| `--mixed-gravity-spin` | 735 | 1,494 | 56 |
| `--mixed-late` | 32 | 72 | 0 |
| `--mixed-late-spin` | 36 | 66 | 0 |
| `--mixed-late-gravity` | 674 | 1,410 | 102 |
| `--mixed-late-gravity-spin` | 611 | 1,193 | 53 |

### Interleaved floor and moving contacts

The `--interleaved` and `--interleaved-spin` cases give both moving
triangles a horizontal velocity of 5 m/s. The floor faces share an
edge at x = 1.5 m. The upper triangle starts at z = 0.5 m. In the
frictionless run without spin, the first floor face gets a slot at
step 32, the moving pair at 46 and the second floor face at 48.
At step 54, two contacts on the first floor face precede the three
moving-pair contacts. One contact on the second floor face follows
them. Grouping by body pair would change the solver row order.

The optional `MD02` section supplements `MD01` with a body pair and child
ID for every allocated manifold, including empty ones. Restarts before
steps 45, 50, 54 and 100 preserve the sequence. Older checkpoints have
only pair order, so they cannot recover prior interleaving. The two
replays exercise six interleaved steps across both insertion orders.

| Mode | Active steps | Contacts | At limit |
| --- | ---: | ---: | ---: |
| `--interleaved` | 126 | 252 | 3 |
| `--interleaved-spin` | 84 | 158 | 2 |

### Stack impacts on a four-face floor

These C++ references split a 2.5 × 1.25 m floor into four triangles
meeting at the center. Two 2 kg bodies start at heights of 3/32 and
3/16 m and fall at initial speeds of 0.375 and 0.75 m/s under gravity.
The middle body is an upward-facing triangle in `--fan-stack` or a
1 × 0.5 m plate split into two upward-facing triangles in `--plate-stack`.
The smaller top triangle faces down. The spin variants give the
middle and top bodies angular velocities of +0.5 and −0.5 rad/s about Z.
The crossing variants launch both at 1.375 m/s from x = −0.6875 m.

Native Rust and Wasm match each other exactly across these eight modes.
Both reproduce the C++ positions, velocities, spins, ordered contact
geometry and iteration counts exactly. After normalizing the C++
quaternions, each orientation component differs by less than 1e−15.

Each row covers 1,024 steps across both insertion orders and friction
coefficients 0 and 0.5. An active step reports at least one contact.
“Both” counts steps with contacts above and below the middle body,
including contacts with zero impulse. “At limit” counts steps that
use all 300 BB iterations.

| Mode | Active steps | Both | Contacts | At limit |
| --- | ---: | ---: | ---: | ---: |
| `--fan-stack` | 735 | 206 | 1,803 | 48 |
| `--fan-stack-spin` | 735 | 271 | 1,494 | 56 |
| `--fan-stack-crossing` | 641 | 171 | 1,686 | 69 |
| `--fan-stack-crossing-spin` | 775 | 335 | 1,703 | 88 |
| `--plate-stack` | 827 | 293 | 2,060 | 66 |
| `--plate-stack-spin` | 857 | 495 | 2,296 | 99 |
| `--plate-stack-crossing` | 826 | 399 | 2,318 | 119 |
| `--plate-stack-crossing-spin` | 872 | 538 | 2,430 | 127 |

In the centered `--fan-stack` run, the floor reports five contacts
at step 13. Two corners of the triangle each touch two faces. Step 14
has no reported points, but all five manifolds, including the upper
one, still occupy slots. The replay drivers restore checkpoints before
zero-based steps 10, 14 and 100.

The plate can occupy eight floor slots and two upper slots. At step 15
of `--plate-stack`, inserting the floor first releases the eight floor
slots before allocating the upper two. Inserting the top body first
allocates the upper two first. Removing the floor slots then reverses
the upper slots as the last manifold fills each gap. Across the four
plate variants, 125 C++ steps interleave the two body pairs. In the
frictionless top-first `--plate-stack-crossing-spin` run, step 181
reports an upper contact, a floor contact, another upper contact and
three more floor contacts.

### Checkpoint order for larger meshes

`MP04` stores the complete proxy pair order when any recorded pair
includes a mesh with more than two faces. On restore, `m` moving and
`f` fixed meshes can have at most `m × f + m × (m − 1) / 2` distinct
pairs. The reader checks this bound with 64-bit arithmetic on both
native and Wasm builds. `MP01` permits only the `m × f` moving–fixed
pairs.

`MD03` preserves the global sequence of allocated manifolds when any
dispatched pair includes a mesh with more than two faces. Each slot
has a 64-bit child ID. For two compound meshes this packs the two
32-bit face indices in ascending body ID order. A nearby large mesh
with no dispatched pair can therefore produce `MP04` alongside `MD02`.
A native checkpoint test round-trips face 256 of a 257-face mesh and
checks that replacing the mesh discards stale child slots.

### Reproducing the mesh replays

The 78 C++ reference modes cover 79,872 steps and 135,476 ordered
contacts. Of those steps, 37,294 report contacts and 42,578 are empty.
The solver uses 2,810,065 iterations in total and reaches 300 iterations
on 7,260 steps. The replays compare iteration counts on every step.
Chrono’s cold BB contact solve checks convergence after one iteration
even when the constraint list is empty. Both ports reproduce this count
during free flight, with zero residual and no contact impulse.

The scalar compound path rebuilds the child trees on each query while preserving
the order and witnesses of overlapping children across accepted steps.
Skewed trees can exhaust the mesh work budget. The general compound path
limits dispatched and retained pairs to 65,536 each per body pair.
The direct double-precision query above remains available independently of scalar mode.

With a shared Chrono_core build using single-precision Bullet, run the
following from the checkout root. The loop reuses the C++ executable
built for the first drop.

```sh
set -e
cargo build --locked -p chrono_rs
sh rust/package.sh --runtime dist-runtime
bash src/tests/rust/mesh-drop.sh build out/drop
rustc --edition 2021 --extern chrono_rs=target/debug/libchrono_rs.rlib src/tests/rust/mesh-drop-native.rs -o out/drop/native
(cd out/drop && ./native && node ../../src/tests/rust/mesh-drop-wasm.mjs ../../dist-runtime)
python3 src/tests/rust/mesh-drop.py out/drop
for mode in \
    seam split-floor split-reversed fixed-append square tilt fan offset-fan crossing plate-crossing double-fan tilted-fan \
    fan-bodies fan-bodies-reversed \
    fan-bodies-crossing fan-bodies-crossing-reversed \
    wide-floor wide-reversed offset-floor offset-reversed raised-floor raised-reversed \
    edge-crossing edge-envelope \
    bare-floor bare-plate bare-envelope bare-crossing \
    parallel-crossing shallow-crossing micro-crossing \
    dual dual-late dual-split dual-split-late dual-append dual-append-late \
    impact impact-spin impact-edge impact-edge-spin \
    plates plates-spin plates-offset plates-offset-spin \
    stack stack-spin stack-gravity stack-gravity-spin stack-append stack-append-spin \
    mixed mixed-spin mixed-gravity mixed-gravity-spin \
    mixed-late mixed-late-spin mixed-late-gravity mixed-late-gravity-spin \
    interleaved interleaved-spin \
    fan-stack fan-stack-spin fan-stack-crossing fan-stack-crossing-spin \
    plate-stack plate-stack-spin plate-stack-crossing plate-stack-crossing-spin \
    trio trio-spin trio-late trio-late-spin trio-floor trio-floor-spin trio-append trio-append-spin; do
    mkdir -p "out/$mode"
    out/drop/mesh-drop "--$mode" > "out/$mode/drop.csv"
    (cd "out/$mode" && ../drop/native "--$mode" && node ../../src/tests/rust/mesh-drop-wasm.mjs ../../dist-runtime "--$mode")
    python3 src/tests/rust/mesh-drop.py "out/$mode" "--$mode"
done
```

### Large mesh pairs

Rigid and URDF queries use a bounding volume hierarchy for two surfaces with more than eight faces each. The query restores original face order before contact generation. A native regression covers 4,097 × 8,194 faces and 8,194 ordered contacts. Another compares spatial queries against exhaustive tests under rotation. URDF and Wasm regressions cover 4,097 × 4,097 faces with one local contact. Dense overlapping meshes can still exceed the work budget. The Wasm test verifies rollback on rejection.

## Hertz force reference check

From the full checkout run `sh rust/package.sh --runtime` followed by `bash src/tests/rust/hertz.sh dist-runtime`. The reference uses Python 3, C++17 and Node.js to compare against the original material composition and smooth contact force routine. It covers 16,800 prescribed contacts and 83,335 steps across five two-sphere impacts. The trajectory check uses the parameters of `utest_SMC_cor_normal.cpp`, the reduced sphere radius of 0.25 m and semi-implicit Euler. It does not run a complete C++ Bullet simulation.

The original force law clips the tensile part of the damping force on unloading. In the scalar reference, restitution inputs of 0, 0.25, 0.5, 0.75 and 1 give outgoing speeds of 0.13570, 0.36052, 0.55014, 0.76260 and 1 m/s. The first four exceed the original test's tolerance against nominal restitution. The regression compares the actual force law and the resulting trajectory. Rounding the logarithm to single precision after evaluation in double precision keeps native and Wasm results consistent for these inputs. Other platform math libraries can differ by one rounding unit.

## Smooth contact and full-system comparisons

Run `bash src/tests/rust/smc.sh dist-runtime` to compare 72 combinations of four force models, material or explicit coefficients, three tangential displacement choices and three adhesion choices. The 302,400 prescribed contacts differed by at most 1.83 × 10⁻¹² N in force and 4.56 × 10⁻¹³ N m in torque. The scalar impact comparison covers another 333,340 steps.

The C++ reference explicitly verifies the fallbacks in `ChContactSMC.cpp`. Flores matches Hooke in 75,600 cases, Perko matches constant adhesion in 100,800 cases and MultiStep matches OneStep in 100,800 cases. Rust and Wasm preserve the Flores and Perko selections in checkpoints. Use `oneStep: true` for either C++ displacement choice. The port does not retain a separate MultiStep identifier or friction history.

For full simulations, use a Linux shared-library CMake build of the original Chrono_core with Bullet's default single precision. From the checkout run the following with separate output directories.

```sh
bash src/tests/rust/smc-triangle.sh build out/triangle dist-runtime
bash src/tests/rust/smc-rebound.sh build out/rebound dist-runtime
```

The swept triangle simulation retained three contacts for all 400 steps. The maximum load difference was 3.14 × 10⁻⁵ N. Replaying the C++ contact depth and velocity reduced it to 7.11 × 10⁻¹⁵ N. Bullet's single-precision geometry accounts for the depth differences in this scene.

The rebound check runs five restitution settings with each force law at Bullet's default effective radius (0.1 m) and the sphere pair's geometric radius (0.25 m). Across 500,010 steps both implementations recorded 29,138 contacts. The maximum difference in measured restitution was below 2.59 × 10⁻⁷. Only restitution 1 met the original nominal tolerance across all three laws. Replaying the C++ gaps and incoming velocities reduced the maximum force difference from 0.0274 N to below 5.69 × 10⁻¹⁴ N.

## NSC rolling and spinning resistance

Run `bash src/tests/rust/nsc-resistance.sh build out/resistance dist-runtime` with the same C++ build. The reference uses ChSystemNSC with Bullet and unpreconditioned Barzilai–Borwein. It reads contact couples via ReportAllContacts. The C++ body torque getter sums force moments only. Rust includes direct couples in contact loads.

The 84 impacts cover three coordinate axes, both body orders, fixed supports and mobile pairs. With `setJointSolver("bb-contact")`, all 84 cases agree with C++ to within 9.91 × 10⁻¹⁴ N s in linear impulse, 1.25 × 10⁻¹⁴ N m s in angular impulse and 6.26 × 10⁻¹⁴ rad/s in angular velocity. These impacts have no sliding friction, gravity, restitution or penetration recovery. They do not establish convergence for mixed friction on a stack.

The same script also checks the default fixed-normal projection against its own analytical predictions.

- In 48 control and unsaturated cases, angular velocity differed by less than 9.32 × 10⁻¹⁰ rad/s and angular impulse by less than 1.87 × 10⁻¹⁰ N m s.
- In 24 saturated cases the C++ coupled projection increased normal impulse to 2.378378 N s and angular impulse magnitude to 0.297297 N m s. Rust projects at a fixed normal impulse of 2 N s and limits angular impulse to 0.25 N m s. Final angular speeds were 1.513514 and 1.75 rad/s respectively.
- In 12 cases with rolling enabled and the spinning coefficient zero, C++ arrested spin. Rust treats zero as disabled and preserved the initial 0.5 rad/s.

### Sustained mixed friction

Run `bash src/tests/rust/nsc-mixed.sh build out/mixed dist-runtime --scalar`. The unpreconditioned coupled solver uses separate contact witnesses, a projected-gradient probe of 1e-6 and a relative tolerance of 1e-11. Both implementations use the best available iterate after at most 300 iterations. Inspect `contactSolveStats()` before relying on the loads.

The scalar replay uses a 0.01 m box margin rounded to single precision,
a 0.5 m sphere radius and zero envelopes. The solver assembles angular
momentum and applied torque in the body frame before multiplying by
inverse inertia. In both 100-step cases native Rust and Wasm reproduce
the C++ Bullet gaps, positions, linear and angular velocities, forces,
total torques, iteration counts and convergence flags exactly. The tests
allow 1e-12 N m for the direct couple and 1e-14 for the relative residual.
All sticking steps converge. During fast rolling and sliding, all three
runs reach the 300-iteration limit without convergence on the same 94
steps. These comparisons measure replay fidelity.

For comparison, the following results use automatic contact selection
in Wasm. In a 100-step sticking test, oblique gravity and an external torque simultaneously load the sliding, rolling and spinning rows. Every step converged. With the original single-precision Bullet witnesses the maximum differences were below 1.21 × 10⁻¹³ N in force and 4.37 × 10⁻¹⁵ N m in total torque. Both implementations also matched the force and torque needed to stop the initial motion and balance the applied loads.

A second 100-step test starts at 1 m/s with 2 rad/s of rolling and 0.5 rad/s of spin. C++ exhausted the iteration budget on 94 steps and Wasm on 88. The convergence flags differ on 18 steps. The peak position difference is 0.00882 m. This run diagnoses solver behavior and does not establish physical accuracy. A diagnostic C++ callback substituting exact sphere witnesses changed 19 convergence outcomes. The default fixed-normal solver retains its separate convergence and rollback rules.

Open work includes implicit stiff contact, penalty contact envelopes and broader full-system comparisons.

### Rebound and penetration recovery

Run `bash src/tests/rust/nsc-recovery.sh build out/recovery dist-runtime`. For the coupled solver, use `recovery: 1` to apply Chrono's full correction. The test uses a fixed box or unequal mobile spheres along each coordinate axis, both body orders, threshold equality, gravity and submicrometre penetration. It compares against C++ and a separate momentum calculation.

The 252 trials include 84 rebounds, 120 uncapped corrections, 36 capped corrections and 12 departures. Maximum differences were below 3.06 × 10⁻¹² N s in impulse, 1.53 × 10⁻¹² m/s in velocity and 1.20 × 10⁻¹⁴ m in position. The test uses binary fractions for the depth comparisons. A 2⁻¹³ m overlap produced a single-precision rounding difference in Bullet in one body order. The strict comparison uses 2⁻¹² m and also covers 2⁻²² m.

### NSC compliance

Run `bash src/tests/rust/nsc-compliance.sh build out/compliance dist-runtime`. This compares 410 steps across 12 cases, including settlement, sliding, angular compliance, rigid normal contact and bounce. The reference checks the actual C++ constraint coefficients. In both implementations a 20 N load compressed a surface pair with combined compliance 1/16384 m/N by 1.220703125 mm. The native `compliance.rs` regression also compares 500 steps of both solvers with an independent implicit spring and damper calculation.

With automatic detection, peak settlement differences against Bullet
were below 1.22 × 10⁻⁸ m and 0.000813 N. Supplying analytical sphere
contact points to C++ reduced these to 1.12 × 10⁻¹⁶ m and 1.30 × 10⁻¹¹ N.
All 410 steps converged, including sliding in two iterations.

For scalar replay, set the box margin to 0.01 m in single precision
and keep both envelopes at zero. Chrono multiplies the measured gap by
the reciprocal of the step plus damping. Direct division changed the
settling force at step 17. Native Rust and Wasm now match all 211 Bullet
steps exactly for gap, position, velocity, spin, force, torque and
iteration count. The fixture excludes the 200 analytical callback steps.
It includes one additional sliding trial at (0.5, −0.375, 0) m/s.
All three solvers return the same best iterate after 300 iterations
with relative residual 1.09914 × 10⁻¹¹, above the 10⁻¹¹ tolerance.

```sh
bash src/tests/rust/nsc-compliance.sh build out/compliance-scalar dist-runtime --scalar
awk -F, '$1!="exact"' out/compliance-scalar/contacts.csv | cmp - rust/tests/scalar-compliance.csv
cargo test --locked --test scalar_compliance
node rust/tests/scalar_compliance.mjs dist-runtime/chrono_rs.wasm
```

### NSC cohesion

Run `bash src/tests/rust/nsc-cohesion.sh build out/cohesion dist-runtime`. This probes 36 projected impulses directly in C++ and compares a sphere separating from a box at different timesteps. Chrono passes the material cohesion directly into the impulse projection. Both systems produce −0.125 N s for a 2 kg sphere separating at 0.0625 m/s with a 0.25 N s cohesion setting and no initial slip or angular resistance. At 1 ms that is −125 N, and at 20 ms it is −6.25 N.

The scalar tests replay all 166 C++ Bullet trials, including eight gap
probes and checkpoint restores. For solves with only contact rows, BB
forms the free velocity contribution separately from the impulse
contribution before differencing successive gradients. Adding the
velocities first changed three iteration counts near the cohesive cone
tip, including a false convergence at 0.25 m/s slip and separation.

With a 0.01 m single-precision box margin, Rust and Wasm reproduce
the normal force, tangential impulse, velocity and spin exactly.
The normal impulse reconstructed from force agrees within 1e−14 N s.
Of 162 steps with contacts, 119 converge and the same 43 reach the
iteration limit in all implementations. All 162 iteration counts match.
For the four steps without contacts the C++ logger writes zero and the
Rust and Wasm APIs report one empty gradient check.

```sh
cmp rust/tests/scalar-cohesion.csv out/cohesion/contacts.csv
cargo test --locked --test scalar_cohesion
node rust/tests/scalar_cohesion.mjs dist-runtime/chrono_rs.wasm
bash src/tests/rust/nsc-cohesion.sh build out/cohesion-exact dist-runtime --exact
```

The script compares automatic Wasm contact detection with Bullet on
158 overlapping cases. Both converge on 114 trials and exhaust the
iteration budget on 42. The two differing convergence flags occur at
(slip, separation) speeds of (0.1, 0.125) and (0.25, 0.25) m/s.
The diagnostic `--exact` supplies analytical contact points to C++.
With matching geometry, all 158 iteration counts, convergence flags,
forces, tangential impulses and velocities agree.

Eight additional C++ gap probes in the cohesion script isolate the effect of Bullet's collision envelope. The following tests exercise that behavior in Wasm.

### NSC collision envelopes

Run each script with a shared Chrono_core build directory, a separate output directory and a packaged Wasm runtime directory. Body envelopes default to zero and apply only to NSC. They change the detection range while mesh sweep radii change the physical surface.

- `src/tests/rust/mesh-envelope.sh` compares 672 placements against ChSystemNSC. All 882 contacts agreed exactly on signed gap, witnesses, normal and effective radius. The 108 positive-gap cases included 36 with pre-contact impulses. Maximum impulse difference was below 1.48 × 10⁻¹² N s. Connected triangles exclude the outer limit.
- `src/tests/rust/nsc-envelope.sh` compares sphere pairs and spheres against boxes across axes and insertion orders. All 336 cases agreed in coupled NSC. Of the 300 contacts, 12 were at the positive outer limit and 12 at zero-envelope tangency. The maximum impulse difference was below 3.95 × 10⁻¹² N s. The default PSOR solver and penalty contact still require strict overlap at zero envelope.
- `envelope.rs` exercises native contact geometry and predictive response. `envelope.mjs` covers both solvers, checkpoint persistence and the public JS interface. The earlier mixed, compliance, recovery, resistance and cohesion comparison tables were byte-identical with envelopes disabled.

Open work includes arbitrary orientations, curved edges and corners of expanded primitives, mesh–primitive manifolds and long trajectories. Native tests cover aligned primitive pairs. The reference comparisons above do not establish Bullet parity for all geometries.

### Connected triangles against spheres

`src/tests/rust/mesh-sphere.sh` checks 1,120 ChSystemNSC placements against coupled Wasm. It varies insertion order, sweep and envelope allocation on front and back faces, edges, vertices and a diagonal seam. The sweep now offsets the physical mesh witness for spheres in rigid systems and URDF self-contact. This changes the earlier behavior of scenes with a positive mesh sweep and a sphere. Ground samples and other primitives retain the unswept surface.

- Contact counts agreed in 1,095 placements, including all 800 axial cases and all 104 two-contact seams. Wasm reproduced all 811 C++ contacts. Maximum differences on shared contacts were below 9.32 × 10⁻⁸ m in signed gap, 1.03 × 10⁻⁷ m in witness location and 1.20 × 10⁻⁵ N s in normal impulse. Effective radii matched exactly.
- Coupled NSC tests each triangle independently. When the child bounds overlap, the smaller Bullet breaking threshold admits four additional oblique cases in both implementations. A native regression checks this bound and rejects the same gap along a separating axis.
- Wasm retained 25 additional oblique contacts. Bullet missed 21 inside the detection range at zero breaking threshold and four at the outer limit. The default mode uses double-precision analytic distances and does not mimic single-precision GJK roundoff or post-refresh point loss. The script reports these cases separately and checks the analytic result for every placement. Long trajectories, rotating meshes and other primitive types still need comparison.

With `scalar` and `bb-contact`, the same script checks a second Wasm
run for every placement. All 1,120 counts matched, including the 25
oblique exceptions above. The 811 reported contacts agreed exactly in
gap, witnesses, normal and effective radius. The projected normal impulse
and velocity also matched exactly.

### Connected triangles against capsules

`src/tests/rust/mesh-capsule.sh` compares C++ ChSystemNSC with coupled Wasm for 1,120 placements in both body orders. It checks forward and back end caps, seams, parallel supports, edge contacts and overhangs. All 936 contacts and all separated placements agreed on multiplicity. The largest witness difference was below 1.83 × 10⁻⁷ m. The largest differences in impulse and angular velocity were below 1.91 × 10⁻⁶ N s and 4.77 × 10⁻⁶ rad/s. A native replay matched Wasm impulses exactly.

In the default mode, for a parallel interval the coupled solver searches the triangle and segment supports, then clamps the selected point to the analytic interval. A single triangle dispatches in body order. Compound children dispatch mesh-first. This choice matters for torque. The default solver retains two supports. If the support search is degenerate or needs a fourth improving vertex, Rust retains the analytic endpoints. General oblique configurations, deeply piercing axes and sustained sliding still need independent comparisons.

The separate `scalar` run of the same script matched all 1,120 counts and
936 contacts. The largest normal error was below 2.23 × 10⁻¹⁶. Both
witnesses, gap, effective radius, normal impulse, normal speed and angular
velocity matched exactly. The comparison sorts seam witnesses along
the capsule axis.

### Moving mesh with a sphere and a capsule

The scalar BB tree accepts a sphere or capsule alongside a mesh. The collision envelope expands the radius without
lengthening the capsule axis. For single triangles, a new contact
requires overlapping proxy bounds. The breaking distance applies to
retained contacts. For example, a 1/128 m axial gap with a 1/32 m mesh
sweep is inside the breaking distance but cannot start a new pair.

A moving four-face fan, a sphere and a capsule run through 12 prescribed
placements, with six insertion orders and two envelope settings. Their
masks exclude direct contact between the two probes. The fixture changes
the capsule orientation, moves the fan clear of both probes and returns
it to contact. Native Rust and Wasm match the C++ order, gap, witnesses
and normal to 1e−14 across 360 sphere and 432 capsule contacts. There
are 18 empty passes and 108 reported contacts with positive gaps. The
tests restore after each step, then reset all three poses and velocities.
[Filtered free motion](#filtered-probes-on-a-moving-mesh) covers all six
insertion orders and both envelope settings in a separate drop test.

```sh
bash src/tests/rust/mesh-rounded-repeat.sh build out/rounded
diff -u rust/tests/mesh-rounded-repeat.csv out/rounded/rounded.csv
bash src/tests/rust/mesh-sphere.sh build out/sphere dist-runtime
bash src/tests/rust/mesh-capsule.sh build out/capsule dist-runtime
```

### Direct contacts with spheres and capsules

In scalar BB scenes with a mesh and two or more primitives, the tree
supports every combination of sphere, capsule, box and cylinder.
Bullet stores anchors in proxy order except for capsule–box, where
Chrono always puts the capsule first. The public order is cylinder,
box, capsule, sphere, with lower body ID first for ties. Older readers
can reject the new mixed proxy records.

The first fixture covers sphere–box, sphere–cylinder and capsule–cylinder.
A distant four-face mesh selects the tree without touching either
probe. The reference changes insertion order and envelopes, then
prescribes 12 poses for each pair. The 144 calls include 30 empty
passes and 122 contacts, including 14 positive gaps. Eight sphere–box
passes retain two points. Both native Rust and Wasm match ordered C++
witnesses, normals and gaps within 1e−14. For coincident sphere and
cylinder centers the choice of normal depends on the 256-face EPA limit.
Bullet counts the new faces before releasing the faces they replace.
The second fixture covers sphere–sphere, sphere–capsule, capsule–capsule
and capsule–box. Sphere pairs clear old points on every call. Capsule
pairs can retain contacts between calls, including at coincident centers.
At a 1/32 m gap the sphere–capsule pair reports a retained contact, while
two capsules exceed their combined reporting margin. The 256 calls
include 84 empty passes and 222 contacts, 20 with positive gaps. Native
Rust and Wasm match C++ contact order, witnesses, normals and gaps within
1e−14. Both targets also produced byte-identical checkpoints for all 400
calls across the two fixtures. These tests prescribe the motion. The
[stack drops](#rounded-stacks-on-a-four-face-floor) exercise the same pairs in free motion.

```sh
bash src/tests/rust/mesh-direct-rounded.sh build out/direct-rounded
cmp rust/tests/mesh-direct-rounded.csv out/direct-rounded/rounded.csv
bash src/tests/rust/mesh-direct-special.sh build out/direct-special
cmp rust/tests/mesh-direct-special.csv out/direct-special/special.csv
cargo test --locked --test mesh_direct_rounded
node rust/tests/mesh_direct_rounded.mjs dist-runtime/chrono_rs.wasm
```

### Rounded stacks on a four-face floor

Two moving bodies start in contact with each other above a fixed triangle
fan. The lower sphere or capsule also touches the floor. Both interfaces
start with 1/1024 m of overlap. The lower body moves sideways at 0.125 m/s
and down at 0.375 m/s. The upper body falls at 0.75 m/s. Each weighs 2 kg.
The seven pairs above run in both insertion orders, with friction 0 and
0.5, for 128 steps of 1/256 s under gravity. There are no envelopes.

Native Rust and Wasm match the C++ positions, velocities, spins, contact
impulses and ordered witnesses exactly across 3,584 steps and 12,333
contacts. The normalized quaternion error is below 1e−15. Both interfaces
report contacts on 2,170 steps and transfer vertical impulses above
1e−9 N·s on 1,969 steps. The 127,388 BB iterations include one iteration
on each of 428 empty steps. All three implementations reach the 300
iteration limit on the same 55 steps. Matching the limit does not
establish convergence.

The compact CSV used by the native and Wasm suites records each step as
the iteration count followed by the ordered lower body IDs (0 for floor,
1 for the lower mover). It also stores the final state of both movers.
Both tests check checkpoint replay. For a full comparison, generate
the three traces and rebuild the compact reference in a scratch directory.

```sh
out="$PWD/out/rounded-drop"
bash src/tests/rust/mesh-rounded-drop.sh build "$out"
CHRONO_ROUNDED_TRACE="$out/native.csv" cargo test --locked --test mesh_rounded_drop
CHRONO_ROUNDED_TRACE="$out/wasm.csv" node rust/tests/mesh_rounded_drop.mjs dist-runtime/chrono_rs.wasm
python3 src/tests/rust/mesh-rounded-drop.py "$out" --fixture "$out/summary.csv"
cmp rust/tests/mesh-rounded-drop.csv "$out/summary.csv"
```

### Rolling and spinning on a four-face floor

Two more runs repeat all 28 stacks with rolling resistance of 1/128 m
and spinning resistance of 1/256 m. The first applies both lengths to
every body. The second leaves the top body free of resistance, so the
upper interface uses three rows and the floor interface uses six.
Chrono reports and solves all three-row contacts first, preserving
manifold order within each group. The dispatcher retains its own slot
order when material properties change.

| Interfaces with resistance | Steps | Contacts | BB iterations | Steps at 300 iterations | Both interfaces loaded |
|---|---:|---:|---:|---:|---:|
| Both | 3,584 | 12,295 | 252,492 | 555 | 1,939 |
| Floor only | 3,584 | 12,079 | 183,623 | 289 | 1,933 |

Across the 7,168 additional steps, native Rust and Wasm match C++
positions, velocities, angular velocities, linear impulses, ordered
contact geometry and iteration counts exactly. Normalized quaternion
errors stay below 1e−15. In 844 steps the solver reaches its iteration
limit. The scalar solver also reproduces the iteration counts for the
[high-speed sphere on a box](#sustained-mixed-friction).

The coupled solver uses Chrono's global Y reference to construct the
contact plane, rotates pure torque rows into body coordinates and
reduces each six-component body contribution separately. The C++
generator checks the contact couples against their bounds. The trace
compares net linear impulses and both angular velocities. It does not
compare individual torque multipliers. These scenes omit cohesion,
joints and moving floors.

### Compliant stacks on a four-face floor

The compliant run repeats the 28 stacks with resistance at both
interfaces. Each surface has normal and tangential compliance of
1/32768 and 1/65536 m/N, rolling and spinning compliance of
1/131072 and 1/262144 rad/(N·m), and damping time 1/64 s.

Chrono selects the smallest projected gradient norm before dividing by
the initial norm to test convergence. In the two-capsule stack with
friction 0.5 and the floor inserted first, candidates 185 and 207 at
zero-based step 51 have different norms but identical relative residuals
after rounding. Selecting 185 changes the iteration count at step 93
from 63 to 64. The fixture checks that count and the final motion.

The 3,584 steps cover 16,466 contacts and 250,277 solver iterations.
Both interfaces have contacts on 3,536 steps and carry vertical impulses above
1e−9 N·s on 3,440. Native Rust and Wasm reproduce the C++ ordered contact
geometry, positions, velocities, spins, net linear impulses and iteration
counts exactly. All three runs hit the iteration limit on the same 373
steps. The comparison checks replay accuracy even on those steps.

Run the three resistance comparisons from the repository root.

```sh
out="$PWD/out/rolling"
for mode in resistance mixed-resistance compliant; do
    bash src/tests/rust/mesh-rounded-drop.sh build "$out/$mode" "--$mode"
done
export CHRONO_RESISTANCE_TRACE="$out/resistance/native.csv"
export CHRONO_MIXED_TRACE="$out/mixed-resistance/native.csv"
export CHRONO_COMPLIANT_TRACE="$out/compliant/native.csv"
cargo test --locked --test mesh_rounded_drop
export CHRONO_RESISTANCE_TRACE="$out/resistance/wasm.csv"
export CHRONO_MIXED_TRACE="$out/mixed-resistance/wasm.csv"
export CHRONO_COMPLIANT_TRACE="$out/compliant/wasm.csv"
node rust/tests/mesh_rounded_drop.mjs dist-runtime/chrono_rs.wasm
unset CHRONO_RESISTANCE_TRACE CHRONO_MIXED_TRACE CHRONO_COMPLIANT_TRACE
for mode in resistance mixed-resistance compliant; do
    python3 src/tests/rust/mesh-rounded-drop.py "$out/$mode" --fixture "$out/$mode/summary.csv"
    cmp "rust/tests/mesh-rounded-drop-$mode.csv" "$out/$mode/summary.csv"
done
```

### Cohesive stacks on a four-face floor

These 28 stacks use a cohesion impulse of 1/256 N·s per contact on all
three bodies, with zero compliance and no rolling or spinning resistance.
The C++ callback checks the friction cone after adding cohesion to the
normal impulse. The comparison also checks the lower bound on vertical
impulse at each interface using its measured contact normals.

Over 3,584 steps, 623 carry a negative vertical impulse below −1e−9 N·s
at one or both interfaces. Both interfaces have contacts on 2,323 steps.
Native Rust and Wasm match the C++ positions, velocities, spins, linear
impulses, ordered geometry of 12,526 contacts and all iteration counts.
The solver takes 809,347 iterations and reaches its 300-iteration limit
on 2,684 steps. These results verify replay of the best available
iterate. They give limited evidence about converged motion.

```sh
out="$PWD/out/cohesive"
bash src/tests/rust/mesh-rounded-drop.sh build "$out" --cohesive
CHRONO_COHESIVE_TRACE="$out/native.csv" cargo test --locked --test mesh_rounded_drop cohesion
CHRONO_COHESIVE_TRACE="$out/wasm.csv" node rust/tests/mesh_rounded_drop.mjs dist-runtime/chrono_rs.wasm
python3 src/tests/rust/mesh-rounded-drop.py "$out" --cohesive --fixture "$out/summary.csv"
cmp rust/tests/mesh-rounded-drop-cohesive.csv "$out/summary.csv"
```

### Rolling and spinning on a freely moving mesh

In the mobile version of the 28 stacks, the four-face mesh starts at
rest and moves under gravity and contact loads. Its mass is 2 kg and
each principal moment is 1 kg·m². All three bodies have rolling and
spinning resistance. The trace records the mesh state after the two
primitive states and its impulse after their impulses. The comparison
checks the momentum change of each body and requires the vector sum
of contact impulses to stay below 1e−9 N·s in magnitude.

Native Rust and Wasm match the C++ positions, velocities, spins,
impulses, ordered geometry and iteration counts over 3,584 steps.
There are 988 contacts across 466 steps, with both interfaces active
on 158 steps. Both interfaces transfer vertical impulses above
1e−9 N·s on the initial step of each stack. The remaining 3,118
contact-free steps exercise free flight after separation. The solver takes 8,156
iterations in total. Fourteen solves reach the 300-iteration limit.

```sh
out="$PWD/out/mobile"
bash src/tests/rust/mesh-rounded-drop.sh build "$out" --mobile
CHRONO_MOBILE_TRACE="$out/native.csv" cargo test --locked --test mesh_rounded_drop mobile
CHRONO_MOBILE_TRACE="$out/wasm.csv" node rust/tests/mesh_rounded_drop.mjs dist-runtime/chrono_rs.wasm
python3 src/tests/rust/mesh-rounded-drop.py "$out" --mobile --fixture "$out/summary.csv"
cmp rust/tests/mesh-rounded-drop-mobile.csv "$out/summary.csv"
```

### Filtered probes on a moving mesh

The same seven shape combinations as the mobile stacks start side by
side, 0.25 m apart. Both probes belong to family 1 and exclude their own
family. Their shapes can overlap while each contacts the free four-face
mesh independently. All three bodies have rolling and spinning resistance.
Each combination runs with two friction settings, six insertion orders
and two envelope settings. This gives 168 trajectories of 128 steps at
1/256 s. The padded runs use a 1/512 m mesh envelope and 1/256 m probe
envelopes.

| Envelopes | Contacts | Positive gaps | Steps with contact | Steps with both probes in contact | BB iterations |
| --- | ---: | ---: | ---: | ---: | ---: |
| Zero | 1,482 | 1,062 | 810 | 288 | 27,756 |
| Padded | 3,696 | 3,276 | 1,326 | 954 | 27,756 |

In C++, changing the envelopes shifts body positions by less than
3.71e−8 m at matching steps, shapes, friction and insertion order. With
envelopes held constant, changing from forward insertion to any other
order shifts positions by less than 7.14e−15 m.

Native Rust and Wasm match the C++ positions, velocities, spins, impulses,
ordered contact geometry and iteration counts over 21,504 steps. The
orientation tolerance is 1e−15 after normalizing the C++ quaternion.
Both probes receive vertical impulses above 1e−9 N·s on the first step
of each trajectory. In each envelope setting 54 solves reach the
300-iteration cap, so matching results do not establish convergence
for those solves.

```sh
out="$PWD/out/filtered"
bash src/tests/rust/mesh-rounded-drop.sh build "$out" --filtered
CHRONO_FILTERED_TRACE="$out/native.csv" cargo test --locked --test mesh_rounded_drop filtered
CHRONO_FILTERED_TRACE="$out/wasm.csv" node rust/tests/mesh_rounded_drop.mjs dist-runtime/chrono_rs.wasm
python3 src/tests/rust/mesh-rounded-drop.py "$out" --filtered --fixture "$out/summary.csv"
cmp rust/tests/mesh-rounded-drop-filtered.csv "$out/summary.csv"
```

### Connected triangles against boxes

`src/tests/rust/mesh-box.sh` compares 2,880 placements against ChSystemNSC, including sharp boxes and boxes with a 0.01 m safe margin, both insertion orders, swept sheets, positive envelopes, seams and rotated supports. The script checks the C++ and Wasm data separately against analytical geometry and reports differences between engines. A passing run does not imply identical Bullet contact sets.

Rigid systems and URDF now apply mesh sweep to boxes. Rigid systems support an optional internal rounding radius for mesh–box contact. A zero radius preserves sharp corners. Coupled NSC selects one point per active triangle. GJK finds separated features. For penetration the separating axis determines depth, and an adapted single-precision Bullet EPA search selects among tied supports. Invalid or ambiguous simplex results fall back to geometric features. The default solver retains reduced coplanar patches.

- All 2,624 placements away from the cutoff agreed with analytical detection and per-triangle counts, including eight tilted supports within the additional contact breaking distance. All 1,008 checks of separated parallel witnesses passed. Maximum Wasm gap error against analytical geometry was below 2.24 × 10⁻¹⁶ m. Native and Wasm replay impulses agreed within 3.20 × 10⁻¹⁴ N s.
- Contact presence differences fell from 806 to 158. Bullet alone reported two cases, Wasm alone reported 156, and 71 differences occurred at the exact cutoff. Among 1,672 placements active in both engines, 18 differed in multiplicity. Maximum differences on these shared active cases were below 6.25 × 10⁻⁵ m in gap, 0.628 N s in normal impulse and 1.621 rad/s in angular velocity. Across all cases a missed contact can change impulse by 13 N s.
- Open work includes feature ties, seam reduction, finite-precision cutoff and refresh behavior, and sustained sliding. Reversing insertion order in Bullet itself changed contact counts in 62 of 1,440 pairs. Use the reference CSV to distinguish those cases from analytical discrepancies.

### Connected triangles against cylinders

`src/tests/rust/mesh-cylinder.sh` compares 2,880 ChSystemNSC placements with Wasm. It varies cap, barrel and tilted rim supports, mesh sweep, cylinder rounding, collision envelopes, seams and insertion order. It also checks the analytical gap and the location of separated witnesses.

Rigid systems and URDF link contacts apply mesh sweep to cylinders. Rigid systems can round the cylinder rim for mesh contacts. The default solver reduces contacts across connected coplanar patches. Coupled NSC selects one support per active triangle. The solver uses geometric distances for separated cores and shares the box GJK and EPA code to select among tied supports. The child bounds and contact breaking threshold matter for tilted contacts near the detection cutoff.

- All 2,624 placements away from the cutoff matched analytical contact presence and counts, including eight beyond the nominal band. All 1,008 parallel and 204 tilted witness checks passed. Maximum analytical depth error was below 9.81 × 10⁻¹⁷ m. Native and Wasm agreed on counts and within 1.60 × 10⁻¹⁴ N s on normal impulse.
- Contact presence differences fell from 791 to 185. Bullet alone reported eight contacts and Wasm alone reported 177. Of the 185 differences, 104 occurred at the cutoff. Of 1,653 placements active in both engines, 32 differed in multiplicity on seams. Maximum shared-case differences were below 0.001487 m in gap and 1.852 rad/s in angular velocity. Seven underside tangencies with nearly horizontal Bullet normals accounted for the largest normal impulse differences, up to 8 N s.
- Open work includes seam multiplicity, near-cutoff decisions, ambiguous normals and sustained rolling. Reversing insertion order changed Bullet counts for 53 of 1,440 pairs. Wasm counts were unchanged.

### Contact retention near the detection limit

The single-precision Bullet callback traces separate initial contact generation, manifold refresh and Chrono reporting. Each trial contains a fixed mesh and one moving primitive. Native Rust and Wasm both reproduced the local points, refreshed world points, normal distances, squared transverse displacement and filtering decisions exactly for all 4,383 recorded contacts. The 5,760 final counts agree when starting from the C++ witnesses.

| Shape and placement | Trials | Bullet starts | Retained | Reported by C++ | Rust analytical contacts |
|---|---:|---:|---:|---:|---:|
| Box away from cutoff | 2,624 | 1,944 | 1,839 | 1,839 | 1,944 |
| Cylinder away from cutoff | 2,624 | 1,944 | 1,831 | 1,831 | 1,944 |
| Box at cutoff | 256 | 264 | 260 | 209 | 296 |
| Cylinder at cutoff | 256 | 231 | 230 | 188 | 298 |

Away from the cutoff the Rust count agrees with the initial count in every trial. All 218 losses came from transverse drift at zero breaking threshold. They account for 103 box and 111 cylinder count differences. At the cutoff five contacts failed refresh and 93 more failed Chrono's strict safe-margin test. The initial counts also differ there. The separate scalar query below generates the initial witnesses before refresh. Refreshing the analytical points directly can remove valid contacts. The default mode retains the analytical path.

To reproduce from the checkout root, prepare a shared scalar Chrono_core build and a Wasm runtime. Use a separate directory for each shape. The trace uses one contact per child manifold and observes one step.

```sh
for shape in box cylinder; do
    bash src/tests/rust/mesh-$shape.sh build out/$shape dist-runtime
    bash src/tests/rust/mesh-refresh.sh build out/refresh/$shape "$shape"
    python3 src/tests/rust/mesh-refresh.py "$shape" out/refresh/$shape out/$shape
done
cargo build --locked --lib
rustc --edition 2021 --extern chrono_rs=target/debug/libchrono_rs.rlib src/tests/rust/mesh-refresh-native.rs -o out/refresh/replay
(cd out/refresh && ./replay && node ../../src/tests/rust/mesh-refresh-wasm.mjs ../../dist-runtime)
```

### Generating separated-core witnesses

The Rust and Wasm replays below start from the triangle vertices, primitive dimensions and poses in the previous fixtures. They use the C++ callback rows only for comparison. The fixture-specific condition `bare + margin > 0` selects 2,160 placements per shape. It agreed with detector method 1 for all recorded starts in this dataset. It is not a general test for arbitrary orientations.

| Shape | Generated | Retained after refresh | Reported |
|---|---:|---:|---:|
| Box | 1,349 | 1,325 | 1,274 |
| Cylinder | 1,306 | 1,288 | 1,246 |

All 2,655 initial point pairs, normal components and signed distances matched exactly. Neither target generated missing or extra points in these trials. Both also matched the cached local coordinates and subsequent refresh decisions. The standalone query requires a positive separating plane and defers very close cores to a penetration query. Of the other 1,728 recorded contacts, 1,408 involved intersecting cores and 320 involved exact core tangency.

```sh
rustc --edition 2021 --extern chrono_rs=target/debug/libchrono_rs.rlib src/tests/rust/mesh-separated-native.rs -o out/refresh/separated
(cd out/refresh && ./separated && node ../../src/tests/rust/mesh-separated-wasm.mjs ../../dist-runtime)
```

### Generating penetrating and tangent contacts

`TrianglePair::scalar_contact` and `world.scalarTriangleContact` also handle intersecting and touching cores. The scalar detector compares the distance and penetration witnesses, checks the normal against both support planes and keeps the chosen point on B when the normal flips. Of 1,728 penetration queries in the C++ traces, 1,408 involved intersecting cores and 320 involved exact tangency. Ten tangent cylinders retained the GJK result and another ten reversed the penetration normal.

Run both full replays from the checkout root after generating the fixtures and compiling the replay above. Append `--verbose` to print unmatched witnesses.

```sh
(cd out/refresh && ./separated --all && node ../../src/tests/rust/mesh-separated-wasm.mjs ../../dist-runtime --all)
```

| Shape | Placements | Generated | Retained after refresh | Reported |
|---|---:|---:|---:|---:|
| Box | 2,880 | 2,208 | 2,099 | 2,048 |
| Cylinder | 2,880 | 2,175 | 2,061 | 2,019 |

Both native Rust and Wasm matched all 4,383 contacts exactly, with zero missing or extra witnesses. The comparison checks initial points, normal, depth, local anchors, refreshed positions, transverse drift and reporting decisions. It treats each compound's contacts as an unordered set. These one-step fixtures do not test persistent manifold replacement, broad-phase ordering or solver impulses.

### Scalar contacts in the rigid solver

Native Rust and Wasm matched the C++ counts in all 5,760 placements. All 2,048 box and 2,019 cylinder contacts had identical depths and effective radii. Maximum absolute errors across both targets were 6.94e-18 m for point coordinates, 3.34e-16 for normal components, 2.77e-12 N·s for normal impulse, 1.39e-12 m/s for normal speed and 1.18e-12 rad/s for angular velocity components.

Set `System.mesh_contact_mode` to `MeshContactMode::Scalar` or call `world.setMeshContactMode("scalar")`. The mode uses the scalar generator, refresh and strict safe-margin test in the box and cylinder narrow phase. A small allowance in the sweep prevents double-precision bounds from dropping contacts at rotated tips. The solver receives mesh-first witnesses with the envelopes removed.

The replays below reconstruct each scene from `raw.csv`, query reported contacts, then advance the frictionless coupled NSC simulation by 1/64 s. They require matching counts per scene, geometry within 1e-12 and normal impulse, normal speed and angular velocity components within 1e-9 of C++. They also check momentum balance. These are single-step results. Compound contact ordering and large-coordinate accuracy remain open.

```sh
rustc --edition 2021 --extern chrono_rs=target/debug/libchrono_rs.rlib src/tests/rust/mesh-scalar-native.rs -o out/refresh/scalar
(cd out/refresh && ./scalar && node ../../src/tests/rust/mesh-scalar-wasm.mjs ../../dist-runtime)
```

### Repeated mesh contacts and persistent manifolds

Chrono clears a triangle–convex manifold before inserting a new point in `cbtConvexConvexAlgorithm.cpp`. Its triangle–triangle algorithm in `ChCollisionAlgorithmsBullet.cpp` also clears the manifold on each pass. The scalar mesh mode follows that behavior.

The repeated-motion fixture tracks the C++ manifold callbacks over 16 scenes of 80 steps each. Each scene holds the pose for 16 steps and then slides forward and back, with both body orders, box and cylinder probes, and zero and positive breaking thresholds. The same manifold object survived each scene. Its previous contact was cleared before insertion on 1,128 steps. Of 1,280 new contacts, 137 failed refresh and 1,143 were reported. Both native and Wasm matched the reported count on every step. The largest witness or normal component error was below 2.23e-16 and the largest normal impulse error was below 1.74e-11 N·s. Prescribing poses isolates collision history from accumulated integration error. The next comparison allows the poses to evolve freely.

For pairs that retain history, `geometry::ContactManifold` and `world.updateContactManifold` reproduce the geometric cache separately. The direct Bullet fixture contains ten resets, 506 offers and 58 refresh-only updates. Native Rust and Wasm matched all 2,128 stored point records exactly, including slot order and signed distance. The cases include 448 full-cache evictions, a moving frame where the previous depth controls replacement, and a collinear patch where all area scores vanish. The query does not track friction impulses, material data or callback lifetimes.

Run from the checkout root with a shared scalar Chrono_core build, a native Rust library and a Wasm runtime.

```sh
bash src/tests/rust/mesh-cache.sh build out/cache
bash src/tests/rust/mesh-repeated.sh build out/cache dist-runtime
for name in cache repeated; do
    rustc --edition 2021 --extern chrono_rs=target/debug/libchrono_rs.rlib src/tests/rust/mesh-$name-native.rs -o out/cache/$name-replay
done
out/cache/cache-replay out/cache/cache.csv
node src/tests/rust/mesh-cache-wasm.mjs dist-runtime out/cache/cache.csv
out/cache/repeated-replay out/cache/steps.csv
```

### Free-running triangle impacts

A box or cylinder starts 0.0625 m above the swept triangle with a horizontal speed of 0.25 m/s. The coupled frictionless NSC solve uses gravity of 9.81 m/s², both insertion orders and two primitive envelopes. Each scene runs for one second at 256 Hz. A second replay restarts from the C++ pose and velocities before each step to isolate single-step errors.

| Primitive | Envelope (m) | Reported steps, mesh first | Reported steps, primitive first |
|---|---:|---:|---:|
| Box | 0 | 34 | 47 |
| Box | 0.015625 | 232 | 232 |
| Cylinder | 0 | 110 | 136 |
| Cylinder | 0.015625 | 232 | 232 |

Native Rust and Wasm matched C++ contact presence on all 2,048 steps in each replay. Across both targets the free-running peak errors were below 6e-15 m in position, 2.1e-13 m/s in velocity, 2.4e-13 rad/s in angular velocity and 6.2e-13 N·s in normal impulse. These measurements apply to the tested scalar build and scenes. The shared-edge comparison below adds simultaneous supports.

With the positive envelope, the detector reports a 0.0175933837890625 m physical gap on step 24 (zero-based). The first positive impulse occurs on step 28. The scalar sweep now includes the smaller breaking distance. For frictionless BB contact systems without joints or cohesion, Rust computes the impulse contribution separately from the free velocity and differences successive gradients as in ChSolverBB. Previously a rounding difference changed a cylinder support point after several dozen steps.

```sh
bash src/tests/rust/mesh-flight.sh build out/flight dist-runtime
rustc --edition 2021 --extern chrono_rs=target/debug/libchrono_rs.rlib src/tests/rust/mesh-flight-native.rs -o out/flight/native
(cd out/flight && ./native)
python3 src/tests/rust/mesh-flight.py out/flight
```

### Frictional box and cylinder drops

The same eight scenes run at two nonzero Coulomb coefficients. The replay reconstructs the three components of the impulse from the change of momentum after subtracting gravity, compares the normal and tangential impulses and checks the friction cone. A loaded step has a normal impulse above 1e-9 N·s. The limit count includes loaded steps within 1e-9 N·s of the cone boundary.

| Coefficient | Reported steps | Loaded steps | At friction limit | Peak position error (m) | Peak tangential impulse component error (N·s) |
|---|---:|---:|---:|---:|---:|
| 0.5 | 1,245 | 1,208 | 4 | < 6.84e-15 | < 8.36e-15 |
| 0.03125 | 1,176 | 1,146 | 1,132 | < 1.38e-12 | < 1.36e-11 |

Both targets matched contact presence on all 4,096 free-running steps and on all 4,096 restarts from C++ states. The table reports the worst free-running component errors across native Rust and Wasm. The two settings exercise different parts of the cone. The higher coefficient mostly permits impulses inside the cone. At the lower coefficient the tangential impulse reaches the bound on nearly every loaded step.

After compiling the native replay above, run from the checkout root with a separate output directory per coefficient.

```sh
for mode in friction slide; do
    bash src/tests/rust/mesh-flight.sh build "out/$mode" dist-runtime "--$mode"
    (cd "out/$mode" && ../flight/native flight.csv "--$mode")
    python3 src/tests/rust/mesh-flight.py "out/$mode" "--$mode"
done
```

### Two simultaneous supports on a shared edge

The frictionless drop starts over the diagonal of a two-triangle square and moves along it at (0.25, −0.25, 0) m/s. The eight runs cover both insertion orders, two envelopes and both shapes. Across 2,048 steps, Chrono reported 744 steps without contact, 252 with one contact and 1,052 with two. The comparator checks both witnesses in reporting order, the magnitude and vertical component of the combined impulse, and all three components reconstructed from momentum.

With a 0.015625 m envelope both faces first report on step 25 and load on step 28. The compound checks each child's bounds in local and world coordinates before invoking the convex solver. The two-leaf tree visits the last child first.

### Scalar boxes and cylinders on a four-face fan

For a unit square divided around its center, Bullet visits triangles
3, 2, 1, 0. Moving only the shared vertex to (17/32, 1/2, 0) changes
the order to 1, 3, 2, 0. The scalar box and cylinder paths query the
same local tree as a single triangle against a compound mesh. Tree
construction and traversal draw from the shared mesh work budget.

Both insertion orders and both fan layouts are covered for each shape.
Native Rust and Wasm compare all 32 ordered contacts in
`rust/tests/mesh-primitive-order.csv` with absolute error below 1e−14
for both witness positions, the unit normal and signed gap. The repeated-pass
fixture adds 160 calls across 16 scenes, with and without rounding and
collision envelopes. It compares 504 ordered contacts at the same tolerance
and includes 16 empty passes after lifting the primitive clear. Rust runs
both continuously and with a checkpoint restart after each step. Wasm
restarts after each step. Both reset the moving body's pose and rates
before querying, since C++ calls collision detection without integrating.

On the centered fan, moving left and returning changes the order from
3, 2, 1, 0 to 3, 2, 0, 1. Moving right and returning changes it again to
1, 2, 0, 3. Bullet allocates new slots before releasing separated children
in face ID order. The last slot fills each hole. Each visited triangle
starts with a fresh manifold. A child missed by the local tree can retain
a witness while its world bounds still overlap, covered separately by a
tilted-sheet Rust test. These isolated pairs do not establish global
dispatcher order for scenes mixing meshes and primitives.

Regenerate the reference with a shared Chrono build and compare it with
the checked-in data.

```sh
bash src/tests/rust/mesh-primitive-order.sh build out/fan-order
diff -u rust/tests/mesh-primitive-order.csv out/fan-order/order.csv
bash src/tests/rust/mesh-primitive-repeat.sh build out/fan-repeat
diff -u rust/tests/mesh-primitive-repeat.csv out/fan-repeat/repeat.csv
```

### A box and cylinder sharing one mesh

Both probes start on the centered fan described above. They belong to
family 1 and their masks exclude that family, so they touch only the
floor. Moving the box left removes its contact with triangle 1. With the
floor inserted first, then the box and cylinder, the cylinder's contact
with triangle 0 takes that slot. The new sequence is box 3, box 2,
cylinder 0, box 0, cylinder 3, cylinder 2, cylinder 1. Sorting contacts
within each body pair alone would put box 0 in the third slot.

The C++ fixture covers all six insertion orders and nine placements per
order. In 36 of the 54 collision passes, contacts from one pair appear
between contacts from the other. The Rust and Wasm tests compare the
body IDs, gap, witnesses and normal for 384 contacts in sequence, with
absolute tolerance 1e−14 for the scalar components. They repeat from
checkpoints after each step. These checks prescribe the poses and rates.
They do not measure long-term motion or primitive-to-primitive impacts.

For scalar BB contact, the global tree requires at least two colliders with valid
collision families. A collider can be a nonempty mesh, sphere, capsule, box
or cylinder. A mesh with one box or cylinder now retains its tree
before a third body joins. Checkpoints written at this stage require
a reader that supports these two-body tree records.

Adding fixed bodies without shapes before, between and after the three
colliders leaves all 3,204 C++ reference rows byte-identical. Run
`bash src/tests/rust/mesh-mixed-direct.sh BUILD OUT` to compare the four
traces with and without these anchors. Native Rust and Wasm replay both
layouts in `mesh_mixed_direct.rs` and `mesh_mixed_repeat.mjs`. For each
layout they match 3,204 ordered contacts over 360 prescribed passes.
The tests check body IDs, gap, both witnesses and normal, restoring
checkpoints between passes. They do not compare free trajectories.

The independent Rust and Wasm
tests in `sparse_collision.rs` and `sparse_collision.mjs` compare each
runtime with its own dense control during insertion, filter changes and
checkpoint replay. Sparse trees use the `MT04` checkpoint record. Leaves
use compact indices while contact pairs and filter edits use public body
IDs. Older readers reject this record.

The insertion probes in `mesh-mixed-repeat.sh` and `mesh_contact_mode.mjs`
start with one mover on a two-triangle sheet and then add another
mover of the same shape. C++ explicitly binds the new body after system
initialization. For boxes and cylinders, the original mover keeps its
first two contact slots and the new one occupies the next two. Native
and Wasm tests restore checkpoints before insertion and again before
the next step. The original six insertion orders still produce the same
384 reference contacts.

A cylinder uses the rotated bounds of its enclosing box in the tree.
This preserves empty triangle slots that a tighter bound could discard.

```sh
bash src/tests/rust/mesh-mixed-repeat.sh build out/fan-mixed
diff -u rust/tests/mesh-mixed-repeat.csv out/fan-mixed/mixed.csv
```

### Direct box–cylinder contacts on the fan

With all masks enabled and 1/128 m rounding on both probes, Chrono
reports 570 contacts over six insertion orders and 11 placements each.
The box and cylinder account for 264 and 246 floor contacts respectively.
The other 60 contacts are between the probes. The comparison checks the
ordered body IDs, signed gaps, both witnesses and normals at the same
tolerance as the filtered scene, including checkpoint restarts.

For example, after approaching the box from the left, moving both centers
to the middle of the fan produces two direct points. The earlier point
survives with a gap near −0.43743 m and the new point has a gap near
−0.31248 m. Repeating that pose after separating the bodies produces
only the second point. The convex algorithm refreshes old points after
inserting the new candidate. The optional `PD01` checkpoint record keeps
these points in proxy order. The public hit always lists the cylinder
first. The test prescribes poses, so it does not establish free-motion
agreement for these impacts.

A separate jump fixture compares 228 more ordered contacts across 30
passes. Moving the cylinder from x = 0.5 m to x = 4 m after deep overlap
can leave a stale point with a signed gap of −3.93743 m. The old normal
still points into the box and the broadphase checks only part of the
proxy cache on an update. In the two floor-last orders, cleanup reaches
the separated pair immediately. The other four orders keep the point
through both checks at x = 4 m. Both targets reproduce this C++ behavior.
The prescribed jump is unsuitable for physical impact calculations.

```sh
bash src/tests/rust/mesh-mixed-direct.sh build out/fan-direct
diff -u rust/tests/mesh-mixed-direct.csv out/fan-direct/direct.csv
diff -u rust/tests/mesh-mixed-jump.csv out/fan-direct/jump.csv
```

### Two boxes or two cylinders on the fan

The same C++ generator also places two unequal boxes or two unequal
cylinders on the four-face floor. Each pair runs through 11 placements in
six insertion orders, first aligned and then with the second shape rotated
by 0.125 rad around Z for boxes or Y for cylinders. Both shapes have a
1/128 m safe margin and zero envelope.

| Pair | Floor contacts | Direct contacts | Total |
| --- | ---: | ---: | ---: |
| Two boxes | 1,020 | 312 | 1,332 |
| Two cylinders | 966 | 108 | 1,074 |

The box detector tests the six face axes and nine edge cross products.
It clips the incident face against the reference face or selects the
closest points on the supporting edge lines. On the aligned slide, reversing
the two boxes can reduce the direct contact count from four to three.
The cylinder pair uses the same scalar convex solver as the box–cylinder
pair. Both routines refresh the existing manifold after inserting new
candidates. The public contact lists the lower body ID first for like
shapes even when a filter change reverses proxy order.

Native Rust and Wasm compare the body IDs, gap, witnesses and normal
in C++ order with a 1e−14 absolute tolerance, including restarts. These
controlled placements do not test long-term motion.

```sh
bash src/tests/rust/mesh-mixed-direct.sh build out/fan-direct
diff -u rust/tests/mesh-mixed-boxes.csv out/fan-direct/boxes.csv
diff -u rust/tests/mesh-mixed-cylinders.csv out/fan-direct/cylinders.csv
```

### Sliding along a shared edge

The frictionless BB solver now sums squared gradient differences in the order used by Eigen on the reference SSE2 build. With sequential summation the cylinder's support changed at step 190 despite agreement on independent restarts. Native Rust and Wasm now match all 2,356 ordered contacts on both the free trajectories and the restarts. Peak free-running errors were below 4e-15 m in position, 9e-13 rad/s in angular velocity and 5e-13 N·s per net impulse component.

After building the native replay as above, run

```sh
bash src/tests/rust/mesh-flight.sh build out/seam dist-runtime --seam
(cd out/seam && ../flight/native flight.csv --seam)
python3 src/tests/rust/mesh-flight.py out/seam --seam
```

### Friction on two simultaneous supports

Across 16 uninterrupted shared-edge drops, native Rust and Wasm matched the
C++ positions, linear velocities and world angular velocities exactly at
every step. Both targets matched all 4,828 ordered contacts and every active
BB iteration count. The maximum absolute component differences were below
4.23e-15 for public quaternions and 2.23e-16 for contact geometry.

| Coefficient | Steps | Contacts | Active solves | Calls reaching 300 iterations |
|---|---:|---:|---:|---:|
| 1/32 | 2,048 | 2,350 | 1,282 | 66 |
| 0.5 | 2,048 | 2,478 | 1,414 | 198 |

At revision `9e527d2`, the high-friction box had 66 mismatched contact counts.
Reconstructing the quaternion derivative from public spin each step changed
the local angular velocity by a few bits. The coupled sliding path now keeps
the raw rotation and derivative for the next step, including torque-free
flight between impacts. The public orientation stays normalized. A checkpoint
taken immediately after the first impact reproduces the remaining 226 steps
byte for byte. Direct edits to orientation or spin invalidate the saved pair.

For the zero-envelope box at step 29 with friction 0.5, the reference solver hits its 300-iteration limit. It selects iteration 208 (zero-based) with a relative projected residual of about 1.10944e-7. Both targets now reproduce this residual and the resulting velocity. The regression checks that the solver still reports nonconvergence. Matching this impact required constructing the tangent axes from the global Y direction, forming both moment arms and contact directions in local coordinates, and matching the different summation orders Eigen uses for a six-component rigid-body row and a dynamic solver vector.

Run the continuous comparison with the original iteration trace. The
`--continuous-reference` check reads counts from the trace. The simulated
world receives only the initial state of each trajectory. The C++ fixture
checks each contact's friction cone independently, and the port replays
check combined impulses against momentum.

```sh
bash src/tests/rust/mesh-bb.sh build out/bb
for mode in seam-slide seam-friction; do
    bash src/tests/rust/mesh-flight.sh build "out/$mode" dist-runtime "--$mode"
    (cd "out/$mode" && ../flight/native flight.csv "--$mode")
    python3 src/tests/rust/mesh-flight.py "out/$mode" "--$mode" --continuous-reference out/bb/bb.csv
    python3 src/tests/rust/mesh-flight.py "out/$mode" "--$mode" --cross-exact
done
```

### Restarting both implementations from the same state

A fresh C++ world can produce a different result from continuing the original
C++ world. The trajectory exports a quaternion and world spin. Restarting
normalizes the quaternion and reconstructs its derivative from spin. At step
213 of the zero-envelope box with friction 0.5, the uninterrupted run took
276 iterations and the C++ restart took 240. Both ports match each run
when initialized the same way. The default comparison also checks fresh
restarts against the uninterrupted trace. This deliberately different
initialization still exceeds 1e-9 at friction 0.5, with a peak angular
velocity difference of about 3.40e-7 rad/s. Use the two separate reference
checks to compare equivalent initial states.

The coupled solver now forms local angular velocity via the quaternion
derivative and Chrono's Gl matrix. It preserves already unit-length inputs
within machine epsilon, uses the rotation-vector increment and converts
solved local spin to world coordinates at the new pose. Scalar mesh contacts
use Chrono's reciprocal-length scaling before removing the envelopes.

| Friction | Independent restarts | Active solves | Largest component difference |
|---|---:|---:|---:|
| 1/32 | 2,048 | 1,282 | 4.45e-16 or less |
| 0.5 | 2,048 | 1,414 | 3.34e-16 or less |

Both targets matched all 4,096 iteration counts, including 70 and 192
calls reaching the limit respectively. The comparison covers state, ordered
contact geometry and combined impulses. The 1,400 contact-free restarts
each took one iteration. Independent restarts do not measure accumulated drift.

After running the two seam replays above, use the original trajectory as
the input for all three fresh worlds. The reference directory contains the
new C++ outputs for comparison.

```sh
bash src/tests/rust/mesh-restart.sh build out/restarts
for mode in slide friction; do
    python3 src/tests/rust/mesh-flight.py "out/seam-$mode" "--seam-$mode" \
        --restart-reference "out/restarts/$mode"
done
```

### Sequential accelerated projected gradient descent

Run `bash src/tests/rust/apgd.sh BUILD OUT` against shared Chrono_core
at `8a86a7b`. Compare `OUT/apgd.csv` and `OUT/apgd-contact.csv` with the
same files under `rust/tests`. The 14 scalar cases mix a bilateral row
and two unilateral rows. The 56 contact cases pair a joint with a
sliding contact and vary cohesion, normal bias and friction. Both sets
include cold and warm starts, fixed budgets and early stopping.
Native Rust and Wasm check velocities, impulses, projected gradient
norms and Chrono's iteration index. The scalar cold start at tolerance
1e-6 and budget 50 returns the same best trial as the fixed 20-step run.

The matrix-free solver follows `ChSolverAPGD`, including its use of
the Schur product alone on line search retries. It uses the maximum
diagonal when the initial displacement to the all-ones vector or its
Schur product vanishes. It stops shrinking the trial step at floating
point resolution. These safeguards avoid division by zero and overflow
at stationary points. The warm cohesive cases exercise the latter guard.
Multicore APGD remains open.

### Sequential APGD rigid contacts

Run `bash src/tests/rust/apgd-rigid.sh BUILD OUT` against shared
Chrono_core at `ea0a979` and compare `OUT/cpp.csv` with
`rust/tests/apgd-rigid.csv`. Repeat with `--resistance` for
`rust/tests/apgd-rigid-resistance.csv`. A 2 kg sphere slides on a
swept triangle with friction 0.5 for 128 steps of 1/512 s. The second
run starts with world spin (0, 1, 0.5) rad/s and adds rolling and
spinning resistance of 1/64 m and 1/128 m. Both runs use 50 cold-start
iterations with zero tolerance.

Compare pre-step witnesses, gap and normal, post-step state, force,
torque and best projected gradient norm. The resistance case keeps a
contact on all steps but produces no load on odd steps 5 through 127
(zero-based). The maximum residual is about 0.075. Matching Chrono's
best trial does not imply convergence. Check restart after 64 steps.

### Sequential APGD with simultaneous mesh contacts

Use `bash src/tests/rust/pjacobi-stack.sh BUILD OUT --apgd` against
Chrono_core at `6bc41ef` and compare `OUT/cpp.csv` with
`rust/tests/apgd-stack.csv`. Repeat with `--apgd-custom` for
`rust/tests/apgd-stack-custom.csv`. Both use the same spinning stack
as the projected Jacobi comparison. Each trajectory spans 64 steps of
1/256 s. Check both moving triangles, all three bodies' loads, impulse
balance and diagnostics. Restart before and after impact at step 22.

With 50 iterations and zero tolerance the contact counts on steps
22–24 are 6, 3 and 3. The best residual on step 22 is about 1.177.
The custom case deliberately uses a loose tolerance of 1.5 with a
20-iteration limit to test early exits. The contact counts on steps
22–26 are 6, 3, 6, 3 and 3. Chrono reports indices 0, 0, 5, 0 and 0,
so the third contact step evaluates six trials. Empty solves return
zero before Chrono resets its iteration counter. The generator uses
the return value and records zero iterations for these empty steps
to avoid carrying the previous impact's counter into free flight.

Unlike the public contact query, the APGD solver needs the mesh pair
in Bullet dispatch order. Reversing the bodies negates one tangent row.
That changes the initial scale computed from the Schur product with an
all-ones vector. At step 22 the reference scale is 1.0656558561041014.
During the default solve Chrono doubles its line search scale to infinity
on iteration 2. Rust uses a zero step when a rejected retry stalls at
machine precision, preserving projection and acceleration without
introducing a nonfinite value.

### Sequential APGD with two mesh supports

Run `bash src/tests/rust/pjacobi-multiple.sh BUILD OUT --apgd` against
Chrono_core at `70e694d`. Compare `OUT/cpp.csv` with
`rust/tests/apgd-multiple.csv`. The sphere touches a triangle floor
and a triangle wall throughout 128 steps of 1/512 s. All four APGD
runs start cold and take 50 iterations with zero tolerance.

| Generator option | Reference in `rust/tests` | Contact order in Chrono |
| --- | --- | --- |
| `--apgd` | `apgd-multiple.csv` | Wall then floor, both resisting rotation |
| `--apgd-mixed` | `apgd-mixed.csv` | Sliding-only floor then resisting wall |
| `--apgd-mixed-wall` | `apgd-mixed-wall.csv` | Sliding-only wall then resisting floor |
| `--apgd-first` | `apgd-first.csv` | Sphere first in both pairs, floor then wall |

The public mesh query always reports witnesses from the mesh toward
the sphere. For a single face, APGD builds its rows in collision proxy
order. The fourth case inserts the sphere first. That changes the
first residual from about 0.14770 to 0.02388 because the initial scale
depends on the signs of the tangent rows. A compound mesh still goes
first against a primitive. Compare sphere state, the three bodies'
loads, contact counts and residuals, then replay from step 64.
The APGD impulses must account for the full linear and angular
momentum changes without the projected Jacobi load correction.

### Sequential projected SOR for scalar and contact rows

Use the shared Chrono_core build at `ad48da2`. Run each script under
`src/tests/rust` with arguments `BUILD OUT --psor` in its own output
directory. Omitting the flag generates the projected Jacobi references.

| Generator | Output | Reference under `rust/tests` | Cases |
| --- | --- | --- | ---: |
| `pjacobi.sh` | `cpp.csv` | `psor-scalar.csv` | 18 |
| `pjacobi.sh` | `boxed.csv` | `psor-boxed.csv` | 32 |
| `pjacobi-contact.sh` | `cpp.csv` | `psor-contact.csv` | 40 |
| `pjacobi-resistance.sh` | `cpp.csv` | `psor-resistance.csv` | 30 |

Compare the final velocities, multipliers, iteration counts, maximum
violations and largest multiplier changes in native Rust and Wasm.
Chrono applies warm impulses before the first sweep. During each sweep
a scalar row updates the velocity immediately. A friction triple shares
one incoming velocity, projects its three multipliers together and then
applies their changes. The angular resistance triple sees the velocity
after the force impulse. Its projection can revise the stored normal
without revising the preceding velocity increment.

### Lumped mass solvers

Run `bash src/tests/rust/lumped.sh BUILD OUT` against a shared Chrono_core
build from `688cd2d`. Compare the three output files with the same names
under `rust/tests`. The C++ variables have identity mass blocks so the
tests distinguish the supplied diagonal from the variable masses.

- `lumped.csv` records six masses, six applied forces and six accelerations
  for four load cases from `ChSolverLumped`.
- `lumped-scalar.csv` covers 18 scalar solves with `ChSolverLumpedPSOR`.
- `lumped-psor.csv` covers 40 joint and sliding contact solves, including
  cohesive contacts, warm starts and early termination.

The constrained traces follow the scalar and contact PSOR layouts above.
Compare velocities, multipliers, iteration counts, maximum violations
and multiplier changes. These references cover supplied rows. Independent
lumped PSOR comparisons for rolling and spinning resistance remain open.

### Explicit structural mesh time integration

Run `bash src/tests/rust/fea-explicit.sh BUILD OUT` with the FEA-enabled
C++ sources at `25fb32f`. Two damped bars connect nodes at x = 0, 1 and
2 m. The first node is fixed. The other two have lumped masses of 4 and
2 kg. The end node carries a constant (1, 2, −0.5) N load without gravity.
Each bar has area 0.25 m², density 16 kg/m³, Young's modulus 400 Pa and
stiffness-proportional damping of 1/64 s.

Compare `rust/tests/fea-explicit.csv` with `OUT/cpp.csv` from ChSolverLumped.
Methods 0–3 are semi-implicit Euler, forward Euler, Heun and classical RK4.
Each row gives method, step, time and the XYZ position and velocity of
each free node. Native Rust and Wasm check 128 steps of 1/128 s per
method with absolute tolerance 10⁻¹² on each state component. This
comparison covers unconstrained bar dynamics with a fixed anchor.
Tetrahedral trajectories need separate C++ checks.

### Projected structural step with a node link

Run `bash src/tests/rust/fea-projected.sh BUILD OUT` with FEA enabled at
`2efe995`. Compare `OUT/cpp.csv` with `rust/tests/fea-projected.csv`.
The two bars above now have separate middle nodes tied by
`ChLinkNodeNode`. The second bar has density 32 kg/m³ and carries the
load at its middle joint end. The three moving nodes have masses 2, 4
and 4 kg. Each of the four explicit methods runs inside
`ChTimestepperExplicitProjected` with stabilization 0.75, recovery speed
1/256 m/s and four cold sweeps of `ChSolverLumpedPSOR`.

Each of 512 rows records method, step, time, three free nodes' positions
and velocities, and the force on the first linked node. Both targets check all components
with absolute tolerance 10⁻¹². All vectors use
world XYZ coordinates. This checks the position correction, velocity
projection and impulse-to-force conversion for a bilateral link.

### Projected node contact with a fixed plane

Run `bash src/tests/rust/fea-plane.sh BUILD OUT` with FEA at `ec05f97`.
Compare `OUT/cpp.csv` with `rust/tests/fea-plane.csv`. A custom C++
collision callback supplies exact plane witnesses to the NSC contact
container. This isolates projection from Bullet collision detection.
A vertical 1 m bar with a fixed top has a 2 kg tip initially at z = 1/8 m.
The tip load changes from (3, 4, −4) N to (0, 0, 8) N after step 64.
The semi-implicit step uses the preceding projection settings and 1/128 s.

Each 128-step trace records friction, step, time, XYZ tip position and
velocity, contact count and XYZ tip reaction. Without friction the tip
contacts the plane on steps 1–61. At friction 0.5 it contacts on steps
1, 3, 6, 11, 19, 32 and 52. At friction 2 the tip sticks through step 64
and unloads on step 65. For restitution, run the same generator with
`--rebound` against the sources at `28c0af9` and compare with
`rust/tests/fea-rebound.csv`. The coefficient is 0.5 and the minimum
rebound speed is 1/256 m/s. The three traces contain 22, 6 and 22
contacts. The first vertical reactions are 6, 6.8 and 6 N.

Native and Wasm tests also check a moving belt and a lifting plane
against analytical impulses. A C++ moving-surface trajectory remains open.

### Projected node contact with a fixed triangle

Run `bash src/tests/rust/fea-plane.sh BUILD OUT --triangle` with the
FEA build at `7cff72f`. Compare `OUT/cpp.csv` with
`rust/tests/fea-triangle.csv`. The same bar now carries (4, 0, −8) N
throughout. Its 1/8 m tip radius reaches the triangle with vertices
(1/32, −1, 0), (1/32, 1, 0) and (−1, 0, 0) m. The C++ callback uses
the known y = 0 path to clamp the closest point to the triangle's
intersection with the X axis. Rust and Wasm use the general 3D query.

With zero friction, 23 face contacts precede five edge contacts at
steps 25, 26, 28, 30 and 33. At friction 0.25, the last two of 16
contacts lie on the edge at steps 37 and 46. At friction 1 the tip
sticks for all 128 steps. Separate analytical tests cover vertices
and the reverse side.
### Projected node contact with a deforming face

Run `bash src/tests/rust/fea-node-face.sh BUILD OUT` with the FEA build
at `a88e84c`. Compare `OUT/cpp.csv` with `rust/tests/fea-node-face.csv`.
Four vertical bars support a spherical tip and the three independent
nodes of a triangular contact face. Each free node carries 2 kg.
The C++ callback uses an interior point projection and passes the
witnesses to Chrono's NSC solver with `ChContactTriangleXYZ` and
`ChContactNodeXYZ`. The load on the tip changes from (1, 0, −8) N to
(0, 0, 8) N after step 32. Each trace uses 64 steps of 1/128 s.

Each row gives friction, step, time, XYZ position and velocity of each
free node in order, contact count and XYZ reaction on the tip. Without
friction the contact is present on steps 1–25 and 27–33. With friction
0.5 the contact persists through step 33. Both unload on step 33.
The C++ generator checks all four nodal impulses. Rust and Wasm replay
both traces with explicit pairs and automatic selection. Analytical
checks cover shared edge and vertex ownership, face order and duplicate
rejection. The selection policy follows the connected Rust sphere query.

### Rebound from a deforming face

Run `bash src/tests/rust/fea-node-face.sh BUILD OUT --rebound` at
`3ea686e` with the updated script. Compare `OUT/cpp.csv` with
`rust/tests/fea-node-rebound.csv` using the same columns as above.
Restitution is 0.5 and minimum bounce speed is 1/256 m/s. For both
friction values, the first outgoing relative normal speed is 1/64 m/s.
Each 64-step trace contains 13 contacts, 12 carrying load. The final
contact on step 34 carries no force. Replay with explicit and automatically
selected pairs. Check the threshold separately with a stationary tip
and moving support.

### Contact between deforming edges

Run `bash src/tests/rust/fea-edge.sh BUILD OUT` with the FEA build at
`e91b226`. Compare `OUT/cpp.csv` with `rust/tests/fea-edge.csv`.
Four bars support two crossing segments with sweep radius 1/16 m each.
The C++ callback uses `ClosestLinesPoints` for interior witnesses and
`ChContactSegmentXYZ` for both sides. The columns are friction, step,
time, four XYZ position and velocity pairs, contact count and XYZ force
on the upper segment. The load on node 0 changes from (1, 0, −8) N to
(0, 0, 8) N after 32 steps of 1/128 s.

At friction 0 and 0.5, contact carries load on steps 1–32, unloads on
step 33 and separates through step 64. The first force has Z component
80/17 N and X component 0 or −10/17 N. The generator checks the friction
cone and all four nodal impulses. Native and Wasm peak errors stayed below
2.5 × 10⁻¹⁶ m, 1.9 × 10⁻¹⁵ m/s and 10⁻¹² N for these explicit pairs.
Rust and Wasm replay both traces with explicit pairs and automatic edge
selection. For the latter, compare the sweep with an independent exhaustive
search over 96 disjoint segments per axis (13,680 possible pairs total).
Separate tests cover shared vertex ownership, exact tangency and exclusion
of adjacent edges. These selection rules are tested analytically. The C++
callback covers interior witnesses only.

### Coupled node-face and edge-edge projection

Run `bash src/tests/rust/fea-mixed.sh BUILD OUT` with an FEA build at
`d2bec86`. Compare `OUT/cpp.csv` with `rust/tests/fea-mixed.csv`.
Seven bars support a spherical node (0), a triangle (1, 2, 3) and two
crossing segments (0, 4) and (5, 6). The load on node 0 reverses after
32 steps. The C++ callback submits the node-face contact before the
segment pair. The two constraints share the velocity of node 0 in each
of four PSOR sweeps.

Each row gives friction, step, time, seven XYZ position and velocity
pairs, contact mask (1 for face, 2 for edges), XYZ force on the sphere
and XYZ force on the first segment. For each friction value (0 and 0.5),
31 steps have no contact, eight have only the face, four have only the
edges and 21 have both. Both contacts carry force for 16 steps.
The generator checks the impulse of each free node. Native Rust and
Wasm reproduce all contact masks, with maximum component errors below
1.4 × 10⁻¹⁶ m, 2.3 × 10⁻¹⁵ m/s and 1.1 × 10⁻¹² N. This case uses
distinct witnesses and zero restitution. Replay with both explicit pairs
and `mixed_contacts` in Rust and `mixedContacts` in JavaScript.

With equal radii the query gives node-face contacts priority over edge contacts
at the same vertex-edge or vertex-vertex feature. Analytical tests cover
reversed endpoint order, reciprocal probes and nearby interior witnesses.
The C++ callback above does not exercise duplicate ownership.

For an independent force comparison, replay all 384 rows of
`fea-triangle.csv` with fixed face nodes. When the tip reaches or passes
the right boundary (x ≥ 1/32 m), also supply the bar and the right edge
as segment candidates. Both queries detect the same contact on seven
steps. The combined query retains one face reaction and matches the
single-contact C++ trace. At friction 0.25 on step 32 the projection is
still inside the triangle. A separate query with both segments retains
two distinct witnesses. Only the face enters the reference solve there.

### Separate face and edge settings

Run `bash src/tests/rust/fea-mixed.sh BUILD OUT --materials` with the
FEA build at `5f916e5`. Compare `OUT/cpp.csv` with
`rust/tests/fea-materials.csv` using the mixed columns above. The first
column is face friction. Edge friction is 0.5 minus face friction.
The spherical radius stays at 1/8 m. The total edge radius increases
to 129/1024 m. With face friction 0 and 0.5, both contacts are present
for 26 and 28 steps respectively. Both carry force for 21 and 22 steps.
Both native Rust and Wasm matched all 12,288 position, velocity and
force components across the two mixed fixtures in local replays.

Use `mixed_contacts_with` or `mixedContactsWith` to select these pairs.
For repeated boundary features the larger radius wins in the Rust query.
This rule is checked analytically. The reference uses distinct points.
For well-conditioned interior crossings, match the computation order of
`ClosestLinesPoints` and project the two surface points back onto the
segments as in `ChContactSegmentXYZ::ComputeUfromP`. Each segment gets
half the total radius for this projection. Nearly parallel edges retain
the scaled cross-product calculation.

### Rebound between deforming edges

Run `bash src/tests/rust/fea-edge.sh BUILD OUT --rebound` and
`bash src/tests/rust/fea-mixed.sh BUILD OUT2 --rebound` against an FEA
build at `6f3afc1`. Compare the two `cpp.csv` outputs to
`fea-edge-rebound.csv` and `fea-mixed-rebound.csv` in `rust/tests`.
The columns match the respective zero-restitution traces. Edge
restitution is 0.5, face restitution is zero and minimum bounce speed
is 1/256 m/s. The edge radius is 1/16 m per segment.

For both friction values, the standalone pair carries load on steps
1, 3 and every third step through 33. In the mixed case, the edge
carries load on steps 1, 3, 10, 16, 22 and 29 without friction and
1, 3, 10, 17, 23 and 30 with friction 0.5. The face is active on
all six of these steps. This checks the incoming surface points and
the velocity interpolation on both predicted lines. The reference
uses interior contacts and equal sweep radii.
Native Rust and Wasm matched all 9,600 C++ motion and force components
across the two rebound traces in local tests.

### Unequal sweep radii on deforming edges

Run `bash src/tests/rust/fea-edge.sh BUILD OUT --radii` and
`bash src/tests/rust/fea-mixed.sh BUILD OUT2 --radii` against the FEA
build at `532c3ca`. Compare with `fea-edge-radii.csv` and
`fea-mixed-radii.csv` in `rust/tests`. Keep the rebound test settings
and columns. Assign 1/32 m to the upper edge and 3/32 m to the lower
edge. The sum stays at 1/8 m. Relative to equal radii, the C++ traces
have the same contact timing but different reactions from step 1.
The peak force component differences are about 0.00336 N for the
edge pair and 0.000637 N for the mixed case.
Native Rust and Wasm matched all 9,600 motion and force components.
Swapping the two segments and their radii preserves motion and reverses
the reaction on the first edge in the analytical test.

Replay the unequal-radius traces using `swept_edge_contacts` and
`swept_mixed_contacts` as well as explicit pairs. In JavaScript the
corresponding methods are `sweptEdgeContacts` and `sweptMixedContacts`.
Each returns the radii in segment order. Set restitution and threshold
on the selected pairs before stepping. The selection tests compare
13,680 pairs of varying thickness with independent distance calculations
and cover coincident feature ownership, exact tangency with decimal
radii, and two unswept segments. The C++ trajectories cover interior
contacts. The shared-vertex ownership rules are tested analytically.

### Sliding and separation of two free XYZ triangles under smooth contact

Run `bash src/tests/rust/fea-smc.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-smc.csv`. Both targets query the upper
face first, matching the C++ callback order. Reversing the query changed
the step-two normal force by about 3.8e-6 N through scalar witness rounding.
The CSV reports force on the upper face, the opposite of the returned
force on the second face.

The comparison covers 64 steps of explicit-coefficient Hooke contact
with one-step slip. The first upper force is (−2, 0, 16) N. Friction
reaches its Coulomb cap at step 9. Steps 10–64 have no contacts. Check
all six positions and velocities, both witnesses, normal, gap, force and
net impulse on each triangle. Fixed vertices, damping and constant
adhesion have analytical tests. The C++ trajectory uses free vertices
because this checkout's XYZ triangle residual writes all three vertex
offsets without checking for disabled variables. See the additional configurations below.

### Smooth contact with two materials

Run `bash src/tests/rust/fea-smc-laws.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-smc-laws.csv`. Each of six runs
contains 32 steps on two free triangles with different surface properties,
one-step slip and DMT adhesion. In CSV order, direct Hertz, material
Hertz, material Hooke, direct PlainCoulomb, material PlainCoulomb and
direct Flores have 32, 19, 16, 11, 10 and 3 active steps. Both targets
check all six nodes, witnesses, normal, gap and force. The impulse checks
use the actual nodal masses. The contact law uses two 1 kg proxies.
Chrono's Flores option currently runs Hooke. This comparison does not
establish an independent Flores model or a multi-step tangential history.

### Smooth contact with attached point masses

Run `bash src/tests/rust/fea-smc-linked.sh BUILD OUT` and
`bash src/tests/rust/fea-smc-face.sh BUILD OUT` with separate output
directories. Compare each `cpp.csv` to the corresponding reference above.
A 1 kg point travels with the upper triangle. A node link at its tip
keeps contact active through step 10. An interior attachment 1/16 m
along the rotating normal keeps contact active through step 9. Both
tests continue for 32 steps to check the attachment after separation.

The contact force in the CSV acts on the upper triangle. The returned
force acts on the lower one. For the node link, the final columns give
the force on the upper tip. For the face link they give the force on
the attached point. Rust and Wasm compare geometry, all seven node states
and both forces, then check the impulse of each side and the attached
mass independently. Simultaneous contact and both link types have an
analytical test with a fixed support, including rollback of a dependent
constraint. A rigid load in the same solve remains unverified.

### Two deforming triangle surfaces

Run `bash src/tests/rust/fea-surface-pair.sh BUILD OUT` against an FEA
build at `5ec35c3`. Compare `OUT/cpp.csv` with
`rust/tests/fea-surface-pair.csv`. Each row contains friction, step,
time, six XYZ position and velocity pairs, contact count and XYZ
reaction on the upper triangle. Six vertical bars support the two
triangles. Their exposed edges cross with 1/16 m sweep radii.

The C++ callback checks the supporting planes of both triangles and
submits the two centerline witnesses to `ChContactTriangleXYZ`. The
generator checks all six nodal impulses. At friction 0 and 0.5 the
contact carries load on steps 1–32 and unloads on step 33. Replay
both 64-step traces from triangle connectivity in both surface orders.
The query uses free vertex probes and exposed interior edge pairs.
This comparison covers the projected dynamics for an isolated crossing.
It does not verify Bullet manifold generation or continuous collision.

### Bullet contact on deforming XYZ triangles

Run `bash src/tests/rust/fea-bullet.sh BUILD OUT` with an FEA-enabled
shared Chrono build to regenerate `rust/tests/fea-bullet.csv` as
`OUT/cpp.csv`. The C++ reference uses ChContactSurfaceMesh boundary
faces and Bullet collision detection. Six bars drive the nodal dynamics.
The BST elements supply face topology only.

Both `fea_bullet.rs` and `fea_bullet.mjs` replay 64 steps each at friction
0 and 0.5. They compare both swept points, signed gap, normal, reaction
and six node trajectories. Exact initial tangency is inactive. Steps
2 through 33 report contact and steps 2 through 32 carry load.
The CSV gives force on the upper triangle and a lower-to-upper normal.
The Rust query takes the upper triangle first, so both signs reverse.
Projection retains negative shape weights when a swept point projects
outside its triangle.

The generator also groups the two faces into a single self-colliding
surface and checks that the crossing trace is byte-identical. Both
replays compare the self-contact query to the two-surface query.
Separate topology tests cover shared IDs and coincident nodes.

### Multiple contacts on one deforming triangle pair

The same generator writes `OUT/manifold.csv` for
`rust/tests/fea-manifold.csv`. The first 40 columns include the
contact count. Each contact adds 13 columns in Bullet report order.
Three upper vertices press against one larger lower triangle, with
sweep radii 1/32 and 3/32 respectively. The 128 steps produce 91
frictionless contacts and 96 contacts with friction. Of these 187
contacts, 181 carry load.

The collision candidate must penetrate before scalar rounding.
At friction 0.5, the third contact on steps 16, 18, 20, 22 and 25
refreshes to a zero gap and still carries load. Chrono's
`InjectTriangleProxy` sets each safe margin to the triangle sweep.
The Rust XYZ query applies the combined margin during reporting.
Dropping these contacts changes subsequent motion.

### Simultaneous contacts across a deforming seam

The same generator writes `OUT/seam.csv` for
`rust/tests/fea-bullet-seam.csv`. Seven vertical bars support one
upper triangle and a lower patch of two faces. The lower faces
`[3, 4, 5]` and `[4, 6, 5]` share nodes 4 and 5. Their reactions
interact through these nodes during each of four PSOR iterations.
The first 46 columns include all seven node states and the contact
count. Each 14-column record adds the lower face index ahead of the
usual reaction and geometry fields.

The C++ reference reports 190 contacts across 128 steps, with 184
carrying load. On steps 2 through 33, the lower face indices appear
in order 0, 1, 1 except on frictionless steps 19 and 27, when only
1, 1 remain. Both replays compare the ordered contacts and every
node's position and velocity. The generator independently checks each
node's impulse against the applied loads and the sum of its weighted
contact forces.

### Predictive triangle contacts with unequal envelopes

The crossing, manifold and seam fixtures use zero envelope. The same
generator writes `OUT/envelope.csv` for `rust/tests/fea-envelope.csv`
using the crossing layout. The upper triangle starts 1/512 m farther
away. The upper and lower collision envelopes are 1/256 and 1/128 m.
The query expands both sweeps, refreshes the scalar contact, then removes
the envelope offsets from the reported geometry as ChCollisionSystemBullet
does. The safe margins remain the original sweep radii.

For both friction values the pair is reported on steps 1–44 and carries
load on steps 5–32. The gap is positive through step 8 and again from
step 34 until the pair leaves the envelope. The replays cover approach,
predictive force, penetration and release. Self-contact with a common
envelope is cross-checked against the paired Rust query.

### Restitution on swept XYZ triangles

The preceding four fixtures use zero restitution. The same generator
writes `OUT/rebound.csv` and `OUT/bounce.csv` for
`rust/tests/fea-bullet-rebound.csv` and `rust/tests/fea-bullet-bounce.csv`.
Both use restitution 0.75, a minimum rebound speed of 1/128 m/s and
the original two friction settings.

With unequal envelopes, all 86 reported contacts have positive gaps
and 17 carry load. Without envelopes, each friction setting produces
seven impacts on steps 2, 6, 11, 16, 21, 26 and 31. All 14 impacts
have negative gaps and carry load.

ChContactTriangleXYZ interpolates speed at each incoming witness using
the predicted node positions and velocities. The impulse calculation
keeps the original barycentric weights. Native tests cover strict speed
and gap thresholds and rollback when a predicted triangle collapses.

### Contact order between two deforming patches

The same generator writes `OUT/patches.csv` for
`rust/tests/fea-bullet-patches.csv`. Each surface has two triangles.
An eighth bar supports the fourth upper corner. Each row has 52 fields
through the contact count, then both face indices and 13 force and
geometry fields per contact.

Bullet inserts one collision proxy per face. Each new proxy visits
earlier proxies in bounding tree order, newer child first. The Rust
query follows that order and preserves the contact slots within each
pair. At step 2, the (upper, lower) pairs are (0, 0), (1, 1), (0, 1)
and (0, 1). Grouping by upper face changes the reactions during the
four solver iterations and alters later contact timing.

The two friction settings yield 250 contacts, 242 carrying load.
This verifies a fresh binding order on these patches. The stateless
query does not retain Bullet's pair cache across frames.

### Pair history during separation and return

Run `bash src/tests/rust/fea-bullet-history.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-bullet-history.csv`. One persistent
Chrono world moves the same two patches between heights 0.1 and 1 m.
The nine queries include two separated frames before the first return
and three before the second. The four witnesses are geometrically
identical on return, but Bullet changes the order twice.

| Pass | Ordered (upper, lower) triangle indices |
| --- | --- |
| Initial | (0, 0), (1, 1), (0, 1), (0, 1) |
| First return | (0, 1), (0, 1), (0, 0), (1, 1) |
| Second return | (1, 1), (0, 0), (0, 1), (0, 1) |

Both `fea_history.rs` and `fea_history.mjs` compare all 16 contacts
using the opt-in history. Triangle bounds update the persistent tree
even on misses. The cache includes within-surface slots during cleanup.
This case verifies collision reporting under prescribed motion.

### Simultaneous pair removal and insertion

The same script generates `OUT/array.csv` for
`rust/tests/fea-bullet-array.csv`. Each skin contains five disconnected
two-triangle patches spaced 4 m apart. The first pass reports 20 contacts.
Each of the next 11 passes lifts two patches and reports 12 contacts.
The two replays compare all 152 contacts in callback order, including
both face indices, the signed gap, the normal and both witnesses.

Bullet adds potential pairs before removing stale ones. The dispatcher
releases old manifolds during removal and allocates new ones afterward.
When a pair leaves and another enters during the same pass, the two
lists can fill a vacated slot differently. Using the potential pair
order for reporting fails six of the twelve passes, even with identical
contact geometry. The tracked query retains both lists.

This checks two skins with prescribed motion. Ordering with unrelated
rigid colliders in the same world and implicit coupled dynamics remain
unverified.

### Deforming triangle on a fixed rigid mesh

Run `bash src/tests/rust/fea-bullet-rigid.sh BUILD OUT` to reproduce
`rust/tests/fea-bullet-rigid.csv` as `OUT/cpp.csv`. Chrono registers
a fixed ChBody with one connected triangle before the three-bar
ChContactSurfaceMesh. Rust represents the stationary triangle with
three fixed nodes and queries the support first. The sweep radii are
3/32 m on the floor and 1/32 m on the deformable triangle.

For friction 0 and 0.5 the solver reports three contacts on steps
2–33, loaded through step 32. The native and Wasm replays check 128
steps and 192 contacts, including node motion, ordered witnesses and
individual reactions. The last six columns give the fixed body's
world force and torque about the world origin from GetContactForce
and GetContactTorque. Each torque contribution uses the floor witness.
This case covers a fixed support at identity pose.

### Freely moving rigid triangle against an XYZ surface

The same generator writes `OUT/mobile.csv` for
`rust/tests/fea-bullet-mobile.csv`. The floor now has mass 8 kg and
principal moments of 2 kg·m². Each row appends the rigid position,
quaternion, world linear velocity and local angular velocity.
`fea_mobile.rs` and `fea_mobile.mjs` replay 128 steps with 175 contacts.

The projected solver includes the body's six velocity components and
the active nodes in one system. The incoming pose defines the moment
arms and local angular Jacobian. Chrono reports contact torque about
the updated center after projection. Both tests check the two moments
separately.

The generator also writes `OUT/mobile-envelope.csv` for
`rust/tests/fea-bullet-mobile-envelope.csv`. Envelopes of 1/64 m on the
body and 1/128 m on the XYZ face expand the search. After Bullet refresh,
the solver removes each envelope from its witness before computing the
rigid moment arm and the deformable interpolation weights. Over 128 steps
the C++ trace contains 258 contacts, including 197 with positive gaps.
Both friction cases retain three witnesses on steps 33–43 with zero force.

The `OUT/mobile-bounce.csv` case in `rust/tests/fea-bullet-mobile-bounce.csv`
adds restitution 0.5 and a minimum rebound speed of 1/256 m/s. Chrono
computes the relative normal speed at the incoming witnesses using the
predicted rigid pose, spin and mesh state. The impulse still uses the
incoming moment arm and interpolation weights. Each friction case has
129 contacts. The frictionless case has 54 loaded contacts and the
frictional case has 59.

### Connected rigid faces against an XYZ surface

The generator also writes `OUT/mobile-compound.csv` for
`rust/tests/fea-bullet-mobile-compound.csv`. Two connected triangles
span a plate with a diagonal at local x + y = 1/8 m. The rigid child
tree visits face 1 then face 0. In both friction cases the deformable
corners arrive in order 1, 2, 0 on steps 1–43. All six rigid velocity
components are shared across the two faces.

The stateless query covers 258 fresh contacts, including all 192 loaded
contacts. Chrono also refreshes 14 unloaded cached points after separation,
three on step 44 and one on each of steps 45–48 per friction case.
The stateless API omits these points. The tracked API keeps child slots
per deformable face and refreshes a skipped child's local contact points
while its world bounds overlap. Native Rust and Wasm compare all 272
tracked points, including the retained normals, signed gaps and witnesses,
and check motion and total reactions through step 64. Clearing history
before step 44 removes the three cached points. A failed step preserves
them for retry.

### Reordering contacts across deformable faces

Run `bash src/tests/rust/fea-bullet-mobile-patches.sh BUILD OUT` and
compare `OUT/cpp.csv` with `rust/tests/fea-bullet-mobile-patches.csv`.
The same moving plate supports two independently loaded XYZ triangles.
The tracked query registers the rigid proxy first and each deformable
face separately. A shared list records the order of the rigid child
manifolds. When a manifold is released, the last entry fills its slot.
Pairs between deformable faces can also occupy slots, although this
rigid contact step does not solve deformable self-contact.

In each 64-step trace the first patch lifts away, leaving only the
second in contact on steps 15–40. The first patch returns on step 41
after the second in callback order. Both carry load on step 45. The
native and Wasm replays check all 534 contacts across friction 0 and
0.5, including 195 loaded contacts, along with rigid motion, nodal
states and resultant loads. The stateless query still starts in input
order.

### Simultaneous rigid contact and deformable self-contact

The same generator writes `OUT/self.csv` for
`rust/tests/fea-bullet-mobile-self.csv`. Two stacked XYZ triangles on a
moving plate share one projected solve. The upper triangle is loaded
twice as heavily as the lower one for 32 steps, then both lift away.
The internal constraint rows occur between the two sets of rigid
contact rows. All three pairs carry load on frictionless step 21.

The native and Wasm replays check 341 rigid and 170 internal contacts
over 128 steps, including 232 loaded points. They compare motion and
reactions and check momentum balance for each patch and the plate.

### Separate NSC materials for rigid and internal contact

The same generator writes `OUT/materials.csv` for
`rust/tests/fea-bullet-mobile-materials.csv`. The stacked scene uses
friction 0.05 and restitution 0.1 on the plate, friction 0.35 and
restitution 0.4 on the mesh, and a rebound threshold of 1/256 m/s.
The material API follows `ChContactMaterial.h` and
`ChContactMaterialNSC.cpp`. It converts the input coefficients to
single precision before taking each minimum independently. The other
step methods still accept precombined double-precision coefficients.

The 64 steps contain 171 rigid and 92 internal contacts, of which
115 carry load. All three pairs carry force on step 21. Coverage is
limited to one rigid body and one material per surface. Different
materials per face, multiple moving bodies and implicit coupling
remain unverified in this combined solve.

### Independent moving triangles against a shared XYZ face

Run `bash src/tests/rust/fea-bullet-multiple.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-bullet-multiple.csv`. Two independently
moving supports of 8 and 12 kg share a diagonal initially. Both are in
collision family 1, which excludes itself and admits the deformable face
in family 0. The solver packs six velocities per body in registration
order before the active node velocities.

The native and Wasm replays cover friction 0 and 0.5 over 128 steps.
Chrono reports contacts on supports 1, 1, 0 in that order through
step 44 of each run. Of 264 contacts, 192 carry load. Each body has
its own force, torque, position, rotation, velocity and spin in the
trace. This comparison excludes rigid-to-rigid collisions, deformable
self-contact and multiple compound supports.

### Multiple connected rigid meshes on a common XYZ surface

The same generator writes `OUT/compound.csv` for
`rust/tests/fea-bullet-multiple-compound.csv`. Each support now has two
connected faces. The two local diagonals lie on x + y = 1/8 m and
x − y = 1/8 m. The replays use each incoming witness in the appropriate
body frame to check its face index independently of the reported body ID.

Chrono dispatches three contacts on body 1 followed by three on body 0
for the first 44 steps of each trajectory. Contacts carry load through
step 32. The final retained point disappears after step 51 without
friction and after step 52 at friction 0.5. The reference contains 587
contacts across 128 steps, including 384 loaded contacts. The comparison
covers separate body motion and reactions with rigid-to-rigid collisions
disabled. Self-contact and rigid-to-rigid contact in the same multibody
projection remain outside this test.

### Multiple moving supports with simultaneous XYZ self-contact

The multiple-support generator also writes `OUT/self.csv` for
`rust/tests/fea-bullet-multiple-self.csv`. Two deformable faces share
the solve with both compound supports. During steps 16–42 the internal
contact comes after six rigid contacts on the first deformable face
and before four on the second. The solver preserves that order before
separating the two contact families for reporting.

Across 64 steps at each of friction 0 and 0.5, the C++ reference records
901 contacts, including 438 carrying load. The native and Wasm tests
compare node and body motion, contacts and reactions. The supports
exclude one another and share one contact law with the deformable faces.
The next test varies the materials. The stack cases below add rigid-to-rigid
contact for single-face bodies and split plates.

### Different contact materials on moving supports

Compare `OUT/materials.csv` from the same generator with
`rust/tests/fea-bullet-multiple-materials.csv`. The two supports use
(friction, restitution) pairs (0.05, 0.6) and (0.5, 0.25). The deformable
surface uses (0.35, 0.4). After conversion to single precision, the
first interface takes its friction from the support and its restitution
from the deformable surface. The second takes its coefficients from
the opposite sources. Internal contacts keep both deformable values.

At a bounce threshold of 1/256 m/s, Chrono reports 449 contacts over
64 steps. Of the 147 carrying load, 31 involve support 0, 88 involve
support 1 and 28 are internal. Steps 33 and 34 have only internal loads.
The Rust and Wasm replays check the same motion, witnesses and reactions.
Each body still has one material across all its faces.

### Rigid pair carrying a deformable surface

Run `bash src/tests/rust/fea-bullet-stack.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-bullet-stack.csv`. The lower triangle
weighs 8 kg and the upper one 12 kg. Three bar ends load the upper
triangle. Both rigid bodies can translate and rotate. Chrono injects
the three rigid pair contacts before the three upper-to-XYZ contacts.
With only four PSOR iterations per step the reactions depend on that
order. Both rigid bodies receive impulses from the same solve as the
bar ends.

The native and Wasm tests replay 64 steps each at friction 0 and 0.5
with zero restitution. The upper-to-XYZ contacts disappear after step 44.
All 384 rigid pair contacts and 264 surface contacts are checked, including
454 carrying load. The tests compare incoming witnesses, forces, torques
and motion.

### Load transfer through three moving rigid triangles

The same generator writes `OUT/three.csv` for
`rust/tests/fea-bullet-stack-three.csv`. A 16 kg triangle sits below
the original two supports. At both friction settings the dispatcher
visits the lower pair, the upper pair and then the deformable face.
Each interface reports three contacts until step 45. The last 19 steps
retain only the two rigid pairs. The Rust and Wasm replays check 1,038
contacts across both runs, including 879 carrying load.

The stack API accepts 1–256 indexed rigid bodies in native Rust.
Sparse tests exercise nonconsecutive body IDs and independent pair
materials. Wasm limits active solver rows and their product with the
configured iteration count. Sparse 256-body tests, dense rollback
and retry cases, and zero versus active resistance exercise these
resource limits independently of C++ numerical comparisons.
The C++ comparisons above cover two and three bodies.

### Node links in a coupled stack

Compare `OUT/linked.csv` from `src/tests/rust/fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-linked.csv`. A fourth free node starts at
skin node 0 with its own bar and fixed anchor. A Chrono `ChLinkNodeNode`
ties the two free nodes. Only the original patch receives external loads.
The three link rows precede the contact rows in each solver sweep.

Native `fea_stack_linked.rs` and Wasm `fea_stack.mjs` replay 64 steps
each at friction 0 and 0.5. Both check the linked node motion and link
reaction alongside the two moving supports and deformable contacts.
The absolute tolerance on the link reaction is 3e-12 N. The native test
also checks the impulse balance against a free prediction.
The shared-radius API and the full resistance API accept links. The
latter also supports per-face margins, materials, collision filters and
prescribed motion. The shorter convenience calls retain their original
signatures.

### Concentrated mass on an XYZ node

Compare `OUT/point-mass.csv` from `src/tests/rust/fea-bullet-stack.sh`
with `rust/tests/fea-bullet-stack-point-mass.csv`. The duplicate node
uses `ChNodeFEAxyz::SetMass(2)` in place of the bar and anchor in the
linked stack case. The tie supplies its entire impulse. The tied corner
remains in the contact envelope through step 49. Native and Wasm tests
check 658 contacts over 128 steps and verify the momentum change of
the 2 kg node. The link reaction tolerance is 5e-12 N.

Compare `OUT/live-mass.csv` from the same generator with
`rust/tests/fea-bullet-stack-live-mass.csv`. Before step 9 the extra
node changes from 2 kg to 4 kg. Before step 25 it changes to 1 kg.
Rust and Wasm replay 654 contacts over two 64-step runs. They check
that the change preserves velocity and that the next link impulse
equals the new mass times the velocity change with the appropriate
sign. Separate assembly tests verify that replacing a point mass
preserves attached bar and tetrahedron contributions even when the
rounded total no longer distinguishes them.

### Relaxing a mesh during contact

Compare `OUT/relax.csv` from `src/tests/rust/fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-relax.csv`. Chrono calls `ChMesh::Relax`
before step 17. The skin and linked point mass stop while both rigid
bodies keep moving. Skin contacts carry no load on steps 17–21.
Rust and Wasm replay 663 contacts over two 64-step runs. Each bar
retains its 4 kg mass and 1 m setup length. Its force drops to zero
as the node references move to their current positions.

Separate tests check the velocity-only reset, unchanged stiffness,
tetrahedron stress and rollback if a tetrahedron has collapsed.
These XYZ nodes store velocity but no independent acceleration state.
The C++ contact comparison above covers bars and point masses.

### Live corotated tetrahedron after relaxation

Run `bash src/tests/rust/fea-tetra-relax.sh BUILD OUT` with a shared
FEA build and compare `OUT/cpp.csv` with `rust/tests/fea-tetra-relax.csv`.
Rust and WebAssembly replay seven motions (stretch, quarter turn, shear,
translation, a combination, a mirror in X and an exchange of two nodes)
before and after `ChMesh::Relax` and after a further displacement. The
two inverted motions follow `UpdateRotation`, which negates the reflection
of the polar factor (ChElementTetraCorot_4.cpp:179-181) and so gives the
forces of a compressed element. Each of the 21 states checks six strain
components, six stresses and twelve world force components against
`ChElementTetraCorot_4` with absolute tolerance 1e-11; the largest
error is 2.3e-13.

The live element keeps the setup gradients for polar rotation and
subtracts the updated nodal references when computing displacement.
After relaxation the quarter turn leaves 640 Pa in both xx and yy,
while pure translation and axial stretch leave zero stress. This
comparison covers undamped elastic response at prescribed positions
with positive orientation. It does not cover corotated time integration.
A fresh nonlinear network snapshot rebuilds the reference gradients
and is checked separately against a fresh Rust element.

### Explicit corotated tetrahedron dynamics

Run `bash src/tests/rust/fea-tetra-step.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-tetra-step.csv`. The driver calls
Chrono’s `ChElementTetraCorot_4::ComputeInternalForces` at each step
and advances four lumped masses with a manual semi-implicit Euler
update at 1/512 s. It starts with a rotated tetrahedron, applies a
constant force at node 3 and calls `ChMesh::Relax` before step 33.
Native and WebAssembly tests compare all 64 steps within 1e-9 N for
internal forces and 1e-11 for positions (m) and velocities (m/s).

This trajectory isolates the element force law. Chrono’s system
integrator and coupled contact dynamics are outside this comparison.

### Linearized implicit corotated tetrahedron dynamics

Run `bash src/tests/rust/fea-tetra-implicit.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-tetra-implicit.csv`. Chrono advances
a loaded tetrahedron with a rotated fixed base using `ChSystemSMC`,
linearized implicit Euler and sparse QR. The driver relaxes the mesh
before step 33. Native and WebAssembly replays check 64 steps against
`DoStepDynamics` within 1e-9 N for incoming elastic forces and 1e-11
for positions (m) and velocities (m/s).

Each solve rotates the setup stiffness into the incoming frame and
holds that rotation fixed. The matrix is symmetric and retains the
setup geometry after relaxation. Repeat the driver with
`--damped` and compare against `rust/tests/fea-tetra-damped.csv`.
The second run uses α = 0.5/s and β = 0.02 s. The incoming force includes
both elastic and viscous contributions. Chrono also includes the damping
matrix in the linear system. Both traces cover a single solid without
contacts.

### Nonlinear static equilibrium of a corotated tetrahedron

Run `bash src/tests/rust/fea-tetra-static.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-tetra-static.csv`. Native and Wasm
tests replay eight successive load cases with a rotated fixed base,
relaxing before case five. They check positions and strain to 1e-11,
stress and force to 1e-9 and the exact number of linear solves.
Chrono uses sparse QR. Rust uses pivoted sparse LU for corrections.

This covers the absolute residual test in `ChStaticNonLinearAnalysis`
for fixed supports and free XYZ nodes. Rust checks the residual again
after the last allowed correction and rolls back on nonconvergence.
Repeat the driver with `--correction` to reproduce
`rust/tests/fea-tetra-correction.csv`. The default weighted RMS test
uses the updated world positions and all three components per free
node. Both targets check the eight resulting states and Chrono's
correction counts (2, 3, 4, 4, 5, 5, 5, 5). The largest absolute
free force component at termination is about 2.22e-6 N.

### Nonlinear statics with node-to-node multipliers

Run `bash src/tests/rust/fea-static-links.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-static-links.csv`. A
`ChLinkNodeNode` connects the tetrahedron tip to a point mass.
Eight successive equilibrium cases check coincident positions, internal
forces, strains, stresses, link reactions and solver correction counts.
The Rust and WebAssembly residual solver adds three multiplier unknowns
per link and reports the world force on the first node in each pair.
Additional tests cover chains, initial gaps and redundant constraints.

### Nonlinear statics with node-to-face multipliers

Compare `OUT/cpp.csv` from `bash src/tests/rust/fea-static-face.sh BUILD OUT`
with `rust/tests/fea-static-face.csv`. Eight load cases each at zero
and 0.125 m offset attach a loaded point to a moving tetrahedron face.
The constraint Jacobian includes the derivative of the unit normal.
Both targets check positions, forces, strains, stresses and correction
counts. The fixture records both the C++ getter and the physical force
on the point, which is the negative of the getter. The Rust and JS APIs
return the physical force. During iteration the force residual uses
the preceding Jacobian as in Chrono. Rust additionally verifies balance
with the current Jacobian before accepting a result. This can require
an extra correction when a fixed point drives a moving triangle.
These tests cover XYZ nodes with prescribed
area coordinates.

### Static node constraints in prescribed frames

Run `bash src/tests/rust/fea-static-frame.sh BUILD OUT` and compare
`OUT/cpp.csv` to `rust/tests/fea-static-frame.csv`. The C++ fixture
uses `ChLinkNodeFrameGeneric` with a rotated fixed attachment. Eight
loads each lock local X, local Y and Z together, or all three axes.
Native Rust and Wasm compare 24 equilibria, correction counts, and
the node reaction transformed from the link frame to world XYZ.

Only enabled axes contribute multiplier rows. The API takes one
nonempty mask per free node.

### Static equilibrium with one movable rigid body

Compare `OUT/cpp.csv` from `bash src/tests/rust/fea-static-body.sh BUILD OUT`
with `rust/tests/fea-static-body.csv`. Three tetrahedral tips support one
rigid body through three full attachments. Six successive loads exercise
translation and rotation. Native and Wasm replays check the pose, tip
positions, local and world reactions, correction counts and balance of
forces and moments. World translation and body-local rotation increments
are solved together with the free node coordinates and link multipliers.
Analytical tests cover partially locked axes and applied torque.

### Static equilibrium with multiple movable bodies

Run `bash src/tests/rust/fea-static-bodies.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-static-bodies.csv`. Two bodies each
rest on three deformable tetrahedral supports. An axial bar joins two
support tips. Six loads applied to the first body transfer through the
bar to the second body. Both targets compare body poses, tip positions
and local and world reactions. Separate tests cover shared nodes,
interleaved attachments and rollback across bodies.

In cases 2 and 5 Chrono stops with a world force component above the
1e-10 N target after the final rotation. Rust and WebAssembly take one
extra correction in each case. Tests require 1e-10 N component balance
in the final pose and compare reactions to Chrono within 3e-9 N
(peak C++ imbalance 2.68e-9 N). Time integration is outside this test.

### Implicit node-to-node links between deformable elements

Run `bash src/tests/rust/fea-dynamic-links.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-dynamic-links.csv`. A ChLinkNodeNode
keeps two tetrahedral tips coincident under a load on one tip. Rust
and WebAssembly replay 32 linearized implicit Euler steps in both
endpoint orders. Compare tip positions and velocities, incoming element
forces and the link reaction. This comparison isolates bilateral links
without simultaneous contact or friction.

### Implicit motion of an offset node on a tetrahedral face

Run `bash src/tests/rust/fea-dynamic-face.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-dynamic-face.csv`. A 2 kg point
follows a triangle with two moving corners at a 0.125 m normal offset.
Rust and WebAssembly compare 32 steps of positions, velocities and
reactions. The point momentum check confirms that the physical force
is the negative of this checkout's `GetReactionOnNode()`. The JavaScript
replay also reverses winding and offset together. This is a bilateral
attachment without separation, sliding friction or contact detection.

### Implicit motion of a body on deformable supports

Run `bash src/tests/rust/fea-dynamic-body.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-dynamic-body.csv`. The native and
WebAssembly replays compare 32 steps of a moving body on three
tetrahedra, including pose, velocities, tip motion and link reactions.
Impulse checks use the incoming orientation and actual tip positions.
Analytical tests cover shared nodes, sliding constraints, per-axis
recovery limited to 0.6 m/s, gyroscopic torque and rollback.

This comparison covers linearized implicit Euler with diagonal local
inertia. Multiple moving bodies sharing a point have analytical coverage
only. The C++ trajectory does not exercise contact or joint limits.

### Two moving bodies connected through a bar

Run `bash src/tests/rust/fea-dynamic-bodies.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-dynamic-bodies.csv`. Each body rests on
three deformable tetrahedra. An axial bar connects one tip on each side.
Only the first body is driven directly. The second has nonzero xy, xz
and yz inertia entries. The Rust and WebAssembly tests replay 32 steps,
including both body states, all six tip motions and local and world
reactions. Separate tests check tensor validation and angular momentum.

Gravity is zero in this comparison. The following test isolates gravity.

### Automatic mesh gravity

Run `bash src/tests/rust/fea-gravity.sh BUILD OUT` and compare
`OUT/cpp.csv` with `rust/tests/fea-gravity.csv`. Both targets replay
32 implicit steps each with mesh gravity enabled and disabled. In
Chrono mode a free tetrahedron accelerates at g. A separate bar with
unequal endpoint point masses accelerates at g/2 at its center of mass
because only half the system's inertial mass contributes weight.
Disabling mesh gravity leaves all six nodes stationary in this test.
The default is the automatic gravity of ChMesh; `use_lumped_gravity`
selects a lumped mode that applies gravity to all lumped mass.

### Moving a skin node out of contact and back

Compare `OUT/position.csv` from `src/tests/rust/fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-position.csv`. Chrono moves node 1 to
(0.25, 0, 0.25) m before step 9 and returns it to its reference
position before step 13. Its corner loses contact for four steps and
returns with zero force. The original bar rest length and incoming
velocity persist. Rust and Wasm replay 650 contacts across 128 steps.

Separate tests exercise atomic position edits, including exchanging
bar endpoints and rejecting nonfinite results without moving any nodes.
The API changes current coordinates only. Reference coordinates and
element rest data remain unchanged.

### Velocity changes during linked mesh contact

Compare `OUT/velocity.csv` from `src/tests/rust/fea-bullet-stack.sh`
with `rust/tests/fea-bullet-stack-velocity.csv`. Chrono sets the world
velocity of the 2 kg point mass before steps 1 and 9, then changes
the velocity of the linked skin node before step 25. The link acts
on the next solve. Neither endpoint changes position during the edit.
The Rust and Wasm tests cover 656 contacts at friction 0 and 0.5.
They check the two rigid bodies, the skin, the free point mass and
the reaction impulse. The velocity setter supports free XYZ nodes.
Direct velocity edits on fixed nodes accept only zero.

### Pinning and releasing a node during contact

Compare `OUT/pin.csv` from `src/tests/rust/fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-pin.csv`. Before step 9 Chrono stops the
linked 2 kg node, fixes it and rebuilds the active degrees of freedom.
Before step 25 it releases the node at rest. Rust and Wasm combine
the stop and pin operations in one call. This case covers a node stopped before pinning.

The two 64-step runs contain 642 contacts. During the pinned interval
the support takes the link impulse and the node stays in place. After
release the node's momentum changes by the opposite link impulse.
Separate tests cover the effect of displaced supports on static bar
and tetrahedron solutions.

### Retaining velocity while fixed

Compare `OUT/retain.csv` from the same generator with
`rust/tests/fea-bullet-stack-retain.csv`. Chrono calls `SetFixed`
without clearing velocity. The node retains its step 8 position and
velocity through step 24. Its stored velocity affects the release
impulse at step 25. Both ports replay 646 contacts in 128 steps.

Run `bash src/tests/rust/fea-bar-fixed-velocity.sh BUILD OUT` and
compare `OUT/cpp.csv` with `rust/tests/fea-bar-fixed-velocity.csv`.
The fixed end stores 0.375 m/s. With initial free-end speeds 0 and
0.125 m/s, semi-implicit Euler gives 0.1875 and 0.25 m/s. Chrono's
linearized implicit Euler gives 3/28 and 1/7 m/s. The Rust
`step_chrono_implicit` and Wasm `chronoImplicit` paths include the
incoming viscous force and damping tangent. The existing implicit
method evaluates free-node damping at the new velocity only.
The comparison covers a lumped axial bar with no gravity or contacts.

### Single rigid mesh with a deformable surface

All stack entry points accept a single rigid mesh. The Wasm result
still includes the rigid pair count, which is zero. The remaining
counts describe rigid-to-surface and internal contacts. A prescribed
support can advance with an empty surface. The per-face APIs then
take just the body records, while shared-material APIs still need
the surface material.

Both `fea_mobile_patches.rs` and `fea_mobile_patches.mjs` replay the
same 320 C++ steps through the original single-mesh and new one-body
stack paths. The three fixtures from `fea-bullet-mobile-patches.sh`
cover 1,308 contacts, including patch separation and reentry, self-contact
and distinct support and skin materials. The Wasm stack replay also
checks 258 contacts from `fea-bullet-mobile-envelope.csv`.
The raw ABI tests cover all eleven stack exports with a loaded face
and an empty surface.

### Rigid contact and deformable self-contact in the same stack

Compare `OUT/self.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-self.csv`. Two rigid triangles and two
deformable faces transmit loads in one solve. On steps 16–41, Chrono
reports the internal contact between two groups of rigid-to-deformable
contacts. All nine contacts carry load on steps 29–32.

Across two 64-step runs with friction 0 and 0.5, the native and Wasm
replays check 384 rigid pair contacts, 356 rigid-to-deformable contacts
and 128 internal contacts. Of these 868 contacts, 517 carry load.
`fea_stack_balance.rs` separately checks linear and angular momentum
in a free impact and the strict restitution threshold.
`fea_stack_abi.mjs` exercises the raw Wasm interface, including malformed
packets, work limits and rollback. Geometry tests cover separation and
reentry in both body registration orders.

### Moving rigid triangle on a connected plate

Compare `OUT/compound.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-compound.csv`. The lower rigid body is a
6 m square split along x + y = 0 in its local frame. The upper rigid
triangle carries the deformable face. Chrono visits upper corners 1,
2 and 0 in that order, corresponding to lower faces 1, 1 and 0.
The C++ callback reports witnesses, so the replay can check the
reported triangle indices against the geometry.

Each 64-step run includes 192 rigid pair contacts and 132 contacts
with the deformable surface. At friction 0 and 0.5, respectively,
265 and 201 contacts carry load.

### Contact between two moving split plates

Compare `OUT/compounds.csv` from the stack generator with
`rust/tests/fea-bullet-stack-compounds.csv`. The lower plate spans
[−3, 2.5] m on both local axes. The upper plate has its diagonal in
the opposite direction. Their seams miss the opposite corners, so the
witnesses identify the contacting faces even though the C++ callback
does not report child indices.

Each step reports four rigid contacts in face-pair order (1, 1),
(1, 0), (1, 0), (0, 0). The upper plate also contacts the deformable
triangle through step 51 at zero friction and step 52 at friction 0.5.
The two 64-step runs contain 819 contacts, including 504 carrying load.
The comparison covers these two connected plates and a single XYZ
face. Larger scenes remain subject to collision and solver work limits.

### Independent sweep radii and envelopes on moving plates

Compare `OUT/margins.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-margins.csv`. The lower plate, upper plate
and deformable surface have sweep radii 1/8, 1/16 and 3/64 m and
collision envelopes 1/128, 1/64 and 1/256 m, respectively. The rigid
centres start at z = −11/64 and 1/64 m. Both interfaces begin tangent.

The native and Wasm replays check 406 contacts without friction and
409 at friction 0.5. Of these, 275 and 229 carry load. From step 44
the upper interface retains unloaded contacts beyond its combined
5/256 m envelope. They disappear after step 50 without friction and
after step 51 at friction 0.5. One margin pair still applies to all
faces of a given rigid body or deformable surface.

### Collision family masks in a coupled stack

Compare `OUT/filtered.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-filtered.csv`. The bottom triangle in
family 1 excludes family 2 with mask 0x7ffb. The middle triangle in
family 2 accepts every family. The top triangle and deformable face
retain Chrono’s defaults of family 0 and mask 0x7fff. The bottom stays
stationary. Removing its 19 state and reaction columns reproduces the
two-body `cpp.csv` byte for byte across 128 steps and 648 contacts.

The native and Wasm tests check the one-sided veto, preserved body IDs
and the shared deformable mask. Compare `OUT/live.csv` with
`rust/tests/fea-bullet-stack-live.csv`. In each 64-step run, the bottom
body disables contact with the middle body before steps 9 and 25 and
restores it before steps 13 and 29. Releasing a manifold moves the last
one into its slot. The restored pair follows the surviving contacts and
Bullet reverses its callback orientation. The fixture converts its
witnesses, normal and force to ascending body order. The two friction
cases exercise 990 contacts, including 823 carrying load.

The stack API compares filter snapshots at successful steps. It rebinds
changed rigid bodies in index order, then changed skin faces in face
order, using the final masks. Unaffected compound contacts retain their
cached witnesses. The snapshot cannot express repeated C++ setters
with identical values, intermediate masks or arbitrary setter order.
The live C++ reference changes one rigid mask at a time.

### Collision filters on individual XYZ faces

Compare `OUT/faces.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-faces.csv`. The second deformable triangle
uses family 2 and mask 0x7ffd. It excludes the upper rigid triangle
in family 1 while retaining contact with the first deformable triangle
in family 0. The two runs cover 384 rigid pair contacts, 252 contacts
between the upper support and the first face, and 161 contacts between
faces. Of the 797 contacts, 514 carry load. With friction 0.5, two
internal contacts coexist on steps 21–53.

Native and Wasm replays check this fixed configuration. Separate tests
change individual masks between steps and check that equivalent shared
and per-face filters preserve proxy order.

Compare `OUT/face-live.csv` with `rust/tests/fea-bullet-stack-face-live.csv`.
Before step 17 the second face admits family 1. Before step 27 it
excludes that family again. During the ten enabled steps the upper
rigid triangle contributes two contacts with that face before the
internal contact in the C++ solve. The two runs cover 825 contacts,
including 490 carrying load. With friction 0.5, two internal contacts
coexist on steps 44–64. This fixture changes only the last face’s mask.

### Materials on individual XYZ faces

Compare `OUT/face-materials.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-face-materials.csv`. Chrono captures the
current surface material when adding each disconnected patch. Both
rigid triangles have friction 0.35 and restitution 0.25. The lower and
upper patches have friction 0.05 and 0.50 and restitution 0.60 and
0.10, respectively. Both patches reach their distinct friction limits
against the upper support. Internal contacts use friction 0.05 and
restitution 0.10.

Native and Wasm replays cover 434 contacts over 64 steps, including
242 carrying load. Separate impact tests check each coefficient against
precomposed controls. The reference uses disconnected patches.

### Sweep radii and envelopes on individual XYZ faces

Compare `OUT/face-margins.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-face-margins.csv`. The two patches retain
their distinct materials. The lower patch uses a 3/128 m sweep and
1/256 m envelope. The upper patch uses a 5/128 m sweep and 1/128 m
envelope. Initial heights of 15/128 m and 23/128 m preserve tangency.

The native and Wasm replays cover 439 contacts over 64 steps, with
245 carrying load. The upper patch contacts the rigid support twice
per step on steps 12–41. The lower patch leaves the support after
step 41. Internal contact continues throughout the run. The reference
does not cover neighboring triangles with a shared edge.

### Adjacent deformable faces on moving rigid supports

Compare `OUT/seam.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-seam.csv`. The four corners of a 0.25 m
square form triangles (0, 1, 2) and (1, 3, 2). Adding both triangles
in one boundary operation gives the first triangle ownership of the
two shared vertices. Each corner generates one contact with the upper
rigid support. The adjacent triangles generate no internal contacts.

In both 64-step runs the first face contributes three contacts and
the second contributes one through step 43. At friction 0.5 a single
contact on the first face persists through step 44. The two rigid
supports contribute three contacts throughout. Native and Wasm tests
replay 729 contacts, of which 529 carry load. Separate tests reverse
the face order and mask one face. Filtering the owner does not transfer
its shared vertices to the other triangle. The C++ square uses uniform
sweep radii, envelopes and materials.

### Shared vertices with different face properties

Compare `OUT/seam-margins.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-seam-margins.csv`. Chrono first constructs
the adjacent triangles together, then replaces their collision shapes
before registration, retaining the neighboring vertices and ownership
flags. The triangles use the materials, sweep radii and envelopes from
the disconnected `face-margins.csv` case. Vertices 0, 1 and 2 start at
15/128 m and vertex 3 starts at 17/128 m.

Both faces reach their effective friction limits, 0.05 on (0, 1, 2)
and 0.35 on (1, 3, 2). Four corners contact the plate through step 42,
only corners 0 and 3 remain at step 43, and both separate by step 44.
The 64-step Rust and Wasm replays cover 362 contacts, including 215
carrying load. The native test checks individual node impulses. A
separate impact test reverses face order to check that the restitution
at shared vertices follows the owning triangle.

### Fixed rigid mesh supports

Compare `OUT/fixed.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-fixed.csv`. Chrono fixes the lower
two-triangle plate at z = −3/16 m using `SetFixed(true)`. The upper
rigid triangle and deformable surface remain free. With friction 0
and 0.5 the upper plate supports the surface through step 46 and
the rigid bodies stay in contact for all 64 steps of each run.

Rust and Wasm replay 660 contacts including 447 carrying load. The
floor pose and velocities remain unchanged while the contact forces
and moments reproduce the ground reaction. Separate native tests
exercise gravity, reversed registration, direct support of deformable
nodes and omission of fixed–fixed contacts. This API requires zero velocity.

### Prescribed motion in a rigid mesh stack

Compare `OUT/kinematic.csv` from `fea-bullet-stack.sh` with
`rust/tests/fea-bullet-stack-kinematic.csv`. The lower plate translates
at 1/8 m/s along X without gravity. Rust prescribes that velocity
directly. The Chrono comparison approximates the trajectory with a
free plate of mass 10²⁴ kg and isotropic inertia 10²⁴ kg·m². The
generator checks pose and velocity drift against a 10⁻²² tolerance
in each quantity’s native units.

The two 64-step traces cover 660 contacts, 424 carrying load. Both
friction cases retain deformable contacts through step 46. The
comparison covers translation and reaction forces.

Compare `OUT/rotating.csv` with `rust/tests/fea-bullet-stack-rotating.csv`.
The same high-inertia C++ support spins at 1/8 rad/s about Z with
no commanded translation. Both friction cases together cover 660
contacts, 452 carrying load. The generator checks spin and orientation
against the analytic rotation within 10⁻¹³. At friction 0.5 the first
reaction torque about Z is approximately −58.113 N·m. Both C++ traces
use free bodies with negligible recoil, without a motion controller.

Separate analytic tests combine translation and rotation. Chrono builds
contact Jacobians at the incoming pose and samples velocity for
restitution after prediction at the original world witness. The change
in point velocity for a constant twist is −Δt (ω × v) in world axes.
Run `bash src/tests/rust/fea-bullet-twist.sh BUILD OUT` with a shared
Chrono_core build to regenerate `rust/tests/fea-bullet-twist.csv` as
`OUT/cpp.csv`. Rust and Wasm replay one frictionless step with both
spin directions and both body insertion orders. The C++ floor has
mass and principal inertias of 1e24 to approximate prescribed motion.
The tip leaves at about 0.371094 or 0.378906 m/s depending on spin.
Separate analytical tests cover rebound on a deformable skin.

### Compliance in coupled mesh stacks

Run `bash src/tests/rust/fea-bullet-compliant.sh BUILD OUT` against
shared Chrono_core. Compare `OUT/cpp.csv` with
`rust/tests/fea-bullet-compliant.csv`. Rust and Wasm replay four
one-step sliding contacts with 1/1024 m initial overlap, both spin
directions and both insertion orders. The support uses the same large
mass approximation as the twist fixture. Normal forces are about
225.50 and 245.00 N. Sliding friction reaches half the normal force.

For positive stabilization, Chrono uses h = dt / stabilization.
The normal and two sliding rows add the corresponding combined
compliance divided by h(h + damping) to the solver diagonal. Recovery
uses the gap divided by h + damping and respects the recovery clamp.
At zero stabilization both contributions vanish. Analytical tests
cover clamped and unclamped gap recovery, restitution bypass and
self-contact between faces with different compliance and damping.

Run `bash src/tests/rust/fea-bullet-stack.sh BUILD OUT` with FEA
enabled and compare `OUT/compliance.csv` with
`rust/tests/fea-bullet-stack-compliance.csv`. A deformable triangle
presses on a free plate over a fixed split quad. Rust and Wasm replay
64 steps each at friction 0 and 0.5, checking all 666 contacts,
node and plate motion, reaction forces and torques. Of these contacts,
576 carry load. After the load reverses on step 33 the skin contacts
remain in the collision envelope through step 47. Without compliance
they leave after step 46. At zero friction the first vertical floor
reaction changes from −22.7500 N to −7.9588 N with compliance.

### Reused NSC constraints

Run `bash src/tests/rust/fea-bullet-reuse.sh BUILD OUT` against shared
Chrono_core and compare `OUT/cpp.csv` with `rust/tests/fea-bullet-reuse.csv`.
The 16 two-step cases vary spin direction, insertion order, explicit
clearing and the second impact law. The first step writes 0.225 to the
normal constraint and 0.1125 to both tangents. Chrono retains these
scaled terms in callback order when a contact bounces or the normal
compliance becomes zero. This occurs with warm starting disabled.

Rust and Wasm compare forces and second-step separation against C++.
For negative spin, switching off compliance gives 135.94 N vertically
with reuse and 356.15 N after clearing. On rebound with unchanged
compliance the corresponding forces are 727.80 N and 1906.71 N.
The fixture uses one rigid pair. Separate mesh tests exercise callback
reassignment through filtering, truncation and rollback.

### Cohesion in coupled mesh stacks

Run `bash src/tests/rust/fea-bullet-cohesive.sh BUILD OUT` against
shared Chrono_core and compare `OUT/cpp.csv` with
`rust/tests/fea-bullet-cohesive.csv`. An 8 kg tip separates from a
support across a 1/1024 m gap inside the collision envelope. For zero
normal compliance the cohesive recovery bias suppresses artificial
gap closure. The solver shifts the friction cone by the smaller
material impulse after single-precision conversion.

At 1/128 s per step and 0.25 N·s cohesion, the 1/64 m/s trial holds
with approximately −16 N on the tip after four sweeps. With a positive
tolerance of 1e−12, the separating normal residual passes Chrono’s
convergence test after one sweep. The force is then −15.8623 N and the
tip retains a small outward velocity. At 1/16 m/s the required impulse
is 0.5 N·s and the tip separates with zero reaction in both cases.
Rust and Wasm replay both insertion orders. The C++ reference uses a
massive support to approximate a stationary prescribed body.

Run `bash src/tests/rust/fea-bullet-stack.sh BUILD OUT` with FEA
enabled and compare `OUT/cohesion.csv` with
`rust/tests/fea-bullet-stack-cohesion.csv`. A deformable triangle,
a moving plate and a fixed split quad share a 1/8 N·s cohesion limit
per contact. At friction 0 and 0.5 all six contacts carry compression
for 32 steps, then tension under an upward load of 8 N per node.
Increasing the load to 32 N per node on step 49 releases the triangle.
Its three contacts transmit zero force through step 55 and leave the
collision envelope on step 56. Rust and Wasm replay 714 contacts
across these two runs and check the shifted friction cone. Separate
analytical tests cover mixed compliance and cohesion, including
internal contacts between deformable faces.

### Rolling and spinning resistance in coupled mesh stacks

Run `bash src/tests/rust/fea-bullet-resistance.sh BUILD OUT` against
shared Chrono_core. Compare `OUT/cpp.csv` with
`rust/tests/fea-bullet-resistance.csv`. Rust and Wasm replay ten
impacts against a fixed support. Both insertion orders cover fast
rotation, fast rotation with compliance, slow rotation and each
resistance length set to zero individually. With rolling enabled
and zero spin length, the unrestricted spin row produces −1524.21 N·m
on the tip. With only spin enabled the two rolling components vanish.

Angular compliance uses the physical time step even when stabilization changes
the effective step for the sliding constraints. Rolling contacts have
their own compliance history and follow all ordinary contacts.

The last three fields record the direct world torque on the tip.
Chrono’s body contact torque reports only the force moment about the
updated center. The angular momentum check includes the direct torque.
During a PSOR sweep the angular projection can revise the reported
normal impulse after the solver has already updated linear velocity.
The fast rigid case shows a 0.752 N·s difference. The slow case shows
none. Tests compare the reported reaction and body motion separately.

Run `bash src/tests/rust/fea-bullet-stack.sh BUILD OUT` with FEA
enabled and compare `OUT/resistance.csv` with
`rust/tests/fea-bullet-stack-resistance.csv`. A free plate moves
between a fixed split quad and a deformable triangle. Chrono processes
the three sliding skin contacts before the three rolling rigid contacts
through step 46. Only the rigid contacts remain on steps 47–64.
At sliding friction 0 and 0.5, the runs contain 330 contacts each,
including 111 and 161 nonzero direct torques respectively. All 276
skin contacts have zero direct torque. The maximum discrepancy between
reported normal impulse and vertical momentum change is about
0.007 N·s. The horizontal momentum and vertical angular momentum
checks include the relevant force and torque components. Rolling
projection can also revise the normal after spin projection. In
the 0.5 friction run the largest excess over the spin limit computed
from the final normal force was 2.365 × 10⁻⁵ N·m at step 15.

### Rolling contacts with a linked deformable node

Compare the same generator's `OUT/resistance-linked.csv` with
`rust/tests/fea-bullet-stack-resistance-linked.csv`. The tied node and
its anchor use the same bar as in the linked stack case. Three link
rows precede the sliding contacts and the rigid resistance rows.
Only the tied corner remains in contact with the moving plate on
steps 47–53. The two 64-step runs contain 674 contacts, including
272 with nonzero direct torque. The peak difference in link reaction
between C++ and either port was 4.42e-12 N. The two replays allow
5e-12 N for this reaction and keep the original contact tolerances.

A separate native test alternates the collision masks of two tied
patches on a translating, spinning support. It checks an 88 N contact
force and the change in link reaction when the active patch changes.

### Crossing a deforming seam

Run `bash src/tests/rust/fea-seam.sh BUILD OUT` against the FEA build
at `5efde9d`. Compare `OUT/cpp.csv` with `rust/tests/fea-seam.csv`.
Five vertical bars support the tip and the four corners of two triangles
sharing an edge. The 1/8 m tip starts 1/32 m to the left of the seam.
Its load changes from (4, 0, −8) N to (0, 0, 8) N after step 64.

Each trace spans 96 steps of 1/128 s. Each row contains friction, step,
time, five XYZ position and velocity pairs, a face mask (1 for left,
2 for right, 3 for both), and each face's XYZ force on the tip in
left-to-right order. The C++ callback tests the two face interiors.
Rust and Wasm select contacts from the connected surface.

With zero friction, both interiors support the tip at step 23 as the
seam bends under load. The two distinct contact points must survive
shared-edge filtering. At friction 0.125 the last left contact occurs
at step 25 and the first right contact at step 29. This comparison
covers interior transitions. The C++ callback does not generate
independent radial edge or vertex contacts.

### Sequential projected SOR in a spinning mesh stack

Run `bash src/tests/rust/pjacobi-stack.sh BUILD OUT --psor` against
Chrono_core at `0514dda`. Compare `OUT/cpp.csv` with `rust/tests/psor-stack.csv`.
Repeat with `--psor-custom` for `psor-stack-custom.csv`. Two oppositely
spinning triangles strike a fixed swept triangle and each other in zero
gravity. Native Rust and Wasm compare both moving poses and velocities,
all three bodies' forces and torques, contact counts and solver statistics
over 64 steps of 1/256 s. Checkpoints replay the impact and separation.

Both runs have six contacts at step 22. Defaults take all 50 sweeps.
With omega 0.875, sharpness 0.75, tolerance 0.01 and a 20-sweep limit,
impact takes 11 sweeps and all other steps take one. Step 23 has three
unloaded contacts under defaults and one with custom settings.

### Sequential projected SOR with two supports

Run `bash src/tests/rust/pjacobi-multiple.sh BUILD OUT --psor` against
Chrono_core at `71678e3` and compare `OUT/cpp.csv` with
`rust/tests/psor-multiple.csv`. Repeat with `--psor-mixed` and
`--psor-mixed-wall` for `psor-mixed.csv` and `psor-mixed-wall.csv`.
A spinning sphere touches a swept triangle floor and wall for 128 steps
of 1/512 s. The baseline uses rolling and spinning resistance on both
supports. The mixed cases disable both on the floor or wall respectively.
Chrono processes the sliding-only contact first in each mixed case.
This matters because the second contact sees the first contact's velocity
change within the same sweep.

All three runs use 50 cold sweeps per step with unit relaxation and
sharpness. Compare the sphere state, solver diagnostics and all three
bodies' forces and torques. The C++ generator checks momentum using
the applied impulse, accounting for the change to the reported normal
multiplier during torque projection. These traces cover orthogonal
supports and zero normal recovery speed.

### Projected Jacobi for scalar rows

Run `bash src/tests/rust/pjacobi.sh BUILD OUT` against a shared Chrono_core
build at `71fb3fb`. Compare `OUT/cpp.csv` and `OUT/boxed.csv` with
`rust/tests/pjacobi.csv` and `rust/tests/pjacobi-boxed.csv`, respectively.
The generator also checks the results against a Python implementation
of simultaneous updates. The first 18 cases combine bilateral and
unilateral rows. Another 32 exercise boxed rows, including release at
both limits and warm starts close to the limits. Native and Wasm replays
check the iteration count, last incoming violation, maximum change in
impulse, final velocities and multipliers.

At `89c1206` the C++ solver also reproduces the free velocity of 3 for
a single variable of mass 2 with input impulse 6 and no constraint rows.
The updated generator checks seven empty sweeps with zero tolerance
and one with tolerance 1e-12. Both return zero violation and change.

The default relaxation is 0.2. Chrono measures violation before applying
each simultaneous update and uses strict inequality for early stopping.
Unilateral rows ignore positive residuals. Boxed rows ignore the residual
when the previous multiplier lies less than 1e-4 from a bound or beyond
it. These rules can give different stopping decisions for a unilateral
row and a boxed row with the same projection. Warm starts retain the
supplied multipliers without adding their impulses to the free velocity.

### Projected Jacobi with sliding contacts

Run `bash src/tests/rust/pjacobi-contact.sh BUILD OUT` against Chrono_core
at `5d94283` and compare `OUT/cpp.csv` with `rust/tests/pjacobi-contact.csv`.
These 40 cases couple a bilateral row to a contact with unequal diagonal
entries. Chrono averages 1.625, 1 and 1.3125 for the three contact rows,
leaving the bilateral diagonal at 1.375. Each sweep computes all trial
impulses from the incoming velocity, projects the contact cone and then
smooths the result. The normal can change during projection. Only its
negative residual contributes to the contact stopping test.

The Rust and Wasm replays check the final six velocities, four impulses,
iteration count, violation and largest change in impulse. Additional tests
exercise multiple contacts.

### Rigid projected Jacobi trajectory

Run `bash src/tests/rust/pjacobi-rigid.sh BUILD OUT` with the shared C++
build at `5d94283` and compare `OUT/cpp.csv` with
`rust/tests/pjacobi-rigid.csv`. A 2 kg sphere slides on a fixed swept
triangle under gravity for 128 steps of 1/512 s. The initial overlap is
1/128 m. Recovery and restitution are zero. The friction coefficient is
0.5. Chrono applies 50 cold-start sweeps with relaxation 0.2 per step.

Compare pre-step witnesses, normals and signed gaps, post-step motion,
contact loads and incoming violation on the last sweep. Verify the
checkpoint at step 64 preserves the selected solver and subsequent
motion. The solver also accepts joint-only steps.

### Projected Jacobi with rolling and spinning resistance

Run `bash src/tests/rust/pjacobi-resistance.sh BUILD OUT` against the
shared Chrono_core build at `c6fce82`. Compare `OUT/cpp.csv` with
`rust/tests/pjacobi-resistance.csv`. The 30 cases cover rolling alone,
spinning alone and their combination. The Schur averages are 1.3125
for force and 1 for torque. With the default relaxation on the first
cold sweep, the applied normal impulse is 0.43495625. The stored value
is 0.52672615 for spin alone or 0.56721068 with rolling. Chrono saves
the force increment before the angular projection modifies the normal.

For the 128-step trajectory, use `bash src/tests/rust/pjacobi-rigid.sh
BUILD OUT --resistance` and compare with
`rust/tests/pjacobi-rigid-resistance.csv`. The same sphere starts at
angular velocity (0, 1, 0.5) rad/s. Both bodies have rolling length
1/64 m and spinning length 1/128 m. The reported normal force times
the time step exceeds the applied normal impulse by up to 0.013131 N·s.
Check the angular impulse using the direct couple plus the moment of
the applied impulse about the pre-step center. These comparisons cover
a single active angular contact.

### Projected Jacobi with two simultaneous resistance contacts

Run `bash src/tests/rust/pjacobi-multiple.sh BUILD OUT` against Chrono_core
at `8d9bb67`. Save `OUT/cpp.csv` as `rust/tests/pjacobi-multiple.csv`.
Repeat with `--custom` and `--early` for `pjacobi-custom.csv` and
`pjacobi-early.csv`. A spinning sphere contacts a swept triangle floor and
wall throughout 128 steps of 1/512 s. Both contacts use rolling and
spinning resistance. The native and Wasm tests compare sphere state,
all three bodies’ loads, contact counts and solver diagnostics, then
replay from a checkpoint after 64 steps.

Defaults use 50 sweeps. With relaxation 0.4, sharpness 0.75 and tolerance
0.001 the solver uses all 12 allowed sweeps. Tolerance 0.9 deliberately
exercises early termination. With zero-based indexing, step 104 takes
six sweeps and steps 105–127 take one each.

### Mixed sliding and resistance contacts in projected Jacobi

With Chrono_core at `89c1206`, repeat the floor and wall run with
`--mixed` for `rust/tests/pjacobi-mixed.csv` and `--mixed-wall` for
`rust/tests/pjacobi-mixed-wall.csv`. The first case disables angular
resistance on the floor and the second disables it on the wall.
Both use default solver settings. Each of the 256 steps has one
sliding-only contact with three rows and one resistance contact with six.
Chrono injects the sliding-only rows first in both configurations.
Only the resistance contact can apply a direct torque or revise its
reported normal impulse after the velocity increment. Both supports
can experience a moment from the force at the contact point.

### Projected Jacobi with a spinning mesh stack

Run `bash src/tests/rust/pjacobi-stack.sh BUILD OUT` with Chrono_core
at `0c2483e` and compare `OUT/cpp.csv` with `rust/tests/pjacobi-stack.csv`.
Two oppositely spinning 2 kg triangles descend onto a fixed triangle
in zero gravity. Each mesh has a 1/32 m sweep radius. Both interfaces
activate at step 22 (zero-based), with six contacts in total. Two
contacts remain at step 23 and the meshes then separate.

The 64 steps of 1/256 s check both moving bodies' poses and velocities,
all three bodies' forces and torques, contact counts and final sweep
diagnostics. Replaying from checkpoints around impact checks the contact
state during separation. At zero tolerance Chrono takes all 50 sweeps
even in free flight. Rust and Wasm report these empty sweeps directly,
with zero violation and zero impulse change. With positive tolerance
the strict stopping test succeeds on the first empty sweep.

### Replaying the coupled solver

The two frictional seam runs above exercise 2,696 active calls to Chrono's
`ChSolverBB`. The instrumented fixture checks that both body traces remain
byte-identical to the original traces. It records each free velocity, bias
and Jacobian before solving, then records the multipliers and final velocity.

| Friction | Single contact | Two contacts | Calls reaching 300 iterations |
| --- | ---: | ---: | ---: |
| 1/32 | 214 | 1,068 | 66 |
| 0.5 | 350 | 1,064 | 198 |

Given these inputs, Rust's `Bb::solve_contacts` and Wasm's `solveContactRows`
both matched every iteration count (129,956 iterations in total), all 14,484
impulses and all 16,176 velocity components with exact numeric equality.
This includes the zero-envelope box at step 213 with friction 0.5, where
both targets took 276 iterations and matched all six multipliers. This
replay bypasses pose reconstruction, collision detection and constraint
assembly. The continuous comparison above also checks the resulting body motion.

With the debug Rust library, runtime and shared Chrono build from above, run

```sh
bash src/tests/rust/mesh-bb.sh build out/bb
rustc --edition 2021 --extern chrono_rs=target/debug/libchrono_rs.rlib src/tests/rust/mesh-bb-native.rs -o out/bb/native
out/bb/native out/bb/bb.csv
node src/tests/rust/mesh-bb-wasm.mjs dist-runtime out/bb/bb.csv
```

### Native and Wasm reproducibility

The six drop variants above cover 48 trajectories at 256 Hz. Across all 12,288 continuous steps and 12,288 independent restarts, native Rust and Wasm produced exactly equal numeric CSV values for body state, contact count, depth, witness coordinates and normals. Use `--cross-exact` to check these fields after generating the two replays. The two impulse summary columns are checked against momentum separately because the JavaScript reporter uses its own length calculation. The default comparison still checks the dynamics against C++.

Previously, different implementations of `hypot` rounded the same raw cylinder normal differently at step 25. On the frictional seam this also affected tangent directions and the BB iterate chosen after projection. Vector and quaternion lengths now use the same corrected hypotenuse calculation on both targets. The norm change alone preserved the native frictional seam CSVs at revision `9f93fda`. This check covers the recorded scenes and does not establish deterministic execution for arbitrary systems.

### Smooth contact on a shared edge

`System.mesh_contact_mode` and `world.setMeshContactMode("per-triangle")` allow each triangle to contribute a separate contact under any rigid contact law. The default remains solver-dependent. Use `bash src/tests/rust/smc-mesh-primitive.sh build out/mesh-smc dist-runtime` with the shared Chrono_core build to compare a 0.25 m sphere against a sheet with a 0.03125 m sweep. The comparison covers both insertion orders and a face or diagonal support for 400 steps each, plus four separated placements.

- All 1,604 samples matched ChSystemSMC in contact count and effective radius. The first vertical force was 3.99938 N on the face and 7.99876 N over the diagonal. Native Rust and Wasm produced identical vertical forces.
- With single-precision Bullet, maximum errors were below 0.000169 N in force, 1.98 × 10⁻⁸ m in depth, 5.72 × 10⁻⁹ m in height and 4.83 × 10⁻⁷ m/s in vertical velocity. Replaying the C++ depth and incoming speed reduced the maximum force difference to 3.56 × 10⁻¹⁵ N.
- This checks sustained normal loading. The next comparison covers tangential motion. Both tests used single-precision Bullet.

### Sliding and rolling across a mesh seam

Run `bash src/tests/rust/smc-mesh-slide.sh build out/mesh-slide dist-runtime` to compare a sphere crossing a diagonal seam with initial speeds of 1.25 m/s and either 0 or 5 rad/s. Each trial uses Hertz contact, independent triangles and 400 steps of 1 ms. Both insertion orders are tested.

- Contact counts matched ChSystemSMC at all 1,600 steps. Two triangles supported the sphere for 188 steps per initially sliding trial and 128 per initially rolling trial. Native Rust and Wasm agreed on force components within 4.87 × 10⁻¹³ N.
- Maximum component differences against C++ were below 0.00347 N in force, 1.34 × 10⁻⁷ m in position, 2.05 × 10⁻⁶ m/s in velocity and 3.05 × 10⁻⁶ rad/s in spin. Depth agreed within 7.23 × 10⁻⁸ m.
- `ChContactContainer::SumAllContactForces` uses the updated body center when queried after stepping. Rust accumulates moments at the start of the step. Translating the C++ torque to the starting center reduced the maximum difference from 0.04121 N m to below 2.70 × 10⁻⁵ N m. Both CSVs retain the original torque readings.

## Rigid-body speed limits and gyroscopic torque

Run `bash src/tests/rust/body-speed.sh build out/body-speed dist-runtime` with the shared Chrono_core build. The 16 trials compare unconstrained rigid bodies in ChSystemSMC with initial speeds above the limits, sustained force and torque, a rotated asymmetric inertia tensor, and an explicit clamp before stepping. Each trial varies both the speed limiter and the gyroscopic term. ChBody clamps on update, including after integrating the pose. With 1.95 m/s initial speed, 20 m/s² acceleration, a 2 m/s limit and a 0.01 s step, the body travels 0.0215 m and finishes at 2 m/s.

Across 1,856 samples the maximum component errors against C++ were below 2.78 × 10⁻¹⁷ m in position, 2.23 × 10⁻¹⁶ m/s in linear velocity, 1.10 × 10⁻¹² in quaternion components and 1.96 × 10⁻¹¹ rad/s in angular velocity. Native replay with 16 midpoint restarts matched Wasm angular velocity within 3.11 × 10⁻¹⁵ rad/s. A separate NSC check on all three axes in both body orders produced a 6 N s impulse and 1 m/s rebound for a 2 kg ball approaching at 10 m/s with a 2 m/s cap and 0.5 restitution. The tests do not establish constraint consistency when stored speeds are capped after solving a driven mechanism.

## Stiff smooth contact status

The C++ stiff-contact path now computes and inserts the stiffness and
damping matrices directly. Use a solver that supports KRM blocks, such as
`SPARSE_QR`, for implicit C++ steps. The [C++ generator](../src/tests/rust/core-contact-objects.sh)
uses the production implementation without modifying the solver source.
The [fixture](tests/core-contact-objects.csv) keeps the compatibility
columns from `47d2a9b0d1` and records current Q, K, R and 12 implicit
steps separately. The [checker](../src/tests/rust/check-contact-stiffness.py)
compares the 24 current contact cases with an independent rigid-frame
calculation. Using the maximum component error divided by the larger
of one and the largest reference component for each block, the maximum
errors were 2.30 × 10⁻¹³ for Q, 2.85 × 10⁻¹¹ for stiffness and 4.27 × 10⁻⁹
for damping.

The current linearization keeps the collision normal fixed, transports
swept-surface witness offsets and reduces the position increment for
shallow overlaps. The [contact regressions](../src/tests/unit_tests/physics/utest_CH_contact_state.cpp)
exercise all 12 rigid-body columns, a frictionless wall at 1 μm overlap,
particle rotation, ANCF and rotational proxies, peridynamics, custom force
and torque callbacks, slot reuse, stiffness toggling and NSC settings.
The native Rust and Wasm contact suites also check the shallow wall and
replay the updated fixture. These checks cover rigid-body parity. The
proxy and peridynamics regressions exercise the C++ implementation.

## Persistent body loads

Run `bash src/tests/rust/body-accumulator.sh build out/body-accumulator dist-runtime` against the shared Chrono_core build. The comparison uses a spinning asymmetric body and two independent ChBodyFrame accumulators. Seven events add forces at local and world points, apply pure torques and selectively clear the slots. The stored force stays in world coordinates and the stored moment stays in body coordinates.

- Over 401 samples, native Rust and Wasm differed from C++ by less than 6 × 10⁻¹⁴ N in force, 3.4 × 10⁻¹⁴ N m in torque and 1.3 × 10⁻¹³ rad/s in angular velocity per component. Native and Wasm forces agreed within 3.12 × 10⁻¹⁵ N.
- Restarts at steps 200 and 220 exercise both populated and empty slots. Native replay reproduced the uninterrupted checkpoints byte for byte. The Rust archive preserves slot indices and contents. The C++ ChBodyFrame archive in this checkout omits the accumulators. This test compares trajectories and does not exchange archive formats.

## Moving-point accelerations

Run `bash src/tests/rust/body-acceleration.sh build out/body-acceleration dist-runtime`. Two rotating asymmetric bodies with identical initial states and loads are simulated separately for 400 steps each, with and without speed limiting. The C++ reference uses ChBody state accessors and ChFrameMoving point transformations. Generalized acceleration is the change from incoming to solved rates divided by the step duration. Angular acceleration uses local principal axes and the new orientation. Speed clamping affects the outgoing stored velocities after the solver computes the rates used for acceleration.

- Over 800 samples, the largest acceleration component differences from C++ were below 2.50 × 10⁻¹¹ m/s² for point queries and 4.52 × 10⁻¹² rad/s² for angular acceleration. Native and Wasm point accelerations agreed within 1.02 × 10⁻¹² m/s².
- Both trials restart after step 200. The native checks compare every subsequent checkpoint byte for byte with the uninterrupted simulation. The optional AA01 section preserves nonzero linear and angular accelerations. Legacy archives omit both values and resume with zeros.
- Contact impulse acceleration has separate native tests for both PSOR and coupled BB. The C++ moving-point fixture uses a free body and does not cover constrained acceleration recovery.

## Composition of moving frames

Run `bash src/tests/rust/moving-frame.sh build out/moving-frame dist-runtime` to compare ChFrameMoving transformations for two spinning, accelerating rigid bodies, a rigid attachment and a frame moving relative to its parent. The fixture checks eight queries per step over 400 steps and restarts after step 200. It exercises both directions of relative motion.

- Across 3,200 samples, maximum component differences from C++ were below 1.51 × 10⁻¹² m in position, 6.30 × 10⁻¹² m/s in velocity, 1.58 × 10⁻¹² rad/s in spin, 4.11 × 10⁻¹¹ m/s² in acceleration and 1.21 × 10⁻¹¹ rad/s² in angular acceleration.
- Native and Wasm linear accelerations agreed within 2.27 × 10⁻¹² m/s². Independent Rust tests differentiate nested trajectories with nonparallel spin axes. Chassis tests cover a driver and reference origin offset from the mass center.

## Auxiliary body reference frames

Run `bash src/tests/rust/auxref.sh build out/auxref dist-runtime` with Chrono_core and Node. The test follows both setter sequences in `utest_CH_body_auxref.cpp`, then drives an asymmetric body for 400 steps. It moves COM relative to REF at step 100 and reattaches REF without moving COM at step 200.

- Of 1,224 frame samples, 1,216 compare all fields. Eight compare poses only after replacing the orientation. Rust retains physical world velocities and accelerations. C++ retains raw quaternion derivatives, so the reported angular rates can differ. The fixture initializes zero angular acceleration explicitly and recomputes REF from COM to avoid stale cached acceleration. It calls `system.Update` after COM relocation to refresh C++ gyroscopic torque before the next step.
- Maximum component errors against C++ were below 5.4 × 10⁻¹³ m in position, 4.1 × 10⁻¹² m/s in velocity and 2.15 × 10⁻¹¹ m/s² in acceleration. Native and Wasm replay agreed within 4.5 × 10⁻¹³ across compared fields. The fixture exercises two Wasm checkpoint restores and an independent native midpoint replay.
- The optional RF01 section stores each nonidentity REF pose in COM axes. Legacy chassis checkpoints retain their COM-local meshes. New chassis installs store the mesh in REF. Collision bounds, primitives, mesh pairs, sensor targets and default SCM geometry follow REF. Native tests check torque about COM for offset frictionless spheres with penalty contact, PSOR and coupled BB.
- Outstanding work includes raw quaternion derivative compatibility and automatic rebasing of attached markers.

## Contact stack and front suspension

- `solver-stack.sh` extracts the 15-sphere descriptor from the C++
  convergence demo. Both replays solve the same rows. With the demo
  tolerance of 1e−6, preconditioned BB converges in 86 and 101 iterations
  for snapshots 1 and 4. Unscaled BB needs 97 and 103. APGD exhausts
  all 120 with residuals of about 0.00971 and 0.01147. This isolates
  the solvers from differences in collision detection.
- `vehicle-steering.sh` uses HMMWV JSON parts to construct a fixed-chassis
  front suspension in Chrono_core. Compare 41 samples over 320 steps.
  The shaft Jacobian is −1, so the physical torque has opposite sign
  to the C++ multiplier. The benchmark excludes tire forces and the
  full powertrain.

## Additional comparisons and limits

- [Directed curve distances](tests/curve-segment.csv) extend the
  `curve-distance` checks with 126 cases generated by
  [curve-segment.sh](../src/tests/rust/curve-segment.sh). The same two
  tests compare both directed and symmetric distances. The Rust nearest
  search uses the first actual distance instead of a 9,999,999 sentinel.
  Projections very far from a curve can differ.
- [Nested sequence edits](tests/sequence-operator.csv) add 51 samples
  to `sequence-edit`. The C++ reader reloaded the Wasm export with a
  shared ramp inside and outside a repeated operator.
- [Native adapters](README.md#native-language-bindings) use the same
  solver as Rust and Wasm. The two revolute scenes each run 10,000
  linearized implicit Euler steps with PSOR. Python, C#, Rust and JS
  compare time, position and velocity to the same C++ trace.
- The STEP comparison uses OpenCascade via cadquery-ocp for regeneration.
  It checks the parent and two children against default and adaptive
  volume integration. It leaves tessellation and inertia open.
- `parser-opensim` uses the original OpenSim reader. The three trees
  include pin, ball, universal and weld joints. The replays allow 2,048
  solver sweeps per step. The two demo actuators are reported as skipped.
- `parser-opensim-actuators` replays `PointActuator` and `TorqueActuator`
  loads with `compiled_quirks`. The compiled C++ takes a local point in the
  center-of-mass frame (ChParserOpenSim.cpp:270), not the documented body
  frame, and turns a torque axis with the world-aligned frame that body A
  carries from assembly (ChLoadsBody.cpp:303); at assembly a global axis is
  thus turned by the transpose of the body A rotation. A third case puts
  the torque reactions on the moving bodies. The difference grows from
  2.8e-13 after one step to 4.9e-11 after 32 steps, within 1e-10.
- `parser-adams-shapes` replays the GRAPHICS shapes of ChParserAdams with
  `compiled_quirks`. The compiled parser centres a CYLINDER on its CM marker
  and a BOX on its CORNER marker (ChParserAdams.cpp:543 and :615), where ADAMS
  puts the marker at the center of one end and at one corner; the box of the
  test deck runs from x = 0 to 4 along the pendulum, as ADAMS draws it, only by
  default. A box whose corner field is the ADAMS abbreviation `COR` (the
  Prismatic decks) is reported as two unexpected tokens and not drawn
  (ChParserAdams.cpp:607). GetBodyList and GetJointList are empty, because
  `m_bodyList` and `m_jointList` are never filled; SetVerbose stores a flag
  that nothing reads. The report maps are unordered, so the entry lines of
  each section are sorted.
- `parser-opensim-shapes` replays the shape stage of ChParserOpenSim with
  `compiled_quirks`, each case in its own process: the parser keeps its shape
  table in a file-static map (ChParserOpenSim.cpp:693) that a second Parse in
  one process reads with the bodies of the first system. The compiled link
  cylinder is centred at half the difference of its two points
  (ChParserOpenSim.cpp:746 and :764), which is the documented midpoint only
  for a center of mass at the reference origin, and its collision cylinder is
  half as long as the visual one, because `utils::AddCylinderGeometry` takes
  the half length as the height (ChParserOpenSim.cpp:839); a colliding body
  without a cylinder crashes in SetFamily (ChParserOpenSim.cpp:843), so that
  case uses a deck where every body has a link. A cylinder is compared by its
  center and axis: for a link along Y the roll that SetFromAxisX picks follows
  the 1e-17 rounding of the joint position. The report maps are unordered, so
  the generator sorts the entry lines of each section; the console line that
  prints two node addresses (ChParserOpenSim.cpp:159) is left out.
  The compiled mesh folder joins `parent_path()`, `/` and the stem
  (ChParserOpenSim.cpp:122), so a document without a folder reads its meshes
  from `/model/` in the root of the file system; by default the folder is
  `model/`, next to the document, as the comment at :114 documents.
- `fmi-drive` compares the fixed-housing HMMWV shaft assembly with
  Chrono_core at 1 ms intervals. The standalone FMU replays the same
  outputs. The original complete vehicle FMU has separate chassis and
  suspension dynamics.
- `tdpf-heave` compares 307 snapshots over 14,084 steps. The generator
  combines Chrono_core with the pinned SEA-Stack hydrostatic, excitation
  and radiation components and the sphere coefficients from
  `data/fsi-tdpf/sphere_5.0/sphere.h5`. It uses a single-axis data
  initializer. An end-to-end TDPF module comparison remains open.
- The two graphics fixtures run extracted demo code with Chrono_core.
  `irrlicht-paths` compares 303 world markers and an analytic camera.
  `vsg-wave` compares selected corners and totals over 15,000 triangle
  corners at eight stages. Neither needs a window or a GPU.

## Nonlinear stepping and contact solves

- `step-control.sh` uses ChTimestepperHHT with a cubic spring, viscous
  damping and a fresh Jacobian every Newton iteration. For two damping
  parameters the 128 recorded intervals check positions, rates,
  accelerations, internal step sizes, success counts and iteration totals.
  The first 1/16 s request needs one rejection and two half steps.
- `solver-admm.sh` runs 32 cold solves on two sliding-contact snapshots.
  With a tolerance of 1e−6, adaptive BASIC converges in 7 and 20 trials,
  adaptive Nesterov in 25 and 36. Both snapshots also test iteration
  exhaustion. These are assembled constraints with diagonal mass.
- `field-plasticity.sh` checks total and incremental material updates
  against ChContinuumPlasticVonMises. Axial and shear paths retain a
  permanent set on unloading. Reversal increases the cumulative work
  from 30,000 to 90,000 J/m³. Mesh-level unloading remains open.
- `sequence-edit.sh` adds a serialized cubic fillet. Eigen zero
  initialization supplies unspecified entries in Chrono’s cubic system.
  The C++ reader reloaded all three Wasm exports with matching traces.

- `field-boundary.sh` compares 24 flat and bowed boundary cases and ten
  thermal solutions. The C++ reference uses Chrono shape functions,
  normals, heat flux, capacity and quadrature with an independent Eigen
  assembly. Chrono lacks a ten-node thermal element. The bowed faces
  check surface powers only.

## Coupled systems and moving sensors

- The universal swing runs 4,096 steps with two moving bodies. During
  anchor drift the moment at A differs from the negated moment at B by
  up to 2.52e−6 N·m. The tests check both anchor and mass-center moments
  and restart halfway through the four seconds.
- `shaft-chain` compares a three-shaft train with two signed ratios under
  preload and reversal. `beam-sections` checks centered, compensated and
  rotated sections across five static loads. The floating-frame test
  compares 2,076 quantities for each of five instantaneous beam states,
  using the same reduced basis as C++.
- The two mounted tire tests use prescribed spindles. They compare
  bristle states, tire forces and moments through reversal, camber
  and loss of contact. Single-point Fiala now includes Chrono’s camber
  scaling. The other two methods normalize the final contact axes.
- The LiDAR generator compiles extracted sensor formulas for the CPU
  alongside ChSystemSMC. It checks ranges, labels and timestamps for
  three 9 × 2 windows. It does not run OptiX.
- `optix-sensors.sh` compiles the unchanged OptiX ray generation,
  intersection, hit and miss programs for the host. `optix-host` supplies
  the CUDA and OptiX interfaces: `optixTrace` tests every object in f64
  and calls the hit program of the nearest one. Three scenes hold spheres,
  boxes, cylinders and meshes at rest, in motion and inside a 5 ms window.
  A hit point can differ by 6·10⁻⁶ m, because the shaders use f32. The
  Rust rays reproduce two defects of the shaders in the test only: the end
  disks of a cylinder report the normal (0, 1, 0), and all sensors except
  the cameras use the first material of a mesh with many materials.
- The FOV lens of the shaders is not symmetric. The condition
  `d.x > 1e-5 || abs(d.y) > 1e-5` omits the absolute value of `d.x`, so the
  center row of an image with an odd height has pinhole rays on its left
  half. The table holds an image of 27 × 1 pixels that shows this. The Rust
  and WGSL lenses bend both halves.
- `optix-camera.sh` compiles the color camera in the same way. The buffers keep
  the full f32 precision in place of half floats, and the generator names the
  two random numbers of one call, because the order of arguments depends on
  the C++ compiler. All 7,180 pixels agree within 10⁻⁴ plus the change of the
  f64 value when the sensor turns by 3·10⁻⁶ rad. The Rust camera keeps the
  formulas of the shaders: the direct light of the legacy shader holds the
  cosine twice, each light of the path integrator replaces the one before it,
  and `phys_cam_raygen.cu` always applies the fog, which `ColorCamera::compiled_quirks`
  reproduces; by default the fog follows the `use_fog` of the camera.
- `sensor-formulas.sh` compiles the CUDA kernels of the filters for the host,
  and the branch without OptiX of the same filters. The enum
  `sensor::Formulas` selects one of them, and the README lists the
  differences.
- `gpu/tests/rays.rs` traces four times as many rays per axis through the
  same scenes on a GPU. A result can differ by 10⁻⁶ of the distance plus the
  change of the f64 value when the sensor turns by 2·10⁻⁶ rad. A ray that
  hits another surface passes when one of the turned rays hits this surface.
- The YAML reader checks the slider-crank example against ChParserMbsYAML
  and yaml-cpp. The comparison covers the first eight steps without
  impact plus independent command samples through reversal.
- Python and C# replay the four spinning fixtures, comparing both poses,
  linear and angular velocities, net loads and all 428 contact records
  through 384 steps. Each individual comparison includes the signed gap,
  normal, both points, radius, force and direct couple.

## Coupled mechanisms and solvers

- `joint-loop.sh` runs two universal joints and an offset distance rod
  between three moving bodies. At 68 times through loading, reversal and
  release the tests compare kinetic energy, length, signed tension and
  six endpoint reactions. A second run replaces the first universal joint
  with a prismatic guide and reverses an oblique load twice. Both targets
  restart halfway through both runs. The slider test uses 300 PSOR
  iterations because eliminating the slider arm changes convergence.
  It integrates work from the mass-center loads and compares it with
  C++ work at the two moving markers to 1e-12 J over 512 steps.
- `slider-control.sh` drives Chrono HHT through a stiffness jump from
  10 to 8,000 N/m in a reduced planar model. With both alpha values,
  three rejected trials cut the step from 1/32 to 1/256 s. Tests match
  the 180 accepted times, retry and iteration counts. The largest
  multiplier difference was below 2.1e-10 N.
- `solver-mixed.sh` runs 36 ADMM cases with bilateral rows and optional
  friction, then repeats each with a changed impulse. Wasm agreed within
  8.8e-15 using the same starting values. Reusing its own previous
  solution increased the largest difference to 1.75e-8. The accelerated
  method divides initial dual values by the small bilateral penalty.
- `sequence-motion.sh` checks shared angular commands before and after an
  edit and a duration change. Chrono reproduced the last 16 samples after
  reading the Wasm export. `archive-anchor.sh` checks four initial system
  assemblies with displaced local motor anchors.
- `archive-anchor-restart.sh BUILD OUT WASM` saves the displaced assemblies
  at step 112. On the tilted speed motor, restarting without recovering
  the phase changed the first torque by 1,985 N·m. Correcting the speed
  offset reduced the peak C++ restart difference below 3e-13. Resuming
  two generations of Wasm exports in C++ kept errors below 2e-11.
- `sequence-splice.sh BUILD OUT WASM` checks moved definitions, shared
  references, weights, timing, jerk and rotation through twelve edits and
  reloads. C++ reproduced the 168 samples from Wasm exports byte for byte.
- `solver-precondition.sh` repeats mixed solves with diagonal scaling,
  averaging the three entries in each sliding contact before taking the
  square root. Tests require matching iteration counts and compare physical
  residuals, velocities and impulses within 1e-11.
- `shaft-branch.sh` uses SparseQR and fixed-step HHT. The clutch locks at
  step 20, slips in the opposite direction at 62 and locks again at 102.
  The peak reaction difference was below 4.5e-11 N·m.
- `beam-transient.sh` uses ChElementBeamEuler matrices at rest and advances
  the linearized system with ChTimestepperNewmark. Three 64-step runs
  check eccentricity, transverse inertia and damping under load reversal
  and release. Large rotation and gyroscopic terms remain untested.
- Run `vehicle-steering.sh BUILD OUT --free` for the two HMMWV sweeps.
  Both use a free chassis at 3 m/s, two reduced wishbone axles with four
  rims and reversing shaft torques. Each runs 160 steps at 0.5 ms with
  restart at step 80. The larger steering command reaches the 0.6 m/s
  rack recovery limit. Wheel-center forces are prescribed.
- `vehicle-steering.sh BUILD OUT --road` replaces wheel-center forces with
  four HMMWV Fiala tires on two surfaces with friction 0.75 and 0.5.
  The first nominal slip is +0.06533 and the loaded slip is −0.002667.
  The latter drives a longitudinal force of −517.144 N. Both targets
  compare 160 steps and restart halfway. Shaft torques remain prescribed.
- `solver-blocks.sh` repeats mixed ADMM tests with off-diagonal inertia.
  Unscaled and preconditioned runs agree on iteration counts and match
  the C++ reactions, velocities and residuals to 1e-11.
- `archive-profiles.sh BUILD OUT WASM` exports five shared motor graphs
  and a sequence. C++ checks the pointer aliases and reproduces all 180
  rows after loading the original and edited Wasm exports.
- `field-curved.sh` uses Chrono ten-node structural shape functions and
  the thermal material law in a separate C++ scalar assembly. Graded
  blocks contain 6, 48 or 384 cells. The quadratic field balances 12 W
  on every mesh. For the quartic field the integrated surface powers
  are 21.34, 20.95 and 22.85 W. The reactions balance 24 W on each mesh.
  Four transient steps also check thermal storage and boundary power.
- `thermal-prescribed.sh` advances a layered 12-cell block in ChSystemSMC
  for 64 steps. Reactions include fixed-node storage. For fixed nodes
  use the prescribed temperature change divided by the step duration.
  The discrete energy balance error stayed below 2e-13 J.
- `solver-steps.sh` compares the three adaptive ADMM policies on coupled
  inertia blocks. The checks require identical iteration counts and
  1e-11 agreement on residuals, velocities and impulses for 72 cold and
  72 warm solves.
- `vehicle-steering.sh BUILD OUT --powered` applies 350 then −250 N·m to
  the driveshaft through an angled gearbox and rear open differential.
  Input power changes from 12,064.96 W at step 80 to −7,818.88 W at 88.
  Tests check the two output powers, housing loads and momentum. The
  clutch stays open throughout the C++ run.

## Translating indexed meshes

`mesh-sweep.sh` uses Chrono closest-feature distances and an independent
time search over every face pair. Rust prunes the index by overlapping
time intervals before testing triangles. Across both input orders the
tests agree on 140 hits, 52 misses and every face pair. The maximum
time fraction error was 1.12e-16 or less. These are geometric queries.
Bullet's discrete manifold and the simulation step are unchanged.

## Rotating triangle pairs

`rotating-sweep.sh` advances by the gap divided by a relative speed
bound using Chrono rotations and closest-feature distances. Rust instead
bounds projections over time intervals by the error between each arc
and its chord. Of 192 ordered comparisons, 162 hit and 30 missed. The
largest upper-time error was below 5.69e-11 with a tolerance of 1e-10.
These checks cover the geometric onset of contact. A separate analytical
case makes 16 complete turns within the step.

`rotating-mesh-sweep.sh` compares every candidate pair on two-face
patches. Both orders reproduce 178 hits, 14 misses and the C++ face
indices. At tolerance 1e-10 the largest upper-time error was below
5.76e-11. An unresolved grazing pass cannot silently select a later hit.
On search failure a bounded static query can still establish overlap at
time zero.

## Particles, motion and contact

- The SPH piston generator compiles the original wave function and
  `CfdCalcDvDt_D` for a CPU host in double precision. An independent
  loop advances four samples between a moving marker and a fixed wall.
  It uses analytical derivatives with the right-hand acceleration at
  onset. Each viscosity law runs 4,608 steps including a 0.125 s delay
  and two periods. The table gives step-start motion, midpoint force,
  impulse accumulated over the current cycle and end-of-step particles.
  The three-dimensional CUDA wave tank remains untested.
- The emitter generator uses GCC and libstdc++ to reproduce the draw
  order. The first trace tests mixtures at a moving outlet. The second
  tracks 628 survivor positions and 48 removals per case. A detector
  margin of 0.5 m reports 14 crossings and 0.1 m reports two.
- The steering reference uses prescribed poses. At the forward seam C++
  indexes an unwrapped successor, so that pass starts the same control
  polygon two knots later to keep the query in bounds. The reverse C++
  pass and both Rust passes use the original path.
- DEM mesh rolling reuses the C++ friction and Schwartz helpers on the CPU
  with user units. The diagnostic crosses the threshold at step 12,690
  (1.269 s). CUDA quantization and parallel accumulation remain open.
- The fracture reference uses Chrono NSC and Bullet. Both sphere radii
  break four of the original 426 bonds at 175 µs. At 600 µs the 0.7 m
  sphere leaves 258 bonds and the 0.2 m sphere leaves 297. The reduced
  box has no floor, friction, restitution or penetration recovery.
- The M113 reference assembles 63 left and 64 right shoes and tests the
  original sprocket callback on 102 poses. The 282 ordered records include
  58 positive roller gaps and four lateral guide hits. The comparisons
  cover geometry before the dynamics solve.

## Direct solver diagnostics

The Rust direct solver uses sparse LU and natural column order. The
`direct-diagnostics.sh` generator uses Chrono_core SparseLU. It tests
the diagonal example from MUMPS and two 21-coordinate blocks verified
against full 10,767-unknown wheel solves with a 1 ms step. The temporary
wheel input drops midside-only node set references, and the bench omits
random stones and graphics. Compare pattern reuse with fresh analysis,
multiple right-hand sides, transpose solves, backward errors and null
pivots. The wheel comparison uses no vendor backend.

The separate `mumps-engine.sh` generator instruments the C++ demo and
links the original ChMumpsEngine to sequential MUMPS. The 5.8.2 run
gave zero backward error on the nonsingular diagonal and identified
the third pivot after zeroing that entry. The final right-hand side
is inconsistent. MUMPS returns an iterate with residual 3. Rust rejects
that solve and matches the residual and backward error of the supplied
iterate. The portable library does not link MUMPS.

The [ordered solves](tests/direct_ordered.rs) extend the comparison to
20 right-hand sides, including transposes, a values-only refactorization
and an indefinite symmetric matrix with three negative pivots. The
[generator](../src/tests/rust/mumps-ordered.sh) initializes symmetry
before analysis. The original engine needs a new initialization after
changing the symmetry mode. MUMPS 5.7.3 and 5.8.2 agreed to 1.78 × 10⁻¹⁵
on these cases. The largest Wasm solution difference was 2.67 × 10⁻¹⁵.
Rust factors with its own sparse LU and accepts an explicit permutation.
It does not reproduce MUMPS postordering, parallel scheduling or pivot logs.

[PARDISO comparisons](tests/direct_pardiso.rs) use the original Chrono
adapter and sequential LP64 oneMKL. Both fresh analysis and a locked
pattern are checked over two revisions of three matrices, including the
21-coordinate wheel patches. Maximum Wasm solution deviation was
4.45 × 10⁻¹⁵. The portable solver accepted refinements on eight of the
twelve cases. It counts accepted corrections, which can differ from
the PARDISO iteration count. The complex adapter remains untested.

## Blender scene export

[Scene checks](tests/blender_scene.rs) include a world camera, a
body-mounted camera, wire thickness, resolution and moving point lights.
The C++ generator uses trusted custom commands for the moving light.
The Rust exporter uses typed fields. It emits global axis flags for
the importer because the original assignments had local scope.
All six exports loaded in Blender 4.3.2 with the repository's unmodified
4.4 importer. Both 96 × 64 CPU Cycles comparisons matched C++ RGB on this
host. This does not establish GPU or GUI parity.

The [contact export](tests/blender_contacts.rs) checks two, one, zero
and two contacts in four consecutive frames. The original arrow and
bar exports matched both Rust and Wasm CPU renders. The original sphere
setting still emits arrows. The portable exporter requests point glyphs
instead. The importer was checked separately for sphere dimensions
and nonempty renders.

## Multicore rigid contact

The [dynamic assembly](tests/multicore_assembly.rs) follows 795 contacts
over 192 steps. C++ produced identical output with one and two OpenMP
threads. The most sensitive edge contact had a gap of about 5.1 × 10⁻¹¹ m
and a normal difference of 1.31 × 10⁻⁵. Tests check the direction and
the separation vector separately. The portable implementation uses the
separating axis at exact coincidence.

## Offscreen rendering and matrix kernels

The [perspective checks](tests/vsg_perspective.rs) compare nine
32 × 16 frames with clipping, changes in draw order and a large world
translation. All 4,608 pixels agreed on coverage. The largest depth
difference was 2.69 × 10⁻⁷ and RGB differed by at most one level.

The [VSG harness](../src/tests/rust/vsg-offscreen.sh) uses the original
Chrono mesh upload and visibility code with VulkanSceneGraph 1.1.10
and Mesa lavapipe. Coverage matched for all 7,168 pixels. Twelve
Wasm color channels differed by one level. The wave frames matched
exactly. The comparisons use an unlit pass, with no GUI or PBR pipeline.
The [rectangular kernels](tests/multicore_rectangular.mjs) also ran on
Dawn with SwiftShader. Neither run establishes hardware GPU parity.

The [native GPU tests](gpu/tests) run the same WGSL on hardware through
Vulkan and Direct3D 12, on NVIDIA Pascal and Intel UHD 630 GPUs. No matrix
entry differed from the compiled single-precision C++ products by more than
2.4 × 10⁻⁷, scaled by the larger of 1 and the entry. Over the [granular
scenes](gpu/tests/common/scenes.rs), positions, velocities and
spins differed from the CPU solver by at most 3.1 × 10⁻⁶ and loads by at most
6.3 × 10⁻⁴ in the units of the scene. The [browser
recording](gpu/tests/dem-browser.csv) from the same NVIDIA GPU differed by at
most 7.5 × 10⁻⁹ in motion and 1.2 × 10⁻⁷ in loads. There is no comparison with
the CUDA solvers.

The granular kernel bins grains in a hash grid with cells of the smallest
power of two above 1.001 diameters. A grain position is an integer cell and an
f32 offset inside it, in place of the integer subdomain positions of CUDA, so
pair separations and the gaps to the box faces keep the resolution of one cell
at any distance from the origin. A box that reaches more than 2²³ cells
from the device origin fails. Curved
boundaries, planes, spheres and meshes still see an f32 position in the frame
of the box centre. It keeps one shear spring per partner, up to the twelve of
`MAX_SPHERES_TOUCHED_BY_SPHERE`. A thirteenth partner fails the step, where
CUDA aborts. On Mesa llvmpipe (LLVM 20.1.2, four threads, debug build) a step
took 5.4 ms for 4,096 grains and 44 ms for 32,768. A packed lattice of 4,096
grains of 0.25 m with 5 mm overlaps and multi-step friction stays within the
limits of the native tests against the CPU solver. Placed against the walls of
boxes of 16, 256 and 65,536 m half-width, a lattice of 512 grains differed
after 16 steps by 2.0 × 10⁻⁷ m in position and 1.1 × 10⁻⁵ in any field at
every width, where f32 positions in the box frame gave 1.8 × 10⁻⁴, 2.5 × 10⁻³
and 0.20. The
[audits](audits/ChDemSMC.cuh.tsv) list each kernel of `ChDemSMC.cuh` and
`ChDemHelpers.cuh` with its CPU and WGSL counterpart.

## Middleware and exports

- `ros-imu.sh` runs the C++ handler clock, sensor covariance calculation,
  IMU field writes and schema-backed CDR serializer. The replays compare
  every byte on scheduled ticks, including UTF-8 frame IDs, rollover at
  one second and the default zero orientation fields. Synchronized
  inertial samples replace the sensor buffers. No subscriber is involved.
- `synchrono-wheeled.sh` checks timestamped chassis and wheel frames
  against ChFrameMoving and ChBodyAuxRef. `wheel-rig.sh` compares
  imposed-slip spindle loads and work to ChFialaTire in 64 snapshots.
  Both exchanges are in process. MPI, DDS and network timing are open.
- The `blender-export` check shares a mesh and material among three
  instances on two bodies. Blender 4.3.2 and the repository’s 4.4 add-on
  loaded the original C++ and Wasm exports. Across two frames the
  largest world vertex difference was below 6e−8 per coordinate.
- The Adams replay covers 13 decks and five joint types. Both solvers
  run 2,048 PSOR sweeps for the first-step comparison. With the default
  50 sweeps the two offset slider models retain different iteration
  errors. The default solver settings are unchanged.

## Matrix decomposition reference

The checkout lacks the CUDA SVD header included by `utest_MCORE_svd.cpp`.
`multicore-svd.sh` uses the published PhysBAM factors from that test
and independent Eigen JacobiSVD results with Chrono Mat33 products.
Check reconstruction, orthogonality and signed stretch, allowing
nonunique bases at repeated and zero singular values. This comparison
does not run CUDA.

## Inclined prismatic joint

`bash src/tests/rust/joint-prismatic.sh BUILD OUT` repeats Case 02 of
`utest_JOINT_prismatic.cpp` and then rotates the whole scene. Over
1,000 steps per orientation the Rust transverse drift stays below
1e−11 m. At step one C++ retains a force error of
(9.80665 / √2)(40/41)³⁰⁰ N after 300 PSOR sweeps. Rust eliminates
the coupling algebraically. Both replays account for this first-step
residual and compare subsequent moments and forces to 2e−7 N·m and
1e−7 N respectively. The largest allowed position error is 1.1e−9 m.

## Direct and Lock revolute joints

Run `bash src/tests/rust/pendulum-auxref.sh build out/pendulum-auxref dist-runtime`. This adapts `utest_MCORE_bodyauxref.cpp` to sequential Chrono_core NSC. Two identical rods rotate about world Y, with one modeled about its mass center and the other referenced at the pin. The test compares ChLinkLockRevolute and ChLinkRevolute separately with PSOR and Barzilai–Borwein, using 5,000 steps of 1 ms for each combination.

- The direct joint retains world-axis translation rows. The Lock joint differentiates the three components of marker separation in marker B axes and the X and Y components of the relative quaternion. A separate native finite-difference test perturbs both pivot location and orientation with two moving bodies.
- The four trajectories contain 60,000 frame samples including both mass centers and the auxiliary pin. Native and Wasm maximum position component differences against the corresponding C++ runs were below 1.45 × 10⁻¹¹ m for direct joints and 9.8 × 10⁻¹² m for Lock joints. Acceleration differences were below 2.8 × 10⁻⁷ m/s² and 7.8 × 10⁻⁷ rad/s². The pin drifted by up to 4.91 × 10⁻⁶ m in the simulation. Each solver also reproduced the last 2,500 steps after a midpoint restart.
- Continuing all four Wasm midpoint checkpoints in native Rust adds 30,000 frame comparisons. The native and Wasm BB trajectories can differ by 1.38 × 10⁻⁶ rad/s² in angular acceleration. These cross-target tests use the original 10⁻⁵ acceleration tolerance. Same-target restarts check exact checkpoint bytes.
- The original multicore APGD run remains unverified. A separate sequential core APGD probe at 100 iterations and tolerance 10⁻⁵ exhausted the iteration budget on 4,980 steps and failed the paired-body tolerances on 3,654 steps. These results apply only to the sequential solver.
