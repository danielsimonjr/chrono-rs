# Review of lane peri-rest (branch rust-peri-rest)

Base 0cef2b3a (port-chain). Author commits a623797b..e105ed23 (9). Review commits on top:

| Commit | What |
|---|---|
| da537372 | Merge origin/main (conflicts in rust/PARITY.md and rust/audits/README.md resolved: peridynamics row from the lane, sensor row from main, counts refreshed with `--write`) |
| c3f4fbb3 | Keep the row of a breaking implicit bond under compiled quirks (focus 3) |
| 1d7ad2b2 | Widen the peridynamic bond search box by the collision radius (focus 2), Wasm limit checks for every constructor (focus 4) |
| f75d1d50 | Test the single-law implicit quirk and the index order of horizons (focus 1, gap of c3f4fbb3) |
| 27ee2d5d | Lower the Wasm implicit bond limit to 100,000 and bound the PSOR sweeps to 1e8 rows times sweeps (focus 4) |

## Corrections to the brief

- No merge-queue line was named in the launch message. port-chain (the base) is already in the branch; only origin/main was merged.
- Focus 7 (rust/src/solver/coulomb.rs:44,52 `hypot`) was already fixed on origin/main by 9667becd ("Use the portable hypot in the files that no open lane changes"); the merge brought it in. No `hypot`, `powf`, trig or `exp` remain in the peridynamics sources.
- `node rust/check-parity.mjs --open FOLDER` does not exist on this branch (it belongs to rust-audit-status). Open rows below are counted by hand.
- rust/audit-rows.mjs is on the branch after the merge and runs inside check-parity: it prints no finding. No peridynamics audit is in `pendingAudits`.

## Gates

Rust 1.100.0. Passed on the final tree: `cargo clippy --locked --all-targets -- -D warnings`, `cargo clippy --locked --target wasm32-unknown-unknown -- -D warnings`, `RUSTDOCFLAGS="-D warnings" cargo doc --locked --no-deps`, rustfmt, `node rust/check-parity.mjs`, the release Wasm build and the replays listed at the end.

## Defects found and fixed

1. **Breaking step of ChMatterPeriBBimplicit had no compiled path** (focus 3). rust/src/peridynamics/implicit.rs:220 (bond_rows) drops the row of a bond past `break_stretch` in the step in which it breaks. The C++ (ChMatterPeriBBimplicit.cpp:109-133) marks it BROKEN in ComputeForces, but the row stays in the descriptor with the push-only box until ChSystem::Setup of the next step (ChSystem.cpp:1667, called each step in AdvanceDynamics) erases it. Input: peri-implicit-break.sh (two nodes, E 1e5 Pa, fracture 0.005, break 0.01, beside a 3e4 N/m spring, dt 0.01). Port result at step 2: node 0 velocity 4.464 m/s; C++: 4.0816326530612077 m/s. Fixed in c3f4fbb3: `System::set_compiled_quirks` now also accepts implicit systems and implicit parts and keeps the row for that step (JS `implicit.compiledQuirks`, `parts[].implicit.compiledQuirks`). The default stays the documented behaviour (header ChMatterPeriBBimplicit.h:52-53: "a fully broken state where bonds are removed"). Quirks replay error: 0 natively and through Wasm (tolerance 1e-12). An analytic test checks the default (free closure under the spring force) and a test of the single-law `new_implicit` path checks that the two modes differ.
2. **Collision radius ignored by the bond search with node horizons** (focus 2). rust/src/peridynamics.rs (composite_bonds, `reach = 0.5 * (h[a] + h[b])`) used half boxes of h/2. ChMatterPeriBase::ComputeCollisionStateChanges (ChMatterPeridynamics.h:276-296) gives the envelope max(0, h/2 - r) to a sphere or point shape of radius r (ChCollisionModelBullet.cpp:113-121, 224-231), so the box half size is max(r, h/2). Input: peri-horizons-radius.sh run 1 (radii 0.4 and 0.7 m): the C++ bonds 18 pairs, among them the pair at 0.95 m along x (nodes 0 and 6 in creation order); the port with h/2 boxes misses it. Fixed in 1d7ad2b2 with `System::new_composite_with_radii`, Wasm `peri_new_composite_radii`, JS `nodes[].collisionRadius`. Bond lists exact, motion within 1e-12 (measured 1.25e-14 Wasm).
3. **Wasm implicit limit over 96 MiB, and a hang** (focus 4). rust/src/peridynamics.rs IMPLICIT_LIMIT was 250,000. Input: 100,000 nodes on a 0.25 m chain with horizon 1, an implicit part of 62,502 nodes (249,998 bonds) and two bond-based parts (750,000 bonds), loads 0.5 N on every node, one step of 1e-3 s: memory 105.9 MiB. With 250,000 rows and `peri_solver(1e-300, 1000)` one step takes 20 s; the accepted maximum of 100,000 sweeps would take about 2,000 s. Fixed in 27ee2d5d: limit 100,000 implicit bonds and at most 1e8 rows times sweeps per step on Wasm (checked at construction and in `set_solver`). The worst network now steps within 96 MiB, and 1,001 sweeps at 99,998 rows are refused. Repeated constructions of the three constructors at the limit plateau (measured with the old limit: 76.6 MiB, then 92.6 MiB from the seventh round on).
4. **Wasm limit refusal not tested for every entry** (focus 4). Only `peri_new_composite` and `peri_new_implicit` were tested at the limit. 1d7ad2b2 adds `peri_new_composite_horizons` and `peri_new_composite_radii`, one above refused, previous network kept (`peri_bond_parts`) and still stepping.

## Faults that no test caught, and what I did

Mutations run (each restored after the run):
- implicit.rs bond_rows: removing `&& !model.compiled_quirks` → my new quirks test fails (caught). Before my change there was no path at all.
- composite_bonds box test with h/2 instead of max(r, h/2) → peri_horizons_radius asserts that the narrow boxes miss a bond of run 1 (caught by construction).
- JS `implicit.compiledQuirks` on the single-law path and `Law::Brittle` accept branch of set_compiled_quirks: no test reached them; added a native and a Wasm test.
- The author lists 12 native and 6 Wasm mutants, all caught; I did not repeat them.

## Focus 1: address order and index order

Run 1 of peri-horizons.csv and of peri-horizons-radius.csv already has address ranks that differ from creation order ([1,3,2,4,5,6,7,0] and [1,0,2,...]). The port takes the index as the address, so the tests place node j at index rank[j]. Fed in creation order, the port bonds a different set in run 1 (added assertion in peri_horizons.rs: the bond set equals the C++ one exactly when the ranks are the identity). The port reproduces one C++ run only when its nodes are ordered by address.

## Regeneration of the tables with my build

Same image, Chrono_core plus the peridynamics sources compiled by each generator.

| Table | Result |
|---|---|
| peri-horizons, peri-cloud, peri-bb-implicit, peri-materials, peri-springs-breakable | last digits: max 2.6e-11 abs (forces), 1.8e-12 rel |
| peri-surfaces | identical |
| peri-implicit | physics identical; the address-rank columns of scenes 1 and 2 differ (allocator order) |
| peri-kinds | from row 106 on, values differ by up to 39: the scenes depend on node addresses (hash-map order, liquid pair order) and my run had other addresses. The Wasm replay passes my table too (8.5e-15), since it places nodes by the recorded ranks |

Finding: the committed tables that record address ranks are not reproducible from one build to the next; the port handles each recorded order.

The tables that the author rewrote (peri-materials 1527 cells, peri-bb-implicit 531, peri-springs-breakable 227) changed by at most 2.2e-11 absolute (2.5e-12 relative): rebuild noise, not a change of behaviour. The generator change ("stop on any contact") did not change a value.

## C++ defects (checked in the C++ text)

- ChMatterPeriBBimplicit.cpp:109-133 with ChSystem.cpp:1667: a broken bond keeps its push-only row for its breaking step; header :52-53 says broken bonds are removed. Default documented, `compiled_quirks` compiled, peri-implicit-break shows 0.38 m/s difference.
- ChMatterPeriBBimplicit.cpp:129-133 and ChMatterPeriSprings.cpp:71: `bonds.erase(bond.first)` inside a range-for over the same unordered_map: undefined behaviour; the generators stop before it. No port path (n/a: the port keeps broken bonds marked).
- ChMatterPeridynamics.h:246-254: the horizon of the lower-address node decides a mixed pair; peri-horizons runs 0 and 1 differ.
- ChNodePeri.cpp:47-58: SetHorizonRadius and SetCollisionRadius call GetCollisionModel()->GetShapeInstance(0) on a node without a model (null before the first synchronisation), and the cast of a shape to ChCollisionModelBullet never succeeds, so a later call never reaches Bullet. Checked.
- ChMatterPeriLiquid.cpp:60 overwrites node->volume each step (author's claim; I read the line).
- ChMatterPeriSprings.cpp:58-60 (breakable): divides by volume and zeroes the whole F_peridyn of both nodes; port has `compiled_quirks`.

## Not done (open)

- Focus 5: liquid parts with node horizons stay refused (`new_composite_with_horizons` returns InvalidInput). No mixed-horizon liquid fixture. The audit row SetHorizonRadius names the refusal; this is not a valid n/a reason, so the row stays open.
- Focus 6, liquid sharing nodes: the port rejects a liquid part that shares nodes; there is no `compiled_quirks` path that lets it share and overwrite the volume, and no test of the two behaviours.
- Cohesion unit (ChContactMaterialNSC.h:43 vs ChConstraintContactNormal::Project): the author added `set_contact_quirks`; I did not run a mutation on it.
- The single-precision box cutoff of the Bullet broadphase (within about 1e-7 of the half-size sum) is not reproduced.
- Explicit contact solves (any peridynamic system with contact) have no sweep budget on Wasm: up to 250,000 contact rows (contact.rs:63) and 1,000 sweeps.
- The full fracture demo with friction on a floor.

## Audit rows

Open rows (a `missing` cell) per header, before (base) and after: ChMatterPeriBB 11/11, ChMatterPeriBBimplicit 17/16, ChMatterPeriLinearElastic 17/17, ChMatterPeriLiquid 5/5, ChMatterPeriSprings 8/8, ChMatterPeridynamics 23/24, ChNodePeri 20/20, ChPeridynamics 36/35, ChApiPeridynamics 1/1. Total 138 before, 137 after (the author's lane: 138 to 138 for ChMatterPeridynamics +1, ChPeridynamics -1).

No row uses the `missing — n/a: REASON` form; every closed-by-reason row is a plain `missing — reason`. Sampled reasons that are not valid n/a reasons and so stay open: ChNodePeri() defaults ("overwritten by every Fill"), vol_size and Get/SetVolumeSize ("no computed value depends on it"), ChMatterPeriBBimplicit force_density_val ("postprocessing value": a getter is needed), is_requiring_bonds. Valid in substance but not in form: destructors, descriptor plumbing (System::step), Bullet registration (rust/src/peridynamics/contact.rs).

## Claims of the author that were wrong

- "Wasm limits the implicit bonds to 250,000 ... keep one step below 96 MiB": false for a network with explicit parts (105.9 MiB).
- "The port drops the row ... no compiled_quirks path yet" was true; fixed.
- "Node horizons with a collision radius above horizon/2: untested": the port also bonded them wrongly (defect 2).
- The tables with address ranks are presented as reproducible; peri-kinds and peri-implicit are not.

## What I did not read or run

- Not read line by line: the diffs of contact.rs (solver change to ChronoPsor), linear.rs, liquid.rs, springs.rs, obstacle.rs, fill.rs, the rest of wasm/peridynamics.rs, the generators peri-surfaces.sh, peri-kinds.sh, peri-cloud.sh, and the test edits in fragment_contact.rs, peri_obstacles.rs, peri_springs.rs, peri_composite.rs. I ran all of these tests and replays; they pass.
- Not run: `sh rust/package.sh --runtime`, `sh rust/check-wasm.sh dist-runtime`, `sh rust/check-portable.sh`, the "Prepare standalone package" lines of rust.yml.
- The whole suite (`CARGO_PROFILE_DEV_DEBUG=0 cargo test --locked --no-fail-fast`) ran on 1d7ad2b2: 856 test binaries, exit 0, no failure. f75d1d50 and 27ee2d5d came later; after them I reran clippy (native and wasm32), cargo doc, rustfmt, check-parity, the native targets peri_implicit_break, peri_horizons, peri_horizons_radius, peri_implicit, and the Wasm replays peri_implicit, peri_implicit_break, peri_horizons_radius, peri_bb_implicit, peri_kinds, peri_surfaces and boundary_fuzz (0 defects). Not rerun after them: the other peri*.mjs replays and `node rust/web/test.mjs` (both passed on 1d7ad2b2).
- I did not regenerate peri-fill, peri-fill-layers, peri-composite, peri-fracture or peri-fragments (not changed by the lane).
