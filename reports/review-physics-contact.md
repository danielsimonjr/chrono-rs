READY: 137fbb18d1

# Review of the lane physics-contact

The question about rust/src/physics.rs (QUESTION.md on this branch) is answered with YES to both points.

## Defects found and repaired

| Place | Input | Wrong result | Right result | Commit |
| --- | --- | --- | --- | --- |
| rust/src/loads/custom.rs, BodyInertiaLoad | An inertia load on a rotated body, default settings | The force rows of Q, M, R and K were in body axes, as compiled. The default repeated the C++ defect | World axes by default; `compiled_quirks` gives the C++ terms | c6dbf95fec |
| rust/src/physics/feeder.rs, `feed` | A screw vibration, and a body pair that Bullet stores in the other order | Speed taken at the point of the port's second body, with its sign | Point pB and body order of the compiled manifold. Three new scenes tell pB from pA; error at most 3.2e-14 | e5d3e753f1 |
| physics/applied.rs, solve.rs, residuals.rs, matrices.rs, mesh_step.rs, hydraulic_implicit.rs | A custom load with any stepper other than the default | The load was left out without an error | Q is applied in every rigid stepper; a load with Jacobians is refused where M, R and K have no place | c5710338d3 |
| physics.rs `item_counts` | A custom load or a feeder added with `cached_weight` on | The system was not marked out of date | It is | c5710338d3 |
| web/chrono.mjs `configureFeeder` | `{ object: 1, vibration: with a NaN speed }` | The feeder moved to body 1, then the call threw | Nothing changes | 6fffb9266a |
| tests/loads_body_access.* | - | The memory check compared an absent property. The GetForce bound was 2.5e-7 | The check runs. The bound is 1e-15 (measured 1.1e-16) | e236b67862, d7697a68c8 |
| audits/ChLoadsBody.h.tsv, nine rows | SetStiffness, SetDamping, SetYield and their kinds on a registered bushing | Rows closed with "no setter afterwards" | `System::set_bushing_law`, JavaScript `setBushingLaw` | f428e7c2dd |
| audits/ChLoadsBody.h.tsv:83, :133, :346 | SetModulationFunction with any ChFunction | Rows closed; only four laws exist | Rows open again | f428e7c2dd |
| audits/ChNodeBase.h.tsv:97 | - | Cited the mass of a mesh node, which is another quantity | Cites FeaNode::node_int_load_lumped_mass_md | 840e7497e3 |
| check-parity.mjs `pendingAudits` | - | Two contact material audits were still listed | Removed; no findings | 840e7497e3 |

## Faults put in to test the tests

41 faults, one build of a scratch copy, each run against one Rust test file. 40 make it fail. By file: feeder 6 of 6, loads 19 of 19, contact materials 10 of 10, nodes 5 of 6.

- Not caught: `FeaNode::applied_force` without the accumulators. No audit row of the sample rests on it. Commit bf806cac8d adds the assertion; the fault now fails.
- Limits of this sample: the faults and the test files were chosen by hand, not at random. Some faults stand for a limit or a switch and not for one closed row. All are of src/chrono/physics, the only folder of this lane's rows. The sample was made before `cached_loads` was added, so no fault was put in rust/src/loads/held.rs. The JavaScript tests were not run against the faults, and the C++ text was not compared again for each row.
- Closed rows that failed: 0 in the fault runs. The 13 rows changed above came from reading the audits.

## The bounds of 2.5e-7: the explanation holds

The compiled Q, K and R of every step were written out and given to the port together in a scratch run. In loads-body-access they took the place of the port's bushings.

| Scene | Port's own Jacobians | Compiled Jacobians |
| --- | --- | --- |
| load-step variant 0 | 1.02e-7 | 1.0e-13 |
| load-step variant 2 | 1.02e-7 | 7.8e-14 |
| loads-body-access | 9.2e-8 | 1.1e-15 |

So the whole error is in Q, K and R. In load-step they were also compared one by one: those of the pair spring are identical bit for bit; for the centre spring Q differs by at most 1.1e-16, and K and R by at most 1.1e-8, which is that difference over the step 1e-8. For the bushings only the three together were replaced, so the share of R alone is not measured there. The bounds stay as they are.

## C++ defects, each read in the C++ text

| Place | Input | C++ | Port |
| --- | --- | --- | --- |
| ChLoadsBody.cpp:221-227, :257-296 | Inertia load on a rotated body | Force rows in body axes loaded as world axes | Default right, switch, both tested |
| ChFeeder.cpp:140 | Feeder contact with a gap or an overlap | Writes 0 over the normal term, so the overlap does not recover | Default right, switch, both tested |
| ChFeeder.cpp:170 | Archive of a feeder | The driven object is not archived | No archive in the port; checkpoint is refused; rows open |
| ChTimestepperImplicit.cpp:593-594 | Inertia load on a body that accelerates | K reads the accelerations of the step before | Default right, switch `cached_loads`, both tested |
| ChTimestepperImplicit.cpp:567-594 | 1 N on 2 kg changed to 4 N after the first of three steps of 0.5 s | 1.5 m/s: the setter acts one step late | 2.25 m/s by default, 1.5 m/s with `cached_loads`; both tested |

The switch of the last two is `CompiledQuirks::cached_loads` (JavaScript `cachedLoads`), commit 137fbb18d1, code in rust/src/loads/held.rs. With it, free runs follow the C++ to 1.5e-13 (inertia load, 40 steps), 2.5e-7 (springs) and 3.1e-7 (bushings and setters, 20 steps). One known difference: a first contact that appears in a step does not renew the loads of that step. cached_loads.patch on this branch is the earlier form of that commit.

Also seen:
- ChTimestepperEulerImplicitLinearized adds `dt R` without the matching momentum, so a damper of a custom load acts twice. The port follows it for custom loads without a switch; bushings have `consistent_damping`.
- The sign of a feeder at zero normal speed depends on the order in which the bodies were added. The port follows the C++.

## Edits of rust/src/physics.rs

The feeder module, its exports and field, `custom_loads` and its two calls come from the author. The review added `feeder_swaps` (e5d3e753f1), the counts in `item_counts` (c5710338d3) and all lines of `cached_loads`, `held_loads` and `current_held_loads` (137fbb18d1). The first two were pushed before the lead was asked; the answer keeps them. Every changed line against main:

```
@@ -22,0 +23,3 @@ mod conveyor;
+mod feeder;
+pub(crate) use feeder::feed;
+pub use feeder::{Feeder, MAX_FEEDERS};
@@ -1111,0 +1115,9 @@ pub struct CompiledQuirks {
+    /// Take the body loads, the bushings and the custom loads from the last ChSystem::Update, as the load container
+    /// stores them. The update runs as [Self::cached_weight] describes, except that a first contact of an NSC system
+    /// does not renew the loads of its own step here. Otherwise a setter of a load (`SetForce`, `SetTorque`,
+    /// `SetApplicationPoint`, `SetApplicationFrameA`, `SetStiffness`) acts one step late, and the
+    /// inertial stiffness of ChLoadBodyInertia reads the accelerations of the step before, as
+    /// ChTimestepperEulerImplicitLinearized updates the loads (ChTimestepperImplicit.cpp:593) before it scatters the
+    /// accelerations (:594). No setter documents the delay, so the default evaluates every load at the state at the
+    /// start of the step. Only the EULER_IMPLICIT_LINEARIZED step reads this switch.
+    pub cached_loads: bool,
@@ -1153,0 +1166 @@ pub struct System {
+    pub(crate) held_loads: Option<crate::loads::HeldLoads>,
@@ -1178,0 +1192,4 @@ pub struct System {
+    /// Custom loads of a ChLoadContainer (ChLoadCustom, ChLoadCustomMultiple, ChLoadBodyInertia) on body ids.
+    pub(crate) custom_loads: Vec<crate::loads::SystemLoad>,
+    /// ChFeeder items, which set the tangential speed of the NSC contacts of their bodies.
+    pub(crate) feeders: Vec<Feeder>,
@@ -1238,0 +1256 @@ impl System {
+            held_loads: None,
@@ -1263,0 +1282,2 @@ impl System {
+            custom_loads: Vec::new(),
+            feeders: Vec::new(),
@@ -2449,2 +2469,4 @@ impl System {
-        for mount in &self.bushings {
-            let terms = mount.implicit_terms(bodies, dt).ok_or(Error::InvalidBody)?;
+        let held = self.current_held_loads();
+        let at = held.map_or(bodies, |h| h.bodies());
+        for mount in held.map_or(&self.bushings[..], |h| h.bushings()) {
+            let terms = mount.implicit_terms(at, dt).ok_or(Error::InvalidBody)?;
@@ -2453,0 +2476,2 @@ impl System {
+        crate::loads::add_custom_load_terms(&self.custom_loads, at, bodies, dt, &mut stiffness)
+            .ok_or(Error::InvalidBody)?;
@@ -2488,0 +2513 @@ impl System {
+                self.held_loads = None;
@@ -2499,0 +2525 @@ impl System {
+        self.held_loads = None;
@@ -2507 +2533 @@ impl System {
-    /// [CompiledQuirks::cached_weight] reads it.
+    /// [CompiledQuirks::cached_weight] and [CompiledQuirks::cached_loads] read it.
@@ -2509,0 +2536,3 @@ impl System {
+        if let Some(held) = &mut self.held_loads {
+            held.items = None;
+        }
@@ -2519 +2548 @@ impl System {
-            self.loads.len(),
+            self.loads.len() + self.custom_loads.len() + self.feeders.len(),
@@ -2547,0 +2577,8 @@ impl System {
+    // The loads of the last update, when the step reads them (CompiledQuirks::cached_loads).
+    fn current_held_loads(&self) -> Option<&crate::loads::HeldLoads> {
+        let fresh = self.nsc.is_some() && !self.contact_reports.is_empty();
+        self.held_loads
+            .as_ref()
+            .filter(|h| !fresh && h.current(self.time, self.item_counts()))
+    }
+
@@ -2692 +2729,2 @@ impl System {
-        for load in &self.loads {
+        let cached = self.current_held_loads().is_some();
+        for load in self.loads.iter().filter(|_| !cached) {
@@ -2721,3 +2759,10 @@ impl System {
-        for mount in &self.bushings {
-            let plastic = mount.apply(&mut self.next).ok_or(Error::InvalidBody)?;
-            self.trial_plastic.push(plastic);
+        if let Some(held) = self.held_loads.as_ref().filter(|_| cached) {
+            held.apply(&self.custom_loads, &mut self.next, &mut self.trial_plastic)
+                .ok_or(Error::InvalidBody)?;
+        } else {
+            for mount in &self.bushings {
+                let plastic = mount.apply(&mut self.next).ok_or(Error::InvalidBody)?;
+                self.trial_plastic.push(plastic);
+            }
+            crate::loads::apply_custom_loads(&self.custom_loads, &mut self.next)
+                .ok_or(Error::InvalidBody)?;
@@ -2857,0 +2903 @@ impl System {
+        let feeder_swaps = self.feeder_swaps();
@@ -2863,0 +2910,2 @@ impl System {
+            feeders: &self.feeders,
+            feeder_swaps: &feeder_swaps,
@@ -3125,0 +3174,3 @@ impl System {
+        if self.compiled_quirks.cached_loads {
+            self.held_loads = self.hold_loads(&self.next, self.item_counts());
+        }
```

## Raw Wasm exports

load_query, load_set, bushing_parameters, bushing_frames, bushing_set_frames, bushing_set_law, custom_load_add, feeder_add and feeder_set: malformed records, unknown indices, state unchanged, memory fixed over repeated calls. The largest accepted sizes and one more were tested: 4096 custom loads and 1024 feeders. contact_material_method and contact_material_composite_default refuse unknown codes. bushing_set_law stands after bushing_set_frames, which is the last function of wasm/loads.rs; no other open branch changes that file.

A custom inertia load with a negative mass is accepted. ChLoadBodyInertia does not check the mass either, and a negative mass can stand for removed material. A draft of the test expected a refusal; that case was taken out because the expectation was wrong.

## Duplicates

No item of this lane has a second implementation by name on an open `rust-*` branch. Six open branches change files that this lane changes: core-utils-assets, fea-sections, physics-links (joints.rs, loads.rs), physics-motors (joints.rs), physics-system (loads/body.rs, physics.rs, checkpoint.rs, remove.rs) and vehicle-suspension. The search used names, not a reading of those branches.

## Open rows

| Header | Open on main at the start (Rust, JS or test cells) | Rows open now | Waits for |
| --- | ---: | ---: | --- |
| ChContactMaterial | 13 | 8 | Archive classes |
| ChContactMaterialNSC | 9 | 4 | Archive classes |
| ChContactMaterialSMC | 7 | 2 | Archive classes |
| ChFeeder | 24 | 3 | Archive and checkpoint record |
| ChLoad | 30 | 17 | The ChLoad wrapper of a ChLoader (15), checkpoint (1), JavaScript of IsStiff (1) |
| ChLoadContainer | 12 | 2 | ChLoadContainer in the archive factory |
| ChLoadsBody | 37 | 4 | Modulation by any ChFunction (3; physics-system adds `Modulation::sample`), checkpoint (1) |
| ChNodeBase | 33 | 0 | - |
| ChNodeXYZ | 22 | 0 | - |

The first count is of rows with a missing cell, n/a rows included, so the two columns do not compare exactly. All rows of the repository after the merge: 5855 open, 3810 not applicable, 21200 closed.

Over the whole repository: 5975 open rows when the review started, 5978 after it on the same base, 5855 after the merge of main. The review closed none in total and opened three.

The n/a rows of these headers were all read; each reason is a property of the language or names the replacement.

## Not ported

- Archive of ChFeeder, ChLoadContainer and the contact materials.
- Checkpoint of the feeder and of custom loads.
- The ChLoad wrapper of a ChLoader: 15 rows of ChLoad.h.
- SetModulationFunction with any ChFunction.

## Mistakes of the review

- c5710338d3 was pushed with a failing rust/tests/load_step.mjs: it called a function that does not exist. d7697a68c8 repairs it. The commit alone does not pass.
- The merge 494ae7d65c lost some rows of main in rust/PARITY.md. 20164fae5e restores them.

## Wrong claims of the author

- "Defaults follow the documentation": not for the inertia load.
- The feeder speed is at pB: true only when the port and Bullet order the bodies alike.
- Bushing setters covered by construction values: they were not.
- The two C++ timing defects had no library switch, and the report did not say so; the author's tests reorder the setters and give the accelerations by hand.

## Not read or not run

- Contact material Rust tests that repeat the formulas prove little alone; the replay of the compiled table covers the composites.
- Not run: the C# and Python bindings, the browser jobs and the jobs in rust/gpu and rust/net of the workflow.
- The message to the lead did not arrive: no session named Mothership could be reached. The lead answered through QUESTION.md.

## Defects for other lanes

None found.

## Last gate, on 137fbb18d1

```
fmt exit 0 10s
doc exit 0 16s
clippywasm exit 0 29s
clippy exit 0 51s
runtime exit 0 2112s
test exit 0 3064s
ci_runtime exit 0 1377s
ci_checkpoint exit 0 82s
portable exit 0 142s
package exit 0 347s
mjs_load_hooks exit 0 0s
mjs_load_step exit 0 0s
mjs_loads_body_access exit 0 0s
mjs_core_feeder exit 0 1s
mjs_core_contact_material exit 0 0s
mjs_fea_nodes exit 0 0s
mjs_loads_body_jacobian exit 0 1s
mjs_bushing_contact exit 0 1s
mjs_core_gravity_update exit 0 0s
mjs_parser_mbs_yaml exit 0 1s
mjs_parser_fluid_yaml exit 0 1s
mjs_sph_yaml exit 0 19s

cargo test: 1046 result lines, 6487 passed, 0 failed, 1 ignored (a documentation example of rust/src/lib.rs, not of this lane)
check-parity.mjs and audit-rows.mjs: exit 0
```
