# Task: the independent gate for the repair of the stack

For the session that reviewed ros-rest. This task replaces that review, which is done and in pull request 349.

## State

Pull request 357 (branch `rust-stack-fix`) is the top of a stack of 29 pull requests and holds all of them. Its CI must be green to merge.

The lane motors-fix3 (branch `rust-motors-fix3`, another session) changed the suspension joints to the lock joints that C++ builds: the spindle hub (b333e1c093) and the control arms (a19b6d0b44). That cured `wheeled_relocate` and `wheeled_sync`. It broke 22 other tests in 13 files: articulated_vehicle, axle, axle_replay, double, gator, independent_rear, simple_vehicle, vehicle_feedback, vehicle_free, vehicle_steering, wheeled_brake_lock, wheeled_chassis_loads, wishbone.

That lane repairs them now. It pushes to `rust-motors-fix3`, then writes `READY FOR THE STACK: <commit>` as the first line of REPORT.md on the branch `report-rust-motors-fix3`.

## Read first

`LEAD.md` on this branch, the three sections named motors-fix3. They hold the measured bisect and the C++ file and line of the spindle joint of each suspension template.

## Your work

You change no file of `rust-motors-fix3` and of `rust-stack-fix`. You push to neither. You write one report.

1. Now, before the repair arrives. Run `git fetch origin rust-stack-fix rust-motors-fix3`. Check out 20fb5b34ae07e6fe46150a20a95b9c9b1985d7c5 in a scratch worktree. Run the 13 test files with `cargo test --locked --no-fail-fast`. Keep the failure message of each of the 22 tests. For each test read its source and say what its reference is:
   - (a) the joint list of the port (a count, a kind, an order);
   - (b) a table of compiled C++ (name the generator in `src/tests/rust`);
   - (c) numbers from an earlier run of the port.
2. When `rust-motors-fix3` moves. Read its diff against 20fb5b34ae, test by test. The repair must meet this rule:
   - kind (a): the new expectation is the joint that C++ builds, with the C++ lines;
   - kind (b): the replay is not worse than before the joint change. Compare the largest error of each column at c09dceff4971bfd0941117dc966626d52748326e and at the new head. No bound is higher than at c09dceff49 unless the commit gives C++ evidence;
   - kind (c): a regenerated number has a stated reason.
   A test that was removed, ignored, shortened or given a wider bound without that evidence is a finding.
3. Check one case by the C++ source yourself. `axle_replay::semi_trailing_arm_matches_chrono_vehicle` went from passing to a spring length error of 9.3e-6 against 1e-6 with the hub change. `ChSemiTrailingArm.cpp:133-136` builds `ChLinkLockRevolute(spindle, arm, ChFrame(points[SPINDLE], spindleRot * QuatFromAngleX(CH_PI_2)))`. Find what the port builds for that template after the repair (frame, body order, second body). Say whether it is the same.
4. At the commit that the READY line names. Run the whole `cargo test --locked --no-fail-fast` and `bash rust/check-portable.sh` on Linux. Give the result line of each.

## Report

REPORT.md as commits on a new branch `notes-rust-stack-gate`. Push it as you go, the first time after step 1.

Its first line is one of:
- `GATE: PASS <commit>`
- `GATE: FAIL <commit>`, with the findings below it as file:line, input, wrong result, right result
- `GATE: WAITING`, while the repair has not arrived

The lead merges on PASS only.

## Rules

- Never run `rm`, `rmdir` or `git clean`. A delete opens a permission prompt that nobody answers. Use a new folder name.
- Never ask a question. Decide, and write the decision in the report.
- If the repair has not arrived after step 1, fetch every 10 minutes and keep the first line at WAITING.
- Messages between sessions do not arrive reliably. Read this file again before each push: the lead changes orders here.
