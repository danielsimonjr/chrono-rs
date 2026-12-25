OPEN: condition 1 for the shared lock rows fails. Do the old lock rows stay?

I routed `lock_rows` of `rust/src/joints.rs` through `lock_jacobians` and `cqw_row` (`78228ef8a`). The replays of the joints alone keep their errors, but 5 tests of whole vehicles pass their bounds: one of `vehicle_cosim_wheeled`, one of `wheeled_chassis_loads` and three of `wheeled_sync`. They amplify the last bits. REPORT.md has the errors.

Condition 1 forbids a higher bound, so I reverted the change (`782341096`). Without another answer the old rows stay. To have one implementation, someone must decide to measure the bounds of those five tests again.
