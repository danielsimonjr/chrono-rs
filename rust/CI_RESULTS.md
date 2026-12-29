# Native build cache and failure reporting

For [#366](https://github.com/danielsimonjr/chrono-rs/issues/366) we measured two things on
[the same revision](https://github.com/danielsimonjr/chrono-rs/tree/f47827c2c1d3440f08e2bba00b9b19547dcb22ec).
How soon does CI expose independent failures? Does a restored compiler cache save time on the native test build?

## Failure visibility and suite coverage

All 12 jobs in [the main workflow](https://github.com/danielsimonjr/chrono-rs/actions/runs/52523769088)
passed, including the package, browser, native, portable, GPU and network checks.
The workflow started at 12:47:14 UTC on 29 December 2026.
[Lint](https://github.com/danielsimonjr/chrono-rs/actions/runs/52523769088/job/162499748043)
ran from 12:48:01 to 12:50:42. It completed 3 minutes 28 seconds after the workflow started.
[Native](https://github.com/danielsimonjr/chrono-rs/actions/runs/52523769088/job/162499747491)
finished at 14:02:37 and portable at 14:16:01.

At 12:50:39, [the isolated failure test](check-ci.test.mjs) printed all three expected
results in that lint job. The subprocesses use a temporary Cargo project and disposable
replay scripts. The outer job succeeds only after verifying the failed subprocesses,
their individual summary files and the final sentinel.

| Fixture | Exit status | Observed duration |
| --- | ---: | ---: |
| Clippy warning denied | 101 | 0.12 s |
| Failing native test | 101 | 0.14 s |
| Late Wasm failure, 8 of 8 commands completed | 1 | 0.12 s |

[The runner test](check-wasm.test.mjs) checks that two failures separated by a passing
suite each appear once in the summary. It verifies that fail-fast stops at the first
failure, that the clean serial and parallel runs execute the same nine commands, and
that every recorded worker PID has exited.

[The two-worker Wasm job](https://github.com/danielsimonjr/chrono-rs/actions/runs/52523769088/job/162505061535)
ran 1,122 of 1,122 commands with zero failures in 1,077.59 seconds. An independent local
release replay of the same Rust and JavaScript sources also passed all 1,122 commands.
We matched the index and path of every local completion against the single-worker
manifest from `WASM_JOBS=1 sh rust/check-wasm.sh --list dist-runtime`.
The full-size comparison checks coverage. Only the nine-command fixture ran both ways.

## Linux native compilation

The [manual benchmark](https://github.com/danielsimonjr/chrono-rs/actions/runs/52534796391/job/162537180964)
used rustc 1.100.0 and sccache 0.13.0. Each sample ran `cargo test --locked --no-run`
on the same hosted runner with an empty target and incremental compilation disabled.
Each target occupied 13,446,519,718 bytes. Restore time measures local archive extraction.

| Sample | Build time | Cache bytes | Hits | Misses | Hit rate | Restore time |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Uncached, first | 412.725 s | 0 | — | — | — | — |
| Empty cache | 419.392 s | 0 | 0 | 0 | undefined | — |
| Restored cache | 423.391 s | 0 | 0 | 0 | undefined | 5 ms |
| Uncached, repeat | 417.259 s | 0 | — | — | — | — |

Both wrapped builds sent 1,297 requests to sccache. It classified every call as
uncacheable, with 1,294 attributed to crate type, two to missing input and one to
an unspecified reason. No requests entered the cache lookup, so a hit percentage
cannot be computed. The restored build took 6.132 seconds longer than the final
uncached build before restore cost. A single run cannot establish a general timing
penalty. The empty cache explains why this setup offers no reuse for the native job.

Keep the ordinary job uncached. Repeat the [benchmark](measure-native-cache.sh)
after a change to the compiler, cache support or crate types before revisiting that decision.
