#!/usr/bin/env bash
# Linux benchmark, run from the workspace root. Optional Cargo filters (e.g. --test wheel_test_rig) apply to every build.
set -euo pipefail
command -v sccache >/dev/null
revision=${GITHUB_SHA:-$(git rev-parse HEAD)}
work=$(mktemp -d)
server=no
cleanup() {
    if [[ $server == yes ]]; then sccache --stop-server >/dev/null || true; fi
    rm -rf "$work"
}
trap cleanup EXIT
# Discard only this benchmark's build output between samples. Never clean the developer's target or compiler cache.
# Empty values disable wrappers configured in .cargo/config.toml as well.
export RUSTC_WRAPPER="" RUSTC_WORKSPACE_WRAPPER=""
export CARGO_INCREMENTAL=0 CARGO_PROFILE_DEV_DEBUG=0 CARGO_TARGET_DIR="$work/target"
export SCCACHE_DIR="$work/cache" SCCACHE_CACHE_SIZE=1G
report() {
    echo "$*"
    if [[ -n ${GITHUB_STEP_SUMMARY:-} ]]; then echo "$*" >> "$GITHUB_STEP_SUMMARY"; fi
}
millis() { date +%s%3N; }
report "### Native compilation at $revision"
report "$(rustc --version), $(sccache --version)"
report ""
report '| Sample | Build ms | Target bytes | Cache bytes | Hits | Misses | Hit rate | Restore ms |'
report '| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |'
for sample in uncached-cold cached-cold cached-warm uncached-repeat; do
    hits=- misses=- rate=- bytes=0 restore=0
    if [[ $sample == cached-warm ]]; then
        start=$(millis)
        tar -C "$work" -xf "$work/cache.tar"
        restore=$(( $(millis) - start ))
    fi
    if [[ $sample == cached-* ]]; then
        export SCCACHE_SERVER_UDS="$work/$sample.sock"
        mkdir -p "$SCCACHE_DIR"
        sccache --start-server
        server=yes
        export RUSTC_WRAPPER=sccache
    fi
    start=$(millis)
    cargo test --locked --no-run "$@"
    elapsed=$(( $(millis) - start ))
    target=$(du -sb "$CARGO_TARGET_DIR" | cut -f1)
    rm -rf "$CARGO_TARGET_DIR"
    if [[ $server == yes ]]; then
        export RUSTC_WRAPPER=""
        sccache --show-stats | tee "$work/stats"
        sccache --stop-server >/dev/null
        server=no
        hits=$(awk '/^Cache hits +[0-9]+$/ {print $NF}' "$work/stats")
        misses=$(awk '/^Cache misses +[0-9]+$/ {print $NF}' "$work/stats")
        [[ $hits =~ ^[0-9]+$ && $misses =~ ^[0-9]+$ ]] || { echo "Unrecognized sccache statistics" >&2; exit 1; }
        if (( hits + misses > 0 )); then
            rate=$(awk -v h="$hits" -v m="$misses" 'BEGIN {printf "%.1f%%", 100*h/(h+m)}')
        fi
        bytes=$(find "$SCCACHE_DIR" -type f -printf "%s\n" | awk '{total += $1} END {print total+0}')
        if [[ $sample == cached-cold ]]; then
            tar -C "$work" -cf "$work/cache.tar" cache
            rm -rf "$SCCACHE_DIR"
        fi
    fi
    report "| $sample | $elapsed | $target | $bytes | $hits | $misses | $rate | $restore |"
done
report ""
report "Each build starts with an empty Cargo target. Restore measures local archive extraction only. No remote cache is used."
