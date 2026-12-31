#!/usr/bin/env bash
# Separate Actions workers can share one host's apt lists and dpkg database.
set -euo pipefail

if [[ ${RUNNER_ENVIRONMENT:-} == self-hosted ]]; then
    # Lock an existing directory by descriptor. The shell holds this advisory
    # lock across both commands and releases it on exit, including on failure.
    exec 9</var/lib/apt
    if ! flock --timeout 600 9; then
        echo "Could not acquire the shared CI apt lock within 600 seconds" >&2
        exit 1
    fi
fi

sudo apt-get update
sudo apt-get install -y "$@"
