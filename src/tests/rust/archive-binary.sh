#!/usr/bin/env bash
# ChArchiveBinary round trip of the standalone math values. See archive-formats.sh.
exec bash "$(dirname "$0")/archive-formats.sh" binary "$@"
