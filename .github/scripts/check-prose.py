#!/usr/bin/env python3
"""Check the Markdown lines that a change adds. Lines that exist already are never reported.

Usage: python3 .github/scripts/check-prose.py [BASE]    (default: HEAD^1)

Reports conflict markers and relative links to files that do not exist. The Doxygen manuals resolve
their links and images through Doxygen, so only the conflict markers are checked there.
"""

import os
import re
import subprocess
import sys
from urllib.parse import unquote

LINK = re.compile(r"\]\(\s*<?([^)\s>]+)")
MARKER = re.compile(r"(<{7}|>{7})( |$)")


def added_lines(base):
    diff = subprocess.run(
        ["git", "-c", "core.quotePath=false", "diff", "--unified=0", "--no-color", "--no-ext-diff",
         "--src-prefix=a/", "--dst-prefix=b/", "--diff-filter=d", base, "HEAD", "--", "*.md"],
        check=True, stdout=subprocess.PIPE, encoding="utf-8", errors="replace").stdout
    path, number, header = None, 0, False
    for line in diff.split("\n"):
        if line.startswith("diff --git "):
            header = True
        elif header and line.startswith("+++ b/"):
            path = line[6:].rstrip("\t")
        elif line.startswith("@@ "):
            header = False
            number = int(re.search(r"\+(\d+)", line).group(1))
        elif not header and line.startswith("+"):
            yield path, number, line[1:]
            number += 1


def problems(path, text):
    if MARKER.match(text):
        yield "conflict marker"
    if path.startswith("doxygen/"):
        return
    # Code spans can hold text that looks like a link.
    for target in LINK.findall(re.sub(r"`[^`]*`", "", text)):
        if re.match(r"[a-zA-Z][a-zA-Z0-9+.-]*:|#|/|@", target):
            continue
        name = unquote(target.split("#")[0].split("?")[0])
        if name and not os.path.exists(os.path.join(os.path.dirname(path), name)):
            yield f"missing link target {target}"


def main():
    base = sys.argv[1] if len(sys.argv) > 1 else "HEAD^1"
    count = failures = 0
    for path, number, text in added_lines(base):
        count += 1
        for problem in problems(path, text):
            failures += 1
            print(f"::error file={path},line={number}::{problem}")
    print(f"Checked {count} added Markdown lines, {failures} problems")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
