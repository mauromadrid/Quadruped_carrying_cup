#!/bin/bash
# syncCopy.sh <repo> <copy>: copy the sources of the repo into a second copy, for flights in parallel
# with edits or with another version. The first time it also copies the root files, robot and third_party.
set -e
R=$1; X=$2; mkdir -p "$X"
if [ ! -f "$X/setupProject.m" ]; then
  cp "$R"/*.m "$R"/CLAUDE.md "$X/"; cp "$R"/*.mexw64 "$X/" 2>/dev/null || true
  for d in robot third_party; do cp -r "$R/$d" "$X/"; done
fi
for d in models params tests tools interfaces +metrics; do mkdir -p "$X/$d"; cp -r "$R/$d/." "$X/$d/"; done
