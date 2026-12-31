#!/usr/bin/env bash
# Copies dwx, formats and polish into the engine submodule, where the engine's build and its checks look for them.
set -euo pipefail

root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
place="$root/engine/packages/extractor"

if [[ -e "$place/.git" ]]; then
  echo "place_in_engine.sh: $place is a checkout of its own; edit it there" >&2
  exit 1
fi
# Out of the engine's index, so that its checks list these files and not a submodule.
git -C "$root/engine" rm -rqf --cached --ignore-unmatch packages/extractor
rm -rf "$place"
mkdir -p "$place"
cp -R "$root/dwx" "$root/formats" "$root/polish" "$root/vcpkg.json" "$place/"
