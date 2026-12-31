#!/usr/bin/env bash
# Export committed Lab files only. Never copy a live workspace or its site settings.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
commit=$(git rev-parse --verify HEAD)
name="panda-lab-${commit:0:12}"
out=${1:-dist}
mkdir -p "$out"
tmp=$(mktemp -d "$out/.lab-XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir "$tmp/$name"
git archive "$commit" -- CMakeLists.txt package.xml pyproject.toml README.md \
    configs docs experts launch maintenance models/README.md native scripts src \
    ':!configs/local' ':!configs/legacy' ':!scripts/start_live_policy.sh' |
    tar -xf - -C "$tmp/$name"
printf '%s\n' "$commit" > "$tmp/$name/LAB_COMMIT"
tar -czf "$tmp/$name.tar.gz" -C "$tmp" "$name"
mv -fT "$tmp/$name.tar.gz" "$out/$name.tar.gz"
echo "$out/$name.tar.gz"
