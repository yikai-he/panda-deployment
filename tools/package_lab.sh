#!/usr/bin/env bash
# Export committed Lab files only. Never copy a live workspace or its site settings.
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."
commit=$(git rev-parse --verify HEAD)
name="panda-lab-${commit:0:12}"
maintenance=(maintenance)
if [[ ${1:-} == --daily ]]; then
    shift
    name+=-daily
    maintenance=(maintenance/README.md maintenance/configs 'maintenance/check_*.py'
                 maintenance/episode_reset.py maintenance/lab_calibrate.py maintenance/hammer_nail_diagnose.py
                 'maintenance/*place.py' maintenance/placement_camera.py 'maintenance/placement/push_cuboid_*')
fi
if (( $# > 1 )) || [[ ${1:-} == -* ]]; then
    echo "Usage: $0 [--daily] [output-directory]" >&2
    exit 2
fi
out=${1:-dist}
mkdir -p "$out"
tmp=$(mktemp -d "$out/.lab-XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir "$tmp/$name"
git archive "$commit" -- CMakeLists.txt package.xml pyproject.toml README.md \
    configs docs experts launch "${maintenance[@]}" models/README.md native scripts src \
    ':!configs/local' |
    tar -xf - -C "$tmp/$name"
printf '%s\n' "$commit" > "$tmp/$name/LAB_COMMIT"
# Keep local manuals usable offline. Resolve omitted targets against the same Git tree.
python3 -I - "$tmp/$name" "$commit" <<'PYTHON'
import posixpath
import re
import subprocess
import sys
from pathlib import Path
from urllib.parse import quote, unquote

root, commit = Path(sys.argv[1]), sys.argv[2]
tree = subprocess.check_output(["git", "ls-tree", "-rtz", commit])
tracked = {}
for entry in tree.decode().rstrip("\0").split("\0"):
    meta, path = entry.split("\t", 1)
    tracked[path] = meta.split()[1]
repo = "https://github.com/yikai-he/panda-deployment"

def resolve(match):
    path = match[1]
    if path.startswith(("https://", "http://", "mailto:")):
        return path
    target = posixpath.normpath(posixpath.join(folder, unquote(path)))
    if target not in tracked:
        raise SystemExit(f"{doc}: unknown link target {path}")
    if (root / target).exists():
        return path
    return f"{repo}/{tracked[target]}/{commit}/{quote(target)}"

for doc in root.rglob("*.md"):
    folder = doc.parent.relative_to(root).as_posix()
    text = doc.read_text(encoding="utf-8")
    # Inline paths only. Keep the original fragment, query and optional title.
    updated = re.sub(r"(?<=\]\()([^\s)#?]+)", resolve, text)
    if updated != text:
        doc.write_text(updated, encoding="utf-8")
PYTHON
tar -czf "$tmp/$name.tar.gz" -C "$tmp" "$name"
mv -fT "$tmp/$name.tar.gz" "$out/$name.tar.gz"
echo "$out/$name.tar.gz"
