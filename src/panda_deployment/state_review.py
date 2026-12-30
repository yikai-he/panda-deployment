"""One bounded read or offline replay. Never publishes a controller state."""
import argparse
import hashlib
import ipaddress
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import zipfile

if __package__:
    from .franky_sdk import FILES, RUNTIME
else:
    # The standalone reader carries only the pinned library manifest.
    with zipfile.ZipFile(sys.argv[0]) as bundle:
        manifest = json.loads(bundle.read("runtime.json"))
    FILES = manifest["files"]
    RUNTIME = Path(manifest["runtime"])

HASH = "9b986c5835c95944293eab557d2547affe3a1fccb4e458474af09e7f308fa397"


def capture(address, archive=None):
    ip = str(ipaddress.IPv4Address(address))
    root = Path.cwd() / ".runtime" / RUNTIME.name
    if root.resolve() != root:
        raise ValueError("redirected project runtime")
    with tempfile.TemporaryDirectory(dir=root.parent) as tmp:
        dst = Path(tmp)
        for name, digest in FILES.items():
            if not name.startswith("libs/"):
                continue
            src = root / name
            if src.resolve() != src:
                raise ValueError("library mismatch: " + name)
            data = src.read_bytes()
            if hashlib.sha256(data).hexdigest() != digest:
                raise ValueError("library changed: " + name)
            (dst / src.name).write_bytes(data)
        with zipfile.ZipFile(archive or sys.argv[0]) as z:
            binary = z.read("state_read")
        if hashlib.sha256(binary).hexdigest() != HASH:
            raise ValueError("reader mismatch")
        exe = dst / "state_read"
        exe.write_bytes(binary)
        exe.chmod(0o500)
        return subprocess.run([str(exe), ip], env={}, check=True, stdout=subprocess.PIPE,
                              timeout=10, stdin=subprocess.DEVNULL).stdout


def vector(row, key, n):
    v = row[key]
    if not isinstance(v, list) or len(v) != n or not all(
            type(x) in (float, int) and math.isfinite(x) for x in v):
        raise ValueError("invalid " + key)
    return v


def summarize(data, *, live=False):
    rows = [json.loads(line) for line in data.splitlines() if line.strip() not in (b"", b"Done.")]
    if len(rows) != 10 and (live or len(rows) != 101):
        raise ValueError("expected %s samples, received %d" % ("10" if live else "10 or 101", len(rows)))
    times = [r["time"] for r in rows]
    if any(type(t) != int or t < 0 for t in times) or any(t <= s for s,t in zip(times,times[1:])):
        raise ValueError("invalid or non-advancing robot time")
    flags = {k:0 for k in ("joint_contact","joint_collision","cartesian_contact","cartesian_collision")}
    bad = {k:0 for k in ("O_T_EE","O_T_EE_d","O_T_EE_c")}
    for r in rows:
        for k in ("q","q_d","dq","dq_d"):
            vector(r,k,7)
        for k in flags:
            flags[k] += int(any(vector(r,k,7 if k.startswith("joint") else 6)))
        for k in bad:
            v = vector(r,k,16)
            bad[k] += int(any(abs(a-b)>1e-6 for a,b in zip(v[3::4],(0,0,0,1))))
        for k in ("current_errors","last_motion_errors"):
            if not isinstance(r[k],list) or not all(isinstance(e,str) for e in r[k]):
                raise ValueError("invalid " + k)
    last = rows[-1]
    return dict(execution_disabled=True, samples=len(rows), span_ms=times[-1]-times[0],
                modes=sorted(set(r["robot_mode"] for r in rows)),
                current_errors=sorted(set(e for r in rows for e in r["current_errors"])),
                last_motion_errors=sorted(set(e for r in rows for e in r["last_motion_errors"])),
                flagged_samples=flags, invalid_bottom_rows=bad,
                last_ee_mm=[round(x*1000,3) for x in last["O_T_EE"][12:15]] if not bad["O_T_EE"] else None,
                peak_abs_dq_rad_s=max(abs(x) for r in rows for x in r["dq"]),
                configured_mass_kg={k:last.get(k) for k in ("m_ee","m_load","m_total")},
                motion_authorized=False)


def main():
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--read", metavar="ROBOT_IPV4")
    mode.add_argument("--replay", type=Path)
    args = parser.parse_args()
    if args.read:
        data = capture(args.read)
        path = Path("outputs") / ("panda_readonly_%d.jsonl" % time.time_ns())
        path.parent.mkdir(exist_ok=True)
        with path.open("xb") as f:
            f.write(data)
        print("Saved", path.resolve())
    else:
        data = args.replay.read_bytes()
    print(json.dumps(summarize(data, live=bool(args.read)), indent=2, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (OSError, KeyError, ValueError, TypeError, subprocess.SubprocessError) as e:
        sys.exit("Read-only review failed: " + str(e))
