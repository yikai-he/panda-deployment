"""Record the machine and local source versions for the CPU study."""
import json
import platform
import subprocess
from datetime import datetime, timezone
from .common import HERE, WORK, CFG, OUT, artifact, write, digest


def git(path, *args):
    return subprocess.check_output(["git", "-C", str(path), *args], text=True).strip()


def inventory():
    versions = {}
    for name in ("panda-deployment-github", "mjx-parallel-rl", "maniskill-parallel-rl", "panda-deployment"):
        path = WORK / name
        versions[name] = (
            dict(head=git(path, "rev-parse", "HEAD"), branch=git(path, "branch", "--show-current"),
                 status=git(path, "status", "--short", "--branch").splitlines())
            if (path / ".git").exists() else None
        )
    write(OUT / "model_inventory.json", {task: artifact(task)[1] for task in ("push", "reach")})
    data = lambda key: json.loads((OUT / (key + ".json")).read_text())
    write(OUT / "environment_versions.json", dict(
        scene=data("maniskill")["versions"], mjx=data("mjx")["checkpoint"]["provenance"]["versions"],
        analysis=platform.python_version(), device="CPU", platform=platform.platform(),
        cpu=next(x for x in open("/proc/cpuinfo") if x.startswith("model name")).strip()))
    files = [*HERE.glob("*.py"), HERE / "config.json", HERE / "README.md",
             HERE.parents[1] / "tests/test_policy_supervision_analysis.py"]
    episodes = {p.name: len(list(p.glob("*.npz"))) for p in (OUT / "trajectories").iterdir()}
    stamps = [p.stat().st_mtime for p in (OUT / "trajectories").glob("*/*.npz")]
    write(OUT / "metadata.json", dict(
        date_utc=datetime.now(timezone.utc).isoformat(), git=versions, config=CFG, episodes=episodes,
        elapsed_first_to_last_episode_s=max(stamps)-min(stamps), timing_logs="*.log",
        source_sha256={str(p.relative_to(WORK)): digest(p) for p in files}, instructions="commands.md"))


if __name__ == "__main__":
    inventory()
