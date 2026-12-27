"""Bundle the pinned extension and its sources for offline checks, omitting site libraries."""
import argparse
from pathlib import Path
import sys
import zipfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from panda_deployment.project_franky import FILES, verify_bytes

MAIN = '''from pathlib import Path
import sys
from panda_deployment import project_franky

if not sys.flags.isolated or not sys.dont_write_bytecode:
    sys.exit("Use /usr/bin/python3 -I -B")
if not (Path.cwd() / "scripts/panda_hardware_controller.py").is_file():
    sys.exit("Start in the Panda deployment checkout")
if len(sys.argv) != 1:
    sys.exit("No arguments allowed")
project_franky.RUNTIME = Path.cwd() / ".runtime" / "franky-091-review1"
if not project_franky.RUNTIME.exists():
    sys.argv.extend(["--prepare", sys.argv[0]])
from check_project_franky import main
sys.exit(main())
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("payload", type=Path)
    parser.add_argument("sources", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with zipfile.ZipFile(args.payload) as src, zipfile.ZipFile(args.output, "x", zipfile.ZIP_DEFLATED) as out:
        for name in FILES:
            if not name.startswith("libs/"):
                data = src.read(name)
                verify_bytes(name, data)
                out.writestr(name, data)
        out.writestr("__main__.py", MAIN)
        for name in ("__init__.py", "franky_sdk.py", "project_franky.py"):
            out.write(ROOT / "src/panda_deployment" / name, "panda_deployment/" + name)
        out.write(ROOT / "scripts/check_project_franky.py", "check_project_franky.py")
        for path in sorted(args.sources.rglob("*")):
            if path.is_file():
                out.write(path, "sources/" + str(path.relative_to(args.sources)))


if __name__ == "__main__":
    main()
