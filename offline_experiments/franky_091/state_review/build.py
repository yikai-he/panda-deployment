"""Pack only the symbol-checked diagnostic binary and inspection code."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile

here = Path(__file__).resolve().parent
src = here.parents[2] / "src"
sys.path.insert(0, str(src))
from panda_deployment.franky_sdk import FILES, RUNTIME

review = src / "panda_deployment/state_review.py"
exe = Path(sys.argv[1])
symbols = subprocess.check_output(["nm","-DC",str(exe)], text=True)
members = {line.split("franka::Robot::",1)[1].split("(")[0] for line in symbols.splitlines()
           if "franka::Robot::" in line}
if members != {"Robot","~Robot","read"}:
    raise ValueError(members)
if hashlib.sha256(exe.read_bytes()).hexdigest() not in review.read_text():
    raise ValueError("unreviewed build")
with zipfile.ZipFile(sys.argv[2],"x",zipfile.ZIP_DEFLATED) as z:
    z.write(exe,"state_read")
    z.write(review,"__main__.py")
    z.write(here/"read.cpp","read.cpp")
    z.write(here/"buffer.hpp","buffer.hpp")
    libs = {key: value for key, value in FILES.items() if key.startswith("libs/")}
    z.writestr("runtime.json", json.dumps(dict(runtime=RUNTIME.name, files=libs), sort_keys=True))
