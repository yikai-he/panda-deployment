"""Pack only the symbol-checked diagnostic binary and inspection code."""
import hashlib
from pathlib import Path
import subprocess
import sys
import zipfile

here = Path(__file__).resolve().parent
review = here.parents[2] / "src/panda_deployment/state_review.py"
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
    z.write(here.parents[2]/"src/panda_deployment/project_franky.py","project_franky.py")
