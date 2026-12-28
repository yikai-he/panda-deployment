import sys
import numpy as np
from common import OUT, artifact, write, error
from panda_deployment.legacy.artifacts import CubePolicy

for task in sys.argv[1:] or ["push", "reach"]:
    p, m = artifact(task)
    policy = CubePolicy(p)
    data = np.load(p / "parity.npz")
    x = data["observations"]
    y = np.stack([policy.act(a) for a in x])
    result = error(y, data["native_actions"])
    print(task, result)
    assert result["maximum"] <= m["parity"]["tolerance"]
    target = OUT / (task + "_parity.json")
    if not target.exists():
        write(target, dict(result=result, obs=str(x.dtype), act=str(y.dtype), manifest=m))
        np.save(OUT / (task + "_npz.npy"), y)
