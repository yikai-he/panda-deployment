"""Supplementary masks, native target shadow, paired comparisons and logit recovery."""

import numpy as np
from .common import OUT, artifact, check, digest, write
from .statistics_io import MET, save, stats, ci
from .supplement import get, read
from .replay import positions, norm, shadow, L, first, verify_prefix


def raw_reach():
    from panda_deployment.policy_artifacts import CubePolicy

    actor = CubePolicy(artifact("reach")[0])
    torch = actor.torch
    raw = []
    with torch.inference_mode():
        for i in range(100):
            d = load("reach", i)
            for x, a in zip(d["obs"], d["action"]):
                z = torch.from_numpy(x)
                for w, b in actor.layers[:-1]:
                    z = torch.relu(torch.nn.functional.linear(z, w, b))
                z = torch.nn.functional.linear(z, *actor.layers[-1])
                assert np.array_equal(a, torch.tanh(z).numpy())
                raw.append(z.numpy())
    with (MET / "reach_logits.npz").open("xb") as f:
        np.savez_compressed(f, raw=np.stack(raw).reshape(100, 200, 4))


def native():
    for task in ("reach", "push", "push_adapted"):
        base = task.split("_")[0]
        for i in range(100):
            with np.load(OUT / "trajectories" / task / f"{i//20}-{i:03}.npz") as ff:
                d = dict(ff)
            check(d)
            m = positions(base, d["tcp"])
            t = positions(base, d["after"])
            disp = positions(base, d["next"][:, :3]) - m
            moving = norm(disp) > 0.0001
            proj = ((t - m) * disp).sum(1) / np.maximum(norm(disp), 1e-14)
            gap = norm(m - t)
            for box in (False, True):
                s = shadow(base, m, t, m[None], box)
                reason = verify_prefix(base, m, t, m[None], s, box)[0]
                yield dict(
                    task=task,
                    row=i,
                    box=int(box),
                    end=s["end"][0],
                    reason=reason,
                    gap_mm=gap.mean() * 1000,
                    peak_mm=gap.max() * 1000,
                    ahead=(proj[moving] > 0).sum(),
                    moving=moving.sum(),
                    projection_mm=proj[moving].sum() * 1000,
                    over=(gap > L).mean(),
                    clipped=(
                        norm(
                            d["after"]
                            - (d["tcp"] if base == "reach" else d["before"])
                            - d.get("env_action", d["action"])[:, :3]
                            * (0.1 if base == "reach" else 0.005)
                        )
                        > 1e-6
                    ).mean(),
                    accept=(s["issue"] == 0).mean(),
                )


def summaries():
    for task in ("reach", "push"):
        with np.load(MET / (task + "_shadow.npz")) as x:
            step = np.arange(200)
            masks = {}
            for key in ("", "geo_"):
                end = x[key + "end"][..., None]
                masks[key + "accepted"] = step < end
                masks[key + "counterfactual"] = step > end
            with (MET / (task + "_masks.npz")).open("xb") as f:
                np.savez_compressed(f, **masks)
        tick = read(task + "_timestep_metrics.csv.gz")
        mat = lambda k: get(tick, k).reshape(100, 200)
        for label, sample in [
            ("small_reversal", (mat("norm") <= 0.05) & (mat("reversal") > 0)),
            ("all", mat("norm") >= 0),
        ]:
            for field in ("B0", "B5", "lead_mm", "plan5", "tracking5"):
                v = mat(field)[sample]
                yield dict(
                    task=task,
                    sample=label,
                    field=field,
                    rmse=np.sqrt(np.mean(v * v)),
                    over=(v > 20).mean(),
                    **stats(v),
                )
        over = mat("B0") > 20
        j = first(over)
        yield dict(
            task=task,
            sample="first_over_step",
            field="B0",
            rmse=None,
            over=over.any(1).mean(),
            **stats(j[j < 200] + 1),
        )


def schemes():
    for task in ("reach", "push"):
        data = read(task + "_supervision_disagreement.csv")
        for b, subset, method in dict.fromkeys((i["bias"], i["subset"], i["method"]) for i in data):
            rows = [i for i in data if (i["bias"], i["subset"], i["method"]) == (b, subset, method)]
            yield dict(
                task=task,
                bias=b,
                subset=subset,
                method=method,
                **{k: int(get(rows, k).sum()) for k in list(rows[0])[-5:]},
            )


if __name__ == "__main__":
    raw_reach()
    save("native_shadow.csv", native())
    save("diagnostics.csv", summaries())
    save("scheme_summary.csv", schemes())
    files = sorted((OUT / "trajectories/push_adapted").glob("*.npz"))
    r = [x for x in read("push_closed_loop.csv") if x["scope"] == "geometry"]
    change = get(r, "adapted") - get(r, "original")
    write(
        OUT / "wrapper.json",
        dict(delta={**stats(change), **ci(change)}, files={f.name: digest(f) for f in files}),
    )
