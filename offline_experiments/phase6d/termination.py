"""Offline branches after seven equal diagonal updates. No controller I/O."""
import csv
import math
import subprocess
import sys
from pathlib import Path


def compare(probe):
    for name, axes in (("site", [x/math.sqrt(3) for x in (.010,.025,.25)]),
                       ("ma05", [.68*.05,1.6*.05,416*.05]), ("sdk", [.68,1.6,416])):
        output = subprocess.check_output([str(Path(probe).resolve()), *map(str, axes), "--p1"],
                                         text=True, timeout=15)
        data = {row["case"]: row for row in csv.DictReader(output.splitlines())}
        def value(case, key):
            return float(data[case][key])
        for branch, case in (("hold", "diag8"), ("reverse", "reverse7"), ("zero", "zero7"),
                             ("stop_now", "stop7"), ("tick_then_stop", "stop8")):
            delayed = branch == "tick_then_stop"
            prefix = "diag8" if delayed else "diag7"
            for initial, previous in (("v0_x","v125_x"), ("a0_x","a125_x")):
                if value(case, initial) != value(prefix, previous):
                    raise ValueError("state discontinuity")
            advance = value("diag8", "planned_mm") if delayed else 0
            yield dict(profile=name, branch=branch,
                       duration_ms=round(value(case,"hold_ms") + (125 if delayed else 0), 4),
                       net_along_diagonal_mm=round(advance + {"hold":1,"reverse":-1}.get(branch,0)
                                                   * value(case,"request_mm"), 5),
                       peak_forward_mm=round(advance + math.sqrt(3)*value(case,"forward_mm"), 5))


if __name__ == "__main__":
    rows = list(compare(sys.argv[1]))
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0], lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
