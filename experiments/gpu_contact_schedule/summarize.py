"""Summarize two reversed resident timing runs and separately instrumented GPU phase timestamps."""
import argparse
import json
import math
from pathlib import Path


def percentiles(values):
    values = sorted(values)
    return {f"p{p}": values[math.ceil(len(values)*p/100)-1] for p in (50,95)}


def read(path):
    return json.loads(path.read_text())


def main(root, matched):
    output = {}
    for key in ("1-basic","1-support","4-support","8-support"):
        case = root/key
        a, b, ts, audit = [read(case/p/"timing.json") for p in ("a","b","timestamps","audit")]
        for t in ("25","32","48","64"):
            counts = a["checkpoints"][t]["cumulative_counts"]
            assert all(counts == r["checkpoints"][t]["cumulative_counts"] for r in (b,ts,audit))
        groups = [[e for e in run["batches"] if e["steps"]==2] for run in (a,b)]
        host = [e for g in groups for e in g]
        st = [row for batch in ts["batches"] if batch["steps"]==2 for row in batch["gpu_phase_ms"]]
        assert all(len(row)==1+6*a["rounds"] and min(row)>=0 for row in st)
        out = {
            "two_tick_batches_per_run":len(groups[0]), "two_tick_host_ms":percentiles([e["wall_ms"] for e in host]),
            "runs_two_tick_ms":[percentiles([e["wall_ms"] for e in g]) for g in groups],
            "record_ms":percentiles([e["record_ms"] for e in host]),
            "submit_ms":percentiles([e["submit_ms"] for e in host]),
            "wait_ms":percentiles([e["wait_ms"] for e in host]),
            "single_tick_gpu_timestamp_ms":percentiles([sum(row) for row in st]),
            "single_tick_gpu_integrate_ms":percentiles([row[0] for row in st]),
            "single_tick_gpu_faces_ms":percentiles([sum(row[1:]) for row in st]),
            "draw_readback_ms":percentiles([ck["two_draw_buffers_read_ms"] for ck in audit["checkpoints"].values()]),
            "counter_readback_ms":percentiles([ck["counter_read_ms"] for ck in audit["checkpoints"].values()]),
            "bytes":a["bytes"],"allocation_upload_and_fence_ms":[r["allocation_upload_ms"]+r["upload_submit_wait_ms"] for r in (a,b)],
            "counts_at_64":a["checkpoints"]["64"]["cumulative_counts"],
        }
        if (case/"audit"/"accuracy.json").exists():
            out["accuracy"]=read(case/"audit"/"accuracy.json")
        output[key]=out
        print(key,"2tick",out["two_tick_host_ms"],"1tick_gpu",out["single_tick_gpu_timestamp_ms"],
              "read",out["draw_readback_ms"],"boundary",out["counts_at_64"][4])
    if matched:
        results = [read(matched/p/"matched.json") for p in ("a","b")]
        pairs = []
        per_run = []
        for result in results:
            times = result["steps_ms"]
            if len(times) != 40:
                raise ValueError("The matching CPU timing window requires 40 ticks")
            run = [times[i]+times[i+1] for i in range(2,40,2)]
            pairs.extend(run)
            per_run.append(percentiles(run))
        cpu = {"threads":results[0]["threads"],"two_tick_ms":percentiles(pairs),
               "runs_two_tick_ms":per_run,"checks":results[-1]["checks"]}
        output["matched_cpu_basic"] = cpu
        print("matched CPU 2tick", cpu["two_tick_ms"])
    (root/"summary.json").write_text(json.dumps(output,indent=2))


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    p.add_argument("--matched",type=Path)
    args = p.parse_args()
    main(args.root,args.matched)
