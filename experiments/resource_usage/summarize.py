"""Summarize cumulative Windows CPU and per-process WDDM engine time."""
import json
import re
import sys
from pathlib import Path


def summarize(folder):
    log = (folder / "game.log").read_text(encoding="utf-8-sig")
    if "SCRIPT ERROR" in log or "ERROR:" in log:
        raise ValueError("Godot reported a runtime error")
    markers = {(op, int(i)): float(t) for op, i, t in re.findall(
        r"RESOURCE_(BEGIN|END) (\d+) ([\d.]+)", log)}
    run = next(json.loads(line) for line in log.splitlines() if line.startswith('{"cell_m"'))
    if run["samples"] != 48 or [m["sand"] for m in run["maps"]] != [5312952, 5097168]:
        raise ValueError("Unexpected game workload")
    series = [json.loads(x) for x in (folder / "samples.jsonl").read_text(encoding="utf-8-sig").splitlines()]
    maps = []
    for i in range(2):
        start, end = markers["BEGIN", i], markers["END", i]
        points = [p for p in series if start <= p["time"] <= end and p["gpu_time"] is not None]
        if len(points) < 5:
            raise ValueError(f"Too few valid counter samples on map {i}")
        first, last = points[0], points[-1]
        wall = last["time"] - first["time"]
        gpu_wall = last["gpu_time"] - first["gpu_time"]
        if wall <= 0 or gpu_wall <= 0:
            raise ValueError("Invalid counter time base")
        thread_cpu = {key: value - first["threads"][key] for key, value in last["threads"].items()
                      if key in first["threads"]}
        # The driver reports one cumulative running time per engine. Engines can
        # overlap, so keep them separate instead of summing percentages.
        busy = {key: round(100 * (val - first["engines"][key]) / gpu_wall, 2)
                for key, val in last["engines"].items() if key in first["engines"]}
        if not busy:
            raise ValueError("No process GPU counters survived the sample window")
        cpu = last["cpu"] - first["cpu"]
        maps.append(dict(map=i + 1, samples=len(points), wall_s=round(wall, 3),
                         window_s=round(end - start, 3), cpu_core_equivalents=round(cpu / wall, 3),
                         busiest_thread_core_equivalents=round(max(thread_cpu.values()) / wall, 3),
                         busiest_thread_share=round(max(thread_cpu.values()) / cpu, 3),
                         busiest_gpu_engine_percent=max(busy.values()), gpu_engines_percent=busy,
                         max_sampled_rss_mib=round(max(p["rss"] for p in points) / 2**20)))
    return dict(route=run, resource_windows=maps)


if __name__ == "__main__":
    folder = Path(sys.argv[1])
    result = summarize(folder)
    (folder / "summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result["resource_windows"]))
