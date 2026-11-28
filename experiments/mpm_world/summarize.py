"""Summarize the common eight ticks separately from the longer release trajectory."""
import argparse
import json
from pathlib import Path

import numpy as np


def summarize(directory):
    for pitch, subs in ((2, 1), (2, 2), (2, 8), (4, 1), (4, 2)):
        runs = [json.loads(p.read_text(encoding="utf-8"))
                for p in sorted(directory.glob(f"{pitch}cm-{subs}sub-*.json"))]
        if not runs:
            continue
        samples = [r for run in runs for r in run["samples"] if r["tick"] <= 32]
        times = [r["wall_ms"] for r in samples]
        gpu = [sum(r["gpu_ms"].values()) for r in samples]
        stage = {s: float(np.median([r["gpu_ms"][s] for r in samples])) for s in samples[0]["gpu_ms"]}
        checkpoints = [run["checkpoints"]["32"] for run in runs]
        c = checkpoints[0]
        print(f"{pitch}cm {subs}sub, ticks 25-32, {len(samples)} samples; "
              f"synchronized wall P50/P95 ms {np.percentile(times,[50,95]).round(2).tolist()}; "
              f"CUDA P50/P95 ms {np.percentile(gpu,[50,95]).round(2).tolist()}; "
              f"mean wall by pass {[round(float(np.mean([s['wall_ms'] for s in run['samples'][:8]])),2) for run in runs]}")
        print("  stage medians ms", {k: round(v, 3) for k, v in stage.items()})
        print(f"  active nodes {c['active_grid_nodes']:,}; unique cells {c['occupied_cells']:,}; "
              f"occupied IoU {c['occupied_iou']:.6f}; same ID cell {c['same_id_cell_fraction']:.6f}; "
              f"center error {c['centroid_error_mm']:.2f}mm; "
              f"paired error mean/P95 mm {np.round(c['paired_cell_error_mm_mean_p95_max'][:2],2).tolist()}; "
              f"velocity mean/P95 m/s {np.round(c['paired_velocity_error_m_s_mean_p95'],3).tolist()}")
        for run in runs:
            for t, snap in run["checkpoints"].items():
                if t in ("48", "64"):
                    print(f"  tick {t}: active nodes {snap['active_grid_nodes']:,}, IoU {snap['occupied_iou']:.6f}, "
                          f"same ID {snap['same_id_cell_fraction']:.6f}, center error {snap['centroid_error_mm']:.2f} mm, "
                          f"paired mean/P95 {np.round(snap['paired_cell_error_mm_mean_p95_max'][:2],2).tolist()} mm")
        maximum_mass_error = max(c["mass_relative_error"] for r in runs for c in r["checkpoints"].values())
        print(f"  max mass error {maximum_mass_error:.4g}; array payload {runs[0]['device_array_payload_bytes']/2**20:.1f} MiB")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    summarize(parser.parse_args().directory)
