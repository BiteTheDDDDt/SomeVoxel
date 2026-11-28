"""Compare stable IDs, occupied cells and velocity against the production CPU continuation."""
import argparse
import json
from pathlib import Path

import numpy as np


def load(directory, name, dtype):
    return np.memmap(directory / name, mode="r", dtype=dtype)


def xyz(p, width, depth):
    row = p // width
    return np.column_stack((p % width, row // depth, row % depth))


def measure_sizes(values):
    return {"mean": float(np.mean(values)), "p95": float(np.percentile(values, 95)),
            "max": float(np.max(values))}


def compare(fixture, run):
    config = json.loads((fixture / "fixture.json").read_text())
    n = config["sand"]
    width, height, depth = config["size"]
    world_x, _, world_z = config["world"]
    origin = np.array(config["origin"], dtype=np.int32)
    occupancy = load(fixture, "cells.i32", "<i4")
    initial = load(fixture, "position.i32", "<i4")
    ids = np.arange(1, n + 1, dtype=np.int32)
    assert len(initial) == n and np.array_equal(occupancy[initial], ids)
    initial_xyz = xyz(initial, width, depth) + origin
    initial_global = initial_xyz[:,0] + world_x*(initial_xyz[:,2]+world_z*initial_xyz[:,1])
    out = {}
    for tick in (25, 32, 48, 64):
        pos = load(run, f"position{tick}.bin", "<i4")
        prev = load(run, f"previous{tick}.bin", "<i4")
        velocity = load(run, f"velocity{tick}.bin", "<f4").reshape(-1, 3)
        reference = load(fixture, f"position{tick}.i32", "<i4")
        ref_velocity = load(fixture, f"velocity{tick}.f32", "<f4").reshape(-1, 3)
        assert len(pos) == n and len(np.unique(pos)) == n
        assert pos.min() >= 0 and pos.max() < len(occupancy) and not np.any(occupancy[pos] < 0)
        assert np.isfinite(velocity).all() and len(ref_velocity) == n
        gpu_xyz = xyz(pos, width, depth) + origin
        gpu_global = gpu_xyz[:, 0] + world_x * (gpu_xyz[:, 2] + world_z * gpu_xyz[:, 1])
        ref_xyz = xyz(reference, world_x, world_z)
        extents = np.array((width,height,depth),dtype=np.int32)
        overlap = np.intersect1d(gpu_global, reference, assume_unique=True).size
        gpu_changed = np.setxor1d(initial_global, gpu_global, assume_unique=True)
        cpu_changed = np.setxor1d(initial_global, reference, assume_unique=True)
        common_changes = np.intersect1d(gpu_changed,cpu_changed,assume_unique=True).size
        changed_union = gpu_changed.size + cpu_changed.size - common_changes
        def metrics(v, cells):
            return {"com_m": ((np.mean(cells, axis=0) + 0.5) * 0.01).tolist(),
                    "mean_velocity_m_s": np.mean(v, axis=0, dtype=np.float64).tolist(),
                    "mean_speed_m_s": float(np.mean(np.linalg.norm(v,axis=1))),
                    "specific_kinetic_energy_j_kg": float(0.5*np.sum(v*v,dtype=np.float64)/n),
                    "displacement_from_tick24_mm": measure_sizes(10*np.linalg.norm(cells-initial_xyz,axis=1))}
        out[tick] = {"n": n, "unique": n, "static_intersections": 0,
                     "same_id_cell_fraction": np.count_nonzero(gpu_global == reference)/n,
                     "occupied_cell_overlap_fraction": overlap/n,
                     "occupied_cell_iou": overlap/(2*n-overlap),
                     "changed_cell_iou": common_changes/changed_union if changed_union else 1.0,
                     "gpu_changed_cell_count": int(gpu_changed.size), "cpu_changed_cell_count": int(cpu_changed.size),
                     "gpu_ids_on_low_crop_faces": np.count_nonzero(gpu_xyz==origin,axis=0).tolist(),
                     "gpu_ids_on_high_crop_faces": np.count_nonzero(gpu_xyz==origin+extents-1,axis=0).tolist(),
                     "cpu_ids_outside_crop": int(np.count_nonzero(np.any((ref_xyz<origin)|(ref_xyz>=origin+extents),axis=1))),
                     "moved_gpu_ids_last_tick": int(np.count_nonzero(pos != prev)),
                     "paired_position_error_mm": measure_sizes(10*np.linalg.norm(gpu_xyz-ref_xyz,axis=1)),
                     "paired_velocity_error_m_s": measure_sizes(np.linalg.norm(velocity-ref_velocity,axis=1)),
                     "gpu": metrics(velocity, gpu_xyz),
                     "cpu": metrics(ref_velocity, ref_xyz)}
        if tick == 64:
            final = load(run, "cells64.bin", "<i4")
            assert len(final) == width*height*depth and np.array_equal(final[pos], ids)
            assert np.count_nonzero(final > 0) == n and np.array_equal(np.minimum(final,0),np.minimum(occupancy,0))
            out[tick]["occupancy_id_links_verified"] = int(n)
            out[tick]["frozen_water_cells_in_crop"] = int(np.count_nonzero(occupancy == -3))
        print(tick, round(out[tick]["same_id_cell_fraction"],5), round(overlap/n,5),
              round(out[tick]["paired_position_error_mm"]["mean"],3), flush=True)
    (run/"accuracy.json").write_text(json.dumps(out, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("fixture", type=Path)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    compare(args.fixture,args.run)
