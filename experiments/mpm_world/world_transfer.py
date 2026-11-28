"""Real 1 cm world capture with the existing Warp APIC transfer kernels."""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
import warp as wp

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gpu_mpm import p2g
from matched_cuda import mpm_g2p


@wp.kernel
def field_grid(mass: wp.array3d(dtype=float), grid: wp.array3d(dtype=wp.vec3),
               dx: float, dt: float, origin: wp.vec3, target: wp.vec3, enabled: int):
    x, y, z = wp.tid()
    m = mass[x, y, z]
    if m > 0.0:
        v = grid[x, y, z] / m
        acceleration = wp.vec3(0.0, -13.0, 0.0)
        if enabled:
            p = origin + (wp.vec3(float(x), float(y), float(z)) - wp.vec3(2.0)) * dx
            delta = target - p
            response = wp.clamp((1.0 - wp.dot(delta, delta) / (2.4 * 2.4)) * 2.8, 0.0, 1.0)
            acceleration += 94.0 * response * delta - 13.0 * wp.sqrt(response) * v
        v += acceleration * dt
        grid[x, y, z] = wp.vec3(wp.clamp(v[0], -32.4, 32.4), wp.clamp(v[1], -32.4, 32.4),
                                 wp.clamp(v[2], -32.4, 32.4))


@wp.kernel
def terrain_contacts(old: wp.array(dtype=wp.vec3), candidate: wp.array(dtype=wp.vec3),
                     velocity: wp.array(dtype=wp.vec3), affine: wp.array(dtype=wp.mat33),
                     obstacles: wp.array(dtype=wp.uint8), size: wp.vec3i, pad: float,
                     hits: wp.array(dtype=int)):
    i = wp.tid()
    p = old[i] - wp.vec3(pad)
    dst = candidate[i] - wp.vec3(pad)
    cell = wp.vec3i(int(wp.floor(p[0] * 100.0)), int(wp.floor(p[1] * 100.0)),
                    int(wp.floor(p[2] * 100.0)))
    v = velocity[i]
    c = affine[i]
    count = int(0)
    for axis in range(3):
        end = int(wp.floor(dst[axis] * 100.0))
        diff = end - cell[axis]
        direction = int(1)
        if diff < 0:
            direction = -1
        for step in range(wp.abs(diff)):
            cell[axis] += direction
            index = cell[0] + size[0] * (cell[2] + size[2] * cell[1])
            if obstacles[index] != wp.uint8(0):
                face = cell[axis]
                if direction < 0:
                    face += 1
                dst[axis] = float(face) * 0.01 - float(direction) * 0.00001
                cell[axis] -= direction
                v[axis] = 0.0
                c[axis, 0] = 0.0
                c[axis, 1] = 0.0
                c[axis, 2] = 0.0
                count += 1
                break
    if count > 0:
        candidate[i] = dst + wp.vec3(pad)
        velocity[i] = v
        affine[i] = c
        hits[i] += count


def xyz(flat, size):
    row = flat // size[0]
    return np.column_stack((flat % size[0], row // size[2], row % size[2]))


def packed(cells, size):
    return cells[:, 0] + size[0] * (cells[:, 2] + size[2] * cells[:, 1])


def read(directory, filename, dtype):
    return np.memmap(directory / filename, mode="r", dtype=dtype)


def measure(args):
    with (args.fixture / "fixture.json").open() as source:
        meta = json.load(source)
    size, origin, world = (np.array(meta[key], np.int32) for key in ("size", "origin", "world"))
    ids = np.arange(0, meta["sand"], args.stride, dtype=np.int32)
    n = len(ids)
    material = read(args.fixture, "cells.i32", "<i4")
    initial_flat = read(args.fixture, "position.i32", "<i4")[ids]
    if not np.array_equal(material[initial_flat], ids + 1):
        raise ValueError("Initial stable particle IDs do not point to their captured cells")
    initial_cells = xyz(initial_flat, size)
    dx = args.grid_cm * 0.01
    pad = np.float32(2 * dx)
    travel = read(args.fixture, "travel.f32", "<f4").reshape(-1, 3)[ids]
    start = (initial_cells.astype(np.float32) + np.float32(0.5)) * np.float32(0.01) + travel
    # Include the FP32 round trip through the padded transfer coordinates.
    start_cells = np.floor(((start + pad) - pad) * np.float32(100.0)).astype(np.int32)
    if np.any(start_cells < 0) or np.any(start_cells >= size):
        raise ValueError("Initial positions outside the fixture crop")
    inside = material[packed(start_cells, size)] < 0
    start[inside] = (initial_cells[inside].astype(np.float32) + np.float32(0.5)) * np.float32(0.01)
    start_cells[inside] = initial_cells[inside]
    v0 = read(args.fixture, "velocity.f32", "<f4").reshape(-1, 3)[ids]
    if not np.isfinite(start).all() or not np.isfinite(v0).all():
        raise ValueError("Non-finite source")

    cache = args.out.resolve().parent / "warp-cache"
    cache.mkdir(parents=True, exist_ok=True)
    wp.config.kernel_cache_dir = str(cache)
    wp.init()
    if wp.__version__ != "1.19.0":
        raise ValueError(f"Expected Warp 1.19.0, found {wp.__version__}")
    dev = wp.get_device(args.device)
    dt = 1 / (120 * args.substeps)
    volume = 0.01 ** 3
    particle_mass = 1600.0 * volume
    dims = tuple(int(k) for k in np.ceil(size / args.grid_cm).astype(int) + 5)
    origin_m = wp.vec3(*(origin * 0.01))
    shape = wp.vec3i(*(int(q) for q in size))
    lo = wp.vec3(float(pad + 0.005))
    hi = wp.vec3(*(size * 0.01 - 0.005 + pad))
    x = wp.array(start + pad, dtype=wp.vec3, device=dev)
    v = wp.array(v0, dtype=wp.vec3, device=dev)
    old = wp.empty_like(x)
    c = wp.zeros(n, dtype=wp.mat33, device=dev)
    j = wp.ones(n, dtype=float, device=dev)
    boundary = wp.zeros(n, dtype=wp.vec3i, device=dev)
    hits = wp.zeros(n, dtype=int, device=dev)
    solid = wp.array(np.asarray(material < 0, dtype=np.uint8), dtype=wp.uint8, device=dev)
    mass = wp.zeros(dims, dtype=float, device=dev)
    grid = wp.zeros(dims, dtype=wp.vec3, device=dev)
    initial_unique = np.unique(packed(start_cells, size))
    initial_overlap = np.intersect1d(initial_unique, initial_flat, assume_unique=True).size
    output = {"fixture": str(args.fixture), "map": meta["map"], "particles": n,
              "grid_cm": args.grid_cm, "substeps": args.substeps, "ticks": args.ticks,
              "stride": args.stride, "warp": wp.__version__, "device": dev.name,
              "origin": origin.tolist(), "crop": size.tolist(), "world": world.tolist(),
              "grid_nodes": dims, "transfer_count_per_pass_per_substep": n * 27,
              "device_array_payload_bytes": int(n * 92 + np.prod(dims) * 16 + len(material)),
              "particle_mass_kg": particle_mass, "solid_cells": int(np.count_nonzero(material < 0)),
              "initial_peak_axis_displacement_over_grid_pitch": float(np.max(np.abs(v0)) * dt / dx),
              "water_cells": int(np.count_nonzero(material == -3)),
              "initial_residual_projected_out_of_solid": int(inside.sum()),
              "initial_same_id_cell_fraction": float(np.mean(np.all(start_cells == initial_cells, axis=1))),
              "initial_occupied_iou": initial_overlap / (len(initial_unique) + n - initial_overlap),
              "samples": [], "checkpoints": {}}
    # JIT and touch the kernels before measurement. Reset all state it modified.
    def advance(field, events):
        def mark():
            if events is not None:
                event = wp.Event(dev, enable_timing=True)
                wp.record_event(event)
                events.append(event)
        mark()
        mass.zero_()
        grid.zero_()
        mark()
        wp.launch(p2g, n, [x, v, c, j, mass, grid, dx, dt, particle_mass, volume], device=dev)
        mark()
        wp.launch(field_grid, dims, [mass, grid, dx, dt, origin_m, wp.vec3(*field[:3]), int(field[3])], device=dev)
        mark()
        wp.copy(old, x)
        wp.launch(mpm_g2p, n, [x, v, c, grid, dx, dt, lo, hi, boundary], device=dev)
        mark()
        wp.launch(terrain_contacts, n, [old, x, v, c, solid, shape, float(pad), hits], device=dev)
        mark()

    with wp.ScopedDevice(dev):
        advance(meta["fields"][0], None)
        wp.synchronize_device(dev)
        x.assign(start + pad)
        v.assign(v0)
        c.zero_()
        j.fill_(1.0)
        boundary.zero_()
        hits.zero_()
        wp.synchronize_device(dev)
        for step, field in enumerate(meta["fields"][:args.ticks], start=1):
            groups = []
            start_clock = time.perf_counter()
            for _ in range(args.substeps):
                events = [] if dev.is_cuda else None
                advance(field, events)
                groups.append(events)
            wp.synchronize_device(dev)
            wall_ms = (time.perf_counter() - start_clock) * 1000
            stages = {}
            if dev.is_cuda:
                for index, label in enumerate(("clear", "p2g", "grid", "g2p_with_copy", "terrain")):
                    stages[label] = sum(wp.get_event_elapsed_time(e[index], e[index + 1]) for e in groups)
            tick = step + 24
            output["samples"].append({"tick": tick, "wall_ms": wall_ms, "gpu_ms": stages})
            if tick in (25, 32, 48, 64):
                pos = x.numpy() - pad
                vel = v.numpy()
                compression = j.numpy()
                grid_mass = mass.numpy()
                if not all(np.isfinite(data).all() for data in (pos, vel, compression, grid_mass, c.numpy(), grid.numpy())):
                    raise ValueError(f"Non-finite state at tick {tick}")
                cells = np.floor(pos * np.float32(100.0)).astype(np.int32)
                if np.any(cells < 0) or np.any(cells >= size):
                    raise ValueError(f"Escaped crop at tick {tick}")
                flat = packed(cells + origin, world)
                ref = read(args.fixture, f"position{tick}.i32", "<i4")[ids]
                refv = read(args.fixture, f"velocity{tick}.f32", "<f4").reshape(-1, 3)[ids]
                ref_xyz = xyz(ref, world)
                pred_xyz = cells + origin
                pd = np.linalg.norm(pred_xyz - ref_xyz, axis=1) * 10.0
                vd = np.linalg.norm(vel - refv, axis=1)
                occupied = np.unique(flat)
                overlap = np.intersect1d(occupied, ref, assume_unique=True).size
                ref_center = (ref_xyz.mean(axis=0) + 0.5) * 0.01
                center = (pred_xyz.mean(axis=0) + 0.5) * 0.01
                total_mass = grid_mass.sum(dtype=np.float64)
                result = {"finite": True, "centroid_m": center.tolist(), "reference_centroid_m": ref_center.tolist(),
                          "centroid_error_mm": float(np.linalg.norm(center - ref_center) * 1000),
                          "same_id_cell_fraction": float(np.mean(flat == ref)),
                          "occupied_cells": len(occupied), "occupied_iou": overlap / (len(occupied) + n - overlap),
                          "ids_moved_from_seed_cell": int(np.count_nonzero(np.any(cells != initial_cells, axis=1))),
                          "static_intersections": int(np.count_nonzero(material[packed(cells, size)] < 0)),
                          "cumulative_terrain_hits": int(hits.numpy().sum(dtype=np.int64)),
                          "cumulative_crop_hits": int(boundary.numpy().sum(dtype=np.int64)),
                          "active_grid_nodes": int(np.count_nonzero(grid_mass > 0)),
                          "grid_mass_kg": float(total_mass), "mass_relative_error": abs(total_mass / (n * particle_mass) - 1),
                          "peak_axis_displacement_over_grid_pitch": float(np.max(np.abs(vel)) * dt / dx),
                          "volume_ratio_min_mean": [float(compression.min()), float(compression.mean(dtype=np.float64))],
                          "paired_cell_error_mm_mean_p95_max": [float(pd.mean()), float(np.percentile(pd, 95)), float(pd.max())],
                          "paired_velocity_error_m_s_mean_p95": [float(vd.mean()), float(np.percentile(vd, 95))]}
                output["checkpoints"][tick] = result
                print(f"tick={tick} n={n} dx={dx} sub={args.substeps} mass_err={result['mass_relative_error']:.3g} "
                      f"same_id={result['same_id_cell_fraction']:.4f} solid={result['static_intersections']}", flush=True)
                if result["mass_relative_error"] >= 1e-4 or result["static_intersections"]:
                    raise ValueError(f"Invalid transfer or terrain result at tick {tick}: {result}")
    times = [row["wall_ms"] for row in output["samples"]]
    output["wall_ms_p50_p95"] = np.percentile(times, [50, 95]).tolist()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(output, indent=2), encoding="utf-8")
    print(args.out, output["wall_ms_p50_p95"], flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--grid-cm", type=int, choices=(2, 4), default=2)
    parser.add_argument("--substeps", type=int, choices=(1, 2, 4, 8), default=1)
    parser.add_argument("--ticks", type=int, choices=(1, 8, 24, 40), default=8)
    parser.add_argument("--stride", type=int, default=1, help="Sample stable IDs for a functional smoke test")
    parser.add_argument("--device", default="cuda:0")
    opts = parser.parse_args()
    if opts.stride < 1:
        parser.error("stride must be positive")
    measure(opts)
