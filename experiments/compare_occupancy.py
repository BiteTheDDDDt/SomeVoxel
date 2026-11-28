"""Compare complete loose-sand cell sets at equal simulation times."""
import argparse
import json
from pathlib import Path

import numpy as np


def load(path, bounds):
    if path.stat().st_size % 4:
        raise ValueError(f"{path} ends mid-index")
    cells = np.sort(np.fromfile(path, dtype="<i4"))
    if (not cells.size or cells[0] < 0 or cells[-1] >= np.prod(bounds)
            or np.any(cells[1:] == cells[:-1])):
        raise ValueError(f"{path} contains no cells, duplicate cells, or out-of-bounds indices")
    return cells


def read_candidate(path, world, scale, fixture):
    if fixture:
        if scale != 1:
            raise ValueError("A GPU crop must use the reference cell size")
        meta = json.loads(fixture.read_text(encoding="utf-8"))
        if list(world) != meta["world"]:
            raise ValueError("Reference and crop world dimensions differ")
        nx, ny, nz = meta["size"]
        x, y, z = meta["origin"]
        if any(a < 0 or a + n > stop for a, n, stop in zip((x, y, z), (nx, ny, nz), world)):
            raise ValueError("Crop outside world")
        local = load(path, (nx, ny, nz))
        rows = local // nx
        return (local % nx + x) + world[0] * (rows % nz + z + world[2] * (rows // nz + y))
    if scale == 1:
        return load(path, world)
    if scale <= 0 or any(side % scale for side in world):
        raise ValueError("Coarse cells must exactly tile the reference grid")
    nx, ny, nz = [side // scale for side in world]
    coarse = load(path, (nx, ny, nz))
    row = coarse // nx
    base = scale * ((coarse % nx) + world[0] * (row % nz + world[2] * (row // nz)))
    blocks = [base + x + world[0] * (z + world[2] * y)
              for y in range(scale) for z in range(scale) for x in range(scale)]
    return np.sort(np.concatenate(blocks))


def centroid(cells, bounds, pitch):
    nx, _, nz = bounds
    rows = cells // nx
    return (np.array([(cells % nx).mean(), (rows // nz).mean(), (rows % nz).mean()]) + 0.5) * pitch


def overlap(a, b):
    same = np.intersect1d(a, b, assume_unique=True).size
    union = a.size + b.size - same
    return same / union if union else 1.0


def difference(a, b):
    return np.setdiff1d(a, b, assume_unique=True)


def measure(initial, reference, candidate, bounds, pitch):
    origin = centroid(initial, bounds, pitch)
    report = {}
    changes = []
    for label, current in (("reference", reference), ("candidate", candidate)):
        if current is None:
            continue
        gained, lost = difference(current, initial), difference(initial, current)
        center = centroid(current, bounds, pitch)
        report[label] = dict(grains=int(current.size), gained_cells=int(gained.size),
                             lost_cells=int(lost.size), center_m=center.tolist(),
                             center_shift_m=(center - origin).tolist())
        changes.append((gained, lost, center))
    if candidate is not None:
        a, b = changes
        report["comparison"] = dict(occupied_iou=overlap(reference, candidate),
                                    gained_iou=overlap(a[0], b[0]), lost_iou=overlap(a[1], b[1]),
                                    center_error_m=float(np.linalg.norm(a[2] - b[2])))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("initial", type=Path)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path, nargs="?")
    parser.add_argument("--bounds", type=int, nargs=3, default=[1296, 648, 1008])
    parser.add_argument("--pitch", type=float, default=0.01)
    parser.add_argument("--candidate-scale", type=int, default=1,
                        help="Candidate cell width in reference cells")
    parser.add_argument("--candidate-crop", type=Path, help="GPU fixture.json for crop-local candidate indices")
    args = parser.parse_args()
    if min(args.bounds) <= 0 or args.pitch <= 0:
        parser.error("Grid dimensions and pitch must be positive")
    candidate = read_candidate(args.candidate, args.bounds, args.candidate_scale, args.candidate_crop) if args.candidate else None
    result = measure(load(args.initial, args.bounds), load(args.reference, args.bounds),
                     candidate, args.bounds, args.pitch)
    print(json.dumps(result, indent=2))
