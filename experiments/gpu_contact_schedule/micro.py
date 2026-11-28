"""Generate and check a small Vulkan fixture for contact impulse, clipping and material obstacles."""
import argparse
import json
from pathlib import Path
import numpy as np


def flat(x, y, z):
    return x + 48*(z + 12*y)


def make(root):
    root.mkdir(parents=True, exist_ok=True)
    xyz = [(2,2,1), (4,2,3), (4,2,5), (5,2,5), (2,2,7), (47,2,9)]
    p = np.array([flat(*cell) for cell in xyz], dtype="<i4")
    cells = np.zeros(48*5*12, dtype="<i4")
    cells[:48*12] = -1
    cells[flat(8,2,1)] = -1
    cells[flat(6,2,3)] = -3  # Water in the real ABI, frozen in this model.
    cells[p] = np.arange(1,len(p)+1)
    v = np.zeros((len(p),3), dtype="<f4")
    v[:,0] = [12,12,3,-3,12,12]
    for name, data in (("position.i32",p),("cells.i32",cells),("velocity.f32",v),
                       ("travel.f32",np.zeros_like(v))):
        data.tofile(root/name)
    config = {"map":0, "sand":len(p), "water":1, "world":[48,5,12], "size":[48,5,12],
              "origin":[0,0,0], "fields":[[0,0,0,0]]*40}
    (root/"fixture.json").write_text(json.dumps(config))


def verify(root, rounds):
    pos = np.fromfile(root/"position25.bin", dtype="<i4") % 48
    v = np.fromfile(root/"velocity25.bin",dtype="<f4").reshape(-1,3)
    # Float32 carry after ten subtractions may defer the tenth crossing until next tick.
    free = min(9, 2*rounds)
    assert pos[:4].tolist() == [min(2+rounds*2,7),5,4,5], pos
    assert pos[4] in [2+free,2+min(10,2*rounds)] and pos[5] == 47, pos
    assert np.array_equal(v[1:4,0],[0,0,0]) and v[5,0] == 0 and v[4,0] == 12, v
    assert v[0,0] == (12 if rounds==1 else 0), v
    counters = json.loads((root/"timing.json").read_text())["checkpoints"]["25"]["cumulative_counts"]
    assert counters[1] == 1 and counters[4] == 1, counters
    print(f"rounds={rounds} wall/water/pair/free/boundary x={pos} vx={v[:,0]} counters={counters}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("command", choices=["make","verify"])
    parser.add_argument("directory", type=Path)
    parser.add_argument("rounds", type=int, nargs="?", default=1)
    a = parser.parse_args()
    if a.command == "make":
        make(a.directory)
    else:
        verify(a.directory,a.rounds)
