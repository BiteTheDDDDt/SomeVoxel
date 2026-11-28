"""Run the same GPU contact workload with GPU-resident and CPU-roundtrip presentation."""
import argparse
from array import array
import hashlib
import json
import math
from pathlib import Path
import re
import subprocess
import sys


def percentile(values, fraction):
    values = sorted(v for v in values if v is not None)
    return round(values[math.ceil(len(values) * fraction) - 1], 3)


def reference_hash(directory, n):
    """Compact texture stores current/previous uint32 in consecutive RGBA16 channels."""
    current = array("I")
    previous = array("I")
    with (directory / "position64.bin").open("rb") as f:
        current.fromfile(f, n)
    with (directory / "previous64.bin").open("rb") as f:
        previous.fromfile(f, n)
    capacity = math.ceil((n + 1) / 2048) * 2048
    if sys.byteorder == "big":
        current.byteswap()
        previous.byteswap()
    packed = array("I", [0]) * (capacity * 2)
    packed[:2*n:2] = current
    packed[1:2*n:2] = previous
    packed[-2] = 64
    if sys.byteorder == "big":
        packed.byteswap()
    return hashlib.sha256(packed).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--godot", required=True, type=Path)
    parser.add_argument("--fixture", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--reference", type=Path, help="Independent GPU outputs position64.bin and previous64.bin")
    parser.add_argument("--smoke", action="store_true", help="Run each mode once")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("Choose a new output directory so that measured runs are preserved.")
    args.output.mkdir(parents=True)
    project = Path(__file__).resolve().parent
    modes = ["resident", "bounce"] if args.smoke else ["resident", "bounce", "bounce", "resident"]
    rows = []
    previous = None
    reference = None
    for i, mode in enumerate(modes, 1):
        out = args.output / f"{i}-{mode}"
        out.mkdir()
        cmd = [str(args.godot.resolve()), "--rendering-driver", "vulkan", "--path", str(project),
               "--script", "res://bench.gd", "--", str(args.fixture.resolve()), str(out.resolve()), mode]
        with (out / "godot.log").open("w", encoding="utf-8") as log:
            result = subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=90)
        log = (out / "godot.log").read_text(encoding="utf-8", errors="replace")
        if result.returncode or re.search(r"(?m)^(?:SCRIPT |SHADER )?ERROR:", log):
            raise SystemExit(f"Godot failed in {out}:\n{log[-2000:]}")
        result = json.loads((out / "timing.json").read_text(encoding="utf-8"))
        if args.reference and reference is None:
            reference = reference_hash(args.reference, result["sand"])
        if reference and result["verification"]["packed_sha256"] != reference:
            raise SystemExit("Final GPU texture differs from independent local-device positions.")
        if result["sand"] > 1000 and result["foreground_samples_every_four_pixels"] < 100:
            raise SystemExit("The final rendered viewport has insufficient sand coverage.")
        check = [result[k] for k in ("contact_shader_sha256", "sand", "verification", "screen_sha256",
                                     "rendered_frame_stamps","foreground_samples_every_four_pixels")]
        if previous and check != previous:
            raise SystemExit("Computed endpoints, active contacts, or rendered pixels differ between runs.")
        previous = check
        metrics = {}
        counts = {}
        for name in result["frames"][0]:
            if name == "tick":
                continue
            values = [entry[name] for entry in result["frames"] if entry[name] is not None]
            if name in ("gpu_contact_and_pack_ms", "viewport_gpu_ms"):
                values = [x for x in values if x > 0]
                if len(values) < 28 and (name == "viewport_gpu_ms" or mode == "resident"):
                    raise SystemExit(f"Insufficient GPU timestamps for {name}")
            counts[name] = len(values)
            metrics[name] = [percentile(values, .5), percentile(values, .95)] if values else None
        rows.append({"mode": mode, "metrics_p50_p95_ms": metrics, "valid_samples": counts,
                     "host_read_bytes_per_tick": result["host_read_bytes_per_tick"],
                     "host_upload_bytes_per_tick": result["host_upload_bytes_per_tick"]})
        print(i, mode, metrics, flush=True)
    summary = {"runs": rows, "contact_shader_sha256": previous[0], "sand": previous[1],
               "verification": previous[2], "screen_sha256": previous[3],
               "tick_stamps": previous[4], "foreground_samples_every_four_pixels": previous[5],
               "independent_packed_sha256": reference}
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
