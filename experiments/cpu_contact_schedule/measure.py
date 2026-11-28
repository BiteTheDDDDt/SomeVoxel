"""Run an alternating in-process scaling sweep on each immutable trace."""
import argparse
from pathlib import Path
import subprocess
import sys

parser = argparse.ArgumentParser()
parser.add_argument("--exe", type=Path, required=True)
parser.add_argument("--traces", type=Path, required=True)
parser.add_argument("--samples", type=int, default=7)
parser.add_argument("--ticks", type=int, nargs="+", default=[40, 49, 12, 64, 4])
parser.add_argument("--output", type=Path, required=True)
args = parser.parse_args()
cases = [str(args.traces / f"map{m}-tick{t}.bin") for t in args.ticks for m in (1, 2)]
cases += ["chain:250000", "independent:250000"]
with args.output.open("w", encoding="utf-8") as out:
    for name in cases:
        print("starting", name, file=sys.stderr, flush=True)
        child = subprocess.run([str(args.exe.resolve()), name, str(args.samples), "1", "4", "8", "16"],
                               capture_output=True, text=True)
        out.write(child.stdout)
        out.flush()
        if child.returncode:
            sys.stderr.write(child.stderr)
            raise SystemExit(child.returncode)
