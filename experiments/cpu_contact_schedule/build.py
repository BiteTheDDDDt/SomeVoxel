"""Build two standalone binaries. The production checkout is only read."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

here = Path(__file__).resolve().parent
repo = here.parent.parent
parser = argparse.ArgumentParser()
parser.add_argument("--cxx", default=os.environ.get("CXX", "c++"))
parser.add_argument("--build", type=Path, default=repo / "build" / "cpu-contact-schedule")
args = parser.parse_args()
build = args.build.resolve()
build.mkdir(parents=True, exist_ok=True)
# Only the temporary header is instrumented. Require one unambiguous match
# for each hook when the production routine changes.
shutil.copytree(repo / "core", build / "instrumented/core", dirs_exist_ok=True)
header = build / "instrumented/core/world.hpp"
source = header.read_text(encoding="utf-8")
def replace_once(old, new):
    global source
    if source.count(old) != 1:
        raise SystemExit(f"Production hook changed: {old}")
    source = source.replace(old, new)
replace_once('#include "types.hpp"', '#include "types.hpp"\n#include "trace.hpp"')
start = """        const float relative_speed = (grain.velocity[axis] - other.velocity[axis]) * direction;
        if (relative_speed > 0.f) {"""
replace_once(start, """        const float before_left = grain.velocity[axis], before_right = other.velocity[axis];
        const float relative_speed = (before_left - before_right) * direction;
        if (relative_speed > 0.f) {""")
anchor = """            settled_sand_chunks[chunk] = false;
        }
    }

    void resolve_granular_contact"""
replace_once(anchor, """            settled_sand_chunks[chunk] = false;
        }
        if (contact_schedule::recording)
            contact_schedule::emit(voxels[grain.position].occupant, voxels[obstacle].occupant, obstacle, axis, direction,
                before_left, before_right, grain.velocity[axis], other.velocity[axis], relative_speed,
                particle_mass(Sand, 1), minimum_sand_compaction_speed);
    }

    void resolve_granular_contact""")
header.write_text(source, encoding="utf-8")
flags = ["-std=c++17", "-O3", "-DNDEBUG", "-pthread"]
if os.name == "nt":
    flags += ["-static"]
suffix = ".exe" if os.name == "nt" else ""
def build_target(name, params):
    subprocess.run([args.cxx, *flags, *map(str, params), "-o", str(build / (name + suffix))], check=True)
build_target("schedule", ["-I", repo, here / "schedule.cpp"])
build_target("capture", ["-I", build / "instrumented", "-I", here, "-I", repo,
    "-DSOMEVOXEL_REFINEMENT=18", "-DSOMEVOXEL_EXPERIMENTAL_SIMULATION_HZ=120",
    "-DSOMEVOXEL_EXPERIMENTAL_WATER_HZ=60", "-DSOMEVOXEL_EXPERIMENTAL_WATER_SWEEP_PHASE",
    "-DSOMEVOXEL_PARALLEL_WATER_WORKERS=8", "-DSOMEVOXEL_PARALLEL_RENDER_WORKERS=4",
    here / "capture.cpp", build / "instrumented/core/world.cpp"])
