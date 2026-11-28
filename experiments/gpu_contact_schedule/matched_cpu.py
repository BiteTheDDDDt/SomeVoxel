"""Run the matched host operator on the exact GPU input; compare its outputs against that GPU run."""
import argparse
import json
from pathlib import Path
import subprocess
import numpy as np

p = argparse.ArgumentParser()
p.add_argument("executable",type=Path)
p.add_argument("fixture",type=Path)
p.add_argument("output",type=Path)
p.add_argument("gpu",type=Path)
p.add_argument("--threads",type=int,default=8)
p.add_argument("--steps",type=int,choices=[1,8,24,40],default=8)
a = p.parse_args()
m = json.loads((a.fixture/"fixture.json").read_text())
params = [m["sand"],a.steps,*m["size"],*m["origin"]]
for row in m["fields"][:a.steps]:
    params.extend(row)
subprocess.run([str(a.executable.resolve()),str(a.fixture),str(a.output),str(a.threads)],
               input=" ".join(map(str,params)),text=True,check=True)
result = {"threads":a.threads,"steps_ms":np.atleast_1d(np.loadtxt(a.output/"ticks-ms.txt")).tolist(),"checks":{}}
gpu_stats = json.loads((a.gpu/"timing.json").read_text())["checkpoints"]
cpu_stats = {int(row[0]):row[1:].tolist() for row in np.loadtxt(a.output/"events.txt",dtype=np.int64,ndmin=2)}
for t in sorted({25,24+a.steps}):
    pos = [np.fromfile(d/f"position{t}.bin","<i4") for d in (a.output,a.gpu)]
    prev = [np.fromfile(d/f"previous{t}.bin","<i4") for d in (a.output,a.gpu)]
    vel = [np.fromfile(d/f"velocity{t}.bin","<f4") for d in (a.output,a.gpu)]
    result["checks"][t] = {"different_id_positions":int(np.count_nonzero(pos[0]!=pos[1])),
                            "different_previous_positions":int(np.count_nonzero(prev[0]!=prev[1])),
                            "cpu_counts":cpu_stats[t],"gpu_counts":gpu_stats[str(t)]["cumulative_counts"][:5],
                            "max_velocity_component_error_m_s":float(np.max(np.abs(vel[0]-vel[1])))}
(a.output/"matched.json").write_text(json.dumps(result,indent=2))
print(json.dumps(result))
