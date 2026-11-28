"""Compare tiny synchronous/asynchronous GPU query replies against same-tick full occupancy."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess

from run import percentile


def inspect(result):
    frames = sorted(result["frames"], key=lambda frame: frame["tick"])
    if [f["tick"] for f in frames] != list(range(25, 65)):
        raise ValueError("Missing or duplicate tick replies")
    outcomes = {q[0]: [] for q in result["queries"]}
    digest = hashlib.sha256()
    for frame in frames:
        answers = frame["answers"]
        if len(answers) != len(outcomes) * 4:
            raise ValueError("Incorrect result payload size")
        digest.update(struct.pack(f"<{len(answers)}i", *answers))
        for index, name in enumerate(outcomes):
            seq, tick, raw, cell = answers[4*index:4*index+4]
            if seq != index or tick != frame["tick"]:
                raise ValueError(f"Stale or misrouted output for {name} at tick {tick}")
            outcomes[name].append((raw,cell))

    def raws(name):
        return [v for v, _ in outcomes[name]]

    outside = -2147483647
    for name in ("outside_low","outside_high","ray_exit","stand_crosses_crop"):
        if set(raws(name)) != {outside}: raise ValueError(f"{name} missed the crop boundary")
    for name in ("short_clear_ray","air","stand_clear"):
        if set(raws(name)) != {0}: raise ValueError(f"{name} should stay clear")
    if (set(raws("stone")) != {-1} or set(raws("bedrock")) != {-6}
            or not all(v == -1 for v in raws("stand_in_floor"))
            or not all(v > 0 for v in raws("stand_in_pile"))):
        raise ValueError("Unexpected material/placement result")
    if 0 not in raws("stand_transition") or max(raws("stand_transition")) <= 0:
        raise ValueError("Real sand did not enter the fixed character footprint")
    if 0 not in raws("moving_a") or max(raws("moving_a")) <= 0:
        raise ValueError("Real sand did not leave the point probe")
    if len(set(outcomes["oblique_cast"])) < 2 or min(raws("oblique_cast")) <= 0:
        raise ValueError("The changing diagonal ray did not hit different sand cells")

    measured = [f for f in frames if f["tick"] >= 33]
    summary = {}
    for key, scale in (("frontend_ms",1),("available_ms",1),("read_to_available_ms",1),
                       ("frame_age",1),("read_call_us",.001),("full_read_us",.001),
                       ("cpu_lookup_us",.001),("encode_us",.001)):
        if key in measured[0]:
            values = [f[key]*scale for f in measured]
            summary[key.replace("_us","_ms")] = [percentile(values,.5),percentile(values,.95)]
    summary["frame_interval_ms"] = [percentile(result["frame_intervals_ms"],q) for q in (.5,.95)]
    coverage = {key: {"first":v[0], "last":v[-1], "distinct_answers":len(set(v)),
                      "first_blocked_tick": next((25+i for i,(raw,_) in enumerate(v) if raw>0),None)}
                for key,v in outcomes.items()}
    return digest.hexdigest(), summary, coverage


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--godot",type=Path,required=True)
    parser.add_argument("--fixture",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    parser.add_argument("--single",action="store_true",help="Run each mode once")
    parser.add_argument("--fps", type=int, default=0, help="Optional front-end frame cap; default uncapped")
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    project=Path(__file__).resolve().parent
    modes=["full","async","sync"] if args.single else ["full","async","sync","sync","async","full"]
    reference=None
    rows=[]
    for i,mode in enumerate(modes,1):
        path=args.output/f"{i}-{mode}"
        path.mkdir()
        pacing = ["--max-fps",str(args.fps)] if args.fps else []
        with (path/"godot.log").open("w",encoding="utf8") as out:
            code=subprocess.run([str(args.godot.resolve()),"--rendering-driver","vulkan",*pacing,"--path",str(project),
                                 "--script","res://queries.gd","--",str(args.fixture.resolve()),str(path.resolve()),mode],
                                stdout=out,stderr=subprocess.STDOUT,timeout=90).returncode
        log=(path/"godot.log").read_text(encoding="utf8",errors="replace")
        if code or re.search(r"(?m)^(?:SCRIPT |SHADER )?ERROR:",log):
            raise SystemExit(f"Godot failure at {path}:\n{log[-2000:]}")
        r=json.loads((path/"queries.json").read_text())
        digest,metrics,coverage=inspect(r)
        if reference is None:
            reference=digest
        elif reference!=digest:
            raise SystemExit(f"Query results differ from the full-grid independent CPU evaluator: {path}")
        rows.append({"mode":mode,"peak_outstanding":r["peak_outstanding"],"p50_p95":metrics})
        print(i,mode,metrics,flush=True)
    summary={"max_fps":args.fps,"query_count":len(r["queries"]),"validated_batches":40,"frames_measured":32,"input_bytes":r["input_bytes"],
             "reply_bytes":r["reply_bytes"],"grid_bytes":r["grid_bytes"],"answers_sha256":reference,
             "contact_shader_sha256":r["contact_shader_sha256"],"coverage":coverage,"runs":rows}
    (args.output/"summary.json").write_text(json.dumps(summary,indent=2)+"\n",encoding="utf8")


if __name__ == "__main__":
    main()
