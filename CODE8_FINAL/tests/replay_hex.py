"""Host only. python CODE8_FINAL/tests/replay_hex.py [data/hex] [--app path/to/App]
Replay optical decisions one edge at a time. Trace frames have no encoder field.
Interpolate inside each step using its two MM anchors and live EL/ER samples.
Do not infer unrecorded sensor frames or use this as a closed-loop simulation.
"""
from pathlib import Path
import argparse
import re
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
EDGES = ("HEX_UP_R1", "HEX_UP_R2", "HEX_DN_R1", "HEX_DN_R2", "FINAL_SPRINT")


def slices(path):
    text = path.read_text(encoding="utf-8-sig", errors="replace")
    if ">> LINE [HEX_UP_R1]" not in text:
        return
    track, plan = re.search(r"GO PWM=.*? TRACK=([AB])\w* GRID=PLAN(\d)", text).groups()
    label = track + re.search(r"trial(\d+)", path.name)[1]
    events = re.findall(r"^>> (\w+).*?\[(\w+)\].*? MM=(-?\d+)", text, re.M)
    trace, live = [], []
    for line in text.splitlines():
        if line.startswith("#T,"):
            values = line.split(",")[1:]
            if len(values) == 11 and all(v.lstrip("-").isdigit() for v in values):
                trace.append(tuple(map(int, values)))
        if line.startswith("T:"):
            d = dict(a.split(":", 1) for a in line.split() if ":" in a)
            if all(k in d for k in ("EL", "ER", "T", "NEXT", "ST")):
                mm = ((int(d["EL"]) + int(d["ER"])) // 2) * 10 // 61
                live.append((d["NEXT"], int(d["ST"].split("/")[0]), int(d["T"]), mm))
    for j, (state, name, start) in enumerate(events[:-1]):
        if state != "LINE" or name not in EDGES:
            continue
        start, end = int(start), int(events[j + 1][2])
        node = next((i for tag, i, _, _ in live if tag == name), None)
        idx = [i for i, t in enumerate(trace) if t[-1] == node and t[1] == 1]
        header = label, name, end - start
        if not idx or not idx[0] or idx[-1] + 1 >= len(trace):
            yield header, None
            continue
        # The sample that changes state already belongs to PUSH/STOP.
        frames = trace[idx[0]:idx[-1] + 2]
        t0, t1 = frames[0][0], frames[-1][0]
        anchors = [(t0, start)] + [(t, mm) for tag, i, t, mm in live
                                   if tag == name and i == node and t0 < t < t1] + [(t1, end)]
        result = [f"{int(track == 'B')} {int(plan)-1} {node} {name} {len(frames)}"]
        for k, f in enumerate(frames):
            t, mask, pos, yaw = f[0], f[2], f[3], f[6]
            a, b = next((a, b) for a, b in zip(anchors, anchors[1:]) if a[0] <= t <= b[0])
            mm = round(a[1] - start + (b[1] - a[1]) * (t - a[0]) / (b[0] - a[0]))
            rate = round((yaw - frames[k-1][6]) * 1000 / (t - frames[k-1][0])) if k else 0
            result.append(f"{t-t0+10} {mm} {mask} {pos} {yaw} {rate}")
        yield header, "\n".join(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="?", default=HERE.parents[1]/"data"/"hex")
    parser.add_argument("--app", type=Path, default=HERE.parent/"App")
    args = parser.parse_args()
    rows = [s for p in sorted(list(args.logs.glob("*_trial*.txt")) + list(args.logs.glob("*trial*.log"))) for s in slices(p)]
    if not rows:
        parser.error("No final logs containing HEX_UP_R1")
    with tempfile.TemporaryDirectory() as td:
        exe = Path(td)/"replay.exe"
        subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", args.app,
                        HERE/"hex_replay.c", args.app/"follow_core.c", args.app/"final_course.c",
                        args.app/"sensor_math.c", "-o", exe], check=True)
        buf = "\n".join(row for _, row in rows if row) + "\n"
        out = subprocess.run([exe], check=True, text=True, capture_output=True, input=buf)
        decisions = iter(out.stdout.splitlines())
        print("run step recorded_end_mm replay_state estimated_mm")
        for (run, name, mm), row in rows:
            print(run, name, mm, next(decisions) if row else "missing -")
        assert next(decisions, None) is None


if __name__ == "__main__":
    main()
