"""Recompute the counts in docs/debugging.md from the anonymized CSVs."""
from collections import Counter
from csv import DictReader
from pathlib import Path
from statistics import median

DATA = Path(__file__).resolve().parents[1] / "data"


def read(name):
    with (DATA / name).open(encoding="utf-8", newline="") as f:
        return list(DictReader(f))


def main():
    runs = read("runs.csv")
    print(len(runs), "runs", dict(Counter(r["stop"] for r in runs)))
    for start, end in [(1, 16), (17, 39), (40, 44)]:
        group = [r for r in runs if start <= int(r["id"]) <= end]
        found = sum(bool(r["fork_found_mm"]) for r in group)
        print(f"{start}-{end}: fork={found}/{len(group)}", dict(Counter(r["stop"] for r in group)))
    pair = [r for r in runs if r["id"] in ("39", "43")]
    keys = "lane ticket fast kp kd knl kgz base".split()
    assert len(pair) == 2 and all(pair[0][k] == pair[1][k] for k in keys)
    for r in pair:
        delta = int(r["wait_turn_mm"]) - int(r["align_start_mm"])
        assert delta == int(r["align_mm"])
        end = r["fork_found_mm"] or r["stop_mm"]
        span = int(end) - int(r["fork_search_mm"])
        print(f'#{r["id"]}: align={delta} mm, search={span} mm, {r["stop"]}')
    grid = read("grid.csv")
    first = [int(r["first_mm"]) for r in grid if r["first_mm"]]
    print(f"Grid: {len(grid)} segments, {len(first)} with candidates, "
          f"{sum(x < 260 for x in first)} first seen before 260 mm")
    for prev in ("entry", "turn", "pass"):
        values = [int(r["first_mm"]) for r in grid if r["prev"] == prev and r["first_mm"]]
        print(f"{prev}: n={len(values)}, {min(values)}..{max(values)} mm")
    assert (len(runs), len(grid), len(first)) == (44, 51, 39)
    trials = read("grid-trials.csv")
    print("Grid trials:", dict(Counter(r["stop"] for r in trials)))
    for name, column in [("grid-turns.csv", "angle_deg"), ("grid-spacing.csv", "spacing_mm")]:
        xs = [float(r[column]) for r in read(name)]
        print(f"{column}: n={len(xs)}, range={min(xs)}..{max(xs)}, median={median(xs)}")
    assert sum(int(r["segments"]) for r in trials) == len(grid)
    assert sum(int(r["early_candidates"]) for r in trials) == len(first)


if __name__ == "__main__":
    main()
