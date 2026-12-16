"""Aggregate logged board trials by speed (Table 5b) and profile (Table 5c)."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
from statistics import median

from .braking_model import estimated_clearance_m


def middle(values):
    return median(values) if values else None


def approaches(rows):
    clean = [r for r in rows if not r["other_trips"]]
    triggered = [r for r in clean if r["range_trips"]]
    ranges = [r["first_mm"]/1000 for r in triggered]
    estimates = [estimated_clearance_m(r["first_mm"], r["speed_m_s"]) for r in triggered]
    return dict(trials=len(rows), faults=len(rows)-len(clean), with_trip=len(triggered),
                trips=sum(r["range_trips"] for r in clean),
                retrip_trials=sum(r["range_trips"] > 1 for r in clean),
                median_first_m=middle(ranges), min_first_m=min(ranges, default=None),
                max_first_m=max(ranges, default=None), estimated_median_at_rest_m=middle(estimates))


def profile(rows):
    wall = [r for r in rows if r["onset_ms"] == -1]
    obstacles = [r for r in rows if r["onset_ms"] >= 0]
    # Count only first decisions within the 500 ms stimulus as obstacle detections.
    hits = [r for r in obstacles if not r["other_trips"] and r["range_trips"]
            and 0 <= r["first_ms"]-r["onset_ms"] < 500]
    return dict(wall_trials=len(wall), wall_with_trip=sum(r["range_trips"] > 0 for r in wall),
                obstacle_trials=len(obstacles), obstacle_with_trip=len(hits),
                hits_with_one_request=sum(r["requests"] == 1 for r in hits),
                early_trips=sum(r["range_trips"] > 0 and r["first_ms"] < r["onset_ms"]
                                for r in obstacles),
                faults=sum(r["other_trips"] > 0 for r in rows),
                median_decision_ms=middle([r["first_ms"]-r["onset_ms"] for r in hits]),
                median_wall_fits=middle([r["fits"] for r in wall]),
                median_wall_hz=middle([1000*(r["samples"]-1)/r["elapsed_ms"] for r in wall]),
                max_late_ms=max(r["max_late_ms"] for r in rows))


def summarize(rows):
    by_speed, by_profile, seen = defaultdict(list), defaultdict(list), set()
    for r in rows:
        if r["kind"] == "approach":
            key = ("approach", r["speed_m_s"], r["trial"])
            by_speed[r["speed_m_s"]].append(r)
        elif r["kind"] == "hil":
            key = ("hil", r["profile"], r["onset_ms"] >= 0, r["trial"])
            group = by_profile[r["profile"]]
            if group and (group[0]["sha256"], group[0]["source"]) != (r["sha256"], r["source"]):
                raise ValueError("cannot pool different inputs under one profile")
            group.append(r)
        else:
            raise ValueError("expected approach or hil records")
        if key in seen:
            raise ValueError(f"duplicate trial {key}")
        seen.add(key)
    return dict(approach_by_m_s={s: approaches(rs) for s, rs in by_speed.items()},
                hil_by_profile={p: dict(source=rs[0]["source"], sha256=rs[0]["sha256"], **profile(rs))
                                for p, rs in by_profile.items()})


def read(paths):
    for path in paths:
        with path.open(encoding="utf-8") as log:
            for line in log:
                yield json.loads(line)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+")
    print(json.dumps(summarize(read(parser.parse_args().logs)), indent=2, allow_nan=False))
