"""Motor-off approach trials. Supply the independently measured target speed."""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import time

from .range_throughput import controller, interval


def record(session, speed_m_s, seconds, trial):
    if not 0 < speed_m_s <= 1.5 or not 0 < seconds <= 60:
        raise ValueError("invalid approach speed or duration")
    status, _ = session.poll()
    if status is None or status.state != "disarmed":
        raise RuntimeError("requires a disarmed controller")
    if status.range_m is None or status.age_ms > 250:
        raise RuntimeError("no fresh initial range")
    before = session.trip()
    try:
        session.arm()
        start = session.trip()
        if (start.armed_ms-before.now_ms) % 2**32 > (start.now_ms-before.now_ms) % 2**32:
            raise RuntimeError("no new arm timestamp")
        print("Start the approach", flush=True)
        time.sleep(seconds)
    finally:
        session.disarm()
    # A disarm freezes the trial, including any retrips. No 10 Hz polling latency.
    end = session.trip()
    interval(start, end)
    if (end.sequence-before.sequence) % 2**32 >= 2**31 or end.sequence == before.sequence:
        raise RuntimeError("missing samples or counter reset")
    return dict(kind="approach", trial=trial, speed_m_s=speed_m_s, initial_m=status.range_m,
                **asdict(end))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.10.1")
    parser.add_argument("--motors-off", action="store_true", required=True,
                        help="confirm the aircraft is stationary with motors off")
    parser.add_argument("--speed", type=float, required=True, help="measured m/s")
    parser.add_argument("--seconds", type=float, required=True, help="full observation window")
    parser.add_argument("--trials", type=int, default=1)
    parser.add_argument("--out", type=Path, required=True)
    a = parser.parse_args()
    if a.trials < 1:
        parser.error("positive trial count required")
    with controller(a.host) as session, a.out.open("x", encoding="utf-8") as log:
        for trial in range(1, a.trials+1):
            input(f"Trial {trial}: reset target to 1.20 m and press Enter to arm. ")
            result = record(session, a.speed, a.seconds, trial)
            print(json.dumps(result), file=log, flush=True)
            print(result)


if __name__ == "__main__":
    main()
