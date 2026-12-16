"""Count sensor completions on the ESP32 clock, independent of laptop poll rate."""
import argparse
from contextlib import contextmanager
from dataclasses import asdict
import json
import math
from pathlib import Path
import time

from objectpilot.ground_link import GroundLink
from objectpilot.onboard_guard import GuardSession


@contextmanager
def controller(host):
    link = GroundLink(host)
    try:
        link.connect(range_mode="none", video=False)
        session = GuardSession(link)
        if session.firmware() != "version objectpilot-guard-2":
            raise RuntimeError("requires objectpilot-guard-2")
        yield session
    finally:
        link.close()


def interval(start, end):
    elapsed = (end.now_ms-start.now_ms) % 2**32
    readings = (end.sequence-start.sequence) % 2**32
    if not 0 < elapsed < 2**31 or readings >= 2**31 or start.armed_ms != end.armed_ms:
        raise ValueError("clock or sample counter reset, re-arm or empty interval")
    return dict(elapsed_ms=elapsed, samples=readings, hz=1000*readings/elapsed)


def measure(session, seconds):
    if not math.isfinite(seconds) or not 0 < seconds <= 600:
        raise ValueError("duration must be positive and at most 600 s")
    debug = session.debug()
    start = session.trip()
    time.sleep(seconds)
    end = session.trip()
    return dict(kind="sensor", start=asdict(start), end=asdict(end), debug_start=debug,
                debug_end=session.debug(), **interval(start, end))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.10.1")
    parser.add_argument("--seconds", type=float, default=2.)
    parser.add_argument("--out", type=Path, required=True)
    a = parser.parse_args()
    with controller(a.host) as session:
        result = measure(session, a.seconds)
    with a.out.open("x", encoding="utf-8") as log:
        print(json.dumps(result), file=log)
    print(result)


if __name__ == "__main__":
    main()
