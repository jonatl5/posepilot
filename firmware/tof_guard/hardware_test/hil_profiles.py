"""Run recorded or generated time/range inputs on the USB-only guard_hil sketch."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import random
import time

FIELDS = ("elapsed_ms", "samples", "fits", "range_trips", "other_trips",
          "first_ms", "first_mm", "requests", "max_late_ms")


def load_profile(path):
    with path.open(encoding="utf-8", newline="") as source:
        samples = [(int(r["t_ms"]), int(r["mm"])) for r in csv.DictReader(source)]
    if not 3 <= len(samples) <= 4096 or samples[0][0] != 0 or not 1000 <= samples[-1][0] <= 120000:
        raise ValueError("need 3-4096 samples from time zero over 1-120 s")
    if any(not 0 <= mm <= 8192 for _, mm in samples):
        raise ValueError("invalid range")
    if any(not 2 <= b[0]-a[0] <= 250 for a, b in zip(samples, samples[1:])):
        raise ValueError("input times must increase in 2-250 ms steps")
    return samples


def expect(port, expected):
    reply = port.readline().decode("ascii").strip()
    if reply != expected:
        raise RuntimeError(f"expected {expected!r}, got {reply!r}")


def upload(port, samples):
    port.write(b"hello\n")
    expect(port, "guard-hil-1")
    port.write(f"load {len(samples)}\n".encode())
    expect(port, "ready")
    for at, mm in samples:
        port.write(f"{at} {mm}\n".encode())
    expect(port, "loaded")


def run(port, samples, onset):
    port.write(f"run {onset}\n".encode())
    fields = port.readline().decode("ascii").split()
    if len(fields) != 1+len(FIELDS) or fields[0] != "result":
        raise RuntimeError(f"bad HIL reply: {fields}")
    row = dict(zip(FIELDS, map(int, fields[1:])))
    if (row["samples"] != len(samples) or row["elapsed_ms"] < samples[-1][0]
            or min(row.values()) < 0 or row["first_ms"] > row["elapsed_ms"]):
        raise RuntimeError("inconsistent HIL result")
    return dict(onset_ms=onset, **row)


def main():
    import serial
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True)
    p.add_argument("--profile", choices=("01", "03", "04"), required=True)
    p.add_argument("--source", choices=("recorded", "generated"), required=True)
    p.add_argument("--input", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--trials", type=int, default=100, help="number per condition")
    p.add_argument("--seed", type=int, default=1)
    a = p.parse_args()
    if a.trials < 1:
        p.error("positive trial count required")
    samples = load_profile(a.input)
    digest = hashlib.sha256(a.input.read_bytes()).hexdigest()
    rng = random.Random(a.seed)
    with serial.Serial(a.port, 115200, timeout=4, write_timeout=4) as port:
        time.sleep(2)  # opening the port can reset the ESP32
        port.reset_input_buffer()
        upload(port, samples)
        port.timeout = samples[-1][0]/1000 + 5
        with a.out.open("x", encoding="utf-8") as log:
            for trial in range(1, a.trials+1):
                for onset in (-1, rng.randint(250, samples[-1][0]-500)):
                    result = run(port, samples, onset)
                    row = dict(kind="hil", profile=a.profile, source=a.source,
                               sha256=digest, trial=trial, **result)
                    print(json.dumps(row), file=log, flush=True)


if __name__ == "__main__":
    main()
