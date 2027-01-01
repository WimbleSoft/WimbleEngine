"""Compares the speed of two builds of wimble_bench on the scenes of the physics comparison, taking turns.

  python bench/rivals/compare.py build/steps/old.exe build/release/wimble_bench.exe --threads 7,14

Prints each build's mean step time, the change and whether the recorded positions are the same bytes. Negative is
faster. Other programs can only make a step longer, so the lower quartile of the turns is compared. Before every turn it
waits until the computer is quiet, for at most 20 seconds per scene; "busy" marks a row that was measured anyway.
"""
import argparse
import ctypes
import hashlib
import os
import statistics
import struct
import time

import sweep

MAX_LOAD = 0.20
RECORD = os.path.join(sweep.RUNS, "last.record")


def processor_times():
    idle, kernel, user = (ctypes.c_ulonglong() for _ in range(3))
    ctypes.windll.kernel32.GetSystemTimes(ctypes.byref(idle), ctypes.byref(kernel), ctypes.byref(user))
    return idle.value, kernel.value + user.value # the kernel time includes the idle time


def is_quiet():
    idle, total = processor_times()
    time.sleep(0.5)
    idle_after, total_after = processor_times()
    return idle_after - idle >= (1 - MAX_LOAD) * (total_after - total)


def hash_poses():
    """The record without its header and step times: RecordHeader in samples/physics/scene_format.h."""
    with open(RECORD, "rb") as file:
        data = file.read()
    step_count = struct.unpack_from("<I", data, 100)[0]
    return hashlib.sha256(data[120 + 8 * step_count:]).digest()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("old")
    parser.add_argument("new")
    parser.add_argument("--turns", type=int, default=10)
    parser.add_argument("--threads", default="7,14")
    parser.add_argument("--scenes", default="S1,S2,S3,S4")
    parser.add_argument("--settings", default="--substeps 4")
    options = parser.parse_args()
    builds = [os.path.abspath(options.old), os.path.abspath(options.new)]
    for threads in map(int, options.threads.split(",")):
        for scene in options.scenes.split(","):
            times = ([], [])
            rows = [None, None]
            records = [None, None]
            deadline = time.monotonic() + 20
            busy = 0
            for turn in range(options.turns):
                while not (quiet := is_quiet()) and time.monotonic() < deadline:
                    time.sleep(1)
                busy += not quiet
                # Who goes first alternates, so that warming up favors neither.
                for side in ((0, 1) if turn % 2 == 0 else (1, 0)):
                    row = sweep.run(builds[side], options.settings, scene, threads)
                    if "error" in row:
                        raise SystemExit(f"{builds[side]} {scene}: {row['error']}")
                    times[side].append(row["mean_ms"])
                    rows[side] = row
                    records[side] = hash_poses()
            old, new = (statistics.quantiles(side, n=4, method="inclusive")[0] for side in times)
            same = records[0] == records[1]
            print(f"{scene} {threads:2}  {old:.3f} -> {new:.3f} ms  {100 * (new / old - 1):+5.1f}%  "
                  f"{'same bits' if same else 'new: ' + sweep.describe(rows[1])}"
                  f"{f'  busy in {busy} turns' if busy else ''}", flush=True)


if __name__ == "__main__":
    main()
