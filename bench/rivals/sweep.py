"""Runs one engine with different settings on the scenes of the physics comparison and has the judge read each record.

  python bench/rivals/sweep.py physx "--solver tgs --iterations 8; --solver pgs --iterations 8" --scenes S1,S4
  python bench/rivals/sweep.py wimble "--substeps 4" --threads 14

  python bench/rivals/sweep.py chaos "-iterations=12 -partition=1 -switches=p.Chaos.Solver.FastBodyBinding=1"

The engines: wimble (build/release), physx and box3d (build/rivals), chaos (the package of bench/unreal/run_physics.ps1)
or the path of a wimble_bench. The scene files come
from bench/unreal/run_physics.ps1 or "wimble_bench --physics-scenes build/unreal/physics". One process runs at a time,
because the times are what is measured.
"""
import argparse
import ctypes
import json
import os
import statistics
import subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
SCENES = os.path.join(ROOT, "build", "unreal", "physics")
RUNS = os.path.join(ROOT, "build", "rivals", "runs")
JUDGE = os.path.join(ROOT, "build", "release", "wimble_physics_judge.exe")
ENGINES = {"wimble": os.path.join(ROOT, "build", "release", "wimble_bench.exe"),
           "physx": os.path.join(ROOT, "build", "rivals", "physx_bench.exe"),
           "box3d": os.path.join(ROOT, "build", "rivals", "box3d_bench.exe"),
           "chaos": os.path.join(ROOT, "build", "unreal", "package", "Windows", "CrowdBench", "Binaries", "Win64",
                                 "CrowdBench-Win64-Shipping.exe")}
# The first 7 or 8 physical cores of the first L3 group, as in run_physics.ps1; with 14 and 16 both threads of each.
MASKS = {32: 0xFFFFFFFF, 1: 0x1, 7: 0x1555, 8: 0x5555, 14: 0x3FFF, 16: 0xFFFF}
# PhysX keeps the calling thread besides its workers, mostly asleep. It gets the cores' second threads, so that it does
# not push a worker aside.
PHYSX_MASKS = {**MASKS, 1: 0x3, 7: 0x3FFF, 8: 0xFFFF}

STARTS = 5 # scene_variations in samples/physics/scene_world.h


def set_mask(mask):
    """The child inherits the mask of this process."""
    kernel = ctypes.windll.kernel32
    kernel.GetCurrentProcess.restype = ctypes.c_void_p
    kernel.SetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    if not kernel.SetProcessAffinityMask(kernel.GetCurrentProcess(), mask):
        raise OSError("the affinity mask could not be set")


def run(engine, settings, scene, threads, rounds=3, paced=False):
    """The judge's row of one run, or {"error": ...}."""
    exe = ENGINES.get(engine, engine)
    os.makedirs(RUNS, exist_ok=True)
    scene_file = os.path.join(SCENES, scene + ".scene")
    record = os.path.join(RUNS, "last.record")
    result = os.path.join(RUNS, "last.json")
    args = [exe, "--scene", scene_file, "--out", record, "--threads", str(threads), *settings.split()]
    if engine == "chaos":
        args = [exe, "-bench=physics", f"-scene={scene_file}", f"-out={record}", f"-threads={threads}",
                "-velocity=2", "-projection=1", f"-rounds={rounds}", f"-pace={60 if paced else 0}", "-nullrhi",
                "-nosound", "-unattended", "-nosplash", *settings.split()]
    elif engine in ("physx", "box3d"):
        args += ["--rounds", str(rounds)]
    else:
        args.insert(1, "--physics-run") # it always makes 5 rounds
    if paced and engine != "chaos":
        args += ["--pace", "60"]
    # Unreal places its threads itself, on the same cores.
    masks = PHYSX_MASKS if engine == "physx" else MASKS
    set_mask(masks[32 if engine == "chaos" else threads])
    try:
        done = subprocess.run(args, capture_output=True, text=True, timeout=600)
    finally:
        set_mask((1 << os.cpu_count()) - 1)
    if done.returncode:
        return {"error": f"exit code {done.returncode} {(done.stderr + done.stdout).strip()[-300:]}"}
    subprocess.run([JUDGE, "--scene", scene_file, "--out", result, record], check=True, capture_output=True)
    with open(result, encoding="utf-8") as file:
        return json.load(file)["records"][0]


def describe(row):
    if "error" in row:
        return "ERROR " + row["error"]

    def number(name):
        return "-" if row[name] is None else f"{row[name]:.3g}"

    if not row["finite"]:
        return f"{row['mean_ms']:.3f} ms  not finite"
    return (f"{row['mean_ms']:.3f} ms  1%: {row['slowest_1_percent_ms']:.3f}  "
            f"overlap {number('penetration_p99_mm')}/{number('penetration_max_mm')}  drift {number('drift_max_mm')}  "
            f"gap {number('joint_gap_p99_mm')}/{number('joint_gap_max_mm')}  speed {number('median_speed_m_s')}  "
            f"fallen {row['fallen_bodies']}  {'PASSED' if row['passed'] else 'failed'}"
            + (f" {row['passed_starts']} starts" if "passed_starts" in row else ""))


# The larger the worse in all of them.
MEASURES = ("penetration_p99_mm", "penetration_max_mm", "drift_max_mm", "joint_gap_p99_mm", "joint_gap_max_mm",
            "median_speed_m_s", "fallen_bodies", "slowest_1_percent_ms")


def run_starts(engine, settings, scene, threads, rounds=3, paced=False, starts=STARTS):
    """One row for starts that differ by at most 0.1 mm: the median time and the worst of every measure."""
    rows = [run(engine, settings, scene + (f"-{i}" if i else ""), threads, rounds, paced) for i in range(starts)]
    for row in rows:
        if "error" in row:
            return row
    merged = dict(rows[0])
    for name in MEASURES:
        values = [row[name] for row in rows if row[name] is not None]
        merged[name] = max(values) if values else None
    merged["mean_ms"] = statistics.median(row["mean_ms"] for row in rows)
    merged["finite"] = all(row["finite"] for row in rows)
    merged["passed"] = all(row["passed"] for row in rows)
    merged["passed_starts"] = sum(row["passed"] for row in rows)
    return merged


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("engine")
    parser.add_argument("settings", help="arguments of the program, settings separated by ;")
    parser.add_argument("--scenes", default="S1,S2,S3,S4")
    parser.add_argument("--threads", type=int, default=7, choices=sorted(MASKS))
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--pace", action="store_true", help="60 steps a second, as in a game")
    parser.add_argument("--starts", type=int, default=1, choices=range(1, STARTS + 1),
                        help="5 judges a setting on five starts that differ by at most 0.1 mm")
    options = parser.parse_args()
    for scene in options.scenes.split(","):
        for settings in options.settings.split(";"):
            arguments = (options.engine, settings, scene, options.threads, options.rounds, options.pace)
            row = run(*arguments) if options.starts == 1 else run_starts(*arguments, options.starts)
            print(f"{scene} {options.threads:2} {settings.strip():60} {describe(row)}", flush=True)


if __name__ == "__main__":
    main()
