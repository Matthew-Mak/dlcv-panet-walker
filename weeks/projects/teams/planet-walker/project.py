"""Walking on other planets: at what gravity does the G1's open-loop walker fall, and which gait parameter fixes it?

Usage:
    uv run weeks/projects/teams/planet-walker/project.py
    uv run weeks/projects/teams/planet-walker/project.py --no-viewer
    uv run weeks/projects/teams/planet-walker/project.py --gaits default step_time --gravities 9.81 3.71 1.62 --seeds 0 1 2
    uv run weeks/projects/teams/planet-walker/project.py --set step_time=1.2 --gravities 3.71 --seeds 0
    uv run weeks/projects/teams/planet-walker/project.py --replay-only --replay-gait default --replay-gravity 1.62

SOC4180 term project, team planet-walker (catalogue P2, restricted to gravity).
Based on weeks/projects/templates/project_template.py; the walking loop is taken
from weeks/04-walking/walk.py.

Twin: the default gait. Every other gait changes exactly one GaitParams field;
robot, floor, gravity, seed, number of steps and the fall rule stay the same.
The extra condition "informed" keeps the default gait but lets the controller
plan with the real gravity; it is the diagnosis run, not the fix being checked.

Final run (10 seeds, default + step_time + informed, 16 gravities, about 6-7 min):
    uv run weeks/projects/teams/planet-walker/project.py --no-viewer

Baseline (week 4, re-measured 2026-12-06): Earth walks 0.989 m in 8.80 s,
Moon (1.62) falls at 5.31 s.

Note: WalkingController always builds its pendulum model with g = 9.81, so the
controller never knows the real gravity. A gait retuned for Mars therefore
carries knowledge of the gravity indirectly.

Seeds: the simulation is deterministic. Seed 0 is the unchanged course walk;
seeds > 0 add a small random offset to the joint angles of the starting pose, so
results can be reported as "falls in k of N seeds". Falls are compared by counts,
not by fall times.
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import math
import os
import pathlib
import sys
import time
from concurrent.futures import ProcessPoolExecutor

import mujoco
import numpy as np

import soc4180
from soc4180 import LIPM, GaitParams, WalkingController

HERE = pathlib.Path(__file__).resolve().parent


# Question and prediction (prediction written before the first sweep)
QUESTION = ("Below which gravity does the G1's default LIPM walker stop walking, and which "
            "single gait parameter (step time, step length or double support) restores "
            "walking on Mars (3.71 m/s^2)?")
PREDICTION_DATE = "2026-12-06"
PREDICTION = ("2.11 m/s^2 is the lowest gravity at which the default gait still "
              "walks; below it the robot falls, because the gait timing is tuned for "
              "Earth (9.81 m/s^2): with less gravity the body swings and falls more "
              "slowly than the steps are planned, and the feet press on the ground with "
              "less force, so they slip. The parameter that restores Mars is the gait "
              "period (step frequency), because a walking robot behaves like an inverted "
              "pendulum whose natural speed scales with sqrt(g/h), so slowing the steps "
              "by about sqrt(9.81/3.71) ≈ 1.6x puts the gait back in sync with Mars gravity.")

# Check rule (frozen at check-in 2, before the final runs): PASS if YOURS walks the whole
# run at CHECK_GRAVITY in every seed where the twin falls, and the twin falls in at least one seed.
CHECK_GRAVITY = 3.71  # Mars


# Gaits: "default" is the twin, each other entry changes one field.
DEFAULT = GaitParams()
GAITS = {
    "default":        DEFAULT,
    "step_time":      dataclasses.replace(DEFAULT, step_time=1.06),       # 0.65 * sqrt(9.81 / 3.71)
    "step_length":    dataclasses.replace(DEFAULT, step_length=0.08),     # default 0.14
    "double_support": dataclasses.replace(DEFAULT, double_support=0.35),  # default 0.20
    "informed":       DEFAULT,  # same gait, but the controller plans with the real gravity
}
INFORMED = {"informed"}  # gaits whose one change is the controller's gravity, not a GaitParams field
TWIN = "default"
YOURS = "step_time"
DIAGNOSIS = "informed"  # extra condition in the final run: tests why YOURS does or does not work
FINAL_SEEDS = list(range(10))

INIT_NOISE_RAD = 0.01  # std of joint-angle noise on the starting pose (seed > 0)
FALL_Z = 0.50          # pelvis height below which the robot counts as fallen
HOLD_S = 2.0           # time to stay standing after the last step
FRICTION = 1.0         # floor friction. Note: the foot spheres have contact priority 1 and
                       # friction 0.6, so MuJoCo uses THEIR friction for foot-floor contacts and
                       # this value only matters for other body parts. Use --foot-friction instead.

PLANETS = {  # surface gravity in m/s^2
    "Earth": 9.81, "Venus": 8.87, "Mars": 3.71, "Mercury": 3.70, "Moon": 1.62,
    "Titan": 1.35, "Europa": 1.31, "Pluto": 0.62, "Ceres": 0.28,
}
DEFAULT_GRAVITIES = [9.81, 9.0, 8.0, 7.0, 6.0, 5.0, 4.5, 4.0, 3.71, 3.5, 3.0, 2.5, 2.0,
                     1.62, 1.35, 0.62]


def changed_fields(a: GaitParams, b: GaitParams) -> list[str]:
    return [f.name for f in dataclasses.fields(GaitParams) if getattr(a, f.name) != getattr(b, f.name)]


for _name, _gait in GAITS.items():
    if _name in INFORMED:
        if changed_fields(_gait, GAITS[TWIN]):
            raise SystemExit(f"gait {_name!r} already changes the planner gravity; its GaitParams must equal the twin's")
    elif _name != TWIN and len(changed_fields(_gait, GAITS[TWIN])) != 1:
        raise SystemExit(f"gait {_name!r} differs from the twin in {changed_fields(_gait, GAITS[TWIN])}: "
                         "it must change exactly one field")


def body_name(g: float) -> str:
    return next((n for n, v in PLANETS.items() if abs(v - g) < 1e-9), "")


def run_once(gait: str, gravity: float, seed: int, *, params: GaitParams | None = None,
             friction: float = FRICTION, foot_friction: float | None = None, record: bool = False):
    """Walk the planned steps at the given gravity, then hold the last pose for HOLD_S seconds."""
    params = params or GAITS[gait]
    model = soc4180.load_g1()
    model.opt.gravity[:] = [0.0, 0.0, -gravity]   # world gravity only; the controller still assumes 9.81
    model.geom_friction[0, 0] = friction          # geom 0 is the floor
    foot_geoms = np.nonzero(model.geom_priority > 0)[0]   # the 8 foot spheres (4 per foot)
    if foot_friction is not None:
        model.geom_friction[foot_geoms, 0] = foot_friction
    controller = WalkingController(model, params)
    plan_g = gravity if gait in INFORMED else 9.81
    if gait in INFORMED:  # replace the controller's pendulum with one that uses the real gravity
        controller.lipm = LIPM(params.com_height, gravity=gravity)
        controller._segments = controller._build_segments()
    data = controller.initial_data()
    if seed > 0:
        rng = np.random.default_rng(seed)
        data.qpos[7:] += rng.normal(0.0, INIT_NOISE_RAD, model.nq - 7)
        mujoco.mj_forward(model, data)

    frames, fell_at, min_z, n, walk_x = [], None, float(data.qpos[2]), 0, None
    t_end = controller.total_time + HOLD_S
    while data.time < t_end - 1e-9:
        data.ctrl[:] = controller.control(data.time)
        mujoco.mj_step(model, data)
        n += 1
        min_z = min(min_z, float(data.qpos[2]))
        if walk_x is None and data.time >= controller.total_time - 1e-9:
            walk_x = float(data.qpos[0])          # distance at the end of the last step
        if record and n % 10 == 0:
            frames.append(data.qpos.copy())
        if fell_at is None and data.qpos[2] < FALL_Z:
            fell_at = data.time
        if fell_at is not None and data.time > fell_at + 1.0:
            break

    row = {
        "gait": gait, "body": body_name(gravity), "gravity": gravity, "seed": seed,
        "walked": int(fell_at is None), "fell": int(fell_at is not None),
        "fall_time_s": round(fell_at, 2) if fell_at is not None else "",
        "walk_time_s": round(controller.total_time, 2), "end_time_s": round(float(data.time), 2),
        "distance_m": round(walk_x, 3) if walk_x is not None else "",
        "x_end_m": round(float(data.qpos[0]), 3),
        "pelvis_z_end_m": round(float(data.qpos[2]), 3), "pelvis_z_min_m": round(min_z, 3),
        "step_time": params.step_time, "step_length": params.step_length,
        "double_support": params.double_support, "plan_gravity": plan_g, "friction": friction,
        "foot_friction": round(float(model.geom_friction[foot_geoms[0], 0]), 3),
    }
    return (row, frames, model, data) if record else row


def _run_job(job):
    gait, g, seed, params, friction, foot_friction = job
    return run_once(gait, g, seed, params=params, friction=friction, foot_friction=foot_friction)


def lowest_walking_gravity(rows, gait, seed):
    """Lowest gravity in the sweep where this gait walks, and also walks at every higher gravity."""
    rs = sorted((r for r in rows if r["gait"] == gait and r["seed"] == seed), key=lambda r: -r["gravity"])
    lowest = None
    for r in rs:
        if not r["walked"]:
            break
        lowest = r["gravity"]
    return lowest


def apply_overrides(pairs):
    """Handle --set FIELD=VALUE: adds a gait "custom" and uses it as YOURS."""
    if not pairs:
        return
    kw = {}
    for p in pairs:
        k, v = p.split("=")
        kw[k] = type(getattr(DEFAULT, k))(v)
    gait = dataclasses.replace(GAITS[TWIN], **kw)
    if len(changed_fields(gait, GAITS[TWIN])) != 1:
        raise SystemExit("--set must change exactly one field of the twin")
    GAITS["custom"] = gait
    globals()["YOURS"] = "custom"


def replay(gait, gravity, seed, friction, foot_friction=None):
    row, frames, model, data = run_once(gait, gravity, seed, friction=friction,
                                        foot_friction=foot_friction, record=True)
    print(f"\nreplaying {gait} at g = {gravity:g} ({body_name(gravity) or 'custom'}), seed {seed}: "
          f"{'walked' if row['walked'] else 'FELL'}, ends at x = {row['x_end_m']:+.3f} m (close the window to stop)")
    deadline = time.time() + float(os.environ.get("SOC4180_AUTOCLOSE") or 1e12)
    with soc4180.launch_viewer(model, data, passive=True) as viewer:
        while viewer.is_running() and time.time() < deadline:
            for q in frames:
                if not viewer.is_running() or time.time() > deadline:
                    break
                data.qpos[:] = q
                mujoco.mj_forward(model, data)
                viewer.sync()
                time.sleep(0.02)
            time.sleep(0.5)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--gaits", nargs="+", default=None, help=f"default: {TWIN}, YOURS and {DIAGNOSIS}")
    ap.add_argument("--gravities", type=float, nargs="+", default=DEFAULT_GRAVITIES)
    ap.add_argument("--seeds", type=int, nargs="+", default=FINAL_SEEDS)
    ap.add_argument("--friction", type=float, default=FRICTION, help="floor friction (does not reach the feet)")
    ap.add_argument("--foot-friction", type=float, default=None, help="friction of the foot spheres (model: 0.6)")
    ap.add_argument("--set", nargs="+", metavar="FIELD=VALUE", help="try a one-field change of the twin")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--out", default=str(HERE / "results.csv"))
    ap.add_argument("--no-viewer", action="store_true")
    ap.add_argument("--replay-only", action="store_true", help="skip the sweep, just replay")
    ap.add_argument("--replay-gait", default=None, help="default: YOURS")
    ap.add_argument("--replay-gravity", type=float, default=CHECK_GRAVITY)
    ap.add_argument("--replay-seed", type=int, default=0)
    args = ap.parse_args(argv)
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")  # Windows consoles default to a legacy codepage
    apply_overrides(args.set)

    if args.replay_only:
        replay(args.replay_gait or YOURS, args.replay_gravity, args.replay_seed, args.friction, args.foot_friction)
        return 0

    gaits = args.gaits or list(dict.fromkeys([TWIN, YOURS, DIAGNOSIS]))  # dedupe if --set made YOURS custom
    for g in gaits:
        if g not in GAITS:
            raise SystemExit(f"unknown gait {g!r}; choose from {list(GAITS)}")
    gravities = sorted(set(args.gravities), reverse=True)

    print(f"QUESTION   {QUESTION}\nPREDICTION {PREDICTION}  (dated {PREDICTION_DATE or 'NOT DATED'})")
    if not PREDICTION_DATE or "<" in PREDICTION:
        print("WARNING    the prediction is not written and dated yet: this sweep is exploration only.")
    for n in gaits:
        diff = ", ".join(f"{k}={getattr(GAITS[n], k)}" for k in changed_fields(GAITS[n], GAITS[TWIN]))
        what = ("the twin (course default)" if n == TWIN else
                "twin, but the controller plans with the real gravity" if n in INFORMED else "twin with " + diff)
        print(f"GAIT       {n:>15}: {what}")
    print()

    jobs = [(n, g, s, GAITS[n], args.friction, args.foot_friction) for n in gaits for g in gravities for s in args.seeds]
    t0 = time.time()
    if args.jobs > 1 and len(jobs) > 1:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            rows = list(pool.map(_run_job, jobs))
    else:
        rows = [_run_job(j) for j in jobs]

    out = pathlib.Path(args.out)
    with out.open("w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f"{len(rows)} runs ({len(gaits)} gaits x {len(gravities)} gravities x {len(args.seeds)} seeds) "
          f"in {time.time() - t0:.0f} s -> {out}\n")

    # seeds that walked the whole run, per gait and gravity
    N = len(args.seeds)
    print(f"{'g (m/s^2)':>10} {'body':>8}  " + "  ".join(f"{n:>15}" for n in gaits) + f"   (seeds walked of {N})")
    for g in gravities:
        cells = []
        for n in gaits:
            k = sum(r["walked"] for r in rows if r["gait"] == n and r["gravity"] == g)
            cells.append(f"{f'{k}/{N}' + ('' if k == N else ' FELL' if k == 0 else ' mixed'):>15}")
        print(f"{g:>10g} {body_name(g):>8}  " + "  ".join(cells))

    print("\nlowest swept gravity that walks (and every gravity above it), per seed:")
    for n in gaits:
        print(f"  {n:>15}: " + "  ".join(f"s{s}={lowest_walking_gravity(rows, n, s)}" for s in args.seeds))

    if TWIN in gaits and YOURS in gaits and CHECK_GRAVITY in gravities:
        at = {(r["gait"], r["seed"]): r for r in rows if r["gravity"] == CHECK_GRAVITY}
        twin_fell = [s for s in args.seeds if at[(TWIN, s)]["fell"]]
        restored = [s for s in twin_fell if at[(YOURS, s)]["walked"]]
        ok = bool(twin_fell) and len(restored) == len(twin_fell)
        print(f"\nat g = {CHECK_GRAVITY:g}: twin fell in seeds {twin_fell}; {YOURS} walked in {len(restored)} of them")
        print(f"CHECK {'PASS' if ok else 'FAIL'}  (rule: {YOURS} walks the full run at g = {CHECK_GRAVITY:g} "
              f"in every seed where {TWIN} falls, and {TWIN} falls in at least one)")
    else:
        print(f"\nCHECK not evaluated: needs gaits {TWIN} and {YOURS} and gravity {CHECK_GRAVITY:g} in the sweep")

    if args.no_viewer or soc4180.is_colab():
        return 0
    replay(args.replay_gait or YOURS, args.replay_gravity, args.replay_seed, args.friction, args.foot_friction)
    return 0


if __name__ == "__main__":
    sys.exit(main())
