# Walking on other planets

**Team:** Axiom · 

**Members:**
- Makovetskiy Matvey, U2310152
- Kasimov Takhir, U2310135
- Ismailov Damir, U2310104
- Biynazova Malika, U2310058

**Catalogue entry:** P2 (the walker on hard ground), narrowed to gravity · 

**Date:** 2026-12-06

## 1. The question and the prediction

**Question.** Below which gravity does the G1's default LIPM walker stop walking, and which single gait parameter (step time, step length or double support) restores walking on Mars (3.71 m/s^2)?

The quantities that answer it: the lowest gravity (m/s^2) at which the default gait still walks, and the number of seeds (out of 10) in which a retuned gait walks on Mars.

**Prediction (dated 2026-12-06).** 2.11 m/s^2 is the lowest gravity at which the default gait still walks; below it the robot falls, because the gait timing is tuned for Earth (9.81 m/s^2): with less gravity the body swings and falls more slowly than the steps are planned, and the feet press on the ground with less force, so they slip. The parameter that restores Mars is the gait period (step frequency), because a walking robot behaves like an inverted pendulum whose natural speed scales with sqrt(g/h), so slowing the steps by about sqrt(9.81/3.71) ≈ 1.6x puts the gait back in sync with Mars gravity.

## 2. The setup

**Robot and world.** The Unitree G1 from the course package (`soc4180.load_g1()`) on a flat floor. The only change to the world is gravity, set with `model.opt.gravity = [0, 0, -g]`. No `MjSpec` edits, no added mass.

**Controller.** The course's analytic walker, `soc4180.WalkingController` with `GaitParams` (week 4): a footstep plan, a linear inverted pendulum (LIPM) trajectory for the pelvis, and inverse kinematics that turns pelvis and foot targets into 29 servo angles. The walk loop is taken from `weeks/04-walking/walk.py`; the experiment structure (twin, sweep, `results.csv`, `CHECK` line, replay) from `weeks/projects/templates/project_template.py`. Default gait: 12 steps of 0.14 m every 0.65 s, 20 % double support, after 1 s of standing, so the walk lasts 8.8 s.

**What the controller senses.** Nothing. The walker is open loop: its commands depend only on time. It is also not told the gravity. `WalkingController` builds its pendulum model with g = 9.81 whatever the world's gravity is. The diagnosis condition `informed` (section 3) is the one exception: there the pendulum model is rebuilt with the real gravity.

**What we use from the simulator.** The pelvis height, which is simulator truth, decides whether a run fell. That is used only to score runs, never by the controller.

**One run.** The robot starts in the walker's crouch. For seed 0 the start is exactly the course's; for seeds 1-9 every joint angle gets a random offset with standard deviation 0.01 rad (seeded). The simulation is deterministic, so without this offset all seeds would be identical. The walk runs to the end of the last step and then holds the final pose for 2 more seconds. A run **walked** if the pelvis never dropped below 0.5 m (the rule from `walk.py`) during the whole time. The 2 s hold was added after a smoke test in which the robot crossed 0.5 m at exactly 8.80 s, the last moment of the walk; without the hold, that run would have counted as walking.

**Baselines re-measured on our laptop** (`walk.py`, and seed 0 of `results.csv`): Earth walks 0.989 m in 8.80 s; the Moon (1.62) falls at 5.31 s. Both match the course's numbers.

## 3. The twin

The twin is the **default gait**. Each other condition changes exactly one thing; the robot, floor, gravity, seed, number of steps and fall rule stay the same. `project.py` refuses to run a gait that differs from the default in more than one `GaitParams` field.

| condition | the one change | role |
| --- | --- | --- |
| `default` | none (course gait) | the twin |
| `step_time` | step time 0.65 s to 1.06 s (= 0.65 x sqrt(9.81/3.71)) | the predicted fix, judged by the check |
| `informed` | the controller's pendulum uses the real gravity instead of 9.81 | diagnosis: tests the reason given in the prediction |

Why this comparison answers the question: if the predicted cause is right (the steps are out of time with a body that falls more slowly), then slowing the steps should help on Mars, and giving the controller the right gravity should help too. If only `informed` helps, the cause is right but the fix is not. If neither helps, the cause itself is wrong.

## 4. The results

All numbers below are in `results.csv` (480 runs: 3 conditions x 16 gravities x 10 seeds), printed by `project.py` and again by `plot.py`.

**Seeds that walked the full run (of 10):**

| g (m/s^2) | body | default | step_time | informed |
| --- | --- | --- | --- | --- |
| 9.81 | Earth | 9 | 0 | 9 |
| 9.0 | | 3 | 0 | 4 |
| 8.0 | | 0 | 0 | 1 |
| 7.0 | | 0 | 0 | 4 |
| 6.0 | | 0 | 0 | 6 |
| 5.0 | | 0 | 0 | 2 |
| 4.5 | | 0 | 0 | 1 |
| 4.0 | | 0 | 0 | 5 |
| 3.71 | Mars | **0** | **0** | 3 |
| 3.5 | | 0 | 0 | 10 |
| 3.0 | | 1 | 0 | 6 |
| 2.5 | | 1 | 0 | 5 |
| 2.0 | | 1 | 0 | 6 |
| 1.62 | Moon | 0 | 1 | 5 |
| 1.35 | Titan | 0 | 0 | 9 |
| 0.62 | Pluto | 0 | 0 | 0 |
| **all 15 below Earth** | | **6/150** | **1/150** | **67/150** |

![Seeds that walked, by gravity](figures/walked_vs_gravity.png)

*Figure 1. Seeds that walked the full run at each gravity, one panel per condition, with the default gait repeated in grey. Drawn by `plot.py` from `results.csv`.*

**The lowest gravity that still walks.** The default gait walks in 9 of 10 seeds on Earth, 3 of 10 at 9.0 m/s^2 and 0 of 10 at 8.0 m/s^2 and every gravity down to 3.5. Below that there are three single walks (1 of 10 at 3.0, 2.5 and 2.0), each surrounded by gravities where all 10 seeds fall, so we do not count them as walking. **The default walker stops walking between 9.0 and 8.0 m/s^2**, after a drop in gravity of less than 20 %.

**The predicted fix.** The 1.06 s step time walked in 1 of 160 runs in the whole sweep, a single seed on the Moon. It falls in all 10 seeds on Mars, and also in all 10 on Earth.

**The other parameters (exploration, 3 seeds, before the rule was frozen).** None of them restored Mars. These runs are in `explore/`.

| change | Earth | Mars |
| --- | --- | --- |
| step_time 0.75 / 0.85 / 0.95 / 1.06 s | 1/3, 3/3, 0/3, 0/3 | 0/3 each |
| step_length 0.10 / 0.06 m | 3/3, 3/3 | 0/3 each |
| double_support 0.30 / 0.40 | 0/3, 0/3 | 0/3 each |

**Seed 6 falls even on Earth.** A 0.01 rad offset in the starting pose is enough to tip over the default walk in 1 of 10 seeds. We read this as a sign that the gait has very little margin even on Earth, not as a fault of the offset.

## 5. The check

The rule, as frozen before the final run:

> PASS if the `step_time` gait walks the full run at g = 3.71 in every seed in which the default gait falls, and the default gait falls in at least one seed.

The line `project.py` printed:

```
at g = 3.71: twin fell in seeds [0, 1, 2, 3, 4, 5, 6, 7, 8, 9]; step_time walked in 0 of them
CHECK FAIL  (rule: step_time walks the full run at g = 3.71 in every seed where default falls, and default falls in at least one)
```

**CHECK FAIL.** Both parts of the prediction were wrong: the walker stops walking between 9.0 and 8.0 m/s^2, not at 2.11, and slowing the steps does not restore walking on Mars.

## 6. Why

The prediction gave two reasons for the falls: the steps are out of time with the slower body, and the feet slip because they press less on the floor. We tested each with its own run.

**Timing: supported, but it is not the whole story.** The `informed` condition keeps the default gait and only gives the controller the real gravity. It walked in 67 of 150 runs below Earth gravity, against 6 of 150 for the default gait (Figure 1, right panel). So the controller's wrong model of gravity is the main cause of the falls. This also explains why the step time is the wrong knob: changing it does not change the gravity the controller plans with. A 1.06 s step planned with g = 9.81 is about 4.3 pendulum time constants long instead of 2.6, which asks for a much more extreme sway on any planet. That is consistent with it falling on Earth as well. Even with the right gravity, though, the robot falls in more than half the runs, so something else is still wrong. The `informed` results also jump from one gravity to the next (10 of 10 at 3.5, 3 of 10 at Mars), so we only rely on the totals and not on single cells.

**Slip: rejected.** Details and all expectations, written before each run, are in `diagnosis_friction.md`.

*First attempt (no effect, and why).* Setting the floor friction to 2.0 gave the same walked/fell result in all 320 runs, and the 91 runs that walked were identical to the millimetre. The reason is in the model: each foot touches the floor through 4 spheres with contact priority 1 and friction 0.6. When two surfaces of different priority touch, MuJoCo uses the friction of the higher-priority one, so foot-floor friction is always 0.6 whatever the floor's value. The same applies to the course baseline "ice (friction 0.2) changes nothing for this gait": `walk.py --friction` changes only the floor, so the feet never felt the ice.

*Second attempt.* We added `--foot-friction`, which sets the friction of the 8 foot spheres, and ran the same sweep for `default` and `informed` at half and double the model's value.

| foot friction | default, below Earth | informed, below Earth | Earth (default / informed) |
| --- | --- | --- | --- |
| 0.3 | 7/150 | 89/150 | 2/10 / 2/10 |
| 0.6 (model) | 6/150 | 67/150 | 9/10 / 9/10 |
| 1.2 | 7/150 | 33/150 | 0/10 / 0/10 |

![Runs walked below Earth gravity by foot friction](figures/friction_diagnosis.png)

*Figure 2. Runs that walked below Earth gravity at three foot frictions. Drawn by `plot.py` from `results.csv` and `diagnosis_foot_friction_*.csv`.*

If slip caused the remaining falls, more grip would have helped. It did the opposite: `informed` dropped from 67 to 33 walks, and on Earth both conditions went from 9 of 10 to 0 of 10. Less grip helped `informed` at low gravity (89 walks) but broke the Earth walk (2 of 10).

**Hypothesis (not tested by a run):** the default gait was tuned at the model's foot friction of 0.6 and depends on it, perhaps because the feet slide or turn slightly at touchdown. Any change in grip, up or down, breaks even the Earth walk, which fits the small margin we already saw on Earth (seed 6, and the measured ZMP leaving the support polygon in `walk.py`).

**Best condition found per planet (descriptive).** `best_by_planet.csv`, written by `plot.py`, lists for each planet the 10-seed condition that walked most often. We picked these after seeing the data, so they describe what worked and are not a tested claim:

| planet | best condition | walked | default gait |
| --- | --- | --- | --- |
| Earth 9.81 | default gait (tied with `informed`) | 9/10 | 9/10 |
| Mars 3.71 | `informed`, foot friction 0.3 | 4/10 | 0/10 |
| Moon 1.62 | `informed`, foot friction 0.3 | 10/10 | 0/10 |
| Titan 1.35 | `informed`, foot friction 0.3 | 10/10 | 0/10 |
| Pluto 0.62 | `informed`, foot friction 0.3 | 9/10 | 0/10 |

**On the catalogue's trap ("say whether your fix is allowed to know").** The checked fix, `step_time`, does not tell the controller the gravity, but its value was computed from Mars gravity, so it carries that knowledge indirectly. `informed` knows the gravity directly. A real robot would have to measure gravity (for example from the IMU while standing) before it could use either fix.

## 7. What we would run next

1. **Test the sliding hypothesis directly.** Log the horizontal speed of each foot while it is in contact, on Earth, at foot friction 0.6 and 1.2. Prediction: at 0.6 the stance foot slides measurably at touchdown, and at 1.2 it sticks; the falls at 1.2 start within one step of a touchdown.
2. **Mars with more seeds.** Run `informed` with foot friction 0.3 on Mars with 30 seeds. Prediction: between 8 and 16 of 30 walk (the 4 of 10 measured here), so Mars stays the hardest planet, and the conditions that work on the Moon and Titan do not carry over to Mars.

## Appendix: reproduce

All commands run from the repository root after `uv sync`. Times measured on our machine: Intel Core i3-12100F (4 cores, 8 threads), 16 GB RAM, Windows 11, Python 3.12.16, MuJoCo 3.12.0. Runs use all threads but one.

| what | command | time |
| --- | --- | --- |
| final run, `results.csv` | `uv run weeks/projects/teams/axiom/project.py --no-viewer` | 282 s |
| foot friction 1.2 | `uv run weeks/projects/teams/axiom/project.py --gaits default informed --foot-friction 1.2 --no-viewer --out weeks/projects/teams/axiom/diagnosis_foot_friction_1.2.csv` | 148 s |
| foot friction 0.3 | `... --foot-friction 0.3 --no-viewer --out weeks/projects/teams/axiom/diagnosis_foot_friction_0.3.csv` | 176 s |
| figures and `best_by_planet.csv` | `uv run weeks/projects/teams/axiom/plot.py` | a few seconds |
| demo replay (any planet) | `uv run weeks/projects/teams/axiom/project.py --replay-only --replay-gait default --replay-gravity 3.71` | |

The `--foot-friction` option was added to `project.py` after the final run. The check rule, the gaits and the default model are unchanged, so re-running the final command gives the same outcomes; it only adds a `foot_friction` column (always 0.6) to `results.csv`.

## Sources and acknowledgements

- Walking controller, robot model and experiment template: SOC4180 course repository (`soc4180` package, `weeks/04-walking/walk.py`, `weeks/projects/templates/project_template.py`).
- Simulator: MuJoCo, with the Unitree G1 model from MuJoCo Menagerie, as installed by the course's `uv.lock`.
- AI assistance: <describe how the team used AI tools, e.g. help writing parts of `project.py` and `plot.py`>. Every number in this report comes from our own CSV files.
