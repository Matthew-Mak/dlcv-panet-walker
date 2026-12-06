# Diagnosis run: does slip explain the falls that remain?

Written 2026-12-06, after the final run.

**Hypothesis (from our prediction's second reason):** with less gravity the feet press
on the floor with less force, so they slip.

## Attempt 1: floor friction 2.0 (no effect, and why)

Expectation written before the run: if slip causes the remaining falls, `informed` walks
in clearly more than its 67/150 runs below Earth gravity.

    uv run weeks/projects/teams/planet-walker/project.py --gaits default informed --friction 2.0 --no-viewer --out weeks/projects/teams/planet-walker/diagnosis_friction.csv

Result: every walked/fell outcome was the same as in `results.csv` (320 of 320), and all 91
runs that walked were identical to the millimetre. The reason is in the model, not the
robot: the 8 foot spheres (4 per foot, on `*_ankle_roll_link`) have contact priority 1 and
friction 0.6. When two geoms of different priority touch, MuJoCo uses the friction of the
higher-priority one, so foot-floor friction is always 0.6, whatever the floor's value. The
floor value only matters after a fall, when other body parts touch the floor.

This also applies to the course baseline "ice (friction 0.2) changes nothing for this
gait" (`walk.py --friction 0.2`): that flag changes the floor only, so the feet never
felt the ice.

## Attempt 2: foot friction (the corrected test)

`project.py --foot-friction` sets the friction of the 8 foot spheres. Twin: the matching
rows of `results.csv` (foot friction 0.6, the model's value). Same 16 gravities, seeds 0-9,
gaits `default` and `informed`.

Expectations written before these runs:

- **Foot friction 1.2 (double):** if slip causes the remaining falls, `informed` walks in
  clearly more than 67/150 runs below Earth gravity (more than about 77). If it stays
  within about 10 runs of 67, slip is not the main remaining cause.
- **Foot friction 0.3 (half, real "ice"):** if slip matters, both gaits walk in fewer runs,
  and the default gait may start falling on Earth (it walks 9/10 there now).

Commands:

    uv run weeks/projects/teams/planet-walker/project.py --gaits default informed --foot-friction 1.2 --no-viewer --out weeks/projects/teams/planet-walker/diagnosis_foot_friction_1.2.csv
    uv run weeks/projects/teams/planet-walker/project.py --gaits default informed --foot-friction 0.3 --no-viewer --out weeks/projects/teams/planet-walker/diagnosis_foot_friction_0.3.csv

## Result of attempt 2 (numbers printed by `plot.py`)

Runs that walked below Earth gravity (15 gravities x 10 seeds = 150), and Earth (of 10):

| foot friction | default | informed | Earth, default | Earth, informed |
| --- | --- | --- | --- | --- |
| 0.3 | 7/150 | 89/150 | 2/10 | 2/10 |
| 0.6 (model) | 6/150 | 67/150 | 9/10 | 9/10 |
| 1.2 | 7/150 | 33/150 | 0/10 | 0/10 |

**The slip hypothesis is rejected.** Doubling the grip did not help: `informed` fell from
67 to 33 walks, and on Earth both gaits went from 9/10 to 0/10. Halving the grip helped
`informed` below Earth gravity (89 walks) but broke the walk on Earth (2/10).

What this suggests, as a **hypothesis not yet tested by a run**: the gait was tuned with
the model's foot friction of 0.6 and depends on it. It may rely on the feet sliding or
turning slightly at touchdown, so any change in grip, up or down, breaks the Earth walk.
