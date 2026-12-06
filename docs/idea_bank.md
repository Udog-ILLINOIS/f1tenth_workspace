# Idea bank

Ideas worth building later. Not implemented unless marked otherwise.

## Plan-relative grip limit for pure pursuit (2026-11-12)

**Status:** idea only (not built). Planner change: needs the user's OK.

**Problem:** pure pursuit's grip limit `max_lateral_accel` (added 2026-11-11 against the sim-hitch crashes,
see the memory note "sim hitch grip crashes") is one fixed number, 9.5 m/s^2, calibrated on porto at one speed.
The right value changes with the track (berlin unchecked), the raceline (porto_grip plans ~12 m/s^2, so
`go.sh --max` turns the limit off) and speed_scale.

**Idea:** derive the limit from the raceline being driven, like the adaptive lookahead derives the lookahead
from curvature:

- planned lateral accel at a raceline point: `a_plan = (speed_scale * vx)^2 * |kappa|` (both in raceline.csv)
- limit at the car: `max(margin * max(a_plan over a window around the car), floor)`, e.g. margin 1.3,
  floor ~6 m/s^2 (keeps the small corrections on straights, where a_plan ~ 0)
- as now: steering unchanged, speed capped to `sqrt(limit * wheelbase / tan|steer|)`
- `max_lateral_accel` stays as a manual fixed override (0 = off); `--max` could keep the dynamic limit on

**Why it fits:** every hitch crash was pure pursuit asking far more cornering than the plan at that spot
(car knocked wide, -23 deg vs the plan's -17 deg). A plan-relative cap catches exactly that on any track,
raceline or speed, with no per-track tuning.

**Rejected alternative:** estimating grip online (true yaw rate vs v*tan(steer)/L): it reacts only once the
front already slides, is noisy, is distorted by the very hitches it should catch, and the real car has no
ground-truth yaw rate.

**Test when built:** `./autodrive.sh ctl hitch 80 1.5` then `./race_cars.sh porto 5` three ways: no limit,
fixed 9.5, plan-relative; then berlin and `--max`.
