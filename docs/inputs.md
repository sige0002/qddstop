# URDF, scene and log formats

## Load a robot

Use a trusted expanded URDF. Keep a single fixed root and valid inertial data. Revolute, continuous, prismatic and fixed joints are supported. Each movable joint needs a positive velocity and effort limit. Continuous joints accept one unwrapped angle. QDDstop handles the internal two-coordinate representation.

```sh
qddstop inspect run/openarm_v2.urdf \
  --lock openarm_left_finger_joint1=0 \
  --lock openarm_right_finger_joint1=0
```

The command prints JSON with `joint_order`, units, position ranges, speed and effort limits, damping and link names. A null position bound means unlimited travel. Lock the driving joint of each mimic group. Its dependent coordinates are computed using the mimic multiplier and offset. Their inertias remain in the reduced model.

### Scene JSON

Start from [the one-axis example](../examples/pendulum.json) or [OpenArm V2](../src/qddstop/data/openarm.json). Unknown top-level fields, duplicate JSON keys and inconsistent joint order are rejected. The examples use illustrative actuator budgets. Supply your own validated limits.

| Field | Meaning |
| --- | --- |
| `urdf` | Relative to the JSON file or an absolute local path. |
| `joint_order` | Exact list returned by `inspect` after locking. |
| `q`, `v` | Measured position and velocity vectors in the listed order. Angles use radians and translations use metres. |
| `limits` | Required controller parameters, below. |
| `dt`, `duration` | Positive control period and replay horizon in seconds. Duration must be an integer number of ticks, at most 100,000. |
| `title` | Optional report label. |
| `locked` | Mapping of joint names to fixed coordinates, before reduction. |
| `gravity` | Acceleration in the URDF root frame. Defaults to `[0, 0, -9.81]`. |
| `armature` | Reflected inertia on active axes. Defaults to zero. Use kg m² on revolute axes and kg on prismatic axes. |
| `viscous` | Optional damping override, in effort per unit speed. By default the URDF damping values are used. Coulomb friction is omitted. |
| `payloads` | Additional point masses. Each object has `link`, positive `mass` in kg and optional `center` in metres in that link frame. |
| `probes` | Observed points, each with a unique `name`, URDF `link` and optional local `offset` in metres. |
| `delay` | Seconds during which the previous torque is held before intervention. Default zero, shorter than the horizon, integer ticks. |
| `previous_tau` | Optional vector applied during the delay. Defaults to the initial bias, which gives zero model acceleration at the initial instant only. |
| `fixed_gain` | Comparator gain in inverse seconds. Defaults to 6. The bundled dual-arm example uses 11. |
| `substeps` | RK4 subdivisions per control period, from 1 to 64. Default one. Each completed subdivision checks plant joint positions and speeds. |

### Limits

Per-axis quantities accept either one scalar or an array in `joint_order`. Use N m for revolute effort, N for prismatic effort, rad/s or m/s for velocity, and their respective acceleration units.

| Field | Meaning |
| --- | --- |
| `effort` | Required positive peak absolute braking effort per axis, no higher than the URDF effort field. |
| `hold_effort` | Required positive sustained effort per axis, no higher than `effort`. |
| `acceleration` | Required positive absolute commanded acceleration per axis. |
| `absorption_w` | Required nonnegative sum of absorbed mechanical power across all actuators, in watts. |
| `speed_tolerance` | Measured speed threshold for hold, default 0.01 per axis. |
| `capture_speed` | Optional wider speed band for engaging position feedback. Defaults to `speed_tolerance`. Both must be below the URDF speed limit. |
| `settle_s` | Required continuous dwell time for each measured band, default 0.016 seconds. |
| `max_stop_s` | Optional timeout from the first active tick to hold and from losing hold to regaining it. |
| `hold_omega` | Angular frequency for nominal position control, default 30 s⁻¹. The product with maximum tick interval must be at most 0.5. |
| `hold_error` | Maximum position deviation per axis from the fixed anchor, default 0.05. |
| `min_decay` | Minimum requested decay coefficient during braking, default 1 s⁻¹. See [the kinetic energy constraint](control.md#one-scalar-braking-decision). |

## Scan a log

Here is a synthetic two-sample example for the pendulum.

```csv
time,q.hinge,v.hinge,tau.hinge
0.000,1.4,-1.2,4.83
0.002,1.3976,-1.2,4.83
```

```sh
qddstop scan examples/pendulum.json examples/measured.csv --use-tau --out scan
```

Only measured positions and velocities in SI units are accepted. Rows use strictly increasing seconds. Every row is validated even when `--stride N` selects indices 0, N, 2N and so on. Named columns may appear in any order. Additional columns are ignored. Supply measured velocities explicitly. Differentiating a low-rate position log can conceal the state at the intervention.

With `--use-tau`, `tau.NAME` is the output that would persist from this instant through the delay. An exported trace has one terminal observation with blank torque fields. That final row is skipped in this mode. Otherwise the scene's `previous_tau` or initial bias is used.

The replay evaluates the previous command against the configured peak effort, acceleration and absorption limits. It flags `delay_effort`, `delay_interval_acceleration` or `delay_absorption` when the model exceeds these budgets before active braking begins. The delay absorption peak is the larger of the sampled and interval-average estimates. A previous command exceeding a plant URDF effort limit is invalid input.

The representative trace prioritizes the first fault, then absent hold, then a replay budget overrun, then nominal operation. Within each non-fault group, the largest probe displacement wins. If no probe is defined, the longest time to hold wins. A scan considers only selected recorded states. The intervals between them have no coverage.

## Checking between controller ticks

Set `substeps` above one to check the plant more frequently during both the reaction delay and active motion. The controller still updates once per `dt`. The first observed URDF position or speed violation ends the trial with `plant_joint_position` or `plant_joint_speed`. A violation that occurs and clears between subdivision endpoints can still go undetected.

For example, in the pendulum scene set `q` to `[2.7999]`, `v` to `[0.09]`, `previous_tau` to `[-5]` and both `dt` and `delay` to `0.01`. The hinge starts and ends the delay below 2.8 rad when checked only at controller ticks. With 64 subdivisions the replay observes a violation at subdivision 9, or 1.40625 ms after the request. This is the first detected violation. The actual crossing may have occurred earlier.

## Outputs

- `report.html` is self-contained. It draws the joint centers and illustrative link widths. Use CSV for the full resolution on long traces.
- `brake.csv` records every control tick. `q.NAME` and `v.NAME` refer to that instant and `tau.NAME` to the following interval. The terminal row has no command. For a fault between ticks it records the offending state at its subdivision time. Interval averages use the shorter final duration. With `--compare`, the other trials are `fixed.csv` and `off.csv`.
- `positions.csv` contains only `time` and named positions of the active brake trial. A failed trial yields a partial trace. Check `summary.json` before downstream use.
- `summary.json` gives per-method metrics, limiting axes, excursions, trial faults and a list of exceeded budgets. The optional speed and reaction-delay grid also writes `sweep.csv`. In both files and in `scan.csv`, `end_s` measures time since the simulated request. For faults strictly between ticks, `fault_substep` counts completed subdivisions in the final interval starting at 1, out of `substeps`. Otherwise it is null in JSON or blank in CSV.
- `scan.csv` gives the result at every tested starting row. Other scan outputs apply only to the selected representative trace.

Exit code 0 means the main brake reached sustained hold with no detected budget overrun. A scan requires this for every selected row. Code 1 signals a flagged trial. Code 2 signals an invalid invocation or input. Comparative and sweep trials remain diagnostics and do not set the main trial's exit code. Use a fresh output folder to avoid mixing results from different runs.
