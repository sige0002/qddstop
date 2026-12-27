# Validation and observed failures

The bundled scenario is synthetic. These measurements describe a rigid-body simulation, with no physical robot connected.

## Protocol

The [reference scene](../src/qddstop/data/openarm.json) uses the [OpenArm V2 example URDF](https://github.com/enactic/openarm_description/blob/1717c4fa8948cb8156fb1eea48307f5634a269e2/assets/robot/openarm_v2.0/urdf/example/v2.urdf) with finger joints locked at zero. [The conversion script](../tools/strip_urdf.py) removes visuals, collision and hardware configuration while retaining link inertia and kinematic transforms. The 14 active axes are ordered left 1–7 then right 1–7.

The [upstream MuJoCo defaults](https://github.com/enactic/openarm_mujoco/blob/e7deadedb4efab16f7ae9dae0261bcefc726ae6e/v2/components/bimanual_common.xml) provide reflected inertia estimates and separate reference values for damping. We use their reference values for viscosity. They are unconfirmed gearbox estimates. The scenario's 25/16/5 N m peak and 17/8/2.5 N m sustained caps are illustrative assumptions for the shoulder, middle and wrist groups. They fall below the corresponding published [OpenArm motor specifications](https://docs.openarm.dev/hardware/openarm-2.0/motor/). The assumed 50 W absorption budget is a simulation parameter.

All methods start with the same configuration, velocity and previously applied effort. For 22 ms the initial bias torque remains constant. At 500 Hz this is 11 intervals. Then the simulated robot receives one zero-order-held command per tick for the rest of the 700 ms trial. We stop the calculation if an observed state exceeds URDF position or speed limits. The simulation has no contacts, hard stops or controller process latency beyond that initial delay.

## Nominal comparison

```sh
python tools/benchmark.py > benchmark.json
```

The fixed comparator commands bias minus gain times joint momentum and clips each axis to its peak effort budget. We tested integer gains 1 through 24 s⁻¹, rejecting trials that missed the speed band or exceeded peak effort, sample absorption or interval acceleration. The highest passing gain was 11 s⁻¹. Gain 12 drew 51.12 W of gross mechanical absorption at the peak. These numbers describe this one comparator family and state.

| Measurement | QDDstop | Fixed, 11 s⁻¹ | Drive torque removed |
| --- | ---: | ---: | ---: |
| Time to sustained speed band | 78 ms | 468 ms | — |
| Start of uninterrupted active hold | 94 ms | — | — |
| Peak sampled absorption after delay | 50.00 W | 49.05 W | 0 W |
| Peak left tip displacement | 53.3 mm | 115.5 mm | 368.6 mm |
| Peak right tip displacement | 16.0 mm | 34.4 mm | 251.0 mm |
| Trial endpoint | 700 ms | 700 ms | Speed limit at 198 ms |

Displacement is Euclidean distance from the probe's initial world position. The speed band requires every axis to stay at or below 0.01 rad/s through the end of the trial, for at least 16 ms. The torque-off trial terminated early, so the reported displacement is through the cutoff only. It is not a predicted resting position.

The active controller's peak command is constrained by gross absorption for 10 ticks, left shoulder effort for 17 ticks and one-tick stopping for 9 ticks. A static hold can consume current even when mechanical power is zero. The simulation does not model winding temperature.

## Delay and velocity sweep

```sh
qddstop demo --out run
```

The [offline replay](https://github.com/sige0002/qddstop/raw/refs/heads/main/docs/openarm.html) includes six initial velocity scales and eight delays. Every trial starts a new simulation. The previous effort defaults to the bias recomputed at the scaled initial speed.

- 42 of 48 trials reached hold without a detected replay overrun.
- Four trials at 1.75× velocity and 0, 10, 20 or 22 ms delay found no braking gain meeting the power budget. Their traces end without a new torque.
- Two trials at 1.75× and 40 or 60 ms delay reached hold but exceeded the acceleration budget in interval averages. The largest observed ratio was 1.00048. The controller limits acceleration at command instants. The simulator checks the independent difference in velocities across each held-torque interval.

Feasibility can vary nonmonotonically with delay because configuration, velocity, gravity and available effort change during the previous command. A longer delay also increases excursion. A failed calculation calls for reviewing the operating envelope. Do not use a delayed intervention as a remedy.

## Payload mismatch

For the same 450 g controller model, `tools/benchmark.py` varies only the simulated plant's left payload. Controller estimates and prior commanded effort remain fixed.

| Actual payload | Peak left excursion | Hold starts | Diagnostic |
| ---: | ---: | ---: | --- |
| 150 g | 40.8 mm | — | Timeout, acceleration overrun |
| 300 g | 47.3 mm | 324 ms | Acceleration overrun |
| 400 g | 50.6 mm | 242 ms | Acceleration overrun |
| 450 g | 53.3 mm | 94 ms | Within tested budgets |
| 500 g | 56.7 mm | 246 ms | Within tested budgets |
| 600 g | 66.5 mm | 318 ms | Within tested budgets |
| 900 g | 199.9 mm | — | Timeout, acceleration overrun |

At 600 g, velocity-only braking in this model can creep above the 0.01 rad/s hold threshold. Engaging fixed-anchor position feedback after 16 ms inside a wider 0.04 rad/s capture band lets the controller reach hold at 318 ms. The regression test covers both settings. This illustrates the importance of measuring the load and allowing tracking margins.

## Independent engine check

```sh
python -m pip install -e '.[test,audit]'
python tools/crosscheck_mujoco.py
python -m pytest
```

The [cross-check](../tools/crosscheck_mujoco.py) imports the same URDF into MuJoCo, makes the zero-position fingers fixed, and represents the left point mass as a rigid payload with tiny positive rotational inertia. It replays all 350 recorded torque commands from the initial state without copying the Pinocchio trajectory back into MuJoCo. Both simulations use RK4. Contacts and limit forces are disabled to compare unconstrained rigid-body dynamics.

With Pinocchio 4.1.0 and MuJoCo 4.2.0 on Linux ARM64, the maximum absolute discrepancy over all joints and states was approximately 4.4 × 10⁻⁹ rad and 5.35 × 10⁻⁸ rad/s. The check fails above 10⁻⁶ rad or 10⁻⁵ rad/s. Agreement tests numerical implementation under shared assumptions. It does not validate the assumptions against a physical mechanism.

Other tests include a closed-form pendulum, finite differences of kinetic energy, nonmonotone piecewise power intersections, randomized coupled inverse/forward dynamics, stale feedback, disturbed holds, a position overshoot inside a tick, missed deadlines, mimic joints and invalid log columns.
