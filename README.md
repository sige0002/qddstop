# QDDstop

**How far will a robot arm move after its policy stops responding?**

Give QDDstop a URDF, measured joint state and actuator budgets. It simulates the reaction delay, computes a torque-limited brake and checks whether the arm can hold its weight. Replay one stop or scan a whole robot log.

[![CI](https://github.com/sige0002/qddstop/actions/workflows/ci.yml/badge.svg)](https://github.com/sige0002/qddstop/actions/workflows/ci.yml)
[Download demo and source (ZIP)](https://github.com/sige0002/qddstop/archive/refs/heads/main.zip) · [日本語](README.ja.md) · [Control law](docs/control.md) · [Validation](docs/validation.md) · [Research](docs/research.md)

[![OpenArm V2 simulation of active braking, fixed damping and torque loss](docs/replay.gif)](https://github.com/sige0002/qddstop/archive/refs/heads/main.zip)

In this **14-axis OpenArm V2 simulation**, the left tool moved **53.3 mm** after the request, including 22 ms of reaction delay. Active holding began at 94 ms. The three trials start with the same state and the same previous effort.

| Response after the delay | Peak left tool excursion | All axes settled | Outcome |
| --- | ---: | ---: | --- |
| QDDstop | 53.3 mm | 78 ms | Powered hold |
| Fixed inverse-dynamics damping | 115.5 mm | 468 ms | In the speed band |
| Zero actuator torque | 368.6 mm by cutoff | — | Replay ended at a joint speed limit after 198 ms |

The fixed gain was the highest passing integer in a 1–24 s⁻¹ sweep for this case. The demo assumes a 450 g left payload, 500 Hz control, a rigid robot and a 50 W mechanical absorption budget. [Reproduce the comparison and see the failures](docs/validation.md).

> **Simulation and control research only.** Active braking and holding require working drives, power and fresh state. This package cannot support an unpowered arm. It sends no hardware commands and supplies no certified stop or collision protection. [Safety boundary](docs/control.md#safety-boundary)

## Try it

Download the [ZIP](https://github.com/sige0002/qddstop/archive/refs/heads/main.zip), extract it and open `docs/openarm.html` locally. Scrub the trace, change the observed tool, or drag to orbit. No external scripts or server are required.

With [uv](https://docs.astral.sh/uv/), run the simulation directly from GitHub.

```sh
uvx --from git+https://github.com/sige0002/qddstop.git qddstop demo --out run
```

For the Python API, install from a checkout in a virtual environment. Use Python 3.10 or newer with a [Pinocchio wheel](https://pypi.org/project/pin/) available for the platform.

```sh
git clone https://github.com/sige0002/qddstop.git
cd qddstop
python -m pip install .
qddstop demo --out run
```

Open `run/report.html`. The same folder contains an editable URDF and scenario, per-method CSVs, a 48-case speed and delay sweep, and `summary.json`. ROS, GPU access and motor drivers are unnecessary.

## Find the hardest stop in a recording

The scanner simulates a stop **starting at each selected state**. It checks the logged timestamps and joint names. It checks interval-average budgets. Set `substeps` above one to check joint position and speed limits at additional points between controller samples, including during the delay. Violations between checks can still be missed.

```sh
qddstop scan run/openarm.json run/brake.csv --stride 25 --out scan
```

Replace the sample CSV with your own log. Provide `time` in seconds and one `q.NAME` and `v.NAME` column per active joint. Use SI units and the names reported by `qddstop inspect`. Add `--use-tau` to replay logged `tau.NAME` values during the reaction delay. The default stride is one.

Read `scan/scan.csv` for every tested start and `scan/report.html` for the first fault or the most demanding remaining trial. The [input guide](docs/inputs.md) explains the selection order and exit codes.

## Use your own robot

QDDstop works with torque-controlled fixed-base arms, including quasi-direct drives and geared joints. The bundled [pendulum](examples/pendulum.json) is a complete one-axis example.

```sh
qddstop inspect examples/pendulum.urdf
qddstop run examples/pendulum.json --compare --sweep --out pendulum
qddstop run run/openarm.json --delay-ms 40 --speed-scale 1.25 --out slower-response
```

Set joint order, payload, reflected rotor inertia, viscosity and independent peak and holding effort limits in JSON. The URDF supplies link inertias, kinematics and hard joint limits. [Full schema and units](docs/inputs.md)

## Use the control law

Each tick projects a deceleration along the measured joint velocity vector. The full coupled inertia matrix, gravity, acceleration limits, joint travel and gross mechanical absorption constrain the gain. Near rest, a position controller captures one pose and maintains it. A stale sample, loss of drive authority or infeasible command latches a fault.

```python
from qddstop import Brake, Mode, load_scene

scene = load_scene()  # bundled OpenArm V2 scenario
brake = Brake(scene.robot, scene.limits, dt=scene.dt)
brake.request("policy_timeout")  # an external watchdog requested a stop
decision = brake.step(scene.q, scene.v, now=0.0, sampled_at=0.0, powered=True)
if decision.mode == Mode.FAULT:
    raise RuntimeError(decision.reason)
print(decision.limiting, decision.tau)

trace = scene.run()  # separate full replay, including the configured delay
print(trace.hold_s, trace.summary()["probes"]["Left tip"])
```

`IDLE` and `FAULT` return `tau=None`. Never interpret missing output as a zero-effort command. See the [state machine and assumptions](docs/control.md) before using the API.

## Check geometry separately

The demo also writes `positions.csv` with `time` followed by 14 named arm joints. With [Stoplane](https://github.com/sige0002/stoplane) installed, run `stoplane audit run/positions.csv` to inspect the sampled path against its OpenArm capsule model. The checker uses its own geometry and interpolation. Verify the tool, payload and tracking margins for your scene.

For control loops affected by variable command delivery times, [JitterServo](https://github.com/sige0002/jitterservo) can analyze the effect of a delay distribution on a linear feedback model. QDDstop uses a separate reaction interval after the stop request.

## Develop

```sh
python -m pip install -e '.[test,audit]'
python -m pytest
python tools/benchmark.py
python tools/crosscheck_mujoco.py
```

The optional MuJoCo cross-check independently replays the same 350 torque intervals. See [validation](docs/validation.md) for its tolerances and scope.

[Apache-2.0](LICENSE) · [Upstream model credits](NOTICE) · [Contributing](CONTRIBUTING.md)
