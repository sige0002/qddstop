# Control law and operating assumptions

QDDstop computes a candidate joint effort from one state. It also provides an offline simulation that repeatedly evaluates that law. It assumes the upstream policy has yielded control to an independent stop latch.

## State and dynamics

All quantities use SI units. The fixed-base model is

$$
 M(q)\dot v + b(q,v) = \tau, \qquad b = C(q,v)v + g(q) + Dv.
$$

The joint-space inertia $M$ includes user-specified reflected rotor inertia. $D$ is nonnegative diagonal viscous damping. The controller uses Pinocchio's composite rigid-body algorithm, nonlinear effects and gravity routines. The simulator uses its articulated-body algorithm, subtracts viscous drag from the applied torque, and integrates with fourth-order Runge–Kutta under zero-order-held torque.

## One scalar braking decision

Restrict the requested acceleration to $a=-k v$. The candidate effort is

$$
 \tau(k) = b - k Mv.
$$

QDDstop computes the **largest admissible gain on this line at the measured state**. A joint with zero velocity can still require torque due to coupling. Every active joint shares one gain, including joints on separate arms.

1. Start with $0 \le k \le 1/h$ for nominal period $h$. Under frozen acceleration this prevents velocity reversal within a tick.
2. Intersect with each moving joint's $k \le a_{max,i}/|v_i|$ and every actuator's $-T_i \le b_i-k(Mv)_i \le T_i$.
3. Let $d_i$ be remaining joint travel in the current direction. Constant acceleration $-k v_i$ would stop that axis after $1/k$ seconds with displacement $v_i/(2k)$. Require $k \ge |v_i|/(2 d_i)$ for finite directional room. Zero room with outward speed is rejected. This is a frozen-state estimate. The next call will recompute the gain.
4. For kinetic energy $K=v^T Mv/2$, the rigid-body energy identity gives $\dot K = v^T(\tau-g-Dv)$. Require $\dot K \le -2\alpha K$ while braking. For nonzero velocity this adds the lower bound

$$
 k \ge \alpha + \frac{v^T(b-g-Dv)}{v^T Mv}.
$$

5. Bound gross absorbed mechanical power

$$
 P_{abs}(k)=\sum_i \max(0,-\tau_i(k)v_i) \le P_{max}.
$$

Joint powers can have opposite signs. A generating axis consumes absorption budget even if another axis is motoring. This convex piecewise-linear function need not be monotone. The solver walks its breakpoints from the largest candidate gain down and interpolates the rightmost feasible point. An empty interval produces a fault.

Finally, the implementation checks the returned acceleration, effort, absorption, instantaneous energy rate, predicted speed and the position extrema under frozen acceleration. The adapter allows small floating-point slack. The algorithm optimizes one scalar per command. A different direction, longer horizon, guard margin or path-aware planner can yield a different stop.

## State machine

| Mode | Torque proposal | Transition |
| --- | --- | --- |
| `IDLE` | None | An external `request(reason)` latches braking. |
| `BRAKE` | Projected inverse dynamics | When all speeds remain below the capture threshold for `settle_s`, save the measured position once. |
| `CAPTURE` | Fixed-anchor position control | Measured speeds must remain inside the tighter tolerance for `settle_s` to enter hold. |
| `HOLD` | Same fixed anchor | A velocity disturbance returns to capture. Repeated stop requests leave the anchor unchanged. |
| `FAULT` | None | Only an explicit validated reset can clear the latch. |

The two dwell timers run concurrently. If both criteria are met together, the controller goes directly from braking to hold. In capture and hold the desired acceleration is

$$
 a = \omega^2(q_{anchor}-q)-2\omega v.
$$

The commanded effort remains $b+Ma$ under the separate sustained effort cap. The nominal continuous-time error dynamics are critically damped for an exact model. Gravity mismatch can leave a finite position offset. Position feedback can inject energy to return to the anchor, so the braking decay constraint applies only during `BRAKE`. The controller rejects excessive drift, acceleration, absorbed power or effort. An optional `max_stop_s` bounds time to measured hold after starting or losing hold. A wider capture band helps a slightly mismodeled gravity load settle. See the [payload stress test](validation.md#payload-mismatch).

### Time and fault handling

Call `step` with a nonnegative monotonic `now`, the matching observation time `sampled_at`, and an explicit `powered` flag reflecting available drive authority. Both timestamps must advance. Default maximum observation age is two nominal periods and maximum tick interval is 1.5 periods. These thresholds are configurable. The equations assume nominal period and current state. Passing the age test does not compensate for estimator lag or jitter.

An unavailable drive, an invalid measurement, an infeasible command or a missed deadline sets a persistent fault. `Decision.tau` is then `None`. The application must handle this separately from sending torque. Do not replay old commands or silently switch to zero effort. The simulation terminates the affected trial.

To leave hold or clear a fault, first arrange another validated means of supporting the load. `reset(q, v, now=..., sampled_at=..., powered=True)` checks a fresh low-speed measurement and static gravity effort before returning to idle. It cannot verify that an external handoff has happened.

Use the same clock across requests. The reset sample must postdate every earlier call, including calls during a latched fault and unsuccessful reset attempts. After reset, the first brake sample must postdate the reset itself. Idle time between requests does not count as a missed active tick.

## Safety boundary

- Active control requires an intact power source, drive communication, sensors, torque authority and a functioning controller. Loss of power can allow a gravity-loaded arm to fall. Independently engineer the required physical protection.
- The library contains no communications transport, certified protective function, emergency-stop implementation or hard-real-time scheduler. Python execution time is not the control period specified in a simulation.
- The model assumes instantaneous commanded effort without torque slew, sensing noise, backlash, saturation dynamics, static friction, cable forces or external contact. A point mass has no intrinsic rotational inertia. Add a rigid body to the URDF for extended payloads.
- A sample-time check cannot certify continuous-time acceleration, power, tracking or joint clearance. The replay additionally reports interval-average acceleration and mechanical absorption overruns. Between-sample peaks remain possible.
- Mechanical power does not determine allowable DC bus voltage, regenerated current, drive temperatures or stopping energy capacity. A stationary motor may still overheat. Validate the real supply, brake resistor, drive and thermal model separately.
- No collision geometry is used. Independently validate self-collision, the torso, a shared payload, obstacles and the full swept motion for your application. An application-specific risk assessment and independent protective measures remain necessary. See the [OSHA robotics technical manual](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4).

[Inputs](inputs.md) · [Validation](validation.md) · [Research notes](research.md)
