# Client Computation for Trajectory Profiles

## Profile Payload

`TrajectoryProfile.to_bytes()` produces a fixed 72-byte payload: nine little-endian float64 values in this order:

| Offset | Field | Meaning |
| ---: | --- | --- |
| 0 | `start_position` | Initial position, $x_0$ |
| 8 | `start_velocity` | Initial velocity, $v_0$ |
| 16 | `target_position` | Final position, $x_1$ |
| 24 | `max_velocity` | Velocity limit |
| 32 | `max_acceleration` | Acceleration limit |
| 40 | `signed_acceleration` | Signed acceleration during the first phase, $a$ |
| 48 | `acceleration_end_time` | First switch time, $t_1$ |
| 56 | `cruise_end_time` | Second switch time, $t_2$ |
| 64 | `duration` | End time, $T$ |

The target is stable by contract, so final velocity and acceleration are both zero and need no fields. The payload size does not depend on move distance or sample rate.

In Python, decode once and query the result:

```python
profile = TrajectoryProfile.from_bytes(payload)
state = profile.sample_at(time_seconds)
```

A native client can read the same fields directly as a packed structure using the listed offsets. The byte order is little-endian. Do not decode the nine values again for every sample.

## Work Performed

Without switch times, a client starting from endpoints and limits must determine the motion direction and profile shape. The trapezoid calculation evaluates candidate peak speeds, including a square root, checks whether the velocity limit is reached, and derives acceleration, cruise, and braking durations. The generator does this once; the client receives those results as `a`, `t1`, `t2`, and `T`.

For each requested time, the client clamps time to $[0,T]$, chooses a phase, then evaluates its constant-acceleration equation. There are at most three phase comparisons. The following counts are approximate scalar arithmetic operations from the current `sample_at()` formulas, counting a square as one multiplication and excluding comparisons, validation, and object construction:

| Phase | Multiplications | Additions/subtractions | Work |
| --- | ---: | ---: | --- |
| Acceleration | about 5 | about 3 | Evaluate $x_0 + v_0t + \frac{1}{2}at^2$ and $v_0 + at$ |
| Cruise | about 6 | about 5 | Recompute the acceleration-end position and peak velocity, then advance at constant velocity |
| Braking | about 11 | about 9 | Recompute phase-boundary state, then apply constant deceleration |

These are source-level operation estimates, not measured CPU-cycle timings; a compiler may fuse or rearrange arithmetic. The client does no trajectory search, square root, or division when sampling a valid profile.

## Repeated Queries

The wire profile stays at 72 bytes by not storing positions and velocities at each switch. A client making many queries can derive and cache three boundary values once after decoding:

```text
x_accel = x0 + v0*t1 + 0.5*a*t1*t1
v_peak  = v0 + a*t1
x_cruise = x_accel + v_peak*(t2 - t1)
```

With these cached locally, each cruise query needs roughly one multiplication and two additions/subtractions; each braking query needs roughly five multiplications and four additions/subtractions. This trades 24 bytes of client-local cache for less repeated arithmetic, without changing the transmitted profile size. The acceleration-phase formula is already direct and needs no cached boundary values.

## Memory Tradeoff

A dense sample payload stores four float64 values per sample, or 32 bytes per sample. The fixed profile uses 72 bytes total, instead of $32N$ bytes for $N$ sampled points. For example, 1,000 dense samples take 32,000 bytes; the profile takes 72 bytes, about 99.8% less payload memory. In exchange, the client evaluates the requested state rather than reading a precomputed sample.

This comparison is about serialized payload size. A Python `TrajectoryProfile` instance has normal Python object overhead; use `to_bytes()` for the fixed-size representation passed to another process or client.