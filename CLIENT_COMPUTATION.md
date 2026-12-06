# Trajectory Profile Calculations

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

## Producer: Plan the Motion

Let the start state be $(x_0,v_0)$, target position $x_1$, speed limit $V$, and acceleration limit $A$. The target is stable, so $v(T)=0$ and $a(T)=0$.

The producer checks each travel direction $d\in\{-1,+1\}$. Express distance and initial speed in that direction:

$$
s=d(x_1-x_0),\qquad u=dv_0.
$$

For a candidate peak speed $w$, the distance under acceleration from $u$ to $w$, followed by braking from $w$ to zero, is

$$
s_{\text{ramp}}=\frac{w^2-u^2}{2A}+\frac{w^2}{2A}
=\frac{w^2-u^2/2}{A}.
$$

If the move does not reach the speed limit, set $s=s_{\text{ramp}}$ and solve:

$$
w=\sqrt{As+\frac{u^2}{2}}.
$$

This triangular profile is feasible when $w\ge\max(0,u)$ and $w\le V$. Otherwise, cap the peak at $V$ and use a cruise phase:

$$
s_{\text{cruise}}=s-\frac{V^2-u^2/2}{A},\qquad
t_{\text{cruise}}=\frac{s_{\text{cruise}}}{V}.
$$

Reject a direction if its candidate is infeasible or has negative cruise distance. For each feasible direction, compute the switch times and keep the candidate with the shortest duration. With signed acceleration $a=dA$ and $w$ equal to the selected peak speed:

$$
t_1=\frac{w-u}{A},\qquad
t_2=t_1+t_{\text{cruise}},\qquad
T=t_2+\frac{w}{A}.
$$

The producer stores $(x_0,v_0,x_1,V,A,a,t_1,t_2,T)$. This is the only side that needs to search directions, take a square root, or derive switching times. It solves once per trajectory, not once per sample.

## Consumer: Evaluate a Requested Time

The consumer decodes the profile once, clamps the requested time to $[0,T]$, and selects a phase using $t_1$ and $t_2$. It does not repeat the producer's direction or peak-speed calculation.

For acceleration, $0\le t<t_1$:

$$
x(t)=x_0+v_0t+\frac{1}{2}at^2,\qquad
v(t)=v_0+at,\qquad
\alpha(t)=a.
$$

For cruise, $t_1\le t<t_2$, first define the state at the end of acceleration:

$$
x_1'=x_0+v_0t_1+\frac{1}{2}at_1^2,\qquad
v_p=v_0+at_1=dw.
$$

Here $v_p$ is the signed peak velocity in world coordinates; $w$ is the positive peak speed measured along the selected direction. Then:

$$
x(t)=x_1'+v_p(t-t_1),\qquad
v(t)=v_p,\qquad
\alpha(t)=0.
$$

For braking, $t_2\le t<T$, define $x_2'=x_1'+v_p(t_2-t_1)$ and $\tau=t-t_2$:

$$
x(t)=x_2'+v_p\tau-\frac{1}{2}a\tau^2,\qquad
v(t)=v_p-a\tau,\qquad
\alpha(t)=-a.
$$

For $t\ge T$, return the exact stable endpoint $(x_1,0,0)$. Thus each query requires only a few phase comparisons and the equation for that phase. No iteration, integration, or square root is needed on the consumer.

The consumer may cache $x_1'$, $w$, and $x_2'$ after decoding if it will evaluate many times. That adds three local doubles but does not change the 72-byte profile. Without that cache, it recomputes the small boundary expressions shown above for each query.

## Prototype Serialization

The repository's JSON file is a readable prototype handoff. JSON is larger than 72 bytes; the nine-double binary representation is the compact form. The Python producer and consumer are reference implementations of the calculations above, not requirements for the eventual client.

## Memory Tradeoff

A dense sample payload stores four float64 values per sample, or 32 bytes per sample. The fixed profile uses 72 bytes total, instead of $32N$ bytes for $N$ sampled points. For example, 1,000 dense samples take 32,000 bytes; the profile takes 72 bytes, about 99.8% less payload memory. In exchange, the client evaluates the requested state rather than reading a precomputed sample.

This comparison is about serialized payload size. A Python `TrajectoryProfile` instance has normal Python object overhead; use `to_bytes()` for the fixed-size representation passed to another process or client.