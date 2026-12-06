"""Generate bounded one-dimensional trajectories with stable endpoints."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TrajectoryPoint:
    time: float
    position: float
    velocity: float
    acceleration: float


def _profile_candidate(
    direction: int,
    distance: float,
    start_velocity: float,
    max_velocity: float,
    max_acceleration: float,
) -> tuple[float, list[tuple[float, float]]] | None:
    directed_velocity = direction * start_velocity
    directed_distance = direction * distance
    minimum_peak = max(0.0, directed_velocity)
    required_peak_squared = (
        max_acceleration * directed_distance + directed_velocity**2 / 2.0
    )
    if required_peak_squared < minimum_peak**2 - 1e-12:
        return None

    peak = math.sqrt(max(0.0, required_peak_squared))
    if peak > max_velocity:
        peak = max_velocity
        acceleration_distance = (
            peak**2 - directed_velocity**2 / 2.0
        ) / max_acceleration
        cruise_time = (directed_distance - acceleration_distance) / peak
        if cruise_time < -1e-12:
            return None
        cruise_time = max(0.0, cruise_time)
    else:
        peak = max(peak, minimum_peak)
        cruise_time = 0.0

    accelerate_time = (peak - directed_velocity) / max_acceleration
    decelerate_time = peak / max_acceleration
    phases = [
        (accelerate_time, direction * max_acceleration),
        (cruise_time, 0.0),
        (decelerate_time, -direction * max_acceleration),
    ]
    phases = [
        (duration, acceleration)
        for duration, acceleration in phases
        if duration > 1e-12
    ]
    return sum(duration for duration, _ in phases), phases


def generate_trajectory(
    start_position: float,
    target_position: float,
    max_velocity: float,
    max_acceleration: float,
    time_step: float,
    start_velocity: float = 0.0,
) -> list[TrajectoryPoint]:
    """Return samples from a trapezoidal-velocity trajectory.

    Acceleration is constant at ``-max_acceleration``, zero, or
    ``+max_acceleration`` within each phase. Initial velocity must be within its
    limit; the trajectory ends at the target with zero velocity and acceleration.
    """
    values = (start_position, target_position, max_velocity, max_acceleration,
              time_step, start_velocity)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("trajectory inputs must be finite")
    if max_velocity <= 0.0 or max_acceleration <= 0.0 or time_step <= 0.0:
        raise ValueError("limits and time_step must be positive")
    if abs(start_velocity) > max_velocity:
        raise ValueError("start_velocity exceeds max_velocity")
    if start_position == target_position and start_velocity == 0.0:
        return [TrajectoryPoint(0.0, target_position, 0.0, 0.0)]

    distance = target_position - start_position
    candidates = [
        candidate
        for direction in (-1, 1)
        if (candidate := _profile_candidate(
            direction, distance, start_velocity, max_velocity, max_acceleration
        )) is not None
    ]
    if not candidates:
        raise ValueError("could not find a trajectory within the given limits")
    duration, phases = min(candidates, key=lambda candidate: candidate[0])

    sample_times = {
        index * time_step for index in range(math.ceil(duration / time_step))
    }
    sample_times.add(duration)
    phase_ends: list[float] = []
    phase_end = 0.0
    for phase_duration, _ in phases:
        phase_end += phase_duration
        phase_ends.append(phase_end)
        sample_times.add(phase_end)

    points: list[TrajectoryPoint] = []
    for time in sorted(sample_times):
        if time >= duration:
            points.append(TrajectoryPoint(duration, target_position, 0.0, 0.0))
            continue

        position = start_position
        velocity = start_velocity
        elapsed = 0.0
        acceleration = 0.0
        for (phase_duration, phase_acceleration), phase_end in zip(phases, phase_ends):
            active_time = min(max(time - elapsed, 0.0), phase_duration)
            position += velocity * active_time + 0.5 * phase_acceleration * active_time**2
            velocity += phase_acceleration * active_time
            if time < phase_end:
                acceleration = phase_acceleration
                break
            elapsed = phase_end
        points.append(TrajectoryPoint(time, position, velocity, acceleration))
    return points