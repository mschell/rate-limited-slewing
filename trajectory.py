"""Generate bounded one-dimensional trajectories with stable endpoints."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct


_PROFILE_STRUCT = struct.Struct("<9d")


@dataclass(frozen=True, slots=True)
class TrajectoryPoint:
    time: float
    position: float
    velocity: float
    acceleration: float


@dataclass(frozen=True, slots=True)
class TrajectoryProfile:
    """Fixed-size profile: ``x0, v0, x1, vmax, amax, a, t1, t2, tend``."""

    start_position: float
    start_velocity: float
    target_position: float
    max_velocity: float
    max_acceleration: float
    signed_acceleration: float
    acceleration_end_time: float
    cruise_end_time: float
    duration: float

    def __post_init__(self) -> None:
        values = (
            self.start_position, self.start_velocity, self.target_position,
            self.max_velocity, self.max_acceleration, self.signed_acceleration,
            self.acceleration_end_time, self.cruise_end_time, self.duration,
        )
        if not all(math.isfinite(value) for value in values):
            raise ValueError("profile values must be finite")
        if self.max_velocity <= 0.0 or self.max_acceleration <= 0.0:
            raise ValueError("limits must be positive")
        if abs(self.start_velocity) > self.max_velocity:
            raise ValueError("start_velocity exceeds max_velocity")
        if not (0.0 <= self.acceleration_end_time <= self.cruise_end_time <= self.duration):
            raise ValueError("profile switching times must be ordered")

    def to_bytes(self) -> bytes:
        """Serialize to exactly 72 bytes: nine little-endian float64 values."""
        return _PROFILE_STRUCT.pack(
            self.start_position,
            self.start_velocity,
            self.target_position,
            self.max_velocity,
            self.max_acceleration,
            self.signed_acceleration,
            self.acceleration_end_time,
            self.cruise_end_time,
            self.duration,
        )

    @classmethod
    def from_bytes(cls, data: bytes | bytearray | memoryview) -> TrajectoryProfile:
        if len(data) != _PROFILE_STRUCT.size:
            raise ValueError("a trajectory profile must be exactly 72 bytes")
        return cls(*_PROFILE_STRUCT.unpack(data))

    def sample_at(self, time: float) -> TrajectoryPoint:
        """Evaluate position, velocity, and acceleration at one time."""
        if not math.isfinite(time):
            raise ValueError("time must be finite")
        time = min(max(time, 0.0), self.duration)

        if time < self.acceleration_end_time:
            position = (
                self.start_position + self.start_velocity * time
                + 0.5 * self.signed_acceleration * time**2
            )
            velocity = self.start_velocity + self.signed_acceleration * time
            return TrajectoryPoint(time, position, velocity, self.signed_acceleration)

        acceleration_position = (
            self.start_position
            + self.start_velocity * self.acceleration_end_time
            + 0.5 * self.signed_acceleration * self.acceleration_end_time**2
        )
        peak_velocity = (
            self.start_velocity
            + self.signed_acceleration * self.acceleration_end_time
        )
        if time < self.cruise_end_time:
            cruise_time = time - self.acceleration_end_time
            position = acceleration_position + peak_velocity * cruise_time
            return TrajectoryPoint(time, position, peak_velocity, 0.0)

        cruise_position = (
            acceleration_position
            + peak_velocity * (self.cruise_end_time - self.acceleration_end_time)
        )
        if time < self.duration:
            braking_time = time - self.cruise_end_time
            position = (
                cruise_position + peak_velocity * braking_time
                - 0.5 * self.signed_acceleration * braking_time**2
            )
            velocity = peak_velocity - self.signed_acceleration * braking_time
            return TrajectoryPoint(time, position, velocity, -self.signed_acceleration)

        return TrajectoryPoint(time, self.target_position, 0.0, 0.0)


def _profile_candidate(
    direction: int,
    distance: float,
    start_velocity: float,
    max_velocity: float,
    max_acceleration: float,
) -> tuple[float, int, float, float] | None:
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
    cruise_end_time = accelerate_time + cruise_time
    duration = cruise_end_time + decelerate_time
    return duration, direction, accelerate_time, cruise_end_time


def generate_trajectory(
    start_position: float,
    target_position: float,
    max_velocity: float,
    max_acceleration: float,
    start_velocity: float = 0.0,
) -> TrajectoryProfile:
    """Build a fixed-size trapezoidal-velocity profile.

    The returned wire payload is 72 bytes. Initial acceleration is zero and the
    terminal velocity and acceleration are zero. Samples can be evaluated with
    :meth:`TrajectoryProfile.sample_at` without storing a point array.
    """
    values = (start_position, target_position, max_velocity, max_acceleration, start_velocity)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("trajectory inputs must be finite")
    if max_velocity <= 0.0 or max_acceleration <= 0.0:
        raise ValueError("limits must be positive")
    if abs(start_velocity) > max_velocity:
        raise ValueError("start_velocity exceeds max_velocity")
    if start_position == target_position and start_velocity == 0.0:
        return TrajectoryProfile(
            start_position, 0.0, target_position, max_velocity, max_acceleration,
            0.0, 0.0, 0.0, 0.0,
        )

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
    duration, direction, acceleration_end_time, cruise_end_time = min(
        candidates, key=lambda candidate: candidate[0]
    )
    return TrajectoryProfile(
        start_position,
        start_velocity,
        target_position,
        max_velocity,
        max_acceleration,
        direction * max_acceleration,
        acceleration_end_time,
        cruise_end_time,
        duration,
    )