"""Run example trajectory scenarios and plot their position, velocity, and acceleration."""

from __future__ import annotations

import argparse
from collections.abc import Sequence
import math
from pathlib import Path

import matplotlib.pyplot as plt

from trajectory import TrajectoryPoint, TrajectoryProfile, generate_trajectory


SCENARIOS: dict[str, dict[str, float]] = {
    "short": {
        "start": 0.0, "target": 1.0, "start_velocity": 0.0,
        "max_velocity": 1.0, "max_acceleration": 0.8,
    },
    "long": {
        "start": 0.0, "target": 8.0, "start_velocity": 0.0,
        "max_velocity": 1.5, "max_acceleration": 0.6,
    },
    "reverse": {
        "start": 3.0, "target": -2.0, "start_velocity": 0.0,
        "max_velocity": 1.2, "max_acceleration": 0.7,
    },
    "moving-start": {
        "start": 0.0, "target": 3.0, "start_velocity": 0.6,
        "max_velocity": 1.5, "max_acceleration": 0.8,
    },
    "return": {
        "start": 0.0, "target": 0.0, "start_velocity": 0.6,
        "max_velocity": 1.2, "max_acceleration": 0.7,
    },
}


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=SCENARIOS, default="short")
    parser.add_argument("--start", type=float, help="starting position")
    parser.add_argument("--target", type=float, help="target position")
    parser.add_argument("--start-velocity", type=float)
    parser.add_argument("--max-velocity", type=float)
    parser.add_argument("--max-acceleration", type=float)
    parser.add_argument("--time-step", type=float, default=0.02)
    profile_mode = parser.add_mutually_exclusive_group()
    profile_mode.add_argument(
        "--save-profile", type=Path,
        help="producer mode: write the generated profile as JSON",
    )
    profile_mode.add_argument(
        "--load-profile", type=Path,
        help="consumer mode: load a JSON profile instead of generating one",
    )
    parser.add_argument("--output", type=Path, help="save the plot to this image path")
    parser.add_argument("--no-show", action="store_true", help="save/print without opening a window")
    return parser.parse_args()


def _plot(points: Sequence[TrajectoryPoint], scenario: str,
          max_velocity: float, max_acceleration: float) -> None:
    times = [point.time for point in points]
    series = [
        ([point.position for point in points], "Position", "Position"),
        ([point.velocity for point in points], "Velocity", "Velocity"),
        ([point.acceleration for point in points], "Acceleration", "Acceleration"),
    ]
    figure, axes = plt.subplots(3, 1, sharex=True, figsize=(9, 8))
    for axis, (values, label, title) in zip(axes, series):
        axis.plot(times, values, color="#176b87", linewidth=2)
        axis.set_ylabel(label)
        axis.set_title(title, loc="left", fontsize=10)
        axis.grid(True, alpha=0.25)

    axes[1].axhline(max_velocity, color="#bd4b36", linestyle="--", linewidth=1)
    axes[1].axhline(-max_velocity, color="#bd4b36", linestyle="--", linewidth=1)
    axes[2].axhline(max_acceleration, color="#bd4b36", linestyle="--", linewidth=1)
    axes[2].axhline(-max_acceleration, color="#bd4b36", linestyle="--", linewidth=1)
    axes[-1].set_xlabel("Time (s)")
    figure.suptitle(f"Trajectory scenario: {scenario}")
    figure.tight_layout()


def _sample_for_plot(profile: TrajectoryProfile, time_step: float) -> list[TrajectoryPoint]:
    if not math.isfinite(time_step) or time_step <= 0.0:
        raise ValueError("time_step must be positive and finite")
    sample_count = math.ceil(profile.duration / time_step)
    times = {
        min(index * time_step, profile.duration)
        for index in range(sample_count + 1)
    }
    times.update((0.0, profile.acceleration_end_time, profile.cruise_end_time))
    return [profile.sample_at(time) for time in sorted(times)]


def main() -> None:
    args = _arguments()
    try:
        if args.load_profile:
            profile = TrajectoryProfile.from_json(
                args.load_profile.read_text(encoding="utf-8")
            )
            scenario = args.load_profile.stem
        else:
            parameters = SCENARIOS[args.scenario].copy()
            for argument, parameter in (
                ("start", "start"),
                ("target", "target"),
                ("start_velocity", "start_velocity"),
                ("max_velocity", "max_velocity"),
                ("max_acceleration", "max_acceleration"),
            ):
                value = getattr(args, argument)
                if value is not None:
                    parameters[parameter] = value
            profile = generate_trajectory(
                start_position=parameters["start"],
                target_position=parameters["target"],
                start_velocity=parameters["start_velocity"],
                max_velocity=parameters["max_velocity"],
                max_acceleration=parameters["max_acceleration"],
            )
            scenario = args.scenario
            if args.save_profile:
                args.save_profile.write_text(profile.to_json(), encoding="utf-8")
                print(f"Profile saved to {args.save_profile}")
        points = _sample_for_plot(profile, args.time_step)
    except (OSError, ValueError) as error:
        raise SystemExit(f"Invalid scenario: {error}") from error

    peak_velocity = max(abs(point.velocity) for point in points)
    peak_acceleration = max(abs(point.acceleration) for point in points)
    print(f"Scenario: {scenario}")
    print(f"Duration: {profile.duration:.3f} s")
    print(f"Peak velocity: {peak_velocity:.3f} / {profile.max_velocity:.3f}")
    print(f"Peak acceleration: {peak_acceleration:.3f} / {profile.max_acceleration:.3f}")
    print(f"Final position: {points[-1].position:.3f}")

    _plot(points, scenario, profile.max_velocity, profile.max_acceleration)
    if args.output:
        plt.savefig(args.output, dpi=150)
        print(f"Plot saved to {args.output}")
    if args.no_show:
        plt.close()
    else:
        plt.show()


if __name__ == "__main__":
    main()