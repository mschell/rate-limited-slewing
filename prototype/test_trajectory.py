import math
import struct
import unittest

from trajectory import TrajectoryProfile, generate_trajectory


def _samples(profile: TrajectoryProfile, time_step: float) -> list:
    sample_count = math.ceil(profile.duration / time_step)
    times = {min(index * time_step, profile.duration) for index in range(sample_count + 1)}
    times.update((0.0, profile.acceleration_end_time, profile.cruise_end_time))
    return [profile.sample_at(time) for time in sorted(times)]


class GenerateTrajectoryTests(unittest.TestCase):
    def test_limits_and_stable_target(self) -> None:
        max_velocity = 1.4
        max_acceleration = 0.8
        profile = generate_trajectory(
            start_position=-2.0,
            target_position=3.0,
            max_velocity=max_velocity,
            max_acceleration=max_acceleration,
        )
        points = _samples(profile, 0.01)

        self.assertAlmostEqual(profile.sample_at(0.0).position, -2.0)
        self.assertEqual(points[0].velocity, 0.0)
        self.assertLessEqual(max(abs(point.velocity) for point in points), max_velocity)
        self.assertLessEqual(
            max(abs(point.acceleration) for point in points), max_acceleration
        )
        final = profile.sample_at(profile.duration)
        self.assertAlmostEqual(final.position, 3.0)
        self.assertEqual(final.velocity, 0.0)
        self.assertEqual(final.acceleration, 0.0)

    def test_nonzero_initial_velocity(self) -> None:
        profile = generate_trajectory(0.0, 0.2, 1.0, 0.6, start_velocity=0.5)
        points = _samples(profile, 0.02)

        self.assertAlmostEqual(points[0].velocity, 0.5)
        self.assertLessEqual(max(abs(point.velocity) for point in points), 1.0)
        self.assertLessEqual(max(abs(point.acceleration) for point in points), 0.6)
        final = profile.sample_at(profile.duration)
        self.assertAlmostEqual(final.position, 0.2)
        self.assertEqual(final.velocity, 0.0)
        self.assertEqual(final.acceleration, 0.0)

    def test_rejects_out_of_range_initial_velocity(self) -> None:
        with self.assertRaises(ValueError):
            generate_trajectory(0.0, 1.0, 1.0, 1.0, start_velocity=1.1)

    def test_acceleration_is_piecewise_constant_at_limit(self) -> None:
        max_acceleration = 0.7
        profile = generate_trajectory(0.0, 4.0, 1.2, max_acceleration)
        points = _samples(profile, 0.01)

        for point in points:
            self.assertTrue(
                math.isclose(point.acceleration, 0.0, abs_tol=1e-12)
                or math.isclose(abs(point.acceleration), max_acceleration, abs_tol=1e-12)
            )

    def test_short_move_can_reverse_initial_motion(self) -> None:
        profile = generate_trajectory(0.0, 0.0, 1.0, 0.6, start_velocity=0.5)
        points = _samples(profile, 0.01)

        final = profile.sample_at(profile.duration)
        self.assertAlmostEqual(final.position, 0.0)
        self.assertEqual(final.velocity, 0.0)
        self.assertLess(min(point.velocity for point in points), 0.0)

    def test_profile_is_under_80_bytes_and_round_trips(self) -> None:
        profile = generate_trajectory(1.0, 2.0, 1.0, 0.8)

        data = profile.to_bytes()
        self.assertEqual(len(data), struct.calcsize("<9d"))
        self.assertLess(len(data), 80)
        self.assertEqual(TrajectoryProfile.from_bytes(data), profile)
        self.assertEqual(
            struct.unpack("<9d", data),
            (
                profile.start_position,
                profile.start_velocity,
                profile.target_position,
                profile.max_velocity,
                profile.max_acceleration,
                profile.signed_acceleration,
                profile.acceleration_end_time,
                profile.cruise_end_time,
                profile.duration,
            ),
        )

    def test_json_round_trip_and_rejects_unknown_version(self) -> None:
        profile = generate_trajectory(1.0, 2.0, 1.0, 0.8)

        self.assertEqual(TrajectoryProfile.from_json(profile.to_json()), profile)
        with self.assertRaisesRegex(ValueError, "format or version"):
            TrajectoryProfile.from_json(
                '{"format":"rate-limited-slewing-profile","version":99,"profile":{}}'
            )

    def test_sample_at_switches_and_clamps_to_stable_endpoint(self) -> None:
        profile = generate_trajectory(2.0, 2.0, 1.0, 0.8)

        self.assertEqual(len(profile.to_bytes()), 72)
        self.assertEqual(profile.sample_at(0.0).position, 2.0)
        self.assertEqual(profile.sample_at(10.0).position, 2.0)
        self.assertEqual(profile.sample_at(10.0).velocity, 0.0)

if __name__ == "__main__":
    unittest.main()