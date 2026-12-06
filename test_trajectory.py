import unittest

from trajectory import generate_trajectory
import math


class GenerateTrajectoryTests(unittest.TestCase):
    def test_limits_and_stable_target(self) -> None:
        max_velocity = 1.4
        max_acceleration = 0.8
        points = generate_trajectory(
            start_position=-2.0,
            target_position=3.0,
            max_velocity=max_velocity,
            max_acceleration=max_acceleration,
            time_step=0.01,
        )

        self.assertAlmostEqual(points[0].position, -2.0)
        self.assertEqual(points[0].velocity, 0.0)
        self.assertLessEqual(max(abs(point.velocity) for point in points), max_velocity)
        self.assertLessEqual(
            max(abs(point.acceleration) for point in points), max_acceleration
        )
        self.assertAlmostEqual(points[-1].position, 3.0)
        self.assertEqual(points[-1].velocity, 0.0)
        self.assertEqual(points[-1].acceleration, 0.0)

    def test_nonzero_initial_velocity(self) -> None:
        points = generate_trajectory(0.0, 0.2, 1.0, 0.6, 0.02, start_velocity=0.5)

        self.assertAlmostEqual(points[0].velocity, 0.5)
        self.assertLessEqual(max(abs(point.velocity) for point in points), 1.0)
        self.assertLessEqual(max(abs(point.acceleration) for point in points), 0.6)
        self.assertAlmostEqual(points[-1].position, 0.2)
        self.assertEqual(points[-1].velocity, 0.0)
        self.assertEqual(points[-1].acceleration, 0.0)

    def test_rejects_out_of_range_initial_velocity(self) -> None:
        with self.assertRaises(ValueError):
            generate_trajectory(0.0, 1.0, 1.0, 1.0, 0.01, start_velocity=1.1)

    def test_acceleration_is_piecewise_constant_at_limit(self) -> None:
        max_acceleration = 0.7
        points = generate_trajectory(0.0, 4.0, 1.2, max_acceleration, 0.01)

        for point in points:
            self.assertTrue(
                math.isclose(point.acceleration, 0.0, abs_tol=1e-12)
                or math.isclose(abs(point.acceleration), max_acceleration, abs_tol=1e-12)
            )

    def test_short_move_can_reverse_initial_motion(self) -> None:
        points = generate_trajectory(0.0, 0.0, 1.0, 0.6, 0.01, start_velocity=0.5)

        self.assertAlmostEqual(points[-1].position, 0.0)
        self.assertEqual(points[-1].velocity, 0.0)
        self.assertLess(min(point.velocity for point in points), 0.0)

if __name__ == "__main__":
    unittest.main()