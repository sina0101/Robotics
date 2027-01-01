"""تست‌های واحد برای ماژول برنامه‌ریزی مسیر عاری از تکینگی (src/planner.py)."""

from __future__ import annotations

import unittest

from src import DEFAULT_CONFIG
from src.planner import (
    evaluate_cartesian_path,
    find_safest_working_mode_for_path,
    plan_singularity_free_path,
    plan_straight_path,
)


class TestPathPlanner(unittest.TestCase):
    def test_straight_path_detects_parallel_singularity_crossing(self) -> None:
        # در حالت کاری Mf1 این خط مستقیم از منحنی تکینگی داخلی det(A) = 0 عبور می‌کند
        start = (-1.5, 4.0)
        goal = (6.0, 4.0)
        ev = plan_straight_path(start, goal, working_mode="Mf1", config=DEFAULT_CONFIG, margin=0.06)
        self.assertTrue(ev.is_fully_reachable)
        self.assertFalse(ev.is_singularity_free)
        self.assertGreater(len(ev.danger_indices), 0)

    def test_astar_planner_finds_safe_path_within_single_aspect(self) -> None:
        # در حالت کاری Mf4 خط مستقیم از ۲۱ نقطه در باند خطر عبور می‌کند،
        # اما برنامه‌ریز A* مسیر پیوسته و عاری از تکینگی درون همان Aspect می‌یابد.
        start = (2.0, 10.0)
        goal = (8.5, 3.5)
        straight = plan_straight_path(start, goal, working_mode="Mf4", config=DEFAULT_CONFIG, margin=0.06)
        self.assertTrue(straight.is_fully_reachable)
        self.assertFalse(straight.is_singularity_free)
        self.assertGreater(len(straight.danger_indices), 0)

        planned = plan_singularity_free_path(
            start, goal, working_mode="Mf4", config=DEFAULT_CONFIG, grid_resolution=60, margin=0.06
        )
        self.assertIsNotNone(planned)
        assert planned is not None
        self.assertTrue(planned.is_fully_reachable)
        self.assertTrue(planned.is_aspect_consistent)
        self.assertTrue(planned.is_singularity_free)
        self.assertGreater(planned.min_det_a_margin, 0.06)
        self.assertGreater(planned.min_serial_margin, 0.06)

    def test_safest_working_mode_selection_for_clean_detour(self) -> None:
        start = (3.5, 8.2)
        goal = (5.8, 9.2)
        best = find_safest_working_mode_for_path(start, goal, config=DEFAULT_CONFIG, margin=0.06, grid_resolution=45)
        self.assertIsNotNone(best)
        assert best is not None
        self.assertTrue(best.is_singularity_free)
        self.assertTrue(best.is_aspect_consistent)
        self.assertGreater(best.path_length, 0.0)

    def test_planner_rejects_unreachable_and_invalid_inputs(self) -> None:
        self.assertIsNone(
            plan_singularity_free_path((100.0, 100.0), (0.0, 5.0), working_mode="Mf1", config=DEFAULT_CONFIG)
        )
        with self.assertRaises(ValueError):
            evaluate_cartesian_path([(4.5, 8.0)], working_mode="INVALID")
        with self.assertRaises(ValueError):
            plan_straight_path((0.0, 5.0), (1.0, 5.0), num_samples=1)


if __name__ == "__main__":
    unittest.main()
