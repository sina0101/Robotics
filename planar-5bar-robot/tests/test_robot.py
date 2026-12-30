"""تست‌های واحد پروژه ربات موازی ۵ میله‌ای صفحه‌ای.

شامل راستی‌آزمایی:
- معادلات بستار حلقه، سینماتیک مستقیم (FK) و معکوس (IK)
- تطابق با فرمول‌بندی حاصل‌ضرب نمایی (PoE) کتاب Modern Robotics (FKinSpace)
- ماتریس‌های ژاکوبین A/B با مشتق‌گیری عددی مرکزی (Finite Difference)
- طبقه‌بندی سه‌گانه نقاط تکینگی (Type I, Type II, Type III)
- مکان هندسی تحلیلی تکینگی موازی و خلاصه حالت‌های کاری فضای کار
"""

from __future__ import annotations

import math
import random
import unittest

import modern_robotics as mr
import numpy as np

from src import (
    DEFAULT_CONFIG,
    RobotConfig,
    SingularityType,
    WORKING_MODES,
    analyze_singularity,
    check_assembly_feasibility,
    det_2x2,
    forward_kinematics,
    forward_kinematics_all,
    inverse_kinematics,
    inverse_kinematics_all,
    loop_closure_residual,
    matmul_2x2,
    sample_parallel_singularity_locus,
    sample_serial_singularity_circles,
    singular_values_2x2,
)
from src.workspace import compute_workspace, summarize_aspects


def _poe_2r_end_effector(
    base_x: float,
    l_prox: float,
    l_dist: float,
    theta_prox: float,
    theta_rel: float,
) -> tuple[float, float]:
    """محاسبه موقعیت مجری نهایی یک بازوی 2R با استفاده از Modern Robotics (FKinSpace)."""
    m_home = np.array(
        [
            [1.0, 0.0, 0.0, base_x + l_prox + l_dist],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )
    q1 = np.array([base_x, 0.0, 0.0])
    q2 = np.array([base_x + l_prox, 0.0, 0.0])
    omega = np.array([0.0, 0.0, 1.0])
    s1 = np.concatenate([omega, np.cross(-omega, q1)])
    s2 = np.concatenate([omega, np.cross(-omega, q2)])
    slist = np.column_stack([s1, s2])
    t_end = mr.FKinSpace(m_home, slist, np.array([theta_prox, theta_rel]))
    return (float(t_end[0, 3]), float(t_end[1, 3]))


class TestPlanarFiveBarRobot(unittest.TestCase):
    def test_fk_ik_round_trip_and_loop_closure(self) -> None:
        rng = random.Random(42)
        for cfg in (DEFAULT_CONFIG, RobotConfig.symmetric(L0=9.0, L1=6.0, L2=6.0)):
            for _ in range(120):
                t1 = rng.uniform(-math.pi, math.pi)
                t2 = rng.uniform(-math.pi, math.pi)
                sols = forward_kinematics_all(t1, t2, cfg)
                self.assertEqual(bool(sols), check_assembly_feasibility(t1, t2, cfg))
                for s in sols:
                    f1, f2 = loop_closure_residual(s.theta1, s.theta2, s.p[0], s.p[1], cfg)
                    self.assertLess(abs(f1), 1e-10)
                    self.assertLess(abs(f2), 1e-10)

                    # تطابق با حاصل‌ضرب نمایی (FKinSpace) برای هر دو بازوی چپ و راست
                    px_l, py_l = _poe_2r_end_effector(0.0, cfg.L1, cfg.L2, s.theta1, s.theta3 - s.theta1)
                    px_r, py_r = _poe_2r_end_effector(cfg.L0, cfg.L3, cfg.L4, s.theta2, s.theta4 - s.theta2)
                    self.assertAlmostEqual(px_l, s.p[0], places=9)
                    self.assertAlmostEqual(py_l, s.p[1], places=9)
                    self.assertAlmostEqual(px_r, s.p[0], places=9)
                    self.assertAlmostEqual(py_r, s.p[1], places=9)

                    # تطابق علامت حالت کاری و رفت‌وبرگشت IK
                    s1, s2 = WORKING_MODES[s.working_mode]
                    b11 = cfg.L1 * cfg.L2 * math.sin(s.theta3 - s.theta1)
                    b22 = cfg.L3 * cfg.L4 * math.sin(s.theta4 - s.theta2)
                    if abs(b11) > 1e-6 and abs(b22) > 1e-6:
                        ik = inverse_kinematics(s.p[0], s.p[1], s1, s2, cfg)
                        self.assertIsNotNone(ik)
                        self.assertAlmostEqual(math.sin(ik.theta1 - s.theta1), 0.0, places=8)
                        self.assertAlmostEqual(math.cos(ik.theta1 - s.theta1), 1.0, places=8)
                        self.assertAlmostEqual(math.sin(ik.theta2 - s.theta2), 0.0, places=8)
                        self.assertAlmostEqual(math.cos(ik.theta2 - s.theta2), 1.0, places=8)

    def test_unreachable_and_joint_limits(self) -> None:
        self.assertEqual(inverse_kinematics_all(100.0, 100.0, DEFAULT_CONFIG), [])
        limited = RobotConfig(theta1_min=0.0, theta1_max=math.pi / 2.0)
        self.assertIsNone(forward_kinematics(-0.5, 1.0, config=limited))
        self.assertIsNotNone(forward_kinematics(0.5, 1.0, config=limited))

    def test_jacobian_matches_finite_difference(self) -> None:
        cfg = DEFAULT_CONFIG
        rng = random.Random(7)
        eps = 1e-7
        checked = 0
        for _ in range(80):
            t1 = rng.uniform(-math.pi, math.pi)
            t2 = rng.uniform(-math.pi, math.pi)
            for mode in (1, -1):
                s = forward_kinematics(t1, t2, mode, cfg)
                if s is None:
                    continue
                sa = analyze_singularity(s, cfg, tol=1e-3)
                if sa.is_singular or sa.matrix_j is None:
                    continue
                s1p = forward_kinematics(t1 + eps, t2, mode, cfg)
                s1m = forward_kinematics(t1 - eps, t2, mode, cfg)
                s2p = forward_kinematics(t1, t2 + eps, mode, cfg)
                s2m = forward_kinematics(t1, t2 - eps, mode, cfg)
                if None in (s1p, s1m, s2p, s2m):
                    continue
                dp_dt1 = ((s1p.p[0] - s1m.p[0]) / (2 * eps), (s1p.p[1] - s1m.p[1]) / (2 * eps))
                dp_dt2 = ((s2p.p[0] - s2m.p[0]) / (2 * eps), (s2p.p[1] - s2m.p[1]) / (2 * eps))
                j = sa.matrix_j
                self.assertLess(math.hypot(dp_dt1[0] - j[0][0], dp_dt1[1] - j[1][0]), 1e-5)
                self.assertLess(math.hypot(dp_dt2[0] - j[0][1], dp_dt2[1] - j[1][1]), 1e-5)
                aj = matmul_2x2(sa.matrix_a, j)
                for r in range(2):
                    for c in range(2):
                        self.assertAlmostEqual(aj[r][c], sa.matrix_b[r][c], places=8)
                smax, smin = singular_values_2x2(j)
                self.assertAlmostEqual(smax * smin, abs(det_2x2(j)), places=8)
                checked += 1
        self.assertGreater(checked, 20)

    def test_singularity_classifications_and_loci(self) -> None:
        cfg = DEFAULT_CONFIG
        tx = 8.0
        ty = math.sqrt((cfg.L1 + cfg.L2) ** 2 - tx ** 2)
        s_i = inverse_kinematics(tx, ty, 1, 1, cfg)
        self.assertIsNotNone(s_i)
        sa_i = analyze_singularity(s_i, cfg)
        self.assertEqual(sa_i.singularity_type, SingularityType.TYPE_I)
        self.assertEqual(sa_i.serial_leg, "left")

        self.assertEqual(len(sample_serial_singularity_circles(cfg)), 4)

        locus = sample_parallel_singularity_locus(cfg, num_theta=90)
        self.assertGreater(len(locus), 50)
        for px, py in locus[:20]:
            matched = False
            for s1, s2 in WORKING_MODES.values():
                cand = inverse_kinematics(px, py, s1, s2, cfg)
                if cand is not None and abs(analyze_singularity(cand, cfg).det_a_norm) < 1e-6:
                    matched = True
                    break
            self.assertTrue(matched)

        sym_cfg = RobotConfig.symmetric(L0=10.0, L1=3.0, L2=2.0)
        s_iii = forward_kinematics(0.0, math.pi, 1, sym_cfg)
        self.assertIsNotNone(s_iii)
        sa_iii = analyze_singularity(s_iii, sym_cfg)
        self.assertEqual(sa_iii.singularity_type, SingularityType.TYPE_III)
        self.assertEqual(sa_iii.aspect_signature, ("0", "0", "0"))

    def test_parallel_locus_symmetric_equal_distal_links(self) -> None:
        sym_cfg = RobotConfig.symmetric(L0=8.0, L1=6.0, L2=5.0)
        locus = sample_parallel_singularity_locus(sym_cfg, num_theta=36)
        self.assertGreater(len(locus), 0)
        # نقطه انطباق C == D باید دقیقاً در فاصله L2=5 از P باشد
        proj = 4.0
        h = math.sqrt(sym_cfg.L1 ** 2 - proj ** 2)
        m_pts = [(proj, h), (proj, -h)]
        on_folded_circle = sum(
            1
            for px, py in locus
            if any(abs(math.hypot(px - mx, py - my) - sym_cfg.L2) < 1e-6 for mx, my in m_pts)
        )
        self.assertGreater(on_folded_circle, 0)

    def test_workspace_summary(self) -> None:
        data = compute_workspace(DEFAULT_CONFIG, resolution=30, joint_resolution=25)
        self.assertGreater(len(data.all_points), 50)
        summary = summarize_aspects(data)
        self.assertEqual(set(summary.keys()), set(WORKING_MODES.keys()))
        for stats in summary.values():
            self.assertEqual(stats["total"], stats["det_a_pos"] + stats["det_a_neg"] + stats["det_a_zero"])
            self.assertGreater(stats["total"], 0)


if __name__ == "__main__":
    unittest.main()
