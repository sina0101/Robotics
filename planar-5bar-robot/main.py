"""نقطه ورود اصلی پروژه ربات موازی ۵ میله‌ای صفحه‌ای — فاز ۱ (حدود ۳۰٪).

این نسخه بخش‌های زیر را اجرا و اعتبارسنجی می‌کند:
- بارگذاری پارامترهای هندسی مطابق مقاله مرجع Chablat & Wenger (2007)
- حل سینماتیک مستقیم (FK) در دو حالت تجمیع (Assembly Modes)
- حل سینماتیک معکوس (IK) در چهار حالت کاری (Working Modes: Mf1..Mf4)
- بررسی دقت معادلات بستار حلقه F(theta, x) = 0

بخش‌های workspace.py، singularity.py و simulator.py در فازهای بعدی متصل می‌شوند.
"""

from __future__ import annotations

import math

from src import (
    DEFAULT_CONFIG,
    forward_kinematics_all,
    inverse_kinematics_all,
    loop_closure_residual,
)


def _deg(rad: float) -> float:
    return math.degrees(rad)


def run_phase1_demo() -> None:
    cfg = DEFAULT_CONFIG
    print("=== Planar 5-Bar Linkage | Phase 1 (Config + Kinematics) ===")
    print(
        f"Geometry (Chablat & Wenger 2007): "
        f"L0={cfg.L0}, L1={cfg.L1}, L2={cfg.L2}, L3={cfg.L3}, L4={cfg.L4}"
    )

    # 1) تست سینماتیک مستقیم (FK)
    theta1_deg, theta2_deg = 100.0, 75.0
    t1, t2 = math.radians(theta1_deg), math.radians(theta2_deg)
    fk_solutions = forward_kinematics_all(t1, t2, cfg)

    print(f"\n[FK] Input: theta1={theta1_deg:.1f} deg, theta2={theta2_deg:.1f} deg")
    print(f"Found {len(fk_solutions)} assembly mode(s):")
    for sol in fk_solutions:
        f1, f2 = loop_closure_residual(sol.theta1, sol.theta2, sol.p[0], sol.p[1], cfg)
        print(
            f"  mode={sol.assembly_mode:+d} ({sol.working_mode}) -> "
            f"P=({sol.p[0]:.4f}, {sol.p[1]:.4f}), "
            f"theta3={_deg(sol.theta3):.2f} deg, theta4={_deg(sol.theta4):.2f} deg, "
            f"residual=({f1:.2e}, {f2:.2e})"
        )

    # 2) تست سینماتیک معکوس (IK) برای یک نقطه هدف در فضای کاری
    target_x, target_y = 4.5, 8.0
    ik_solutions = inverse_kinematics_all(target_x, target_y, cfg)

    print(f"\n[IK] Target: P=({target_x:.2f}, {target_y:.2f})")
    print(f"Found {len(ik_solutions)} working mode(s):")
    for sol in ik_solutions:
        f1, f2 = loop_closure_residual(sol.theta1, sol.theta2, target_x, target_y, cfg)
        print(
            f"  {sol.working_mode} (assembly={sol.assembly_mode:+d}) -> "
            f"theta1={_deg(sol.theta1):.2f} deg, theta2={_deg(sol.theta2):.2f} deg, "
            f"residual=({f1:.2e}, {f2:.2e})"
        )

    print("\nPending modules for next phases: workspace.py, singularity.py, simulator.py")


if __name__ == "__main__":
    run_phase1_demo()
