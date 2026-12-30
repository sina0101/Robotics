"""نقطه ورود اصلی پروژه ربات موازی ۵ میله‌ای صفحه‌ای (نسخه کامل گرافیکی).

امکانات:
- بارگذاری پارامترهای هندسی مطابق مقاله مرجع Chablat & Wenger (2007)
- محاسبه و چاپ نتایج FK، IK، بستار حلقه و تحلیل ژاکوبین/تکینگی
- تولید و ذخیره نمودار فضای کاری (outputs/workspace_analysis.png)
- تولید و ذخیره تصویر مقایسه وضعیت‌های تکینگی (outputs/simulation_snapshot.png)
- تولید و ذخیره انیمیشن زنده با داشبورد تلمتری (outputs/simulation_animation.gif)
- اجرای پنجره گرافیکی تعاملی Matplotlib (مگر با فلگ --no-gui)

نحوه اجرا:
    python main.py           # تولید خروجی‌ها + باز کردن پنجره تعاملی
    python main.py --no-gui  # فقط تولید و ذخیره فایل‌های تصویری در outputs/
"""

from __future__ import annotations

import argparse
import math

from src import (
    DEFAULT_CONFIG,
    analyze_singularity,
    forward_kinematics_all,
    inverse_kinematics_all,
    loop_closure_residual,
)


def _deg(rad: float) -> float:
    return math.degrees(rad)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Planar 5-Bar Linkage Kinematics, Workspace & Singularity Simulator"
    )
    parser.add_argument(
        "--no-gui",
        action="store_true",
        help="Run headlessly and save PNG/GIF outputs without opening an interactive window.",
    )
    parser.add_argument(
        "--skip-gif",
        action="store_true",
        help="Skip GIF generation for faster execution.",
    )
    parser.add_argument(
        "--resolution",
        type=int,
        default=140,
        help="Cartesian grid resolution for workspace computation (default: 140).",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    cfg = DEFAULT_CONFIG

    if args.no_gui:
        from src.workspace import ensure_non_interactive_backend
        ensure_non_interactive_backend()

    from src.simulator import (
        launch_interactive_simulator,
        save_animation_gif,
        save_singularity_states_snapshot,
    )
    from src.workspace import (
        compute_workspace,
        plot_joint_space_aspects,
        plot_workspace,
        summarize_aspects,
    )

    print("=== Planar 5-Bar Linkage | Full Graphical Suite ===")
    print(
        f"Geometry (Chablat & Wenger 2007): "
        f"L0={cfg.L0}, L1={cfg.L1}, L2={cfg.L2}, L3={cfg.L3}, L4={cfg.L4}"
    )

    # 1) تحلیل FK و تکینگی
    theta1_deg, theta2_deg = 100.0, 75.0
    fk_solutions = forward_kinematics_all(math.radians(theta1_deg), math.radians(theta2_deg), cfg)
    print(f"\n[FK + Singularity] theta1={theta1_deg:.1f} deg, theta2={theta2_deg:.1f} deg")
    for sol in fk_solutions:
        f1, f2 = loop_closure_residual(sol.theta1, sol.theta2, sol.p[0], sol.p[1], cfg)
        sa = analyze_singularity(sol, cfg)
        print(
            f"  mode={sol.assembly_mode:+d} ({sol.working_mode}) -> "
            f"P=({sol.p[0]:.3f}, {sol.p[1]:.3f}), res=({f1:.1e}, {f2:.1e}), "
            f"det(A)_norm={sa.det_a_norm:+.3f}, cond(J)={sa.cond_j:.2f}, "
            f"aspect={sa.aspect_signature}, type={sa.singularity_type.value}"
        )

    # 2) تحلیل IK در ۴ حالت کاری
    target_x, target_y = 4.5, 8.0
    ik_solutions = inverse_kinematics_all(target_x, target_y, cfg)
    print(f"\n[IK + Working Modes] P=({target_x:.2f}, {target_y:.2f})")
    for sol in ik_solutions:
        sa = analyze_singularity(sol, cfg)
        print(
            f"  {sol.working_mode}: theta1={_deg(sol.theta1):.2f} deg, "
            f"theta2={_deg(sol.theta2):.2f} deg, aspect={sa.aspect_signature}"
        )

    # 3) محاسبه و ترسیم فضای کاری و فضای مفصل (شکل‌های ۹ تا ۱۲ مقاله)
    print(f"\n[Workspace] Computing workspace grid ({args.resolution}x{args.resolution})...")
    ws_data = compute_workspace(cfg, resolution=args.resolution)
    ws_path = cfg.output_dir / "workspace_analysis.png"
    plot_workspace(ws_data, save_path=ws_path, show=False)
    print(f"  Reachable points: {len(ws_data.all_points)} | Saved -> {ws_path}")

    joint_path = cfg.output_dir / "joint_space_aspects.png"
    plot_joint_space_aspects(ws_data, save_path=joint_path, show=False)
    print(f"[Joint Space] Saved -> {joint_path}")

    print("\n[Table 1 Summary — Working Modes & det(A) Sign]")
    for wm_name, stats in summarize_aspects(ws_data).items():
        print(
            f"  {wm_name}: total={stats['total']:4d} | "
            f"det(A)>0: {stats['det_a_pos']:4d} | "
            f"det(A)<0: {stats['det_a_neg']:4d} | "
            f"near 0: {stats['det_a_zero']:2d}"
        )

    # 4) تصویر مقایسه‌ای وضعیت‌های عادی / Type I / Type II
    snap_path = save_singularity_states_snapshot(cfg, workspace_data=ws_data)
    print(f"[Snapshot] Saved -> {snap_path}")

    # 5) تولید انیمیشن GIF
    if not args.skip_gif:
        print("[Animation] Rendering GIF (outputs/simulation_animation.gif)...")
        gif_path = save_animation_gif(cfg, workspace_data=ws_data, num_frames=80, fps=20)
        print(f"[Animation] Saved -> {gif_path}")

    # 6) باز کردن پنجره گرافیکی تعاملی
    if not args.no_gui:
        print("\n[GUI] Launching interactive Matplotlib simulator window...")
        launch_interactive_simulator(cfg, workspace_data=ws_data)


if __name__ == "__main__":
    main()
