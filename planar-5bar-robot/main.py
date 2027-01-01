"""نقطه ورود اصلی پروژه ربات موازی ۵ میله‌ای صفحه‌ای (نسخه کامل ۱۰۰٪).

مراحل اجرای برنامه:
۱. بارگذاری پیکربندی هندسی (مقاله مرجع Chablat & Wenger 2007 یا مدل متقارن شماتیک)
۲. حل و نمایش نتایج سینماتیک مستقیم (FK)، معکوس (IK) و تحلیل ژاکوبین/تکینگی
۳. محاسبه فضای کاری و ذخیره نمودارهای فضای کار و فضای مفصل در پوشه outputs/
۴. مقایسه مسیر مستقیم (عبور از تکینگی) با مسیر ایمن A* درون یک ناحیه موازی (Aspect)
۵. ذخیره تصویر سه‌پنله مقایسه وضعیت‌های تکینگی و انیمیشن GIF با داشبورد تلمتری
۶. باز کردن پنجره گرافیکی تعاملی Matplotlib (مگر با فلگ --no-gui)

نمونه اجرا:
    python main.py                       # اجرای کامل همراه با پنجره تعاملی
    python main.py --no-gui              # تولید تمام نمودارها بدون باز کردن پنجره
    python main.py --config symmetric    # اجرا روی مدل متقارن شماتیک (L0=9, L1=6, L2=6)
    python main.py --skip-gif            # اجرای سریع‌تر بدون تولید فایل GIF
"""

from __future__ import annotations

import argparse
import math

from src import (
    DEFAULT_CONFIG,
    RobotConfig,
    analyze_singularity,
    forward_kinematics_all,
    inverse_kinematics_all,
    loop_closure_residual,
)


def _deg(rad: float) -> float:
    """تبدیل زاویه از رادیان به درجه برای خوانایی بیشتر خروجی ترمینال."""
    return math.degrees(rad)


def _select_config(preset: str) -> RobotConfig:
    """انتخاب پیکربندی هندسی بر اساس آرگومان خط فرمان."""
    if preset == "symmetric":
        return RobotConfig.symmetric(L0=9.0, L1=6.0, L2=6.0)
    return DEFAULT_CONFIG


def parse_args() -> argparse.Namespace:
    """تعریف و تجزیه آرگومان‌های خط فرمان."""
    parser = argparse.ArgumentParser(
        description="Planar 5-Bar Linkage Kinematics, Workspace, Singularity & Path Planning"
    )
    parser.add_argument(
        "--config",
        choices=("paper", "symmetric"),
        default="paper",
        help="Geometry preset: 'paper' (L0=9,L1=8,L2=5,L3=5,L4=8) or 'symmetric' (L0=9,L1=6,L2=6).",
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
    """هماهنگ‌سازی تمام ماژول‌های تحلیل، برنامه‌ریزی مسیر و بصری‌سازی ربات."""
    args = parse_args()
    cfg = _select_config(args.config)

    # در حالت بدون رابط گرافیکی، قبل از ایمپورت pyplot بک‌اند غیرتعاملی Agg تنظیم می‌شود
    if args.no_gui:
        from src.workspace import ensure_non_interactive_backend
        ensure_non_interactive_backend()

    from src.simulator import (
        launch_interactive_simulator,
        save_animation_gif,
        save_path_planning_comparison,
        save_singularity_states_snapshot,
    )
    from src.workspace import (
        compute_workspace,
        plot_joint_space_aspects,
        plot_workspace,
        summarize_aspects,
    )

    print(f"=== Planar 5-Bar Linkage | Full Suite (config={args.config}) ===")
    print(f"Geometry: L0={cfg.L0}, L1={cfg.L1}, L2={cfg.L2}, L3={cfg.L3}, L4={cfg.L4}")

    # ۱) تست سینماتیک مستقیم (FK) و تحلیل لحظه‌ای ژاکوبین و تکینگی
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

    # ۲) تست سینماتیک معکوس (IK) در چهار حالت کاری Mf1..Mf4
    target_x, target_y = 4.5, 8.0
    ik_solutions = inverse_kinematics_all(target_x, target_y, cfg)
    print(f"\n[IK + Working Modes] P=({target_x:.2f}, {target_y:.2f})")
    for sol in ik_solutions:
        sa = analyze_singularity(sol, cfg)
        print(
            f"  {sol.working_mode}: theta1={_deg(sol.theta1):.2f} deg, "
            f"theta2={_deg(sol.theta2):.2f} deg, aspect={sa.aspect_signature}"
        )

    # ۳) محاسبه و رسم فضای کاری دکارتی و فضای مفصل (شکل‌های ۹ تا ۱۲ مقاله)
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

    # ۴) تصویر مقایسه وضعیت‌های عادی، Type I و Type II
    snap_path = save_singularity_states_snapshot(cfg, workspace_data=ws_data)
    print(f"\n[Snapshot] Saved -> {snap_path}")

    # ۵) مقایسه برنامه‌ریزی مسیر عاری از تکینگی A* با خط مستقیم (فقط برای پیش‌فرض مقاله)
    if args.config == "paper":
        path_img, straight_ev, planned_ev = save_path_planning_comparison(cfg, workspace_data=ws_data)
        print(
            f"[Path Planning] Straight danger pts={len(straight_ev.danger_indices)}, "
            f"len={straight_ev.path_length:.2f}"
        )
        if planned_ev is not None:
            print(
                f"  A* safe path: free={planned_ev.is_singularity_free}, "
                f"len={planned_ev.path_length:.2f}, "
                f"min|det(A)|={planned_ev.min_det_a_margin:.3f}, "
                f"max cond(J)={planned_ev.max_cond_j:.2f}"
            )
        print(f"  Saved -> {path_img}")

    # ۶) تولید انیمیشن GIF حرکت ربات همراه با داشبورد تلمتری
    if not args.skip_gif:
        print("[Animation] Rendering GIF (outputs/simulation_animation.gif)...")
        gif_path = save_animation_gif(cfg, workspace_data=ws_data, num_frames=80, fps=20)
        print(f"[Animation] Saved -> {gif_path}")

    # ۷) باز کردن پنجره گرافیکی تعاملی (اسلایدرها، دکمه‌ها و کلیک برای IK)
    if not args.no_gui:
        print("\n[GUI] Launching interactive Matplotlib simulator window...")
        launch_interactive_simulator(cfg, workspace_data=ws_data)


if __name__ == "__main__":
    main()
