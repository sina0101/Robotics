"""شبیه‌ساز گرافیکی و انیمیشن حرکت ربات موازی ۵ میله‌ای صفحه‌ای با Matplotlib.

قابلیت‌ها:
- نمایش ساختار هندسی ربات (پایه L0، بازوهای L1..L4، مفاصل محرک/پسیو و مجری نهایی P)
- نمایش فضای کاری، دایره‌های تکینگی نوع اول (Type I) و مکان هندسی تکینگی نوع دوم (Type II)
- تغییر رنگ پویای لینک‌ها و نمایش هشدار گرافیکی در نزدیکی نقاط تکینگی
- نمودار زنده مقادیر det(A) نرمال‌شده و کمینه |sin(θ3-θ1)| و |sin(θ4-θ2)|
- پنجره تعاملی با اسلایدرهای θ1، θ2، دکمه Play/Pause و تغییر حالت تجمیع (+1/-1)
- ذخیره تصویر مقایسه وضعیت‌ها (PNG) و انیمیشن (GIF) در پوشه outputs/
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import numpy as np

from .config import DEFAULT_CONFIG, Point2D, RobotConfig
from .kinematics import (
    BranchSign,
    KinematicsResult,
    forward_kinematics,
    inverse_kinematics,
)
from .singularity import (
    SingularityAnalysis,
    SingularityType,
    analyze_singularity,
    sample_parallel_singularity_locus,
    sample_serial_singularity_circles,
)
from .workspace import WorkspaceData
from .planner import PathEvaluation, plan_singularity_free_path, plan_straight_path

COLOR_NORMAL_PROX = "#2563eb"
COLOR_NORMAL_DIST = "#0ea5e9"
COLOR_TYPE_I = "#f59e0b"
COLOR_TYPE_II = "#dc2626"
COLOR_BASE = "#334155"


@dataclass(frozen=True)
class TrajectoryFrame:
    """یک فریم معتبر از مسیر حرکت ربات شامل حالت سینماتیکی و تحلیل تکینگی."""

    index: int
    state: KinematicsResult
    analysis: SingularityAnalysis


def _status_color(s_type: SingularityType) -> str:
    if s_type in (SingularityType.TYPE_II, SingularityType.TYPE_III):
        return COLOR_TYPE_II
    if s_type is SingularityType.TYPE_I:
        return COLOR_TYPE_I
    return COLOR_NORMAL_PROX


def _status_label(sa: SingularityAnalysis) -> str:
    if sa.singularity_type is SingularityType.TYPE_III:
        return "WARNING: TYPE III (COMBINED SINGULARITY)"
    if sa.singularity_type is SingularityType.TYPE_II:
        return "WARNING: TYPE II (PARALLEL / INTERNAL)"
    if sa.singularity_type is SingularityType.TYPE_I:
        return f"WARNING: TYPE I (SERIAL - {sa.serial_leg.upper()})"
    return "STATUS: NORMAL"


def build_joint_trajectory(
    config: RobotConfig = DEFAULT_CONFIG,
    num_frames: int = 120,
    assembly_mode: BranchSign = 1,
    warning_tol: float = 0.08,
) -> list[TrajectoryFrame]:
    """تولید مسیر نرم در فضای مفصل که از نواحی عادی و نزدیک تکینگی عبور می‌کند."""
    frames: list[TrajectoryFrame] = []
    for i in range(num_frames):
        phase = 2.0 * math.pi * i / num_frames
        t1 = math.radians(92.0 + 48.0 * math.sin(phase))
        t2 = math.radians(88.0 + 62.0 * math.cos(phase))
        state = forward_kinematics(t1, t2, assembly_mode=assembly_mode, config=config)
        if state is None:
            continue
        sa = analyze_singularity(state, config=config, tol=warning_tol)
        frames.append(TrajectoryFrame(index=len(frames), state=state, analysis=sa))
    return frames


def build_cartesian_circle_trajectory(
    center: Point2D | None = None,
    radius: float = 2.6,
    sigma1: BranchSign = 1,
    sigma2: BranchSign = 1,
    config: RobotConfig = DEFAULT_CONFIG,
    num_frames: int = 120,
    warning_tol: float = 0.08,
) -> list[TrajectoryFrame]:
    """تولید مسیر دایره‌ای در فضای کار با استفاده از IK در یک حالت کاری مشخص."""
    cx, cy = (config.L0 / 2.0, 7.6) if center is None else center
    frames: list[TrajectoryFrame] = []
    for i in range(num_frames):
        angle = 2.0 * math.pi * i / num_frames
        x = cx + radius * math.cos(angle)
        y = cy + radius * math.sin(angle)
        state = inverse_kinematics(x, y, sigma1=sigma1, sigma2=sigma2, config=config)
        if state is None:
            continue
        sa = analyze_singularity(state, config=config, tol=warning_tol)
        frames.append(TrajectoryFrame(index=len(frames), state=state, analysis=sa))
    return frames


def _draw_background(
    ax: Any,
    config: RobotConfig,
    workspace_data: WorkspaceData | None = None,
    parallel_locus: np.ndarray | None = None,
) -> None:
    """رسم پس‌زمینه شامل فضای کاری، دایره‌های Type I و منحنی Type II."""
    ax.set_facecolor("#ffffff")
    if workspace_data is not None and workspace_data.all_points.size > 0:
        ax.scatter(
            workspace_data.all_points[:, 0],
            workspace_data.all_points[:, 1],
            s=3.5,
            color="#dbeafe",
            alpha=0.7,
            edgecolors="none",
            zorder=1,
        )

    theta = np.linspace(0.0, 2.0 * np.pi, 360)
    for idx, (center, r, _name) in enumerate(sample_serial_singularity_circles(config)):
        if r <= 0.0:
            continue
        ax.plot(
            center[0] + r * np.cos(theta),
            center[1] + r * np.sin(theta),
            linestyle="--",
            linewidth=0.95,
            color="#0284c7",
            alpha=0.45,
            zorder=2,
            label="Type I: det(B)=0" if idx == 0 else None,
        )

    locus = (
        parallel_locus
        if parallel_locus is not None
        else (
            workspace_data.parallel_locus
            if workspace_data is not None
            else np.array(sample_parallel_singularity_locus(config, num_theta=360), dtype=float)
        )
    )
    if locus.size > 0:
        ax.scatter(
            locus[:, 0],
            locus[:, 1],
            s=3.5,
            color="#dc2626",
            alpha=0.7,
            zorder=2,
            label="Type II: det(A)=0",
        )

    # لینک پایه ثابت A -> B
    ax.plot(
        [config.base_left[0], config.base_right[0]],
        [config.base_left[1], config.base_right[1]],
        color=COLOR_BASE,
        linewidth=4.0,
        solid_capstyle="round",
        zorder=3,
    )
    ax.scatter(
        [config.base_left[0], config.base_right[0]],
        [config.base_left[1], config.base_right[1]],
        s=70,
        color="#0f172a",
        edgecolors="#f8fafc",
        linewidths=1.2,
        zorder=6,
    )
    ax.annotate("A", xy=config.base_left, xytext=(-1.1, -1.3), fontsize=9.5, fontweight="bold", color="#0f172a")
    ax.annotate("B", xy=config.base_right, xytext=(config.base_right[0] + 0.4, -1.3), fontsize=9.5, fontweight="bold", color="#0f172a")

    y_lim = max(config.L1 + config.L2, config.L3 + config.L4) + 1.5
    ax.set_xlim(-config.L1 - config.L2 - 1.5, config.L0 + config.L3 + config.L4 + 1.5)
    ax.set_ylim(-y_lim * 0.65, y_lim)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", linewidth=0.65, alpha=0.5, color="#94a3b8")


def _draw_robot_pose(
    ax: Any,
    state: KinematicsResult,
    sa: SingularityAnalysis,
) -> None:
    """رسم یک پیکربندی کامل از ربات با رنگ‌بندی پویا بر اساس نوع تکینگی."""
    is_par = sa.is_parallel_singular
    is_ser = sa.is_serial_singular

    prox_left_col = COLOR_TYPE_I if (is_ser and sa.serial_leg in ("left", "both")) else COLOR_NORMAL_PROX
    prox_right_col = COLOR_TYPE_I if (is_ser and sa.serial_leg in ("right", "both")) else COLOR_NORMAL_PROX
    dist_col = COLOR_TYPE_II if is_par else (COLOR_TYPE_I if is_ser else COLOR_NORMAL_DIST)
    ee_col = _status_color(sa.singularity_type)

    ax.plot([state.a[0], state.c[0]], [state.a[1], state.c[1]], color=prox_left_col, linewidth=4.2, solid_capstyle="round", zorder=4)
    ax.plot([state.b[0], state.d[0]], [state.b[1], state.d[1]], color=prox_right_col, linewidth=4.2, solid_capstyle="round", zorder=4)
    ax.plot([state.c[0], state.p[0]], [state.c[1], state.p[1]], color=dist_col, linewidth=3.4, solid_capstyle="round", zorder=4)
    ax.plot([state.d[0], state.p[0]], [state.d[1], state.p[1]], color=dist_col, linewidth=3.4, solid_capstyle="round", zorder=4)

    ax.scatter([state.c[0], state.d[0]], [state.c[1], state.d[1]], s=52, color="#ffffff", edgecolors="#0f172a", linewidths=1.4, zorder=5)
    ax.scatter([state.p[0]], [state.p[1]], s=95, color=ee_col, edgecolors="#0f172a", linewidths=1.5, zorder=7)
    ax.annotate("P", xy=state.p, xytext=(state.p[0] + 0.55, state.p[1] + 0.45), fontsize=9.5, fontweight="bold", color=ee_col)


def save_singularity_states_snapshot(
    config: RobotConfig = DEFAULT_CONFIG,
    workspace_data: WorkspaceData | None = None,
    save_path: Path | str | None = None,
) -> Path:
    """ذخیره تصویر مقایسه‌ای سه‌پنله: حالت عادی، تکینگی مرزی (Type I) و تکینگی داخلی (Type II)."""
    import matplotlib.pyplot as plt

    out_path = Path(save_path) if save_path is not None else config.output_dir / "simulation_snapshot.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    # ۱) حالت عادی
    s_norm = forward_kinematics(math.radians(100.0), math.radians(75.0), 1, config)
    # ۲) حالت Type I (بازوی چپ کاملاً باز)
    tx = 8.0
    ty = math.sqrt((config.L1 + config.L2) ** 2 - tx ** 2)
    s_t1 = inverse_kinematics(tx, ty, 1, 1, config)
    # ۳) حالت Type II (انتخاب نقطه واقعی روی منحنی تکینگی موازی با y > 2)
    locus = sample_parallel_singularity_locus(config, num_theta=360)
    s_t2 = None
    for px, py in locus:
        if py > 4.0 and 0.5 < px < config.L0 - 0.5:
            for s1 in (1, -1):
                for s2 in (1, -1):
                    cand = inverse_kinematics(px, py, s1, s2, config)
                    if cand is None:
                        continue
                    sa_cand = analyze_singularity(cand, config, tol=1e-3)
                    if sa_cand.is_parallel_singular:
                        s_t2 = cand
                        break
                if s_t2 is not None:
                    break
        if s_t2 is not None:
            break

    cases = [
        ("Normal Configuration", s_norm),
        ("Type I — Serial / Boundary (det(B)=0)", s_t1),
        ("Type II — Parallel / Internal (det(A)=0)", s_t2),
    ]

    fig, axes = plt.subplots(1, 3, figsize=(15.5, 5.4), facecolor="#f8fafc")
    locus_arr = np.array(locus, dtype=float) if locus else np.empty((0, 2), dtype=float)

    for ax, (title, state) in zip(axes, cases):
        _draw_background(ax, config, workspace_data=workspace_data, parallel_locus=locus_arr)
        if state is not None:
            sa = analyze_singularity(state, config, tol=5e-3)
            _draw_robot_pose(ax, state, sa)
            badge_col = _status_color(sa.singularity_type)
            info = (
                f"P = ({state.p[0]:.2f}, {state.p[1]:.2f})\n"
                f"Mode: {state.working_mode} | Aspect: {sa.aspect_signature}\n"
                f"det(A) norm = {sa.det_a_norm:+.3f} | cond(J) = "
                f"{f'{sa.cond_j:.2f}' if math.isfinite(sa.cond_j) else 'inf'}"
            )
            ax.text(
                0.03,
                0.97,
                info,
                transform=ax.transAxes,
                va="top",
                ha="left",
                fontsize=7.8,
                family="monospace",
                bbox={"boxstyle": "round,pad=0.35", "facecolor": "#f8fafc", "edgecolor": badge_col, "alpha": 0.94, "linewidth": 1.3},
            )
        ax.set_title(title, fontsize=10.2, fontweight="bold", color="#0f172a", pad=8)
        ax.set_xlabel("X", fontsize=9)
        ax.set_ylabel("Y", fontsize=9)
        ax.tick_params(labelsize=8)

    fig.suptitle(
        "Planar 5-Bar Linkage — Kinematic States & Singularity Warnings",
        fontsize=13,
        fontweight="bold",
        color="#0f172a",
        y=0.98,
    )
    fig.subplots_adjust(top=0.86, left=0.06, right=0.97, bottom=0.10)
    fig.savefig(out_path, dpi=180, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    return out_path


def save_animation_gif(
    config: RobotConfig = DEFAULT_CONFIG,
    workspace_data: WorkspaceData | None = None,
    save_path: Path | str | None = None,
    num_frames: int = 80,
    fps: int = 20,
    warning_tol: float = 0.08,
) -> Path:
    """تولید و ذخیره انیمیشن حرکت ربات با داشبورد زنده تلمتری به صورت GIF."""
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.gridspec import GridSpec
    import matplotlib.pyplot as plt

    out_path = Path(save_path) if save_path is not None else config.output_dir / "simulation_animation.gif"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    frames = build_joint_trajectory(config, num_frames=num_frames, assembly_mode=1, warning_tol=warning_tol)
    if not frames:
        raise RuntimeError("هیچ فریم معتبری برای تولید انیمیشن ساخته نشد.")

    fig = plt.figure(figsize=(11.5, 6.0), facecolor="#f8fafc")
    gs = GridSpec(2, 2, figure=fig, width_ratios=[1.55, 1.0], wspace=0.25, hspace=0.35)
    ax_robot = fig.add_subplot(gs[:, 0])
    ax_det = fig.add_subplot(gs[0, 1])
    ax_ser = fig.add_subplot(gs[1, 1])

    _draw_background(ax_robot, config, workspace_data=workspace_data)
    ax_robot.set_title("Planar 5-Bar Linkage Live Simulation", fontsize=11.5, fontweight="bold", color="#0f172a", pad=10)
    ax_robot.set_xlabel("X", fontsize=9.5)
    ax_robot.set_ylabel("Y", fontsize=9.5)
    ax_robot.legend(loc="lower right", fontsize=8, framealpha=0.9)

    (line_l1,) = ax_robot.plot([], [], linewidth=4.4, solid_capstyle="round", zorder=4)
    (line_l3,) = ax_robot.plot([], [], linewidth=4.4, solid_capstyle="round", zorder=4)
    (line_l2,) = ax_robot.plot([], [], linewidth=3.4, solid_capstyle="round", zorder=4)
    (line_l4,) = ax_robot.plot([], [], linewidth=3.4, solid_capstyle="round", zorder=4)
    (line_trace,) = ax_robot.plot([], [], linewidth=1.6, color="#6366f1", alpha=0.65, zorder=3)
    joints_cd = ax_robot.scatter([], [], s=52, color="#ffffff", edgecolors="#0f172a", linewidths=1.4, zorder=5)
    joint_p = ax_robot.scatter([], [], s=95, edgecolors="#0f172a", linewidths=1.5, zorder=7)
    status_text = ax_robot.text(
        0.02,
        0.97,
        "",
        transform=ax_robot.transAxes,
        va="top",
        ha="left",
        fontsize=8.2,
        family="monospace",
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "#f8fafc", "alpha": 0.94, "linewidth": 1.4},
    )

    idxs = np.array([f.index for f in frames])
    det_norms = np.array([f.analysis.det_a_norm for f in frames])
    min_ser = np.array([min(abs(f.analysis.b11_norm), abs(f.analysis.b22_norm)) for f in frames])
    trace_x = np.array([f.state.p[0] for f in frames])
    trace_y = np.array([f.state.p[1] for f in frames])

    # نمودار بالا راست: det(A) نرمال‌شده (تشخیص Type II)
    ax_det.set_facecolor("#ffffff")
    ax_det.plot(idxs, det_norms, color="#dc2626", linewidth=1.6)
    ax_det.axhline(0.0, color="#0f172a", linestyle="--", linewidth=0.9, alpha=0.7)
    ax_det.axhspan(-warning_tol, warning_tol, color="#fecaca", alpha=0.55)
    det_marker = ax_det.scatter([], [], s=45, color="#dc2626", zorder=5)
    ax_det.set_ylim(-1.08, 1.08)
    ax_det.set_title("det(A) / (L2·L4)  [Parallel Singularity]", fontsize=9.5, fontweight="bold")
    ax_det.grid(True, linestyle=":", alpha=0.5)

    # نمودار پایین راست: کمینه |sin(θ3-θ1)| و |sin(θ4-θ2)| (تشخیص Type I)
    ax_ser.set_facecolor("#ffffff")
    ax_ser.plot(idxs, min_ser, color="#f59e0b", linewidth=1.6)
    ax_ser.axhline(warning_tol, color="#d97706", linestyle="--", linewidth=0.9, alpha=0.8)
    ax_ser.axhspan(0.0, warning_tol, color="#fde68a", alpha=0.55)
    ser_marker = ax_ser.scatter([], [], s=45, color="#d97706", zorder=5)
    ax_ser.set_ylim(-0.03, 1.05)
    ax_ser.set_xlabel("Frame", fontsize=9)
    ax_ser.set_title("min(|B11|, |B22|) norm  [Serial Singularity]", fontsize=9.5, fontweight="bold")
    ax_ser.grid(True, linestyle=":", alpha=0.5)

    def _update(i: int):
        f = frames[i]
        s, sa = f.state, f.analysis
        col = _status_color(sa.singularity_type)
        dist_col = COLOR_TYPE_II if sa.is_parallel_singular else (COLOR_TYPE_I if sa.is_serial_singular else COLOR_NORMAL_DIST)

        line_l1.set_data([s.a[0], s.c[0]], [s.a[1], s.c[1]])
        line_l1.set_color(COLOR_TYPE_I if (sa.is_serial_singular and sa.serial_leg in ("left", "both")) else COLOR_NORMAL_PROX)
        line_l3.set_data([s.b[0], s.d[0]], [s.b[1], s.d[1]])
        line_l3.set_color(COLOR_TYPE_I if (sa.is_serial_singular and sa.serial_leg in ("right", "both")) else COLOR_NORMAL_PROX)
        line_l2.set_data([s.c[0], s.p[0]], [s.c[1], s.p[1]])
        line_l2.set_color(dist_col)
        line_l4.set_data([s.d[0], s.p[0]], [s.d[1], s.p[1]])
        line_l4.set_color(dist_col)
        line_trace.set_data(trace_x[: i + 1], trace_y[: i + 1])

        joints_cd.set_offsets(np.array([s.c, s.d]))
        joint_p.set_offsets(np.array([s.p]))
        joint_p.set_facecolor(col)

        status_text.set_text(
            f"{_status_label(sa)}\n"
            f"P = ({s.p[0]:.2f}, {s.p[1]:.2f}) | {s.working_mode} {sa.aspect_signature}\n"
            f"det(A)={sa.det_a_norm:+.3f} | cond(J)="
            f"{f'{sa.cond_j:.2f}' if math.isfinite(sa.cond_j) else 'inf'}"
        )
        status_text.get_bbox_patch().set_edgecolor(col)

        det_marker.set_offsets(np.array([[f.index, det_norms[i]]]))
        ser_marker.set_offsets(np.array([[f.index, min_ser[i]]]))
        return line_l1, line_l2, line_l3, line_l4, line_trace, joints_cd, joint_p, status_text, det_marker, ser_marker

    anim = FuncAnimation(fig, _update, frames=len(frames), interval=int(1000 / fps), blit=False)
    anim.save(out_path, writer=PillowWriter(fps=fps))
    plt.close(fig)
    return out_path


def save_path_planning_comparison(
    config: RobotConfig = DEFAULT_CONFIG,
    workspace_data: WorkspaceData | None = None,
    save_path: Path | str | None = None,
    start: Point2D = (2.0, 10.0),
    goal: Point2D = (8.5, 3.5),
    working_mode: str = "Mf4",
    margin: float = 0.06,
    grid_resolution: int = 60,
) -> tuple[Path, PathEvaluation, PathEvaluation | None]:
    """ترسیم مقایسه مسیر مستقیم (خطرناک) با مسیر عاری از تکینگی A* درون یک Aspect.

    خروجی شامل دو پنل است:
    - چپ: ناحیه موازی (Aspect) حالت کاری منتخب همراه با هر دو مسیر روی صفحه XY
    - راست: مقایسه عددی حاشیه |det(A)| نرمال‌شده و کمینه |B_ii| در طول مسیر
    """
    from matplotlib.gridspec import GridSpec
    import matplotlib.pyplot as plt

    out_path = Path(save_path) if save_path is not None else config.output_dir / "path_planning_comparison.png"
    out_path.parent.mkdir(parents=True, exist_ok=True)

    straight = plan_straight_path(start, goal, working_mode=working_mode, config=config, num_samples=90, margin=margin)
    planned = plan_singularity_free_path(
        start, goal, working_mode=working_mode, config=config, grid_resolution=grid_resolution, margin=margin
    )

    fig = plt.figure(figsize=(13.2, 6.2), facecolor="#f8fafc")
    gs = GridSpec(2, 2, figure=fig, width_ratios=[1.35, 1.0], wspace=0.25, hspace=0.36)
    ax_map = fig.add_subplot(gs[:, 0])
    ax_deta = fig.add_subplot(gs[0, 1])
    ax_ser = fig.add_subplot(gs[1, 1])

    # پس‌زمینه ناحیه موازی حالت کاری منتخب
    ax_map.set_facecolor("#ffffff")
    if workspace_data is not None:
        pts = workspace_data.by_working_mode[working_mode]
        signs = workspace_data.det_a_signs[working_mode]
        if pts.size > 0:
            ax_map.scatter(pts[signs > 0, 0], pts[signs > 0, 1], s=4.0, color="#bbf7d0", alpha=0.75, edgecolors="none", label="det(A) > 0")
            ax_map.scatter(pts[signs < 0, 0], pts[signs < 0, 1], s=4.0, color="#fed7aa", alpha=0.75, edgecolors="none", label="det(A) < 0")
    _draw_background(ax_map, config, workspace_data=None)

    # رسم مسیر مستقیم (مبنای مقایسه) و نقاط خطرناک آن
    st_arr = np.array(straight.points, dtype=float)
    ax_map.plot(st_arr[:, 0], st_arr[:, 1], linestyle="--", linewidth=2.2, color="#dc2626", zorder=5, label="Naive straight path")
    if straight.danger_indices:
        d_pts = st_arr[straight.danger_indices]
        ax_map.scatter(d_pts[:, 0], d_pts[:, 1], s=26, color="#991b1b", marker="x", linewidths=1.3, zorder=6, label="Danger zone points")

    # رسم مسیر ایمن A* درون یک Aspect
    if planned is not None:
        pl_arr = np.array(planned.points, dtype=float)
        ax_map.plot(pl_arr[:, 0], pl_arr[:, 1], linewidth=2.8, color="#059669", zorder=6, label="A* singularity-free path")

    # نقاط شروع و هدف
    ax_map.scatter([start[0]], [start[1]], s=95, color="#2563eb", edgecolors="#ffffff", linewidths=1.5, zorder=8)
    ax_map.scatter([goal[0]], [goal[1]], s=95, color="#7c3aed", edgecolors="#ffffff", linewidths=1.5, zorder=8)
    ax_map.annotate("Start", xy=start, xytext=(start[0] - 1.8, start[1] + 0.65), fontsize=9, fontweight="bold", color="#1e3a8a")
    ax_map.annotate("Goal", xy=goal, xytext=(goal[0] + 0.45, goal[1] + 0.35), fontsize=9, fontweight="bold", color="#5b21b6")

    ax_map.set_xlim(-3.5, config.L0 + 5.5)
    ax_map.set_ylim(-2.5, 13.0)
    ax_map.set_title(f"Working Mode {working_mode} — Safe Detour vs. Straight Line", fontsize=11, fontweight="bold", color="#0f172a", pad=8)
    ax_map.set_xlabel("X", fontsize=9.5)
    ax_map.set_ylabel("Y", fontsize=9.5)
    ax_map.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

    # نمودار بالا راست: مقایسه |det(A)| نرمال‌شده
    t_st = np.linspace(0.0, 1.0, len(straight.points))
    st_deta = np.array([0.0 if a is None else abs(a.det_a_norm) for a in straight.analyses])
    st_ser = np.array([0.0 if a is None else min(abs(a.b11_norm), abs(a.b22_norm)) for a in straight.analyses])

    ax_deta.set_facecolor("#ffffff")
    ax_deta.axhspan(0.0, margin, color="#fecaca", alpha=0.6, label=f"Danger band (≤ {margin:.2f})")
    ax_deta.plot(t_st, st_deta, "--", color="#dc2626", linewidth=1.8, label="Straight path")
    if planned is not None:
        t_pl = np.linspace(0.0, 1.0, len(planned.points))
        pl_deta = np.array([0.0 if a is None else abs(a.det_a_norm) for a in planned.analyses])
        pl_ser = np.array([0.0 if a is None else min(abs(a.b11_norm), abs(a.b22_norm)) for a in planned.analyses])
        ax_deta.plot(t_pl, pl_deta, color="#059669", linewidth=2.2, label="A* safe path")
    ax_deta.set_ylim(0.0, 1.05)
    ax_deta.set_ylabel("|sin(θ4 - θ3)|", fontsize=9)
    ax_deta.set_title("Parallel Singularity Margin  |det(A)| / (L2·L4)", fontsize=9.8, fontweight="bold")
    ax_deta.grid(True, linestyle=":", alpha=0.55)
    ax_deta.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

    # نمودار پایین راست: مقایسه کمینه |B_ii| نرمال‌شده
    ax_ser.set_facecolor("#ffffff")
    ax_ser.axhspan(0.0, margin, color="#fde68a", alpha=0.6, label=f"Danger band (≤ {margin:.2f})")
    ax_ser.plot(t_st, st_ser, "--", color="#dc2626", linewidth=1.8, label="Straight path")
    if planned is not None:
        ax_ser.plot(t_pl, pl_ser, color="#059669", linewidth=2.2, label="A* safe path")
    ax_ser.set_ylim(0.0, 1.05)
    ax_ser.set_xlabel("Normalized path progress (0 → 1)", fontsize=9)
    ax_ser.set_ylabel("min(|B11|, |B22|)", fontsize=9)
    ax_ser.set_title("Serial Singularity Margin  min(|sin(θ3-θ1)|, |sin(θ4-θ2)|)", fontsize=9.8, fontweight="bold")
    ax_ser.grid(True, linestyle=":", alpha=0.55)
    ax_ser.legend(loc="upper right", fontsize=7.6, framealpha=0.92)

    fig.suptitle(
        "Singularity-Free Path Planning Comparison (Chablat & Wenger Aspect Safety)",
        fontsize=12.8,
        fontweight="bold",
        color="#0f172a",
        y=0.98,
    )
    fig.subplots_adjust(top=0.86, left=0.06, right=0.97, bottom=0.10)
    fig.savefig(out_path, dpi=180, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    return out_path, straight, planned


def launch_interactive_simulator(
    config: RobotConfig = DEFAULT_CONFIG,
    workspace_data: WorkspaceData | None = None,
    warning_tol: float = 0.08,
) -> None:
    """راه‌اندازی پنجره گرافیکی تعاملی Matplotlib با اسلایدر θ1/θ2، دکمه Play/Pause و تغییر mode."""
    import matplotlib.pyplot as plt
    from matplotlib.widgets import Button, Slider

    fig, ax = plt.subplots(figsize=(9.5, 7.2), facecolor="#f8fafc")
    plt.subplots_adjust(bottom=0.22)

    _draw_background(ax, config, workspace_data=workspace_data)
    ax.set_title("Interactive Planar 5-Bar Robot Simulator", fontsize=12.5, fontweight="bold", color="#0f172a", pad=10)
    ax.set_xlabel("X", fontsize=10)
    ax.set_ylabel("Y", fontsize=10)
    ax.legend(loc="lower right", fontsize=8.5, framealpha=0.92)

    (line_l1,) = ax.plot([], [], linewidth=4.5, solid_capstyle="round", zorder=4)
    (line_l3,) = ax.plot([], [], linewidth=4.5, solid_capstyle="round", zorder=4)
    (line_l2,) = ax.plot([], [], linewidth=3.5, solid_capstyle="round", zorder=4)
    (line_l4,) = ax.plot([], [], linewidth=3.5, solid_capstyle="round", zorder=4)
    joints_cd = ax.scatter([], [], s=58, color="#ffffff", edgecolors="#0f172a", linewidths=1.5, zorder=5)
    joint_p = ax.scatter([], [], s=105, edgecolors="#0f172a", linewidths=1.5, zorder=7)
    info_text = ax.text(
        0.02,
        0.97,
        "",
        transform=ax.transAxes,
        va="top",
        ha="left",
        fontsize=8.6,
        family="monospace",
        bbox={"boxstyle": "round,pad=0.35", "facecolor": "#f8fafc", "alpha": 0.94, "linewidth": 1.4},
    )

    state_holder: dict[str, Any] = {
        "mode": 1,
        "working_mode": "Mf1",
        "playing": False,
        "phase": 0.0,
        "updating": False,
    }
    wm_order = ["Mf1", "Mf2", "Mf3", "Mf4"]
    wm_signs = {"Mf1": (1, 1), "Mf2": (1, -1), "Mf3": (-1, -1), "Mf4": (-1, 1)}

    ax_t1 = plt.axes([0.14, 0.115, 0.56, 0.032])
    ax_t2 = plt.axes([0.14, 0.062, 0.56, 0.032])
    ax_mode = plt.axes([0.73, 0.110, 0.11, 0.045])
    ax_wm = plt.axes([0.85, 0.110, 0.11, 0.045])
    ax_play = plt.axes([0.73, 0.055, 0.23, 0.045])

    s_t1 = Slider(ax_t1, "θ1 (deg)", -180.0, 180.0, valinit=100.0, valstep=1.0, color="#2563eb")
    s_t2 = Slider(ax_t2, "θ2 (deg)", -180.0, 180.0, valinit=75.0, valstep=1.0, color="#0ea5e9")
    b_mode = Button(ax_mode, "FK: +1")
    b_wm = Button(ax_wm, "IK: Mf1")
    b_play = Button(ax_play, "Play")
    target_marker = ax.scatter([], [], s=90, marker="x", color="#0f172a", linewidths=1.8, zorder=8)

    def _refresh(_val: Any = None) -> None:
        if state_holder["updating"]:
            return
        t1 = math.radians(s_t1.val)
        t2 = math.radians(s_t2.val)
        sol = forward_kinematics(t1, t2, assembly_mode=state_holder["mode"], config=config)
        if sol is None:
            for ln in (line_l1, line_l2, line_l3, line_l4):
                ln.set_data([], [])
            joints_cd.set_offsets(np.empty((0, 2)))
            joint_p.set_offsets(np.empty((0, 2)))
            info_text.set_text("STATUS: UNREACHABLE (No real FK solution)\nTip: Click inside workspace for IK")
            info_text.get_bbox_patch().set_edgecolor("#64748b")
        else:
            sa = analyze_singularity(sol, config=config, tol=warning_tol)
            col = _status_color(sa.singularity_type)
            dist_col = COLOR_TYPE_II if sa.is_parallel_singular else (COLOR_TYPE_I if sa.is_serial_singular else COLOR_NORMAL_DIST)
            line_l1.set_data([sol.a[0], sol.c[0]], [sol.a[1], sol.c[1]])
            line_l1.set_color(COLOR_TYPE_I if (sa.is_serial_singular and sa.serial_leg in ("left", "both")) else COLOR_NORMAL_PROX)
            line_l3.set_data([sol.b[0], sol.d[0]], [sol.b[1], sol.d[1]])
            line_l3.set_color(COLOR_TYPE_I if (sa.is_serial_singular and sa.serial_leg in ("right", "both")) else COLOR_NORMAL_PROX)
            line_l2.set_data([sol.c[0], sol.p[0]], [sol.c[1], sol.p[1]])
            line_l2.set_color(dist_col)
            line_l4.set_data([sol.d[0], sol.p[0]], [sol.d[1], sol.p[1]])
            line_l4.set_color(dist_col)
            joints_cd.set_offsets(np.array([sol.c, sol.d]))
            joint_p.set_offsets(np.array([sol.p]))
            joint_p.set_facecolor(col)
            info_text.set_text(
                f"{_status_label(sa)}\n"
                f"P = ({sol.p[0]:.2f}, {sol.p[1]:.2f}) | {sol.working_mode} {sa.aspect_signature}\n"
                f"det(A)={sa.det_a_norm:+.3f} | cond(J)="
                f"{f'{sa.cond_j:.2f}' if math.isfinite(sa.cond_j) else 'inf'} | Click for IK"
            )
            info_text.get_bbox_patch().set_edgecolor(col)
        fig.canvas.draw_idle()

    def _toggle_mode(_event: Any) -> None:
        state_holder["mode"] = -1 if state_holder["mode"] == 1 else 1
        b_mode.label.set_text(f"FK: {state_holder['mode']:+d}")
        _refresh()

    def _cycle_wm(_event: Any) -> None:
        idx = (wm_order.index(state_holder["working_mode"]) + 1) % len(wm_order)
        state_holder["working_mode"] = wm_order[idx]
        b_wm.label.set_text(f"IK: {state_holder['working_mode']}")
        fig.canvas.draw_idle()

    def _on_click(event: Any) -> None:
        # نادیده گرفتن کلیک‌های خارج از محور اصلی نمودار
        if event.inaxes is not ax or event.xdata is None or event.ydata is None:
            return
        # توقف خودکار انیمیشن هنگام کلیک دستی تا تایمر مقدار جدید را بازنویسی نکند
        if state_holder["playing"]:
            state_holder["playing"] = False
            b_play.label.set_text("Play")
            timer.stop()
        tx, ty = float(event.xdata), float(event.ydata)
        s1, s2 = wm_signs[state_holder["working_mode"]]
        sol = inverse_kinematics(tx, ty, sigma1=s1, sigma2=s2, config=config)
        if sol is None:
            info_text.set_text(
                f"IK TARGET ({tx:.2f}, {ty:.2f}) UNREACHABLE\n"
                f"Working Mode: {state_holder['working_mode']}"
            )
            info_text.get_bbox_patch().set_edgecolor("#64748b")
            fig.canvas.draw_idle()
            return
        target_marker.set_offsets(np.array([[tx, ty]]))
        state_holder["mode"] = sol.assembly_mode
        b_mode.label.set_text(f"FK: {sol.assembly_mode:+d}")
        # فعال‌سازی قفل updating تا تغییر مقادیر اسلایدرها باعث رسم تکراری نشود
        state_holder["updating"] = True
        try:
            s_t1.set_val(round(math.degrees(sol.theta1)))
            s_t2.set_val(round(math.degrees(sol.theta2)))
        finally:
            state_holder["updating"] = False
        _refresh()

    timer = fig.canvas.new_timer(interval=40)

    def _tick() -> None:
        if not state_holder["playing"]:
            return
        state_holder["phase"] += 0.055
        s_t1.set_val(round(92.0 + 48.0 * math.sin(state_holder["phase"])))
        s_t2.set_val(round(88.0 + 62.0 * math.cos(state_holder["phase"])))

    timer.add_callback(_tick)

    def _toggle_play(_event: Any) -> None:
        state_holder["playing"] = not state_holder["playing"]
        b_play.label.set_text("Pause" if state_holder["playing"] else "Play")
        if state_holder["playing"]:
            timer.start()
        else:
            timer.stop()

    s_t1.on_changed(_refresh)
    s_t2.on_changed(_refresh)
    b_mode.on_clicked(_toggle_mode)
    b_wm.on_clicked(_cycle_wm)
    b_play.on_clicked(_toggle_play)
    fig.canvas.mpl_connect("button_press_event", _on_click)

    _refresh()
    plt.show()
