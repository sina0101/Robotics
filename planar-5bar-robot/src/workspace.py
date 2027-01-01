"""محاسبه، تحلیل و ترسیم فضای کاری (Workspace) ربات موازی ۵ میله‌ای صفحه‌ای.

مطابق مفاهیم مقاله مرجع Chablat & Wenger (2007):
- استخراج فضای کاری قابل دسترس با نمونه‌برداری منظم دکارتی و فیلتر از طریق IK
- تفکیک ۴ حالت کاری (Working Modes: Mf1..Mf4) و علامت det(A) (نواحی تعمیم‌یافته)
- نمایش هم‌زمان دایره‌های تکینگی نوع اول (det(B)=0) و مکان هندسی تکینگی نوع دوم (det(A)=0)
- ذخیره نمودارهای باکیفیت در پوشه outputs/
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import matplotlib
import numpy as np

from .config import DEFAULT_CONFIG, RobotConfig
from .kinematics import WORKING_MODES, forward_kinematics_all, inverse_kinematics
from .singularity import (
    analyze_singularity,
    sample_parallel_singularity_locus,
    sample_serial_singularity_circles,
)


@dataclass
class WorkspaceData:
    """داده‌های محاسبه‌شده فضای کاری ربات و تفکیک حالت‌های کاری."""

    config: RobotConfig
    all_points: np.ndarray                     # (N, 2)
    by_working_mode: dict[str, np.ndarray]     # Mf_i -> (M, 2)
    det_a_signs: dict[str, np.ndarray]         # Mf_i -> (M,) مقادیر +1 / -1 / 0
    parallel_locus: np.ndarray                 # (K, 2) نقاط تحلیلی det(A)=0
    joint_samples: dict[str, np.ndarray]       # Mf_i -> (J, 2) زوایا (deg) برای Mf_i
    joint_det_a_signs: dict[str, np.ndarray]   # Mf_i -> (J,) علامت det(A)


def compute_workspace(
    config: RobotConfig = DEFAULT_CONFIG,
    resolution: int | None = None,
    joint_resolution: int = 90,
    check_limits: bool = True,
) -> WorkspaceData:
    """محاسبه فضای کاری دکارتی و فضای مفصل در ۴ حالت کاری Mf1 تا Mf4."""
    res = config.num_samples if resolution is None else resolution
    if res < 10:
        raise ValueError("resolution باید حداقل ۱۰ باشد.")

    # محدوده جست‌وجوی دکارتی بر اساس اجتماع دو دایره بیرونی بازوی چپ و راست
    r_left_max = config.L1 + config.L2
    r_right_max = config.L3 + config.L4
    x_min = -r_left_max
    x_max = config.L0 + r_right_max
    y_max = max(r_left_max, r_right_max)
    y_min = -y_max

    xs = np.linspace(x_min, x_max, res)
    ys = np.linspace(y_min, y_max, res)

    all_pts: list[tuple[float, float]] = []
    wm_pts: dict[str, list[tuple[float, float]]] = {k: [] for k in WORKING_MODES}
    wm_signs: dict[str, list[int]] = {k: [] for k in WORKING_MODES}

    # پیمایش شبکه دکارتی و فیلتر نقاط قابل دسترس از طریق IK در هر ۴ حالت کاری
    for y in ys:
        yf = float(y)
        for x in xs:
            xf = float(x)
            any_valid = False
            for mode_name, (s1, s2) in WORKING_MODES.items():
                sol = inverse_kinematics(xf, yf, s1, s2, config, check_limits=check_limits)
                if sol is None:
                    continue
                any_valid = True
                sa = analyze_singularity(sol, config)
                wm_pts[mode_name].append((xf, yf))
                # ذخیره علامت det(A) (+1، -1 یا 0) برای تفکیک نواحی موازی (Aspects)
                sign_val = 0 if abs(sa.det_a_norm) <= config.singularity_tol else (1 if sa.det_a_norm > 0 else -1)
                wm_signs[mode_name].append(sign_val)
            if any_valid:
                all_pts.append((xf, yf))

    # نمونه‌برداری فضای مفصل (theta1, theta2) برای بازتولید نماهای شبیه شکل‌های ۹ تا ۱۲ مقاله
    t1_vals = np.linspace(config.theta1_min, config.theta1_max, joint_resolution)
    t2_vals = np.linspace(config.theta2_min, config.theta2_max, joint_resolution)
    j_pts: dict[str, list[tuple[float, float]]] = {k: [] for k in WORKING_MODES}
    j_signs: dict[str, list[int]] = {k: [] for k in WORKING_MODES}

    for t1 in t1_vals:
        for t2 in t2_vals:
            for sol in forward_kinematics_all(float(t1), float(t2), config, check_limits=check_limits):
                if sol.working_mode not in j_pts:
                    continue
                sa = analyze_singularity(sol, config)
                j_pts[sol.working_mode].append((float(np.degrees(sol.theta1)), float(np.degrees(sol.theta2))))
                sign_val = 0 if abs(sa.det_a_norm) <= config.singularity_tol else (1 if sa.det_a_norm > 0 else -1)
                j_signs[sol.working_mode].append(sign_val)

    locus_list = sample_parallel_singularity_locus(config, num_theta=360, check_limits=check_limits)
    locus_arr = np.array(locus_list, dtype=float) if locus_list else np.empty((0, 2), dtype=float)

    def _to_arr(pts: list[tuple[float, float]]) -> np.ndarray:
        return np.array(pts, dtype=float) if pts else np.empty((0, 2), dtype=float)

    return WorkspaceData(
        config=config,
        all_points=_to_arr(all_pts),
        by_working_mode={k: _to_arr(v) for k, v in wm_pts.items()},
        det_a_signs={k: np.array(v, dtype=int) for k, v in wm_signs.items()},
        parallel_locus=locus_arr,
        joint_samples={k: _to_arr(v) for k, v in j_pts.items()},
        joint_det_a_signs={k: np.array(v, dtype=int) for k, v in j_signs.items()},
    )


def _draw_singularity_overlays(ax: Any, config: RobotConfig, locus: np.ndarray, label: bool = False) -> None:
    """رسم دایره‌های تکینگی نوع اول و نقاط تکینگی نوع دوم روی محور Matplotlib."""
    theta = np.linspace(0.0, 2.0 * np.pi, 360)
    circles = sample_serial_singularity_circles(config)
    for idx, (center, radius, _name) in enumerate(circles):
        if radius <= 0.0:
            continue
        cx, cy = center
        ax.plot(
            cx + radius * np.cos(theta),
            cy + radius * np.sin(theta),
            linestyle="--",
            linewidth=1.0,
            color="#0284c7",
            alpha=0.55,
            label="Type I: det(B) = 0" if (label and idx == 0) else None,
        )

    if locus.size > 0:
        ax.scatter(
            locus[:, 0],
            locus[:, 1],
            s=4.0,
            color="#dc2626",
            alpha=0.85,
            zorder=4,
            label="Type II: det(A) = 0" if label else None,
        )

    ax.scatter(
        [config.base_left[0], config.base_right[0]],
        [config.base_left[1], config.base_right[1]],
        s=55,
        color="#0f172a",
        zorder=5,
        label="Base joints A, B" if label else None,
    )


def plot_workspace(
    data: WorkspaceData,
    save_path: Path | str | None = None,
    show: bool = False,
) -> tuple[Any, Path | None]:
    """رسم و ذخیره نمودار جامع فضای کاری و ۴ حالت کاری (Mf1..Mf4)."""
    import matplotlib.pyplot as plt
    from matplotlib.gridspec import GridSpec

    cfg = data.config
    fig = plt.figure(figsize=(14, 7.2), facecolor="#f8fafc")
    gs = GridSpec(2, 3, figure=fig, width_ratios=[1.55, 1.0, 1.0], wspace=0.25, hspace=0.30)

    # پنل اصلی چپ: فضای کاری کل + منحنی‌های تکینگی
    ax_main = fig.add_subplot(gs[:, 0])
    ax_main.set_facecolor("#ffffff")
    if data.all_points.size > 0:
        ax_main.scatter(
            data.all_points[:, 0],
            data.all_points[:, 1],
            s=4.0,
            color="#93c5fd",
            alpha=0.65,
            edgecolors="none",
            label="Reachable Workspace",
        )
    _draw_singularity_overlays(ax_main, cfg, data.parallel_locus, label=True)
    ax_main.annotate("A (0,0)", xy=(0, 0), xytext=(-2.6, -1.6), fontsize=9, color="#0f172a", fontweight="bold")
    ax_main.annotate(f"B ({cfg.L0:g},0)", xy=(cfg.L0, 0), xytext=(cfg.L0 + 0.5, -1.6), fontsize=9, color="#0f172a", fontweight="bold")

    ax_main.set_aspect("equal", adjustable="box")
    ax_main.set_xlim(-cfg.L1 - cfg.L2 - 1.5, cfg.L0 + cfg.L3 + cfg.L4 + 1.5)
    y_lim = max(cfg.L1 + cfg.L2, cfg.L3 + cfg.L4) + 1.5
    ax_main.set_ylim(-y_lim, y_lim)
    ax_main.grid(True, linestyle=":", linewidth=0.7, alpha=0.55, color="#94a3b8")
    ax_main.set_xlabel("X", fontsize=10, color="#1e293b")
    ax_main.set_ylabel("Y", fontsize=10, color="#1e293b")
    ax_main.set_title("Reachable Workspace & Singularity Loci", fontsize=11.5, fontweight="bold", color="#0f172a", pad=10)
    ax_main.legend(loc="lower right", fontsize=8.0, framealpha=0.92)

    # ۴ پنل سمت راست: تفکیک حالت‌های کاری Mf1..Mf4 با رنگ علامت det(A)
    mode_titles = {
        "Mf1": "Mf1  (B11 > 0, B22 > 0)",
        "Mf2": "Mf2  (B11 > 0, B22 < 0)",
        "Mf3": "Mf3  (B11 < 0, B22 < 0)",
        "Mf4": "Mf4  (B11 < 0, B22 > 0)",
    }
    positions = [("Mf1", 0, 1), ("Mf2", 0, 2), ("Mf3", 1, 1), ("Mf4", 1, 2)]

    for mode_name, r, c in positions:
        ax = fig.add_subplot(gs[r, c])
        ax.set_facecolor("#ffffff")
        pts = data.by_working_mode[mode_name]
        signs = data.det_a_signs[mode_name]
        if pts.size > 0:
            pos_mask = signs > 0
            neg_mask = signs < 0
            if np.any(pos_mask):
                ax.scatter(pts[pos_mask, 0], pts[pos_mask, 1], s=2.2, color="#10b981", alpha=0.72, edgecolors="none", label="det(A) > 0")
            if np.any(neg_mask):
                ax.scatter(pts[neg_mask, 0], pts[neg_mask, 1], s=2.2, color="#f59e0b", alpha=0.72, edgecolors="none", label="det(A) < 0")
        _draw_singularity_overlays(ax, cfg, data.parallel_locus, label=False)
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlim(-cfg.L1 - cfg.L2 - 1.0, cfg.L0 + cfg.L3 + cfg.L4 + 1.0)
        ax.set_ylim(-y_lim, y_lim)
        ax.grid(True, linestyle=":", linewidth=0.5, alpha=0.45, color="#cbd5e1")
        ax.set_title(mode_titles[mode_name], fontsize=9.8, fontweight="bold", color="#0f172a")
        ax.tick_params(labelsize=8)
        if r == 0 and c == 1:
            ax.legend(loc="lower right", fontsize=7.5, markerscale=2.5, framealpha=0.9)

    fig.suptitle(
        f"Planar 5-Bar Linkage Workspace & Aspects  "
        f"(L0={cfg.L0:g}, L1={cfg.L1:g}, L2={cfg.L2:g}, L3={cfg.L3:g}, L4={cfg.L4:g})",
        fontsize=13.5,
        fontweight="bold",
        color="#0f172a",
        y=0.98,
    )

    out_path: Path | None = None
    if save_path is not None:
        out_path = Path(save_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_path, dpi=180, bbox_inches="tight", facecolor=fig.get_facecolor())

    if show:
        plt.show()
    else:
        plt.close(fig)

    return fig, out_path


def summarize_aspects(data: WorkspaceData) -> dict[str, dict[str, int]]:
    """خلاصه عددی تعداد نقاط هر حالت کاری و علامت det(A) مطابق جدول ۱ مقاله مرجع."""
    summary: dict[str, dict[str, int]] = {}
    for mode_name in WORKING_MODES:
        signs = data.det_a_signs[mode_name]
        summary[mode_name] = {
            "total": int(signs.size),
            "det_a_pos": int(np.sum(signs > 0)),
            "det_a_neg": int(np.sum(signs < 0)),
            "det_a_zero": int(np.sum(signs == 0)),
        }
    return summary


def plot_joint_space_aspects(
    data: WorkspaceData,
    save_path: Path | str | None = None,
    show: bool = False,
) -> tuple[Any, Path | None]:
    """ترسیم فضای مفصل (theta1, theta2) برای ۴ حالت کاری مطابق شکل‌های ۹ تا ۱۲ مقاله.

    نواحی سبز (det(A) > 0) و نارنجی (det(A) < 0) حداکثر دامنه‌های بدون تکینگی
    در فضای مفصل (Serial Aspects: QA_ij) را نشان می‌دهند.
    """
    import matplotlib.pyplot as plt

    cfg = data.config
    fig, axes = plt.subplots(2, 2, figsize=(11.2, 8.6), facecolor="#f8fafc", sharex=True, sharey=True)
    mode_titles = {
        "Mf1": "Mf1  (B11 > 0, B22 > 0)",
        "Mf2": "Mf2  (B11 > 0, B22 < 0)",
        "Mf3": "Mf3  (B11 < 0, B22 < 0)",
        "Mf4": "Mf4  (B11 < 0, B22 > 0)",
    }
    grid_order = [("Mf1", 0, 0), ("Mf2", 0, 1), ("Mf3", 1, 0), ("Mf4", 1, 1)]

    t1_min_d, t1_max_d = float(np.degrees(cfg.theta1_min)), float(np.degrees(cfg.theta1_max))
    t2_min_d, t2_max_d = float(np.degrees(cfg.theta2_min)), float(np.degrees(cfg.theta2_max))

    for mode_name, r, c in grid_order:
        ax = axes[r, c]
        ax.set_facecolor("#ffffff")
        jpts = data.joint_samples[mode_name]
        jsigns = data.joint_det_a_signs[mode_name]
        if jpts.size > 0:
            pos_mask = jsigns > 0
            neg_mask = jsigns < 0
            zero_mask = jsigns == 0
            if np.any(pos_mask):
                ax.scatter(jpts[pos_mask, 0], jpts[pos_mask, 1], s=4.5, color="#10b981", alpha=0.72, edgecolors="none", label="det(A) > 0 (P)")
            if np.any(neg_mask):
                ax.scatter(jpts[neg_mask, 0], jpts[neg_mask, 1], s=4.5, color="#f59e0b", alpha=0.72, edgecolors="none", label="det(A) < 0 (N)")
            if np.any(zero_mask):
                ax.scatter(jpts[zero_mask, 0], jpts[zero_mask, 1], s=7.0, color="#dc2626", alpha=0.9, edgecolors="none", label="det(A) ≈ 0")

        ax.set_xlim(t1_min_d, t1_max_d)
        ax.set_ylim(t2_min_d, t2_max_d)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, linestyle=":", linewidth=0.6, alpha=0.55, color="#94a3b8")
        ax.set_title(mode_titles[mode_name], fontsize=10.5, fontweight="bold", color="#0f172a")
        if r == 1:
            ax.set_xlabel("θ1 (deg)", fontsize=9.8, color="#1e293b")
        if c == 0:
            ax.set_ylabel("θ2 (deg)", fontsize=9.8, color="#1e293b")
        if r == 0 and c == 0:
            ax.legend(loc="upper right", fontsize=8, markerscale=2.0, framealpha=0.92)

    fig.suptitle(
        f"Joint-Space Working Modes & Serial Aspects (Chablat & Wenger Figs. 9–12)\n"
        f"L0={cfg.L0:g}, L1={cfg.L1:g}, L2={cfg.L2:g}, L3={cfg.L3:g}, L4={cfg.L4:g}",
        fontsize=12.5,
        fontweight="bold",
        color="#0f172a",
        y=0.98,
    )
    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])

    out_path: Path | None = None
    if save_path is not None:
        out_path = Path(save_path)
        out_path.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(out_path, dpi=180, bbox_inches="tight", facecolor=fig.get_facecolor())

    if show:
        plt.show()
    else:
        plt.close(fig)

    return fig, out_path


def ensure_non_interactive_backend() -> None:
    """تنظیم بک‌اند غیرتعاملی Agg در صورت نبود نمایشگر گرافیکی."""
    if matplotlib.get_backend().lower() != "agg":
        matplotlib.use("Agg")
