"""پکیج ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage).

این پکیج شامل تمام ماژول‌های تحلیلی و گرافیکی پروژه است:
- config: پارامترهای هندسی، محدودیت مفاصل و تنظیمات عددی
- kinematics: معادلات بستار حلقه، سینماتیک مستقیم (FK) و معکوس (IK)
- singularity: ماتریس‌های ژاکوبین A/B (J_x/J_theta)، عدد شرط و تحلیل تکینگی
- planner: برنامه‌ریزی مسیر عاری از تکینگی با الگوریتم A* درون یک Aspect
- workspace: محاسبه و ترسیم فضای کاری و فضای مفصل (Mf1..Mf4)
- simulator: شبیه‌ساز گرافیکی تعاملی، تصویر مقایسه وضعیت‌ها و انیمیشن GIF
"""

from .config import DEFAULT_CONFIG, Point2D, RobotConfig
from .kinematics import (
    WORKING_MODES,
    KinematicsResult,
    check_assembly_feasibility,
    forward_kinematics,
    forward_kinematics_all,
    inverse_kinematics,
    inverse_kinematics_all,
    joint_c,
    joint_d,
    loop_closure_residual,
    normalize_angle,
)
from .planner import (
    PathEvaluation,
    evaluate_cartesian_path,
    find_safest_working_mode_for_path,
    plan_singularity_free_path,
    plan_straight_path,
)
from .singularity import (
    Matrix2x2,
    SingularityAnalysis,
    SingularityType,
    analyze_singularity,
    condition_number_2x2,
    det_2x2,
    inv_2x2,
    jacobian_a,
    jacobian_b,
    matmul_2x2,
    sample_parallel_singularity_locus,
    sample_serial_singularity_circles,
    singular_values_2x2,
)

__all__ = [
    "DEFAULT_CONFIG",
    "Matrix2x2",
    "PathEvaluation",
    "Point2D",
    "RobotConfig",
    "SingularityAnalysis",
    "SingularityType",
    "WORKING_MODES",
    "KinematicsResult",
    "analyze_singularity",
    "check_assembly_feasibility",
    "condition_number_2x2",
    "det_2x2",
    "evaluate_cartesian_path",
    "find_safest_working_mode_for_path",
    "forward_kinematics",
    "forward_kinematics_all",
    "inv_2x2",
    "inverse_kinematics",
    "inverse_kinematics_all",
    "jacobian_a",
    "jacobian_b",
    "joint_c",
    "joint_d",
    "loop_closure_residual",
    "matmul_2x2",
    "normalize_angle",
    "plan_singularity_free_path",
    "plan_straight_path",
    "sample_parallel_singularity_locus",
    "sample_serial_singularity_circles",
    "singular_values_2x2",
]
