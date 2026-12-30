"""پکیج هسته ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage).

ماژول‌های پیاده‌سازی‌شده در فاز اول (حدود ۳۰٪ پروژه):
- config: پارامترهای هندسی، محدودیت مفاصل و تنظیمات عددی
- kinematics: معادلات بستار حلقه، سینماتیک مستقیم (FK) و معکوس (IK)

ماژول‌های آماده برای فازهای بعدی:
- workspace: محاسبه و ترسیم فضای کاری
- singularity: ماتریس‌های ژاکوبین A/B و تحلیل تکینگی
- simulator: شبیه‌ساز گرافیکی و انیمیشن حرکت ربات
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

__all__ = [
    "DEFAULT_CONFIG",
    "Point2D",
    "RobotConfig",
    "WORKING_MODES",
    "KinematicsResult",
    "check_assembly_feasibility",
    "forward_kinematics",
    "forward_kinematics_all",
    "inverse_kinematics",
    "inverse_kinematics_all",
    "joint_c",
    "joint_d",
    "loop_closure_residual",
    "normalize_angle",
]
