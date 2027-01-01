"""سینماتیک مستقیم (FK)، معکوس (IK) و معادلات بستار حلقه ربات ۵ میله‌ای صفحه‌ای.

فرمول‌بندی مطابق بخش ۳ مقاله مرجع:
Damien Chablat & Philippe Wenger (2007),
"Working modes and aspects in fully parallel manipulators" (arXiv:0707.2006)

- بازوی چپ: A(0, 0) --L1(theta1)--> C --L2(theta3)--> P(x, y)
- بازوی راست: B(L0, 0) --L3(theta2)--> D --L4(theta4)--> P(x, y)
- حالت‌های تجمیع (Assembly Modes): دو جواب FK برای یک جفت (theta1, theta2)،
  متمایز با علامت det(A) = L2 * L4 * sin(theta4 - theta3).
- حالت‌های کاری (Working Modes): چهار جواب IK برای یک نقطه (x, y)،
  متمایز با جفت علامت (sigma1, sigma2) = (sign(B11), sign(B22)) که در آن:
  B11 = L1 * L2 * sin(theta3 - theta1),  B22 = L3 * L4 * sin(theta4 - theta2).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal

from .config import DEFAULT_CONFIG, Point2D, RobotConfig

BranchSign = Literal[-1, 1]

# چهار حالت کاری (Working Modes) مطابق جدول ۱ و شکل ۸ مقاله مرجع
WORKING_MODES: dict[str, tuple[BranchSign, BranchSign]] = {
    "Mf1": (1, 1),    # B11 > 0, B22 > 0
    "Mf2": (1, -1),   # B11 > 0, B22 < 0
    "Mf3": (-1, -1),  # B11 < 0, B22 < 0
    "Mf4": (-1, 1),   # B11 < 0, B22 > 0
}


@dataclass(frozen=True)
class KinematicsResult:
    """پیکربندی کامل ربات شامل موقعیت مفاصل، زوایا و حالت‌های سینماتیکی."""

    theta1: float
    theta2: float
    theta3: float
    theta4: float
    a: Point2D
    c: Point2D
    d: Point2D
    b: Point2D
    p: Point2D
    assembly_mode: BranchSign
    working_mode: str

    @property
    def joints(self) -> dict[str, Point2D]:
        """مختصات تمام مفاصل ربات در قالب دیکشنری."""
        return {"A": self.a, "C": self.c, "P": self.p, "D": self.d, "B": self.b}

    @property
    def passive_angles(self) -> tuple[float, float]:
        """زوایای مفاصل پسیو (theta3, theta4)."""
        return (self.theta3, self.theta4)

    @property
    def actuated_angles(self) -> tuple[float, float]:
        """زوایای مفاصل محرک (theta1, theta2)."""
        return (self.theta1, self.theta2)


def normalize_angle(angle: float) -> float:
    """نرمال‌سازی زاویه به بازه (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        return math.pi
    return wrapped


def joint_c(theta1: float, config: RobotConfig = DEFAULT_CONFIG) -> Point2D:
    """محاسبه مختصات مفصل میانی چپ C بر اساس زاویه محرک theta1."""
    ax, ay = config.base_left
    return (
        ax + config.L1 * math.cos(theta1),
        ay + config.L1 * math.sin(theta1),
    )


def joint_d(theta2: float, config: RobotConfig = DEFAULT_CONFIG) -> Point2D:
    """محاسبه مختصات مفصل میانی راست D بر اساس زاویه محرک theta2."""
    bx, by = config.base_right
    return (
        bx + config.L3 * math.cos(theta2),
        by + config.L3 * math.sin(theta2),
    )


def loop_closure_residual(
    theta1: float,
    theta2: float,
    x: float,
    y: float,
    config: RobotConfig = DEFAULT_CONFIG,
) -> tuple[float, float]:
    """محاسبه باقیمانده معادلات بستار حلقه F(theta, x) = 0.

    خروجی باید برای هر پیکربندی معتبر نزدیک به (0, 0) باشد:
        F1 = ||P - C||^2 - L2^2
        F2 = ||P - D||^2 - L4^2
    """
    cx, cy = joint_c(theta1, config)
    dx, dy = joint_d(theta2, config)
    f1 = (x - cx) ** 2 + (y - cy) ** 2 - config.L2 ** 2
    f2 = (x - dx) ** 2 + (y - dy) ** 2 - config.L4 ** 2
    return (f1, f2)


def _classify_working_mode(
    theta1: float,
    theta2: float,
    theta3: float,
    theta4: float,
) -> str:
    """تعیین نام حالت کاری (Mf1..Mf4) بر اساس علامت sin(theta3-theta1) و sin(theta4-theta2)."""
    s1: BranchSign = 1 if math.sin(theta3 - theta1) >= 0.0 else -1
    s2: BranchSign = 1 if math.sin(theta4 - theta2) >= 0.0 else -1
    for name, signs in WORKING_MODES.items():
        if signs == (s1, s2):
            return name
    return "unknown"


def check_assembly_feasibility(
    theta1: float,
    theta2: float,
    config: RobotConfig = DEFAULT_CONFIG,
) -> bool:
    """بررسی امکان تشکیل حلقه بسته (وجود جواب حقیقی FK) برای یک جفت زاویه محرک."""
    cx, cy = joint_c(theta1, config)
    dx, dy = joint_d(theta2, config)
    dist = math.hypot(dx - cx, dy - cy)
    if dist <= config.geom_tol:
        return False
    min_dist = abs(config.L2 - config.L4) - config.geom_tol
    max_dist = config.L2 + config.L4 + config.geom_tol
    return min_dist <= dist <= max_dist


def forward_kinematics(
    theta1: float,
    theta2: float,
    assembly_mode: BranchSign = 1,
    config: RobotConfig = DEFAULT_CONFIG,
    check_limits: bool = True,
) -> KinematicsResult | None:
    """سینماتیک مستقیم (FK): محاسبه موقعیت تمام مفاصل و مجری نهایی P.

    پارامتر assembly_mode:
        +1: حالت تجمیع با det(A) >= 0 (تقاطع سمت چپ بردار C -> D)
        -1: حالت تجمیع با det(A) <= 0 (تقاطع سمت راست بردار C -> D)

    در صورت عدم وجود جواب حقیقی یا خروج از محدودیت مفاصل، None برمی‌گرداند.
    """
    if assembly_mode not in (-1, 1):
        raise ValueError("assembly_mode باید +1 یا -1 باشد.")

    t1 = normalize_angle(theta1)
    t2 = normalize_angle(theta2)

    if check_limits and (
        not config.is_theta1_within_limits(t1)
        or not config.is_theta2_within_limits(t2)
    ):
        return None

    # گام ۱: محاسبه موقعیت دو مفصل میانی C و D و فاصله مستقیم بین آن‌ها
    a = config.base_left
    b = config.base_right
    c = joint_c(t1, config)
    d = joint_d(t2, config)

    vx = d[0] - c[0]
    vy = d[1] - c[1]
    dist = math.hypot(vx, vy)
    if dist <= config.geom_tol:
        # دو مرکز منطبق هستند؛ یا بی‌نهایت جواب وجود دارد یا هیچ جوابی نیست
        return None

    # گام ۲: شرط وجود تقاطع دو دایره (C, L2) و (D, L4)
    l2, l4 = config.L2, config.L4
    if dist > l2 + l4 + config.geom_tol or dist < abs(l2 - l4) - config.geom_tol:
        return None

    # گام ۳: تصویر نقطه تقاطع روی خط CD و ارتفاع عمود h بر اساس قضیه فیثاغورس
    proj = (l2 ** 2 - l4 ** 2 + dist ** 2) / (2.0 * dist)
    h_sq = l2 ** 2 - proj ** 2
    if h_sq < -config.geom_tol:
        return None
    h = math.sqrt(max(0.0, h_sq))

    # بردار یکه در امتداد C -> D و بردار عمود چپ‌گرد (-uy, ux)
    ux, uy = vx / dist, vy / dist
    mx = c[0] + proj * ux
    my = c[1] + proj * uy

    # انتخاب شاخه بالا/پایین تقاطع متناظر با حالت تجمیع (+1 یا -1)
    px = mx + assembly_mode * h * (-uy)
    py = my + assembly_mode * h * ux
    p = (px, py)

    # گام ۴: استخراج زوایای لینک‌های پسیو و تشخیص حالت کاری (Mf1..Mf4)
    t3 = normalize_angle(math.atan2(py - c[1], px - c[0]))
    t4 = normalize_angle(math.atan2(py - d[1], px - d[0]))
    mode_name = _classify_working_mode(t1, t2, t3, t4)

    return KinematicsResult(
        theta1=t1,
        theta2=t2,
        theta3=t3,
        theta4=t4,
        a=a,
        c=c,
        d=d,
        b=b,
        p=p,
        assembly_mode=assembly_mode,
        working_mode=mode_name,
    )


def forward_kinematics_all(
    theta1: float,
    theta2: float,
    config: RobotConfig = DEFAULT_CONFIG,
    check_limits: bool = True,
) -> list[KinematicsResult]:
    """برگرداندن تمام جواب‌های حقیقی FK در دو حالت تجمیع (+1 و -1)."""
    results: list[KinematicsResult] = []
    for mode in (1, -1):
        sol = forward_kinematics(theta1, theta2, mode, config, check_limits)
        if sol is not None:
            results.append(sol)
    return results


def _solve_2r_leg(
    base: Point2D,
    target: Point2D,
    l_proximal: float,
    l_distal: float,
    sigma: BranchSign,
    tol: float,
) -> tuple[float, float, Point2D] | None:
    """حل سینماتیک معکوس برای یک بازوی سری دو‌مفصلی (2R).

    پارامتر sigma علامت sin(theta_distal - theta_proximal) را کنترل می‌کند:
    theta_proximal = atan2(ry, rx) - sigma * alpha
    """
    rx = target[0] - base[0]
    ry = target[1] - base[1]
    r = math.hypot(rx, ry)

    if r <= tol:
        return None
    if r > l_proximal + l_distal + tol or r < abs(l_proximal - l_distal) - tol:
        return None

    # محاسبه کسینوس زاویه بین بردار پایه->هدف و لینک اول با قانون کسینوس‌ها
    cos_alpha = (l_proximal ** 2 + r ** 2 - l_distal ** 2) / (2.0 * l_proximal * r)
    if cos_alpha < -1.0 - tol or cos_alpha > 1.0 + tol:
        return None
    # محدود کردن خطای گردکرد عددی به بازه معتبر [-1, 1] پیش از فراخوانی acos
    cos_alpha = max(-1.0, min(1.0, cos_alpha))

    phi = math.atan2(ry, rx)
    alpha = math.acos(cos_alpha)
    # علامت sigma=+1 مقدار sin(theta_dist - theta_prox) را مثبت و sigma=-1 منفی می‌کند
    theta_prox = normalize_angle(phi - sigma * alpha)

    elbow = (
        base[0] + l_proximal * math.cos(theta_prox),
        base[1] + l_proximal * math.sin(theta_prox),
    )
    theta_dist = normalize_angle(math.atan2(target[1] - elbow[1], target[0] - elbow[0]))
    return (theta_prox, theta_dist, elbow)


def inverse_kinematics(
    x: float,
    y: float,
    sigma1: BranchSign = 1,
    sigma2: BranchSign = 1,
    config: RobotConfig = DEFAULT_CONFIG,
    check_limits: bool = True,
) -> KinematicsResult | None:
    """سینماتیک معکوس (IK): محاسبه زوایای محرک برای نقطه هدف P(x, y).

    پارامترهای (sigma1, sigma2) حالت کاری (Working Mode) را تعیین می‌کنند:
        (+1, +1) -> Mf1,  (+1, -1) -> Mf2,  (-1, -1) -> Mf3,  (-1, +1) -> Mf4
    """
    if sigma1 not in (-1, 1) or sigma2 not in (-1, 1):
        raise ValueError("sigma1 و sigma2 باید +1 یا -1 باشند.")

    target = (x, y)
    left = _solve_2r_leg(
        config.base_left, target, config.L1, config.L2, sigma1, config.geom_tol
    )
    right = _solve_2r_leg(
        config.base_right, target, config.L3, config.L4, sigma2, config.geom_tol
    )
    if left is None or right is None:
        return None

    t1, t3, c = left
    t2, t4, d = right

    if check_limits and (
        not config.is_theta1_within_limits(t1)
        or not config.is_theta2_within_limits(t2)
    ):
        return None

    # تعیین حالت تجمیع از روی علامت det(A) = (p-c)x(p-d)
    det_a = (x - c[0]) * (y - d[1]) - (y - c[1]) * (x - d[0])
    assembly_mode: BranchSign = 1 if det_a >= 0.0 else -1
    mode_name = _classify_working_mode(t1, t2, t3, t4)

    return KinematicsResult(
        theta1=t1,
        theta2=t2,
        theta3=t3,
        theta4=t4,
        a=config.base_left,
        c=c,
        d=d,
        b=config.base_right,
        p=target,
        assembly_mode=assembly_mode,
        working_mode=mode_name,
    )


def inverse_kinematics_all(
    x: float,
    y: float,
    config: RobotConfig = DEFAULT_CONFIG,
    check_limits: bool = True,
) -> list[KinematicsResult]:
    """برگرداندن تمام جواب‌های معتبر IK در ۴ حالت کاری (Mf1 تا Mf4)."""
    solutions: list[KinematicsResult] = []
    for s1, s2 in WORKING_MODES.values():
        sol = inverse_kinematics(x, y, s1, s2, config, check_limits)
        if sol is not None:
            solutions.append(sol)
    return solutions
