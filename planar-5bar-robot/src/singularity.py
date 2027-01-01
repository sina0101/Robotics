"""تحلیل دیفرانسیلی، ماتریس‌های ژاکوبین و تشخیص نقاط تکینگی ربات ۵ میله‌ای صفحه‌ای.

فرمول‌بندی مطابق بخش‌های ۲ و ۳ مقاله مرجع:
Damien Chablat & Philippe Wenger (2007),
"Working modes and aspects in fully parallel manipulators" (arXiv:0707.2006)
و دسته‌بندی سه‌گانه Gosselin & Angeles (1990):

    A * p_dot = B * theta_dot   (معادل J_x * x_dot + J_theta * theta_dot = 0)

که در آن:
    J_x = A = [[(p - c)^T], [(p - d)^T]]
    J_theta = -B = -diag(L1*L2*sin(theta3 - theta1), L3*L4*sin(theta4 - theta2))

انواع تکینگی:
- Type I (معکوس / سری / مرزی): det(B) = 0  (هم‌خط شدن A,C,P یا B,D,P)
- Type II (مستقیم / موازی / داخلی): det(A) = 0  (هم‌خط شدن C,D,P)
- Type III (ترکیبی / معماری): det(A) = 0 و det(B) = 0 به‌صورت هم‌زمان
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import math
from typing import Literal

from .config import DEFAULT_CONFIG, Point2D, RobotConfig
from .kinematics import KinematicsResult, joint_c, normalize_angle

Matrix2x2 = tuple[tuple[float, float], tuple[float, float]]
AspectSign = Literal["P", "N", "0"]


class SingularityType(str, Enum):
    """دسته‌بندی سه‌گانه نقاط تکینگی در مکانیزم‌های حلقه-بسته (Gosselin & Angeles)."""

    NONE = "none"
    TYPE_I = "type_1_serial"       # det(J_theta) = det(B) = 0 (مرزی)
    TYPE_II = "type_2_parallel"    # det(J_x) = det(A) = 0 (داخلی / خطرناک)
    TYPE_III = "type_3_combined"   # det(A) = 0 و det(B) = 0 (ترکیبی)


@dataclass(frozen=True)
class SingularityAnalysis:
    """نتیجه کامل تحلیل ژاکوبین و تکینگی برای یک پیکربندی ربات."""

    # ماتریس‌های ژاکوبین (مطابق مقاله: A = J_x و B = -J_theta)
    matrix_a: Matrix2x2
    matrix_b: Matrix2x2
    matrix_j: Matrix2x2 | None  # J = A^{-1} B در صورت غیرتکین بودن A

    # دترمینان‌های خام و نرمال‌شده (بی‌بعد در بازه [-1, 1])
    det_a: float
    det_b: float
    det_a_norm: float  # sin(theta4 - theta3)
    b11_norm: float    # sin(theta3 - theta1)
    b22_norm: float    # sin(theta4 - theta2)

    # عدد شرط و معیار قابلیت دستکاری (Manipulability)
    cond_a: float
    cond_b: float
    cond_j: float
    manipulability: float  # |det(J)| در صورت وجود J

    # طبقه‌بندی تکینگی و امضای ناحیه تعمیم‌یافته (Table 1 مقاله)
    singularity_type: SingularityType
    serial_leg: Literal["none", "left", "right", "both"]
    aspect_signature: tuple[AspectSign, AspectSign, AspectSign]
    tolerance: float

    @property
    def is_singular(self) -> bool:
        return self.singularity_type is not SingularityType.NONE

    @property
    def is_parallel_singular(self) -> bool:
        return self.singularity_type in (
            SingularityType.TYPE_II,
            SingularityType.TYPE_III,
        )

    @property
    def is_serial_singular(self) -> bool:
        return self.singularity_type in (
            SingularityType.TYPE_I,
            SingularityType.TYPE_III,
        )

    @property
    def j_x(self) -> Matrix2x2:
        """نام مستعار سازگار با خلاصه مقاله: J_x = A."""
        return self.matrix_a

    @property
    def j_theta(self) -> Matrix2x2:
        """نام مستعار سازگار با خلاصه مقاله: J_theta = -B."""
        return (
            (-self.matrix_b[0][0], -self.matrix_b[0][1]),
            (-self.matrix_b[1][0], -self.matrix_b[1][1]),
        )


def det_2x2(m: Matrix2x2) -> float:
    """محاسبه دقیق دترمینان یک ماتریس ۲×۲."""
    return m[0][0] * m[1][1] - m[0][1] * m[1][0]


def inv_2x2(m: Matrix2x2, eps: float = 1e-12) -> Matrix2x2 | None:
    """وارون دقیق یک ماتریس ۲×۲؛ در صورت تکین بودن None برمی‌گرداند."""
    d = det_2x2(m)
    if abs(d) <= eps:
        return None
    inv_d = 1.0 / d
    return (
        (m[1][1] * inv_d, -m[0][1] * inv_d),
        (-m[1][0] * inv_d, m[0][0] * inv_d),
    )


def matmul_2x2(m1: Matrix2x2, m2: Matrix2x2) -> Matrix2x2:
    """ضرب دو ماتریس ۲×۲."""
    return (
        (
            m1[0][0] * m2[0][0] + m1[0][1] * m2[1][0],
            m1[0][0] * m2[0][1] + m1[0][1] * m2[1][1],
        ),
        (
            m1[1][0] * m2[0][0] + m1[1][1] * m2[1][0],
            m1[1][0] * m2[0][1] + m1[1][1] * m2[1][1],
        ),
    )


def singular_values_2x2(m: Matrix2x2) -> tuple[float, float]:
    """محاسبه تحلیلی مقادیر تکین (sigma_max, sigma_min) برای ماتریس ۲×۲.

    بر اساس مقادیر ویژه ماتریس M^T M:
        sigma_max^2 + sigma_min^2 = ||M||_F^2 = s
        sigma_max   * sigma_min   = |det(M)|
    """
    a, b = m[0]
    c, d = m[1]
    s = a * a + b * b + c * c + d * d
    det = a * d - b * c
    disc = math.sqrt(max(0.0, s * s - 4.0 * det * det))
    sigma_max = math.sqrt(max(0.0, 0.5 * (s + disc)))
    sigma_min = math.sqrt(max(0.0, 0.5 * (s - disc)))
    return (sigma_max, sigma_min)


def condition_number_2x2(m: Matrix2x2) -> float:
    """محاسبه عدد شرط (kappa = sigma_max / sigma_min) برای ماتریس ۲×۲."""
    s_max, s_min = singular_values_2x2(m)
    if s_min <= 1e-15:
        return math.inf
    return s_max / s_min


def jacobian_a(state: KinematicsResult) -> Matrix2x2:
    """تشکیل ماتریس ژاکوبین مستقیم A (معادل J_x) مطابق معادله (7b) مقاله."""
    return (
        (state.p[0] - state.c[0], state.p[1] - state.c[1]),
        (state.p[0] - state.d[0], state.p[1] - state.d[1]),
    )


def jacobian_b(
    state: KinematicsResult,
    config: RobotConfig = DEFAULT_CONFIG,
) -> Matrix2x2:
    """تشکیل ماتریس ژاکوبین معکوس قطری B (معادل -J_theta) مطابق معادله (7c) مقاله."""
    b11 = config.L1 * config.L2 * math.sin(state.theta3 - state.theta1)
    b22 = config.L3 * config.L4 * math.sin(state.theta4 - state.theta2)
    return ((b11, 0.0), (0.0, b22))


def _sign_label(value: float, tol: float) -> AspectSign:
    """برچسب علامت مطابق جدول ۱ مقاله: 'P' (مثبت)، 'N' (منفی)، '0' (تکین)."""
    if abs(value) <= tol:
        return "0"
    return "P" if value > 0.0 else "N"


def analyze_singularity(
    state: KinematicsResult,
    config: RobotConfig = DEFAULT_CONFIG,
    tol: float | None = None,
) -> SingularityAnalysis:
    """تحلیل کامل ژاکوبین‌ها، عدد شرط و نوع تکینگی در یک پیکربندی ربات.

    پارامتر tol آستانه تشخیص تکینگی روی مقادیر نرمال‌شده بی‌بعد sin(...) است.
    اگر None باشد، از config.singularity_tol استفاده می‌شود.
    """
    threshold = config.singularity_tol if tol is None else tol
    if threshold <= 0.0:
        raise ValueError("آستانه تشخیص تکینگی (tol) باید مثبت باشد.")

    mat_a = jacobian_a(state)
    mat_b = jacobian_b(state, config)

    da = det_2x2(mat_a)
    db = det_2x2(mat_b)

    # دترمینان‌های نرمال‌شده بی‌بعد در بازه [-1, 1] تا آستانه tol مستقل از مقیاس طول باشد:
    # det(A) = L2*L4*sin(theta4-theta3) ، B11 = L1*L2*sin(theta3-theta1) ، B22 = L3*L4*sin(theta4-theta2)
    det_a_norm = math.sin(state.theta4 - state.theta3)
    b11_norm = math.sin(state.theta3 - state.theta1)
    b22_norm = math.sin(state.theta4 - state.theta2)

    # تشخیص تکینگی موازی (داخلی) و سری (مرزی)
    parallel_sing = abs(det_a_norm) <= threshold
    left_serial = abs(b11_norm) <= threshold
    right_serial = abs(b22_norm) <= threshold
    serial_sing = left_serial or right_serial

    if left_serial and right_serial:
        serial_leg: Literal["none", "left", "right", "both"] = "both"
    elif left_serial:
        serial_leg = "left"
    elif right_serial:
        serial_leg = "right"
    else:
        serial_leg = "none"

    # طبقه‌بندی سه‌گانه Gosselin & Angeles (1990)
    if parallel_sing and serial_sing:
        s_type = SingularityType.TYPE_III
    elif parallel_sing:
        s_type = SingularityType.TYPE_II
    elif serial_sing:
        s_type = SingularityType.TYPE_I
    else:
        s_type = SingularityType.NONE

    # در صورت معکوس‌پذیر بودن A، ژاکوبین کلی مجری نهایی J = A^{-1} B محاسبه می‌شود
    inv_a = inv_2x2(mat_a, eps=1e-12)
    if inv_a is not None:
        mat_j = matmul_2x2(inv_a, mat_b)
        cond_j = condition_number_2x2(mat_j)
        manip = abs(det_2x2(mat_j))
    else:
        mat_j = None
        cond_j = math.inf
        manip = 0.0

    aspect_sig: tuple[AspectSign, AspectSign, AspectSign] = (
        _sign_label(det_a_norm, threshold),
        _sign_label(b11_norm, threshold),
        _sign_label(b22_norm, threshold),
    )

    return SingularityAnalysis(
        matrix_a=mat_a,
        matrix_b=mat_b,
        matrix_j=mat_j,
        det_a=da,
        det_b=db,
        det_a_norm=det_a_norm,
        b11_norm=b11_norm,
        b22_norm=b22_norm,
        cond_a=condition_number_2x2(mat_a),
        cond_b=condition_number_2x2(mat_b),
        cond_j=cond_j,
        manipulability=manip,
        singularity_type=s_type,
        serial_leg=serial_leg,
        aspect_signature=aspect_sig,
        tolerance=threshold,
    )


def sample_serial_singularity_circles(
    config: RobotConfig = DEFAULT_CONFIG,
) -> list[tuple[Point2D, float, str]]:
    """استخراج دایره‌های تحلیلی تکینگی نوع اول (مرزی) det(B) = 0 مطابق شکل ۷ مقاله.

    خروجی شامل لیست (مرکز، شعاع، برچسب) برای ۴ دایره مرزی بازوی چپ و راست است.
    """
    return [
        (config.base_left, config.L1 + config.L2, "left_outer"),
        (config.base_left, abs(config.L1 - config.L2), "left_inner"),
        (config.base_right, config.L3 + config.L4, "right_outer"),
        (config.base_right, abs(config.L3 - config.L4), "right_inner"),
    ]


def sample_parallel_singularity_locus(
    config: RobotConfig = DEFAULT_CONFIG,
    num_theta: int = 360,
    check_limits: bool = True,
) -> list[Point2D]:
    """محاسبه تحلیلی مکان هندسی نقاط تکینگی نوع دوم (داخلی) det(A) = 0.

    در تکینگی موازی، نقاط C و D و P هم‌خط هستند (theta3 - theta4 = k*pi)، بنابراین:
    - حالت بازشده (extended):  ||D - C|| = L2 + L4
    - حالت تا‌شده (folded):   ||D - C|| = |L2 - L4|

    با جاروب زاویه theta1 و حل تقاطع دایره (B, L3) با (C, L_cd)، تمام نقاط دقیق
    منحنی تکینگی موازی با دقت تحلیلی استخراج می‌شوند.
    """
    if num_theta < 4:
        raise ValueError("num_theta باید حداقل ۴ باشد.")

    points: list[Point2D] = []
    bx, by = config.base_right
    l2, l3, l4 = config.L2, config.L3, config.L4

    # دو فاصله ممکن بین C و D هنگام هم‌خطی C, D, P
    cases: list[tuple[str, float]] = [("extended", l2 + l4)]
    diff = abs(l2 - l4)
    if diff > config.geom_tol:
        cases.append(("folded", diff))

    for i in range(num_theta):
        t1 = -math.pi + (2.0 * math.pi * i) / num_theta
        if check_limits and not config.is_theta1_within_limits(t1):
            continue

        cx, cy = joint_c(t1, config)
        vx, vy = bx - cx, by - cy
        dist = math.hypot(vx, vy)
        if dist <= config.geom_tol:
            continue

        ux, uy = vx / dist, vy / dist
        for kind, l_cd in cases:
            if dist > l_cd + l3 + config.geom_tol or dist < abs(l_cd - l3) - config.geom_tol:
                continue

            proj = (l_cd ** 2 - l3 ** 2 + dist ** 2) / (2.0 * dist)
            h_sq = l_cd ** 2 - proj ** 2
            if h_sq < -config.geom_tol:
                continue
            h = math.sqrt(max(0.0, h_sq))

            mx = cx + proj * ux
            my = cy + proj * uy
            for sign in (1.0, -1.0):
                dx = mx + sign * h * (-uy)
                dy = my + sign * h * ux
                t2 = normalize_angle(math.atan2(dy - by, dx - bx))
                if check_limits and not config.is_theta2_within_limits(t2):
                    continue

                if kind == "extended":
                    scale = l2 / (l2 + l4)
                else:
                    scale = l2 / (l2 - l4)
                px = cx + scale * (dx - cx)
                py = cy + scale * (dy - cy)
                points.append((px, py))

    # حالت خاص متقارن (L2 == L4): تکینگی تا‌شده هنگام انطباق دو مفصل میانی (C == D)
    # در این حالت P روی دایره‌ای به مرکز تقاطع (A, L1) و (B, L3) و شعاع L2 قرار می‌گیرد.
    if diff <= config.geom_tol:
        l0, l1, l3_val = config.L0, config.L1, config.L3
        if abs(l1 - l3_val) - config.geom_tol <= l0 <= l1 + l3_val + config.geom_tol:
            proj = (l1 ** 2 - l3_val ** 2 + l0 ** 2) / (2.0 * l0)
            h_sq = l1 ** 2 - proj ** 2
            if h_sq >= -config.geom_tol:
                h = math.sqrt(max(0.0, h_sq))
                m_candidates = [(proj, 0.0)] if h <= config.geom_tol else [(proj, h), (proj, -h)]
                for mx, my in m_candidates:
                    t1_m = normalize_angle(math.atan2(my, mx))
                    t2_m = normalize_angle(math.atan2(my, mx - l0))
                    if check_limits and (
                        not config.is_theta1_within_limits(t1_m)
                        or not config.is_theta2_within_limits(t2_m)
                    ):
                        continue
                    for k in range(num_theta):
                        phi = -math.pi + (2.0 * math.pi * k) / num_theta
                        points.append((mx + l2 * math.cos(phi), my + l2 * math.sin(phi)))

    return points
