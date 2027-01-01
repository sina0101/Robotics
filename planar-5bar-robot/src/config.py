"""پارامترهای هندسی و تنظیمات شبیه‌سازی ربات موازی ۵ میله‌ای صفحه‌ای.

مبنای دستگاه مختصات و نام‌گذاری لینک‌ها مطابق شکل ۵ مقاله مرجع است:
Damien Chablat & Philippe Wenger (2007),
"Working modes and aspects in fully parallel manipulators" (arXiv:0707.2006)

- مفصل محرک چپ در مبدا A = (0, 0) با لینک‌های L1 (A->C) و L2 (C->P).
- مفصل محرک راست در B = (L0, 0) با لینک‌های L3 (B->D) و L4 (D->P).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path

Point2D = tuple[float, float]

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_OUTPUT_DIR = PROJECT_ROOT / "outputs"


@dataclass(frozen=True)
class RobotConfig:
    """پیکربندی هندسی، محدودیت مفاصل و تنظیمات عددی ربات ۵ میله‌ای صفحه‌ای.

    مقادیر پیش‌فرض دقیقاً مطابق بخش ۳ مقاله مرجع (ص. ۴) هستند:
    L0 = 9, L1 = 8, L2 = 5, L3 = 5, L4 = 8
    """

    # طول لینک‌ها
    L0: float = 9.0  # فاصله دو مفصل پایه A و B
    L1: float = 8.0  # لینک محرک چپ (A -> C)
    L2: float = 5.0  # لینک پسیو چپ (C -> P)
    L3: float = 5.0  # لینک محرک راست (B -> D)
    L4: float = 8.0  # لینک پسیو راست (D -> P)

    # محدودیت زوایای مفاصل محرک (رادیان) — به‌صورت پیش‌فرض حرکت کامل مجاز است
    theta1_min: float = -math.pi
    theta1_max: float = math.pi
    theta2_min: float = -math.pi
    theta2_max: float = math.pi

    # تنظیمات عددی و شبیه‌سازی (مورد استفاده در فازهای بعدی پروژه)
    num_samples: int = 200
    singularity_tol: float = 1e-3
    geom_tol: float = 1e-9
    output_dir: Path = DEFAULT_OUTPUT_DIR

    def __post_init__(self) -> None:
        for name, value in (
            ("L0", self.L0),
            ("L1", self.L1),
            ("L2", self.L2),
            ("L3", self.L3),
            ("L4", self.L4),
        ):
            if value <= 0.0:
                raise ValueError(f"طول لینک {name} باید مثبت باشد، مقدار دریافتی: {value}")

        if self.theta1_min >= self.theta1_max:
            raise ValueError("theta1_min باید کمتر از theta1_max باشد.")
        if self.theta2_min >= self.theta2_max:
            raise ValueError("theta2_min باید کمتر از theta2_max باشد.")
        if self.num_samples < 2:
            raise ValueError("num_samples باید حداقل ۲ باشد.")
        if self.singularity_tol <= 0.0 or self.geom_tol <= 0.0:
            raise ValueError("تلورانس‌های عددی باید مثبت باشند.")

    @classmethod
    def symmetric(
        cls,
        L0: float = 9.0,
        L1: float = 6.0,
        L2: float = 6.0,
        **kwargs,
    ) -> "RobotConfig":
        """ساخت پیکربندی متقارن (L3 = L1 و L4 = L2) مطابق شماتیک مفهومی مخزن."""
        return cls(L0=L0, L1=L1, L2=L2, L3=L1, L4=L2, **kwargs)

    @property
    def base_left(self) -> Point2D:
        """مختصات مفصل پایه چپ A."""
        return (0.0, 0.0)

    @property
    def base_right(self) -> Point2D:
        """مختصات مفصل پایه راست B."""
        return (self.L0, 0.0)

    def is_theta1_within_limits(self, theta1: float) -> bool:
        """بررسی قرار داشتن زاویه مفصل محرک چپ در بازه مجاز."""
        return self._angle_in_range(theta1, self.theta1_min, self.theta1_max)

    def is_theta2_within_limits(self, theta2: float) -> bool:
        """بررسی قرار داشتن زاویه مفصل محرک راست در بازه مجاز."""
        return self._angle_in_range(theta2, self.theta2_min, self.theta2_max)

    def _angle_in_range(self, angle: float, low: float, high: float) -> bool:
        """بررسی تعلق زاویه (با نرمال‌سازی به تناوب 2π) به بازه [low, high].

        اگر طول بازه مجاز حداقل 2π باشد تمام زوایا معتبرند؛ در غیر این صورت،
        اختلاف زاویه از low به پیمانه 2π منتقل و با طول بازه مقایسه می‌شود.
        """
        if high - low >= 2.0 * math.pi - self.geom_tol:
            return True
        shifted = (angle - low) % (2.0 * math.pi)
        return shifted <= (high - low) + self.geom_tol


DEFAULT_CONFIG = RobotConfig()
