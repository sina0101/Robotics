"""برنامه‌ریزی مسیر عاری از تکینگی (Singularity-Free Path Planning) در فضای کاری.

مبنای علمی مطابق تعریف ۶ مقاله Chablat & Wenger (2007) و نتیجه‌گیری خلاصه مقاله:
- یک «ناحیه موازی» (Parallel Aspect: WA_ij) حداکثر زیرمجموعه پیوسته از فضای کاری
  در یک حالت کاری ثابت (Mf_k) است که در آن علامت det(A) تغییر نمی‌کند و ربات
  از هیچ منحنی تکینگی مرزی (det(B)=0) یا داخلی (det(A)=0) عبور نمی‌کند.
- این ماژول:
  ۱. ایمنی یک مسیر دکارتی دلخواه (مثل خط مستقیم) را ارزیابی می‌کند.
  ۲. با جست‌وجوی A* روی شبکه فضای کاری و یک تابع هزینه حساس به حاشیه تکینگی،
     مسیری کوتاه و ایمن درون همان ناحیه موازی (Aspect) پیدا می‌کند.
  ۳. با الگوریتم هموارسازی دید مستقیم (Line-of-Sight Shortcut Smoothing)،
     تعداد شکستگی‌های مسیر را بدون نقض حاشیه ایمنی کاهش می‌دهد.
"""

from __future__ import annotations

from dataclasses import dataclass
import heapq
import math

from .config import DEFAULT_CONFIG, Point2D, RobotConfig
from .kinematics import WORKING_MODES, KinematicsResult, inverse_kinematics
from .singularity import SingularityAnalysis, analyze_singularity


@dataclass(frozen=True)
class PathEvaluation:
    """نتیجه ارزیابی سینماتیکی و ایمنی تکینگی برای یک مسیر دکارتی."""

    working_mode: str
    points: list[Point2D]
    states: list[KinematicsResult | None]
    analyses: list[SingularityAnalysis | None]
    margin: float
    is_fully_reachable: bool
    is_aspect_consistent: bool
    is_singularity_free: bool
    min_det_a_margin: float
    min_serial_margin: float
    max_cond_j: float
    path_length: float
    danger_indices: list[int]


def _polyline_length(points: list[Point2D]) -> float:
    """محاسبه طول کل یک مسیر چندخطی در صفحه دو‌بعدی."""
    return sum(
        math.hypot(points[i][0] - points[i - 1][0], points[i][1] - points[i - 1][1])
        for i in range(1, len(points))
    )


def _aspect_det_sign(sa: SingularityAnalysis, margin: float) -> int:
    """برگرداندن علامت پایدار det(A) در صورت خروج از باند خطر ±margin."""
    if abs(sa.det_a_norm) <= margin:
        return 0
    return 1 if sa.det_a_norm > 0.0 else -1


def evaluate_cartesian_path(
    points: list[Point2D],
    working_mode: str = "Mf1",
    config: RobotConfig = DEFAULT_CONFIG,
    margin: float = 0.08,
) -> PathEvaluation:
    """ارزیابی کامل یک مسیر دکارتی در یک حالت کاری مشخص (Mf1..Mf4).

    بررسی می‌کند که آیا تمام نقاط:
    - در فضای کاری قابل دسترس و محدودیت مفاصل هستند،
    - از باند خطر تکینگی نوع اول و دوم (|sin(...)| <= margin) فاصله دارند،
    - و در تمام طول مسیر دارای علامت det(A) یکسان (درون یک Aspect) باقی می‌مانند.
    """
    if working_mode not in WORKING_MODES:
        raise ValueError(f"حالت کاری نامعتبر: {working_mode}. مقادیر مجاز: {list(WORKING_MODES)}")
    if not points:
        raise ValueError("لیست نقاط مسیر نباید خالی باشد.")
    if margin <= 0.0:
        raise ValueError("حاشیه ایمنی تکینگی (margin) باید مثبت باشد.")

    s1, s2 = WORKING_MODES[working_mode]
    states: list[KinematicsResult | None] = []
    analyses: list[SingularityAnalysis | None] = []
    danger_indices: list[int] = []

    min_det_a = math.inf
    min_serial = math.inf
    max_cond = 0.0
    fully_reachable = True
    reference_sign: int | None = None
    aspect_consistent = True

    for idx, (x, y) in enumerate(points):
        sol = inverse_kinematics(x, y, s1, s2, config)
        if sol is None:
            fully_reachable = False
            states.append(None)
            analyses.append(None)
            danger_indices.append(idx)
            min_det_a = 0.0
            min_serial = 0.0
            max_cond = math.inf
            continue

        sa = analyze_singularity(sol, config, tol=margin)
        states.append(sol)
        analyses.append(sa)

        det_a_abs = abs(sa.det_a_norm)
        ser_abs = min(abs(sa.b11_norm), abs(sa.b22_norm))
        min_det_a = min(min_det_a, det_a_abs)
        min_serial = min(min_serial, ser_abs)
        max_cond = max(max_cond, sa.cond_j)

        sign_val = _aspect_det_sign(sa, margin)
        if sign_val == 0 or ser_abs <= margin:
            danger_indices.append(idx)
        else:
            if reference_sign is None:
                reference_sign = sign_val
            elif sign_val != reference_sign:
                aspect_consistent = False
                danger_indices.append(idx)

    is_safe = fully_reachable and aspect_consistent and len(danger_indices) == 0

    return PathEvaluation(
        working_mode=working_mode,
        points=points,
        states=states,
        analyses=analyses,
        margin=margin,
        is_fully_reachable=fully_reachable,
        is_aspect_consistent=aspect_consistent,
        is_singularity_free=is_safe,
        min_det_a_margin=0.0 if not math.isfinite(min_det_a) else min_det_a,
        min_serial_margin=0.0 if not math.isfinite(min_serial) else min_serial,
        max_cond_j=max_cond,
        path_length=_polyline_length(points),
        danger_indices=danger_indices,
    )


def plan_straight_path(
    start: Point2D,
    goal: Point2D,
    working_mode: str = "Mf1",
    config: RobotConfig = DEFAULT_CONFIG,
    num_samples: int = 80,
    margin: float = 0.08,
) -> PathEvaluation:
    """ایجاد و ارزیابی مسیر خط مستقیم (مبنای مقایسه) بین دو نقطه."""
    if num_samples < 2:
        raise ValueError("num_samples باید حداقل ۲ باشد.")
    pts = [
        (
            start[0] + (goal[0] - start[0]) * i / (num_samples - 1),
            start[1] + (goal[1] - start[1]) * i / (num_samples - 1),
        )
        for i in range(num_samples)
    ]
    return evaluate_cartesian_path(pts, working_mode=working_mode, config=config, margin=margin)


def _cell_clearance(
    x: float,
    y: float,
    s1: int,
    s2: int,
    required_sign: int,
    config: RobotConfig,
    margin: float,
) -> float | None:
    """بررسی ایمن بودن یک نقطه درون Aspect مطلوب و برگرداندن حاشیه فاصله تا تکینگی."""
    sol = inverse_kinematics(x, y, s1, s2, config)
    if sol is None:
        return None
    sa = analyze_singularity(sol, config, tol=margin)
    if _aspect_det_sign(sa, margin) != required_sign:
        return None
    ser_abs = min(abs(sa.b11_norm), abs(sa.b22_norm))
    if ser_abs <= margin:
        return None
    return min(abs(sa.det_a_norm), ser_abs)


def _segment_is_safe(
    p1: Point2D,
    p2: Point2D,
    s1: int,
    s2: int,
    required_sign: int,
    config: RobotConfig,
    margin: float,
    step_size: float,
) -> bool:
    """بررسی ایمنی تمام نقاط یک پاره‌خط مستقیم برای الگوریتم هموارسازی مسیر."""
    dist = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    steps = max(2, int(math.ceil(dist / step_size)) + 1)
    for i in range(steps):
        t = i / (steps - 1)
        x = p1[0] + (p2[0] - p1[0]) * t
        y = p1[1] + (p2[1] - p1[1]) * t
        if _cell_clearance(x, y, s1, s2, required_sign, config, margin) is None:
            return False
    return True


def _smooth_and_resample(
    raw_points: list[Point2D],
    s1: int,
    s2: int,
    required_sign: int,
    config: RobotConfig,
    margin: float,
    step_size: float,
    samples_per_segment: int = 8,
) -> list[Point2D]:
    """حذف نقاط میانی اضافی با حفظ حاشیه ایمنی و نمونه‌برداری یکنواخت از مسیر."""
    if len(raw_points) <= 2:
        return raw_points

    # هموارسازی حریصانه (Greedy Shortcut Smoothing)
    compact: list[Point2D] = [raw_points[0]]
    cur = 0
    while cur < len(raw_points) - 1:
        nxt = len(raw_points) - 1
        while nxt > cur + 1:
            if _segment_is_safe(
                raw_points[cur], raw_points[nxt], s1, s2, required_sign, config, margin, step_size
            ):
                break
            nxt -= 1
        compact.append(raw_points[nxt])
        cur = nxt

    # نمونه‌برداری مجدد روی پاره‌خط‌های نهایی تا نمودارها و انیمیشن نرم باشند
    dense: list[Point2D] = [compact[0]]
    for i in range(len(compact) - 1):
        p1, p2 = compact[i], compact[i + 1]
        seg_len = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        n_steps = max(2, min(40, int(math.ceil(seg_len / (step_size * 0.6))) or samples_per_segment))
        for k in range(1, n_steps + 1):
            t = k / n_steps
            dense.append((p1[0] + (p2[0] - p1[0]) * t, p1[1] + (p2[1] - p1[1]) * t))
    return dense


def plan_singularity_free_path(
    start: Point2D,
    goal: Point2D,
    working_mode: str = "Mf1",
    config: RobotConfig = DEFAULT_CONFIG,
    grid_resolution: int = 65,
    margin: float = 0.08,
    smooth: bool = True,
) -> PathEvaluation | None:
    """یافتن مسیر عاری از تکینگی با الگوریتم A* درون یک ناحیه موازی واحد (WA_ij).

    اگر مبدأ و مقصد در دو ناحیه با علامت det(A) متفاوت باشند یا مسیر پیوسته‌ای
    بدون عبور از منحنی‌های تکینگی وجود نداشته باشد، None برمی‌گرداند.
    """
    if working_mode not in WORKING_MODES:
        raise ValueError(f"حالت کاری نامعتبر: {working_mode}. مقادیر مجاز: {list(WORKING_MODES)}")
    if grid_resolution < 15:
        raise ValueError("grid_resolution باید حداقل ۱۵ باشد.")

    s1, s2 = WORKING_MODES[working_mode]
    start_sol = inverse_kinematics(start[0], start[1], s1, s2, config)
    goal_sol = inverse_kinematics(goal[0], goal[1], s1, s2, config)
    if start_sol is None or goal_sol is None:
        return None

    start_sa = analyze_singularity(start_sol, config, tol=margin)
    goal_sa = analyze_singularity(goal_sol, config, tol=margin)
    start_sign = _aspect_det_sign(start_sa, margin)
    goal_sign = _aspect_det_sign(goal_sa, margin)

    # مبدأ و مقصد باید هر دو خارج از باند خطر و در یک ناحیه موازی (علامت det(A) یکسان) باشند
    if start_sign == 0 or start_sign != goal_sign:
        return None
    if min(abs(start_sa.b11_norm), abs(start_sa.b22_norm)) <= margin:
        return None
    if min(abs(goal_sa.b11_norm), abs(goal_sa.b22_norm)) <= margin:
        return None

    # تعریف محدوده شبکه جست‌وجو بر اساس حداکثر دسترسی دو بازو
    x_min = -config.L1 - config.L2
    x_max = config.L0 + config.L3 + config.L4
    y_max = max(config.L1 + config.L2, config.L3 + config.L4)
    y_min = -y_max

    dx = (x_max - x_min) / (grid_resolution - 1)
    dy = (y_max - y_min) / (grid_resolution - 1)

    def _to_cell(pt: Point2D) -> tuple[int, int]:
        ix = max(0, min(grid_resolution - 1, round((pt[0] - x_min) / dx)))
        iy = max(0, min(grid_resolution - 1, round((pt[1] - y_min) / dy)))
        return (ix, iy)

    def _to_point(cell: tuple[int, int]) -> Point2D:
        return (x_min + cell[0] * dx, y_min + cell[1] * dy)

    # پیش‌محاسبه حاشیه تکینگی فقط هنگام بازدید در A* برای سرعت بالا
    clearance_cache: dict[tuple[int, int], float | None] = {}

    def _get_clearance(cell: tuple[int, int]) -> float | None:
        if cell not in clearance_cache:
            px, py = _to_point(cell)
            clearance_cache[cell] = _cell_clearance(px, py, s1, s2, start_sign, config, margin)
        return clearance_cache[cell]

    start_cell = _to_cell(start)
    goal_cell = _to_cell(goal)
    clearance_cache[start_cell] = min(
        abs(start_sa.det_a_norm), abs(start_sa.b11_norm), abs(start_sa.b22_norm)
    )
    clearance_cache[goal_cell] = min(
        abs(goal_sa.det_a_norm), abs(goal_sa.b11_norm), abs(goal_sa.b22_norm)
    )

    # همسایه‌های ۸جهته (افقی، عمودی و قطری)
    neighbors = [
        (1, 0, dx), (-1, 0, dx), (0, 1, dy), (0, -1, dy),
        (1, 1, math.hypot(dx, dy)), (1, -1, math.hypot(dx, dy)),
        (-1, 1, math.hypot(dx, dy)), (-1, -1, math.hypot(dx, dy)),
    ]

    def _heuristic(cell: tuple[int, int]) -> float:
        px, py = _to_point(cell)
        gx, gy = _to_point(goal_cell)
        return math.hypot(gx - px, gy - py)

    # اجرای الگوریتم A* با جریمه ملایم برای حرکت نزدیک به مرزهای تکینگی
    open_heap: list[tuple[float, float, tuple[int, int]]] = [(_heuristic(start_cell), 0.0, start_cell)]
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    g_score: dict[tuple[int, int], float] = {start_cell: 0.0}
    closed: set[tuple[int, int]] = set()

    found = False
    while open_heap:
        _f, g_cur, current = heapq.heappop(open_heap)
        if current in closed:
            continue
        if current == goal_cell:
            found = True
            break
        closed.add(current)

        for ox, oy, step_dist in neighbors:
            nx, ny = current[0] + ox, current[1] + oy
            if not (0 <= nx < grid_resolution and 0 <= ny < grid_resolution):
                continue
            nxt = (nx, ny)
            if nxt in closed:
                continue
            clr = _get_clearance(nxt)
            if clr is None:
                continue

            # تابع هزینه: طول گام + جریمه معکوس فاصله از تکینگی (دفع نرم از منحنی‌های خطر)
            repulsion = 0.04 / (clr + 0.05)
            tentative_g = g_cur + step_dist * (1.0 + repulsion)
            if tentative_g < g_score.get(nxt, math.inf):
                came_from[nxt] = current
                g_score[nxt] = tentative_g
                heapq.heappush(open_heap, (tentative_g + _heuristic(nxt), tentative_g, nxt))

    if not found:
        return None

    # بازسازی مسیر از مقصد به مبدأ و اتصال دقیق به مختصات پیوسته start و goal
    cells: list[tuple[int, int]] = [goal_cell]
    cur_cell = goal_cell
    while cur_cell in came_from:
        cur_cell = came_from[cur_cell]
        cells.append(cur_cell)
    cells.reverse()

    raw_points: list[Point2D] = [start] + [_to_point(c) for c in cells[1:-1]] + [goal]
    final_points = (
        _smooth_and_resample(
            raw_points, s1, s2, start_sign, config, margin, step_size=min(dx, dy) * 0.5
        )
        if smooth
        else raw_points
    )
    return evaluate_cartesian_path(final_points, working_mode=working_mode, config=config, margin=margin)


def find_safest_working_mode_for_path(
    start: Point2D,
    goal: Point2D,
    config: RobotConfig = DEFAULT_CONFIG,
    margin: float = 0.08,
    grid_resolution: int = 55,
) -> PathEvaluation | None:
    """مقایسه ۴ حالت کاری و انتخاب ایمن‌ترین مسیر (بیشترین حاشیه فاصله از تکینگی)."""
    best: PathEvaluation | None = None
    best_score = -1.0
    for wm in WORKING_MODES:
        ev = plan_singularity_free_path(
            start, goal, working_mode=wm, config=config, grid_resolution=grid_resolution, margin=margin
        )
        if ev is None or not ev.is_singularity_free:
            continue
        score = min(ev.min_det_a_margin, ev.min_serial_margin)
        if score > best_score:
            best_score = score
            best = ev
    return best
