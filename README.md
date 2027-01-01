# تحلیل سینماتیک، فضای کاری، تکینگی و برنامه‌ریزی مسیر ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage)

پروژه پایانی درس **اصول رباتیک** (مبتنی بر کتاب *Modern Robotics* نوشته Kevin M. Lynch و Frank C. Park) — **دانشگاه فسا**

<p align="center">
  <img src="./Gemini_Generated_Image_5388fk5388fk5388.jpg" alt="شماتیک هندسی و مدل مفهومی سه‌بعدی ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage)" width="780" />
</p>
<p align="center">
  <em>شماتیک هندسی (چپ) و مدل مفهومی سه‌بعدی (راست) ربات موازی ۵ میله‌ای صفحه‌ای با دو موتور محرک پایه</em>
</p>

---

## معرفی و دستاوردهای پروژه

در این مخزن، مکانیزم موازی حلقه-بسته **۵ میله‌ای صفحه‌ای (Planar 5-Bar Parallel Robot)** به‌صورت کامل مدل‌سازی، تحلیل، شبیه‌سازی و آزمایش شده است:

1. **مدل‌سازی و سینماتیک ([kinematics.py](planar-5bar-robot/src/kinematics.py)):** استخراج معادلات بستار حلقه ($F(\theta, x)=0$)، پیاده‌سازی سینماتیک مستقیم (**FK**) در دو حالت تجمیع (*Assembly Modes*) و سینماتیک معکوس (**IK**) در چهار حالت کاری (*Working Modes: Mf1–Mf4*) با راستی‌آزمایی در برابر فرمول‌بندی حاصل‌ضرب نمایی (**PoE**) کتاب *Modern Robotics* (`mr.FKinSpace`).
2. **تحلیل ژاکوبین و تکینگی ([singularity.py](planar-5bar-robot/src/singularity.py)):** تشکیل ماتریس‌های ژاکوبین مستقیم $A$ ($J_x$) و معکوس قطری $B$ ($-J_\theta$)، محاسبه تحلیلی مقادیر تکین و عدد شرط ($\kappa$)، طبقه‌بندی سه‌گانه تکینگی (**Type I / II / III**) و استخراج تحلیلی دایره‌های تکینگی مرزی و منحنی تکینگی موازی (شامل حالت خاص متقارن $L_2 = L_4$).
3. **تحلیل فضای کاری و فضای مفصل ([workspace.py](planar-5bar-robot/src/workspace.py)):** نمونه‌برداری دقیق فضای کاری قابل دسترس (**۵۲۱۲** نقطه در شبکه `140×140`)، تفکیک نواحی تعمیم‌یافته (*Generalized Aspects*) در ۴ حالت کاری و بازتولید شکل‌های **۹ تا ۱۲** و آمار جدول ۱ مقاله مرجع.
4. **برنامه‌ریزی مسیر عاری از تکینگی ([planner.py](planar-5bar-robot/src/planner.py)):** الگوریتم **A\*** روی شبکه فضای کاری همراه با جریمه نزدیکی به مرزهای تکینگی و هموارسازی دید مستقیم (*Shortcut Smoothing*) برای یافتن مسیر ایمن درون یک ناحیه موازی واحد ($WA_{ij}$).
5. **شبیه‌ساز گرافیکی تعاملی ([simulator.py](planar-5bar-robot/src/simulator.py)):** محیط زنده **Matplotlib** با اسلایدرهای $\theta_1, \theta_2$، دکمه‌های تغییر حالت تجمیع (`FK: ±1`) و حالت کاری (`IK: Mf1..Mf4`)، قابلیت **کلیک روی صفحه برای حرکت با IK**، تغییر رنگ پویای لینک‌ها در نزدیکی تکینگی و تولید انیمیشن `GIF`.

---

## مبانی ریاضی (مطابق مقاله مرجع Chablat & Wenger 2007)

با فرض قرارگیری مفصل پایه چپ در $A=(0,0)$ و مفصل پایه راست در $B=(L_0,0)$:
- **بازوی چپ:** $A \xrightarrow{L_1,\;\theta_1} C \xrightarrow{L_2,\;\theta_3} P(x,y)$
- **بازوی راست:** $B \xrightarrow{L_3,\;\theta_2} D \xrightarrow{L_4,\;\theta_4} P(x,y)$
- **ابعاد پیش‌فرض مقاله (بخش ۳، ص. ۴):** $L_0=9,\; L_1=8,\; L_2=5,\; L_3=5,\; L_4=8$ (همچنین پیکربندی متقارن $L_0=9,\; L_1=L_2=L_3=L_4=6$ با فلگ `--config symmetric` پشتیبانی می‌شود).

### معادلات بستار حلقه و سرعت

$$
F_1 = (x - L_1\cos\theta_1)^2 + (y - L_1\sin\theta_1)^2 - L_2^2 = 0
$$

$$
F_2 = (x - L_0 - L_3\cos\theta_2)^2 + (y - L_3\sin\theta_2)^2 - L_4^2 = 0
$$

با مشتق‌گیری زمانی از معادلات بستار حلقه، معادله سرعت سیستم به‌صورت $A\dot{p} = B\dot{\theta}$ (معادل $J_x\dot{x} + J_\theta\dot{\theta} = 0$) به دست می‌آید:

$$
A = \begin{bmatrix} (p - c)^T \\ (p - d)^T \end{bmatrix}, \qquad
B = \begin{bmatrix} L_1 L_2 \sin(\theta_3 - \theta_1) & 0 \\ 0 & L_3 L_4 \sin(\theta_4 - \theta_2) \end{bmatrix}
$$

### طبقه‌بندی سه‌گانه نقاط تکینگی (Gosselin & Angeles 1990)

| نوع تکینگی | شرط ریاضی | شرط هندسی در ربات ۵ میله‌ای | رفتار فیزیکی |
| :--- | :--- | :--- | :--- |
| **Type I** (سری / مرزی) | $\det(B) = 0$ | هم‌خط شدن $(A,C,P)$ یا $(B,D,P)$ | قرارگیری روی مرز فضای کاری و از دست دادن یک درجه آزادی |
| **Type II** (موازی / داخلی) | $\det(A) = 0$ | هم‌خط شدن $(C,D,P)$ | لقی غیرقابل‌کنترل درون فضای کاری و افزایش شدید نیروهای داخلی |
| **Type III** (ترکیبی / معماری) | $\det(A)=\det(B)=0$ | رخداد هم‌زمان هر دو شرط بالا | ترکیب رفتار مرزی و ناپایداری داخلی |

---

## گالری خروجی‌های گرافیکی واقعی

تمام تصاویر زیر مستقیماً توسط اجرای `planar-5bar-robot/main.py` تولید شده‌اند:

### ۱. تحلیل فضای کاری و تفکیک ۴ حالت کاری (`Mf1` تا `Mf4`)
<p align="center">
  <img src="./planar-5bar-robot/outputs/workspace_analysis.png" alt="تحلیل فضای کاری و منحنی‌های تکینگی" width="880" />
</p>

### ۲. فضای مفصل و نواحی تعمیم‌یافته (مطابق شکل‌های ۹ تا ۱۲ مقاله مرجع)
<p align="center">
  <img src="./planar-5bar-robot/outputs/joint_space_aspects.png" alt="فضای مفصل و چهار حالت کاری" width="660" />
</p>

### ۳. مقایسه وضعیت‌های سینماتیکی (عادی، تکینگی Type I و Type II)
<p align="center">
  <img src="./planar-5bar-robot/outputs/simulation_snapshot.png" alt="مقایسه سه وضعیت سینماتیکی" width="900" />
</p>

### ۴. مقایسه مسیر مستقیم (خطرناک) با مسیر ایمن A\* درون یک Aspect
<p align="center">
  <img src="./planar-5bar-robot/outputs/path_planning_comparison.png" alt="مقایسه برنامه‌ریزی مسیر عاری از تکینگی" width="880" />
</p>

### ۵. انیمیشن حرکت ربات همراه با داشبورد تلمتری تکینگی
<p align="center">
  <img src="./planar-5bar-robot/outputs/simulation_animation.gif" alt="انیمیشن شبیه‌سازی ربات ۵ میله‌ای" width="820" />
</p>

---

## فلوچارت معماری و جریان اجرای پروژه

```mermaid
flowchart TD
    A(["شروع و انتخاب پیکربندی هندسی"]) --> B["config.py: ابعاد و محدودیت مفاصل"]
    B --> C["kinematics.py: معادلات بستار حلقه، FK و IK"]
    C --> D["singularity.py: ماتریس‌های A/B، عدد شرط و منحنی‌های تکینگی"]
    D --> E["workspace.py: فضای کاری دکارتی و فضای مفصل Mf1..Mf4"]
    D --> F["planner.py: برنامه‌ریزی مسیر A* درون یک Aspect"]
    E --> G["simulator.py: پنجره تعاملی Matplotlib، تصویر مقایسه‌ای و GIF"]
    F --> G
    G --> H(["ذخیره خروجی‌ها در پوشه outputs/"])
```

---

## ساختار درختی فایل‌های مخزن

```text
Robotics/
├── README.md                                        # مستندات اصلی مخزن، فرمول‌ها، خروجی‌ها و راهنمای اجرا
├── Gemini_Generated_Image_5388fk5388fk5388.jpg      # تصویر شماتیک هندسی و مدل سه‌بعدی ربات
└── planar-5bar-robot/
    ├── README.md                                    # مستندات داخلی پوشه پروژه
    ├── .gitignore                                   # نادیده گرفتن __pycache__، محیط مجازی و فایل‌های IDE
    ├── requirements.txt                             # کتابخانه‌های مورد نیاز (numpy, matplotlib, modern-robotics)
    ├── main.py                                      # نقطه ورود اصلی و هماهنگ‌سازی تمام ماژول‌ها (CLI + GUI)
    ├── src/
    │   ├── __init__.py                              # تعریف پکیج و export توابع و کلاس‌های کلیدی
    │   ├── config.py                                # پارامترهای هندسی (L0..L4)، محدودیت مفاصل و تنظیمات عددی
    │   ├── kinematics.py                            # بستار حلقه، FK (دو حالت تجمیع) و IK (چهار حالت کاری)
    │   ├── singularity.py                           # ژاکوبین A/B، عدد شرط، Type I/II/III و مکان هندسی تحلیلی
    │   ├── workspace.py                             # محاسبه و ترسیم فضای کاری دکارتی و فضای مفصل
    │   ├── planner.py                               # برنامه‌ریزی مسیر عاری از تکینگی با الگوریتم A*
    │   └── simulator.py                             # شبیه‌ساز گرافیکی تعاملی، اسنپ‌شات و انیمیشن GIF
    ├── tests/
    │   ├── test_robot.py                            # تست‌های FK/IK، Modern Robotics PoE، ژاکوبین و تکینگی
    │   └── test_planner.py                          # تست‌های ایمنی مسیر مستقیم، A* و انتخاب حالت کاری
    ├── docs/
    │   ├── Reference_Paper.pdf                      # مقاله مرجع Chablat & Wenger (2007) — arXiv:0707.2006
    │   └── Singularity_Paper_Summary.pdf            # خلاصه ساختاریافته مقاله مرجع به زبان فارسی
    └── outputs/
        ├── workspace_analysis.png                   # نمودار فضای کاری و ۴ حالت کاری Mf1..Mf4
        ├── joint_space_aspects.png                  # نمودار فضای مفصل مطابق شکل‌های ۹ تا ۱۲ مقاله
        ├── simulation_snapshot.png                  # تصویر مقایسه‌ای وضعیت عادی، Type I و Type II
        ├── path_planning_comparison.png             # مقایسه مسیر مستقیم و مسیر ایمن A*
        └── simulation_animation.gif                 # انیمیشن ۸۰ فریمی با داشبورد تلمتری زنده
```

---

## تقسیم کار اعضای گروه

<table dir="rtl">
  <thead>
    <tr>
      <th dir="rtl" align="right">عضو گروه</th>
      <th dir="rtl" align="right">نقش و مسئولیت اصلی</th>
      <th dir="rtl" align="right">شرح وظایف و خروجی‌ها</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td dir="rtl" align="right"><strong>سینا جعفری</strong></td>
      <td dir="rtl" align="right">معماری کد، شبیه‌سازی و تحلیل تکینگی</td>
      <td dir="rtl" align="right">
        <ul dir="rtl">
          <li>راه‌اندازی مخزن GitHub و مدیریت کامیت‌های تدریجی</li>
          <li>پیاده‌سازی شبیه‌سازی گرافیکی تعاملی و انیمیشن (<code dir="ltr">simulator.py</code>، <code dir="ltr">main.py</code>)</li>
          <li>استخراج ماتریس‌های ژاکوبین، تشخیص نقاط تکینگی و برنامه‌ریزی مسیر (<code dir="ltr">singularity.py</code>، <code dir="ltr">planner.py</code>)</li>
          <li>ضبط ویدیوی ۳ دقیقه‌ای عملکرد شبیه‌سازی</li>
        </ul>
      </td>
    </tr>
    <tr>
      <td dir="rtl" align="right"><strong>عارف رستمی</strong></td>
      <td dir="rtl" align="right">ریاضیات سینماتیک و الگوریتم فضای کاری</td>
      <td dir="rtl" align="right">
        <ul dir="rtl">
          <li>استخراج معادلات Loop-Closure و پیاده‌سازی توابع FK و IK (<code dir="ltr">kinematics.py</code>)</li>
          <li>پیاده‌سازی الگوریتم محاسبه و ترسیم فضای کاری و فضای مفصل (<code dir="ltr">workspace.py</code>)</li>
          <li>مستندسازی بخش ریاضیات، فلوچارت‌ها و نمودارها در گزارش نهایی</li>
        </ul>
      </td>
    </tr>
    <tr>
      <td dir="rtl" align="right"><strong>ساره دبیری</strong></td>
      <td dir="rtl" align="right">مقاله علمی، ارائه و تحلیل مفهومی</td>
      <td dir="rtl" align="right">
        <ul dir="rtl">
          <li>مطالعه و خلاصه‌سازی مقاله <em>Working modes and aspects in fully parallel manipulators</em></li>
          <li>آماده‌سازی فایل ارائه (اسلایدها) برای دفاع کلاسی</li>
          <li>تدوین بخش مقدمه، تحلیل نتایج و تست نهایی کدها</li>
        </ul>
      </td>
    </tr>
  </tbody>
</table>

---

## نحوه نصب و اجرا

```bash
# ۱. کلون کردن مخزن
git clone https://github.com/sina0101/Robotics.git
cd Robotics/planar-5bar-robot

# ۲. ساخت و فعال‌سازی محیط مجازی
python -m venv .venv
# ویندوز (PowerShell):
.\.venv\Scripts\Activate.ps1
# لینوکس / مک:
source .venv/bin/activate

# ۳. نصب پیش‌نیازها
pip install -r requirements.txt

# ۴. اجرای کامل (تولید تمام نمودارها + باز شدن پنجره تعاملی)
python main.py
```

### گزینه‌های خط فرمان (CLI)

| دستور | توضیح |
| :--- | :--- |
| `python main.py` | تولید تمام نمودارها و GIF + باز کردن پنجره گرافیکی تعاملی |
| `python main.py --no-gui` | اجرای بدون رابط گرافیکی و ذخیره خروجی‌ها در `outputs/` |
| `python main.py --config symmetric` | اجرا با پیکربندی متقارن شماتیک (`L0=9, L1=L2=L3=L4=6`) |
| `python main.py --skip-gif` | اجرای سریع‌تر بدون بازتولید انیمیشن `GIF` |
| `python main.py --resolution 200` | تغییر دقت شبکه دکارتی فضای کاری |

### راهنمای پنجره گرافیکی تعاملی
- **اسلایدرهای `θ1` و `θ2`:** جابه‌جایی مستقیم مفاصل محرک (FK) و مشاهده زنده رنگ لینک‌ها و مقدار `det(A)` و `cond(J)`.
- **دکمه `FK: +1 / -1`:** تغییر حالت تجمیع (*Assembly Mode*) بین دو جواب سینماتیک مستقیم.
- **دکمه `IK: Mf1..Mf4`:** انتخاب حالت کاری فعال برای حرکت با کلیک.
- **کلیک داخل فضای کاری:** حل لحظه‌ای سینماتیک معکوس (IK) و پرش ربات به نقطه هدف.
- **دکمه `Play / Pause`:** اجرای انیمیشن پیوسته روی مسیر مفصل.

### اجرای تست‌های واحد

```bash
python -m unittest discover -s tests -v
```

تمام **۱۰ تست واحد** (شامل مقایسه FK با `mr.FKinSpace` از کتابخانه `modern-robotics`، تست مشتق‌گیری عددی ژاکوبین، تست هر سه نوع تکینگی، تست حالت خاص متقارن `L2 == L4` و تست برنامه‌ریزی مسیر A\*) در کمتر از `0.3s` اجرا و تأیید می‌شوند.

---

## مراجع علمی

1. Kevin M. Lynch, Frank C. Park, *Modern Robotics: Mechanics, Planning, and Control*, Cambridge University Press, 2017.
2. Damien Chablat, Philippe Wenger, *"Working modes and aspects in fully parallel manipulators"*, [arXiv:0707.2006](https://arxiv.org/abs/0707.2006), 2007 (موجود در `planar-5bar-robot/docs/Reference_Paper.pdf`).
3. Clément M. Gosselin, Jorge Angeles, *"Singularity analysis of closed-loop kinematic chains"*, *IEEE Transactions on Robotics and Automation*, Vol. 6, No. 3, pp. 281–290, 1990.
