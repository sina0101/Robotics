# تحلیل سینماتیک، فضای کاری، تکینگی و برنامه‌ریزی مسیر ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage)

پروژه پایانی درس **اصول رباتیک** (مبتنی بر کتاب *Modern Robotics* نوشته Kevin M. Lynch و Frank C. Park) — **دانشگاه فسا**

<p align="center">
  <img src="../Gemini_Generated_Image_5388fk5388fk5388.jpg" alt="شماتیک هندسی و مدل مفهومی سه‌بعدی ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage)" width="780" />
</p>

---

## امکانات پیاده‌سازی‌شده

- **پیکربندی متمرکز ([src/config.py](src/config.py)):** کلاس `RobotConfig` با مقادیر پیش‌فرض مقاله مرجع (`L0=9, L1=8, L2=5, L3=5, L4=8`) و متد `RobotConfig.symmetric(...)` برای مدل متقارن شماتیک.
- **سینماتیک مستقیم و معکوس ([src/kinematics.py](src/kinematics.py)):** معادلات بستار حلقه، FK در دو حالت تجمیع (`±1`) و IK در چهار حالت کاری (`Mf1` تا `Mf4`).
- **تحلیل ژاکوبین و تکینگی ([src/singularity.py](src/singularity.py)):** ماتریس‌های `A` (`J_x`) و `B` (`-J_θ`)، عدد شرط تحلیلی، طبقه‌بندی `TYPE_I` / `TYPE_II` / `TYPE_III` و استخراج تحلیلی منحنی‌های تکینگی (شامل حالت خاص `L2 == L4`).
- **فضای کاری و فضای مفصل ([src/workspace.py](src/workspace.py)):** رسم فضای کاری دکارتی، تفکیک `Mf1..Mf4` بر اساس علامت `det(A)`، نمودار فضای مفصل مطابق شکل‌های ۹ تا ۱۲ مقاله و خلاصه آماری جدول ۱.
- **برنامه‌ریزی مسیر ایمن ([src/planner.py](src/planner.py)):** جست‌وجوی **A\*** درون یک ناحیه موازی واحد ($WA_{ij}$) با جریمه نزدیکی به تکینگی و هموارسازی مسیر.
- **شبیه‌ساز گرافیکی تعاملی ([src/simulator.py](src/simulator.py)):** پنجره زنده Matplotlib با اسلایدرهای `θ1` و `θ2`، دکمه‌های تغییر حالت تجمیع/کاری، کلیک برای IK، تغییر رنگ هشدار و ذخیره `PNG` و `GIF`.
- **تست‌های واحد ([tests/](tests/)):** ۱۰ تست خودکار شامل راستی‌آزمایی مستقیم با `modern_robotics.FKinSpace`.

---

## خروجی‌های گرافیکی

| فایل | توضیح |
| :--- | :--- |
| [outputs/workspace_analysis.png](outputs/workspace_analysis.png) | فضای کاری کل + تفکیک ۴ حالت کاری و منحنی‌های تکینگی |
| [outputs/joint_space_aspects.png](outputs/joint_space_aspects.png) | فضای مفصل و نواحی تعمیم‌یافته (شکل‌های ۹ تا ۱۲ مقاله) |
| [outputs/simulation_snapshot.png](outputs/simulation_snapshot.png) | مقایسه هم‌زمان وضعیت عادی، Type I و Type II |
| [outputs/path_planning_comparison.png](outputs/path_planning_comparison.png) | مقایسه مسیر مستقیم و مسیر ایمن A\* |
| [outputs/simulation_animation.gif](outputs/simulation_animation.gif) | انیمیشن حرکت ربات با داشبورد تلمتری |

---

## نصب، اجرا و تست

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt

# اجرای کامل همراه با پنجره گرافیکی تعاملی
python main.py

# اجرای بدون پنجره و ذخیره خروجی‌ها در outputs/
python main.py --no-gui

# اجرا روی مدل متقارن شماتیک
python main.py --config symmetric

# اجرای سریع‌تر بدون تولید GIF
python main.py --skip-gif

# اجرای تست‌های واحد
python -m unittest discover -s tests -v
```

برای توضیحات کامل ریاضیات، گالری تصاویر و تقسیم کار گروه به [README اصلی مخزن](../README.md) مراجعه کنید.
