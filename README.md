# تحلیل سینماتیک، فضای کاری و تکینگی ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage)

پروژه پایانی درس **اصول رباتیک** (مبتنی بر کتاب *Modern Robotics* نوشته Kevin M. Lynch و Frank C. Park) — دانشگاه فسا

<p align="center">
  <img src="./Gemini_Generated_Image_5388fk5388fk5388.jpg" alt="شماتیک هندسی و مدل مفهومی سه‌بعدی ربات موازی ۵ میله‌ای صفحه‌ای (Planar 5-Bar Linkage)" width="780" />
</p>
<p align="center">
  <em>شماتیک هندسی (چپ) و مدل مفهومی سه‌بعدی (راست) ربات موازی ۵ میله‌ای صفحه‌ای با دو موتور محرک پایه</em>
</p>

---

## معرفی پروژه

در این پروژه، مکانیزم موازی حلقه-بسته **۵ میله‌ای صفحه‌ای (Planar 5-Bar Parallel Robot)** با دو مفصل محرک پایه تحلیل و شبیه‌سازی می‌شود. اهداف اصلی این مخزن عبارت‌اند از:

1. استخراج معادلات بستار حلقه (Loop-Closure) و پیاده‌سازی **سینماتیک مستقیم (FK)** و **سینماتیک معکوس (IK)**.
2. محاسبه و ترسیم **فضای کاری (Workspace)** پیوسته و محدود ربات در صفحه دو‌بعدی.
3. استخراج ماتریس ژاکوبین ($J$)، شناسایی **نقاط تکینگی (Singularities)** مرزی و داخلی و نمایش گرافیکی آن‌ها در محیط شبیه‌سازی.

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
      <td dir="rtl" align="right"><strong>سینا</strong></td>
      <td dir="rtl" align="right">معماری کد، شبیه‌سازی و تحلیل تکینگی</td>
      <td dir="rtl" align="right">
        <ul dir="rtl">
          <li>راه‌اندازی مخزن GitHub و مدیریت کامیت‌های تدریجی</li>
          <li>پیاده‌سازی شبیه‌سازی گرافیکی و انیمیشن ربات (<code dir="ltr">simulator.py</code>، <code dir="ltr">main.py</code>)</li>
          <li>استخراج ماتریس ژاکوبین، تشخیص نقاط تکینگی و نمایش بصری آن‌ها (<code dir="ltr">singularity.py</code>)</li>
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
          <li>پیاده‌سازی الگوریتم محاسبه و ترسیم فضای کاری پیوسته (<code dir="ltr">workspace.py</code>)</li>
          <li>مستندسازی بخش ریاضیات، فلوچارت‌ها و نمودارها در گزارش نهایی</li>
        </ul>
      </td>
    </tr>
    <tr>
      <td dir="rtl" align="right"><strong>ساره دبیری</strong></td>
      <td dir="rtl" align="right">مقاله علمی، ارائه و تحلیل مفهومی</td>
      <td dir="rtl" align="right">
        <ul dir="rtl">
          <li>مطالعه و خلاصه‌سازی مقاله <em>Singularity Analysis in Closed-Loop Mechanisms</em></li>
          <li>آماده‌سازی فایل ارائه (اسلایدها) برای دفاع کلاسی</li>
          <li>تدوین بخش مقدمه، تحلیل نتایج و تست نهایی کدها</li>
        </ul>
      </td>
    </tr>
  </tbody>
</table>

---

## فلوچارت معماری و جریان اجرای پروژه

```mermaid
flowchart TD
    A(["شروع و تعریف پارامترهای ربات: L0, L1, L2 در config.py"]) --> B{"انتخاب مد کاری"}

    B -->|"مسیر اول: سینماتیک"| C["سینماتیک مستقیم FK<br/>ورودی: زوایای موتور theta1, theta2"]
    B -->|"مسیر دوم: سینماتیک"| D["سینماتیک معکوس IK<br/>ورودی: مختصات هدف x, y"]
    B -->|"مسیر سوم: تحلیل فضا"| E["نمونه‌برداری از بازه زوایای مفاصل"]

    C --> F["محاسبه مختصات مفاصل پسیو و مجری نهایی"]
    D --> F

    E --> G["فیلتر نقاط معتبر بر اساس شرط وجود جواب حلقه"]
    G --> H["رسم نمودار فضای کاری پیوسته Workspace"]

    F --> I["محاسبه ماتریس‌های ژاکوبین Jx و Jtheta"]
    I --> J{"بررسی شرط تکینگی<br/>det(Jx) = 0 یا det(Jtheta) = 0"}

    J -->|"بله"| K["تغییر رنگ لینک‌ها و نمایش هشدار تکینگی"]
    J -->|"خیر"| L["نمایش حرکت عادی ربات در شبیه‌ساز"]

    H --> M(["ذخیره نمودارها و خروجی‌های نهایی در outputs/"])
    K --> M
    L --> M
```

---

## ساختار درختی فایل‌های مخزن (Directory Tree)

```text
Robotics/
├── README.md                                        # مستندات اصلی مخزن، تقسیم کار و راهنمای اجرا
├── Gemini_Generated_Image_5388fk5388fk5388.jpg      # تصویر شماتیک و مدل سه‌بعدی ربات
└── planar-5bar-robot/
    ├── README.md                 # مستندات داخلی پوشه پروژه
    ├── .gitignore                # نادیده گرفتن فایل‌های موقت پایتون، محیط مجازی و تنظیمات IDE
    ├── requirements.txt          # کتابخانه‌های مورد نیاز (numpy, matplotlib, modern-robotics)
    ├── main.py                   # فایل اجرایی اصلی برای فراخوانی ماژول‌ها و نمایش دمو - [مسئول: سینا]
    ├── src/                      # کدهای منبع اصلی پروژه
    │   ├── __init__.py           # تعریف پوشه src به عنوان پکیج استاندارد پایتون
    │   ├── config.py             # پارامترهای هندسی ربات (L0, L1, L2 و محدودیت مفاصل) - [مشترک]
    │   ├── kinematics.py         # توابع سینماتیک مستقیم (FK) و معکوس (IK) - [مسئول: عارف رستمی]
    │   ├── workspace.py          # محاسبه و رسم فضای کاری ربات - [مسئول: عارف رستمی]
    │   ├── singularity.py        # محاسبه ژاکوبین و تشخیص نقاط تکینگی - [مسئول: سینا]
    │   └── simulator.py          # شبیه‌ساز گرافیکی و انیمیشن حرکت ربات - [مسئول: سینا]
    ├── docs/                     # مستندات، گزارش نهایی (Report.pdf)، اسلاید ارائه و مقاله مرجع - [مسئول: ساره دبیری]
    │   └── .gitkeep
    └── outputs/                  # تصاویر و نمودارهای خروجی تولیدشده توسط کد
        └── .gitkeep
```

---

## نحوه نصب و اجرا

1. کلون کردن مخزن:
```bash
git clone https://github.com/sina0101/Robotics.git
cd Robotics/planar-5bar-robot
```

2. ساخت و فعال‌سازی محیط مجازی (اختیاری ولی پیشنهادی):
```bash
python -m venv .venv
# در ویندوز (PowerShell):
.\.venv\Scripts\Activate.ps1
# در لینوکس / مک:
source .venv/bin/activate
```

3. نصب پیش‌نیازها:
```bash
pip install -r requirements.txt
```

4. اجرای شبیه‌ساز:
```bash
python main.py
```
