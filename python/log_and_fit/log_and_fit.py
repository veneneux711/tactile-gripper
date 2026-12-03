#!/usr/bin/env python3
"""
Điều khiển tay + ghi log calib PWM -> lực từ OpenRB-150, rồi fit và xuất biểu đồ cho báo cáo.
pip install pyserial numpy matplotlib
Dùng: python log_and_fit.py COM3                    (điều khiển + ghi log, Windows)
      python log_and_fit.py --file grip_calib.csv   (chỉ fit + vẽ lại từ CSV có sẵn)
      python log_and_fit.py --file raw_data.csv --max-pwm 300   (bảng tra / hồi quy chỉ vùng PWM <= 300)
      python log_and_fit.py --file raw_data.csv --d-mm 30       (dữ liệu đo tại độ mở linkage khác mặc định 23.2 mm)

Phím (gửi thẳng lên board):
  c = đóng (tự dừng khi chạm)   o = mở   space = dừng   . / , = nhích đóng / mở
  t = tare   f = lực   p = vị trí   s = chạy 1 lượt calib   x = dừng khẩn   h = trợ giúp
  a = CALIB TỰ ĐỘNG (3 lượt, xong tự fit)   q = KẾT THÚC và fit dữ liệu đã ghi
Tay: lần đầu c (chạm loadcell) -> s; các lượt sau chỉ cần s
Mỗi điểm PWM đo ĐỘC LẬP như một lần kẹp thật: mở -> tare -> tiến vào -> ép -> tắt PWM -> đo lực worm giữ
Tự động: python log_and_fit.py COM3 --auto   (hoặc AUTO_DEFAULT = True rồi bấm F5)

Kết quả mỗi lần chạy nằm trong thư mục riêng, cạnh file script (không ghi đè lần trước):
  ket_qua/<ngày_giờ>/
    raw_data.csv            dữ liệu thô từng điểm đo
    bang_ket_qua.csv        bảng PWM -> Load -> lực (mở bằng Excel, dán vào báo cáo)
    results.json            hệ số fit, RMSE, R², bảng tra
    tom_tat.txt             toàn bộ kết quả in ra màn hình
    firmware_table.txt      khối bảng calib dán vào gripper_grip.ino (CAL_F)
    hinh1_..., hinh2_, ...  từng biểu đồ: .png (300 dpi) + .pdf + .svg (vector, chèn Word/LaTeX nét)
    tong_quan.png           ảnh ghép xem nhanh
"""
import csv
import json
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

POLY_DEG = 2
CONTACT_N = 0.3
CAL_D_MM = 23.2      # độ mở LINKAGE khi kẹp loadcell bằng ngón gốc (mm). Đo lại 2026-11-12: 23.2 (trước ghi nhầm 30). Lần đo ngón dài thêm 20 mm: D = 42.3 -> dùng --d-mm 42.3
STALL_RPM = 0.5      # |vận tốc| < 0.5 rpm = motor đứng yên (đang ép) -> dùng điểm này cho Load
PWM_FULL = 885       # PWM raw = 100 %

# ---- Mô hình lý thuyết (khớp gripper_force_model.m) ----
# F = (PWM%/100 · T_STALL · Vin/12) · i · η / (N_FINGER · L · cos α),  cos α = sqrt(1 - (D/2L)²)
L_MM = 57.15         # chiều dài khâu dẫn OA = BC (mm)
GEAR = 20            # trục vít 1 mối : bánh vít 20 răng
T_STALL = 1.5        # N·m, mô-men kẹt XL430-W250 @ 12 V
N_FINGER = 2         # 1 trục vít dẫn 2 bánh vít

# ---- Xuất hình cho báo cáo ----
LANG = "vi"                      # "vi" hoặc "en": ngôn ngữ chữ trên biểu đồ + bảng
FIG_SIZE = (6.3, 4.2)            # inch; 6.3 in ≈ 16 cm = bề rộng vùng chữ trang A4
FIG_DPI = 300
FIG_FORMATS = ("png", "pdf", "svg")
FONT = "Times New Roman"         # font hay dùng trong đồ án; máy không có thì tự dùng DejaVu Sans
FONT_SIZE = 11
FIG_TITLE = False                # False: bỏ tiêu đề trên hình (khi ghi chú thích "Hình 3.x ..." trong Word)
SHOW_PLOT = True                 # mở cửa sổ xem ảnh tổng quan sau khi xuất

SCRIPT_DIR = Path(__file__).resolve().parent
RESULTS_ROOT = SCRIPT_DIR / "ket_qua"

TXT = {
    "vi": {
        "pwm_pct": "Độ rộng xung PWM (%)", "force": "Lực kẹp (N)", "load": "Present Load (%)",
        "cycle": "Lượt {}", "mean_std": "Trung bình ± độ lệch chuẩn", "fit": "Hồi quy bậc {}",
        "lookup": "Bảng tra (firmware)", "squeeze": "Lực khi đang ép", "hold": "Lực giữ sau khi tắt PWM",
        "stalled": "Điểm đo (động cơ đứng yên)", "ideal": "Load = PWM",
        "t1": "Lực kẹp theo PWM", "t2": "Lực khi ép và lực bộ truyền tự hãm giữ lại",
        "t3": "Lực kẹp theo Present Load", "t4": "Present Load theo PWM khi ép",
        "ratio": "Lực giữ / lực ép trung bình: {:.1f} %",
        "vel": "Vận tốc động cơ khi ép (vòng/phút)", "skip": "Vùng không tin cậy (trượt / nhảy răng)",
        "t5": "Lực và vận tốc động cơ khi ép trên toàn dải PWM",
        "t6": "So sánh mô hình lý thuyết và thực nghiệm",
        "model": "Mô hình, η = {:.1f} % (ước lượng)", "meas": "Thực nghiệm (TB ± độ lệch chuẩn)",
        "cols": ["PWM (raw)", "PWM (%)", "Present Load (%)", "Lực ép TB (N)", "Độ lệch chuẩn (N)",
                 "Lực giữ PWM=0 (N)", "Lực tiến vào (N)", "Số lần đo"],
    },
    "en": {
        "pwm_pct": "PWM duty cycle (%)", "force": "Gripping force (N)", "load": "Present Load (%)",
        "cycle": "Run {}", "mean_std": "Mean ± std", "fit": "Polynomial fit (deg {})",
        "lookup": "Lookup table (firmware)", "squeeze": "Force while driving", "hold": "Holding force, PWM off",
        "stalled": "Samples (motor stalled)", "ideal": "Load = PWM",
        "t1": "Gripping force vs. PWM", "t2": "Driving force vs. self-locking holding force",
        "t3": "Gripping force vs. Present Load", "t4": "Present Load vs. PWM while squeezing",
        "ratio": "Mean holding / driving force: {:.1f} %",
        "vel": "Motor speed while squeezing (rpm)", "skip": "Unreliable region (slip / tooth skip)",
        "t5": "Force and motor speed over the full PWM range",
        "t6": "Model vs. experiment",
        "model": "Model, η = {:.1f} % (estimated)", "meas": "Experiment (mean ± std)",
        "cols": ["PWM (raw)", "PWM (%)", "Present Load (%)", "Mean force (N)", "Std (N)",
                 "Holding force PWM=0 (N)", "Approach force (N)", "Samples"],
    },
}[LANG]


def col(rows, key):
    """Cột số tuỳ chọn (CSV cũ không có -> toàn nan)."""
    out = []
    for r in rows:
        try:
            out.append(float(r.get(key) or "nan"))
        except ValueError:
            out.append(float("nan"))
    return np.array(out)


def monotone(v, step):
    """Bảng tra tăng CHẶT (bỏ ảnh hưởng stick-slip; nội suy trong firmware không chia cho 0)."""
    v = np.maximum.accumulate(np.asarray(v, dtype=float))
    for k in range(1, len(v)):
        v[k] = max(v[k], v[k - 1] + step)
    return v


def new_run_dir():
    d = RESULTS_ROOT / datetime.now().strftime("%Y-%m-%d_%H%M%S")
    d.mkdir(parents=True, exist_ok=True)
    return d


class Report:
    """In ra màn hình đồng thời ghi lại để lưu tom_tat.txt."""
    def __init__(self):
        self.lines = []

    def __call__(self, s=""):
        print(s)
        self.lines.append(str(s))

    def save(self, path):
        path.write_text("\n".join(self.lines) + "\n", encoding="utf-8")


def log_from_board(port, run_dir, auto=False):
    """Terminal tương tác: phím -> board, dòng từ board -> màn hình; DATA ghi vào CSV ngay."""
    import serial
    try:
        import msvcrt                       # Windows
        def keys():
            out = []
            while msvcrt.kbhit():
                ch = msvcrt.getwch()
                if ch in ("\x00", "\xe0"):
                    msvcrt.getwch(); continue
                out.append(ch)
            return out
    except ImportError:                     # Linux (Jetson): đọc stdin theo dòng nếu có, không chặn
        import select
        def keys():
            if not sys.stdin or not sys.stdin.isatty():
                return []
            if select.select([sys.stdin], [], [], 0)[0]:
                return list(sys.stdin.readline())
            return []
    ser = serial.Serial(port, 115200, timeout=0)
    time.sleep(1.5)
    print(__doc__)
    print(f">>> Kết quả lần này lưu ở: {run_dir}")
    ser.write(b"h")
    if auto:
        time.sleep(0.5)
        print(">>> Bắt đầu CALIB TỰ ĐỘNG (bấm x để dừng khẩn)")
        ser.write(b"a")
    header, rows, buf = None, [], b""
    fh = writer = None
    cycles = set()
    csv_path = run_dir / "raw_data.csv"
    try:
        while True:
            # Phím -> board
            for ch in keys():
                if ch in ("q", "Q"):
                    raise StopIteration
                ser.write(ch.encode("ascii", "ignore"))
            # Board -> màn hình
            data = ser.read(ser.in_waiting or 1)
            if not data:
                time.sleep(0.01)
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="ignore").strip()
                if not line:
                    continue
                print(line)
                if line.startswith("HEADER,") and header is None:
                    header = line.split(",")[1:]
                    fh = open(csv_path, "w", newline="", encoding="utf-8")
                    writer = csv.DictWriter(fh, fieldnames=header)
                    writer.writeheader()
                elif line.startswith("DATA,") and header:
                    vals = line.split(",")[1:]
                    if len(vals) == len(header):    # bỏ dòng bị cắt/nhiễu
                        row = dict(zip(header, vals))
                        rows.append(row)
                        writer.writerow(row)
                        fh.flush()
                elif line.startswith("CYCLE_DONE,"):
                    cycles.add(line.split(",")[1])
                    print(f">>> Đã ghi {len(cycles)} lượt ({len(rows)} điểm). "
                          f"Làm tiếp lượt khác hoặc bấm q để fit.")
                elif line.startswith("AUTO_DONE"):
                    print(f">>> Calib tự động xong: {len(cycles)} lượt, {len(rows)} điểm -> fit")
                    raise StopIteration
                elif line.startswith("AUTO_FAIL"):
                    print(">>> Calib tự động DỪNG giữa chừng. Bấm q để fit phần đã đo, "
                          "hoặc xử lý rồi bấm a để chạy lại.")
    except StopIteration:
        print("\nKết thúc ghi log.")
    except KeyboardInterrupt:
        print("\nCtrl+C -> dừng motor.")
    finally:
        try:
            ser.write(b"x")                         # dừng motor cho chắc
            time.sleep(0.1)
        finally:
            ser.close()
            if fh:
                fh.close()
    if rows:
        print(f"Đã lưu {len(rows)} điểm vào {csv_path}")
    return rows


def load_csv(path):
    with open(path, newline="", encoding="utf-8-sig") as fh:
        return list(csv.DictReader(fh))


def fit(x, y):
    x, y = np.asarray(x, float), np.asarray(y, float)
    c = np.polyfit(x, y, POLY_DEG)
    pred = np.polyval(c, x)
    rmse = float(np.sqrt(np.mean((pred - y) ** 2)))
    ss_tot = float(np.sum((y - y.mean()) ** 2))
    r2 = 1 - float(np.sum((y - pred) ** 2)) / ss_tot if ss_tot > 0 else float("nan")
    return {"coeffs": c.tolist(), "rmse": rmse, "r2": r2}


def poly_str(coeffs, y="F", x="x"):
    """Phương trình hồi quy dạng chữ, vd: F = -0.0012x² + 0.35x + 0.41"""
    sup = {2: "²", 3: "³", 4: "⁴"}
    n = len(coeffs) - 1
    parts = []
    for i, c in enumerate(coeffs):
        k = n - i
        term = f"{abs(c):.4g}" + (x if k >= 1 else "") + (sup.get(k, f"^{k}") if k >= 2 else "")
        sign = "-" if c < 0 else "+"
        parts.append((sign, term))
    s = ("-" if parts[0][0] == "-" else "") + parts[0][1]
    for sign, term in parts[1:]:
        s += f" {sign} {term}"
    return f"{y} = {s}"


def setup_matplotlib():
    import matplotlib
    from matplotlib import font_manager
    from hinh_vn import font_times
    family = font_times()                    # Times New Roman, hoặc Liberation Serif bản 2 (đủ dấu tiếng Việt)
    if family != FONT:
        print(f"(Không có font {FONT} -> dùng {family})")
    matplotlib.rcParams.update({
        "font.family": family,
        "font.size": FONT_SIZE,
        "axes.titlesize": FONT_SIZE + 1,
        "axes.labelsize": FONT_SIZE,
        "legend.fontsize": FONT_SIZE - 1.5,
        "xtick.labelsize": FONT_SIZE - 1,
        "ytick.labelsize": FONT_SIZE - 1,
        "mathtext.fontset": "stix" if family != "DejaVu Sans" else "dejavusans",
        "axes.grid": True,
        "grid.alpha": 0.3,
        "pdf.fonttype": 42,      # nhúng font TrueType vào PDF (chữ tiếng Việt hiển thị đúng, sửa được)
        "svg.fonttype": "none",  # chữ trong SVG giữ dạng text
        "savefig.bbox": "tight",
    })


def save_fig(fig, run_dir, name, saved):
    if not FIG_TITLE:
        for a in fig.axes:
            a.set_title("")
    if LANG == "vi":
        from hinh_vn import vn_fig
        vn_fig(fig)                                  # dấu phẩy thập phân cho báo cáo tiếng Việt
    for ext in FIG_FORMATS:
        p = run_dir / f"{name}.{ext}"
        fig.savefig(p, dpi=FIG_DPI)
        saved.append(p.name)


def analyze(rows, run_dir, max_pwm=None):
    """max_pwm: chỉ dùng điểm goal_pwm <= max_pwm cho bảng tra / hồi quy (vùng tin cậy);
    hình 5 vẫn vẽ toàn bộ dữ liệu để thấy vùng trượt."""
    say = Report()
    say(f"Thư mục kết quả: {run_dir}")
    need = ("v_eff", "force_N", "load_pct", "goal_pwm", "dir")
    missing = [k for k in need if k not in rows[0]]
    if missing:
        sys.exit(f"Thiếu cột {missing}. Các cột hiện có: {list(rows[0].keys())}")
    good = []
    for r in rows:
        try:
            for k in need[:-1]:
                float(r[k])
            good.append(r)
        except (TypeError, ValueError):
            pass
    if len(good) < len(rows):
        say(f"Bỏ qua {len(rows) - len(good)} dòng lỗi")
    # Dòng "hold" (CSV kiểu cũ) = lực còn giữ khi PWM = 0 cuối mỗi lượt -> không đưa vào fit
    hold = [float(r["force_N"]) for r in good if r["dir"].strip() == "hold"]
    rows = [r for r in good if r["dir"].strip() != "hold"]
    # Bỏ điểm motor đã tự ngắt (Overload): goal PWM > 0 nhưng present PWM = 0
    bad = [r for r in rows if float(r["goal_pwm"]) > 0 and float(r.get("present_pwm") or 1) == 0]
    if bad:
        say(f"Bỏ {len(bad)} điểm motor đã tự ngắt (present_pwm = 0)")
        rows = [r for r in rows if r not in bad]
    rows_all = [r for r in rows if r["dir"].strip() == "up"]
    if max_pwm:
        n0 = len(rows)
        rows = [r for r in rows if float(r["goal_pwm"]) <= max_pwm]
        say(f"Chỉ dùng vùng tin cậy PWM <= {max_pwm}: {len(rows)}/{n0} điểm")
    if not rows:
        sys.exit("Không có dòng dữ liệu hợp lệ")
    a = {k: np.array([float(r[k]) for r in rows]) for k in need[:-1]}
    a["vin"] = col(rows, "vin")
    up = np.array([r["dir"].strip() == "up" for r in rows])
    m = up & (a["force_N"] > CONTACT_N)          # chỉ dùng điểm đã có lực
    pwm, F, L = a["goal_pwm"][m], a["force_N"][m], a["load_pct"][m]
    pct = pwm * 100 / PWM_FULL
    vel = np.abs(np.nan_to_num(col(rows, "velocity_rpm")))[m]
    stalled = vel < STALL_RPM                    # motor đứng yên = đang ép thật -> Load đáng tin
    Fh = col(rows, "force_hold_N")[m]            # lực worm còn giữ sau khi tắt PWM (calib từng điểm)
    Fa = col(rows, "force_approach_N")[m]        # lực ngay sau khi tiến vào, trước khi ép
    cyc = np.array([r["cycle"] for r in rows])[m]
    has_hold = bool(np.isfinite(Fh).any())
    if len(pwm) <= POLY_DEG:
        sys.exit("Quá ít điểm có lực để fit")
    n_cycles = len(set(cyc))

    # ---- Bảng PWM -> Load -> lực (gộp các lượt) ----
    table = []
    say("\n PWM raw   PWM %   Load %   Lực ép TB (N)   Lệch lượt (N)   Lực giữ PWM=0 (N)   Lực tiến vào (N)   số điểm")
    for p in np.unique(pwm):
        s = pwm == p
        ss = s & stalled
        fp = F[s]
        lp = L[ss].mean() if ss.any() else L[s].mean()
        fin = np.isfinite(Fh[s])
        fh = float(np.nanmean(Fh[s])) if fin.any() else float("nan")
        fhs = float(np.nanstd(Fh[s])) if fin.any() else float("nan")
        fa = float(np.nanmean(Fa[s])) if np.isfinite(Fa[s]).any() else float("nan")
        table.append({"pwm": int(p), "pwm_pct": round(p * 100 / PWM_FULL, 2), "load_pct": float(lp),
                      "force_mean_N": float(fp.mean()), "force_std_N": float(fp.std()),
                      "force_hold_N": fh, "force_hold_std_N": fhs, "force_approach_N": fa, "n": int(s.sum())})
        say(f"{int(p):8d}  {p * 100 / PWM_FULL:5.1f}%  {lp:6.1f}%  {fp.mean():13.3f}   {fp.std():13.3f}"
            f"   {fh:17.3f}   {fa:16.3f}   {s.sum():6d}")

    # Bảng tra ĐƠN ĐIỆU cho firmware (lực không giảm khi PWM tăng: bỏ ảnh hưởng stick-slip / trượt)
    t_pwm = np.array([t["pwm"] for t in table])
    t_load = monotone([t["load_pct"] for t in table], 0.05)
    t_F = monotone([t["force_mean_N"] for t in table], 0.005)
    t_Fh = None
    ratio = None
    if has_hold:
        fh_col = np.array([t["force_hold_N"] for t in table])
        fh_col = np.where(np.isfinite(fh_col), fh_col, np.array([t["force_mean_N"] for t in table]))
        t_Fh = monotone(fh_col, 0.005)
        ok = np.isfinite(Fh) & (F > 0)
        ratio = Fh[ok] / F[ok]
        say(f"\nLực worm giữ / lực lúc ép: TB {ratio.mean() * 100:.1f} %  "
            f"(min {ratio.min() * 100:.1f} %, max {ratio.max() * 100:.1f} %)")

    # ---- Fit ----
    res = {
        "calib_D_mm": CAL_D_MM,
        "n_cycles": n_cycles,
        "n_points": int(len(pwm)),
        "force_vs_pwm":  {"model": "force_N = polyval(coeffs, pwm_raw)", **fit(pwm, F)},
        "force_vs_pwm_pct": {"model": "force_N = polyval(coeffs, pwm_pct)", **fit(pct, F)},
        "force_vs_load": {"model": "force_N = polyval(coeffs, load_pct)", **fit(L[stalled], F[stalled])}
                         if stalled.sum() > POLY_DEG else None,
        "load_vs_pwm_pct": {"model": "load_pct = polyval(coeffs, pwm_pct)", **fit(pct[stalled], L[stalled])}
                           if stalled.sum() > POLY_DEG else None,
        "pwm_range": [int(pwm.min()), int(pwm.max())],
        "force_range_N": [float(F.min()), float(F.max())],
        "vin_mean": float(np.nanmean(a["vin"][m])),
        "table": table,
        "lookup": {"pwm": t_pwm.tolist(), "load_pct": t_load.tolist(), "force_N": t_F.tolist()},
    }
    res["force_vs_veff"] = {"model": "force_N = polyval(coeffs, v_eff)", **fit(a["v_eff"][m], F)}
    okh = np.isfinite(Fh)
    if has_hold:
        if okh.sum() > POLY_DEG:
            res["force_hold_vs_pwm_pct"] = {"model": "force_hold_N = polyval(coeffs, pwm_pct)", **fit(pct[okh], Fh[okh])}
        res["lookup"]["force_hold_N"] = t_Fh.tolist()
        res["hold_ratio_mean"] = float(ratio.mean())
    if hold:
        res["hold_force_N_at_pwm0"] = hold   # CSV kiểu cũ: lực worm tự giữ cuối lượt

    # ---- Hiệu suất truyền động η từ mô hình F = k · PWM% · η (bình phương tối thiểu qua gốc) ----
    cos_a = np.sqrt(1 - (CAL_D_MM / (2 * L_MM)) ** 2)
    vin_m = np.nan_to_num(a["vin"][m], nan=12.0)
    k_model = T_STALL * vin_m / 12 * GEAR / (N_FINGER * L_MM / 1000 * cos_a) / 100   # N / (PWM% · η)
    kp = k_model * pct
    eta = float(np.sum(F * kp) / np.sum(kp ** 2))
    eta_pts = F / kp
    res["model"] = {"formula": "F = PWM%/100*T_stall*Vin/12*i*eta/(N_finger*L*cos(alpha))",
                    "L_mm": L_MM, "i": GEAR, "T_stall_Nm": T_STALL, "N_finger": N_FINGER,
                    "cos_alpha_at_D": float(cos_a), "eta_fit": eta,
                    "eta_points_min": float(eta_pts.min()), "eta_points_max": float(eta_pts.max()),
                    "F_max_model_pwm100_N": float(eta * 100 * T_STALL * GEAR / (N_FINGER * L_MM / 1000 * cos_a) / 100)}
    say(f"\nHiệu suất truyền động ước lượng: η = {eta * 100:.1f} % "
        f"(từng điểm {eta_pts.min() * 100:.1f}–{eta_pts.max() * 100:.1f} %)")
    say(f"Lực tối đa theo mô hình ở PWM 100 % (nếu không nhảy răng): {res['model']['F_max_model_pwm100_N']:.1f} N")

    fp_ = res["force_vs_pwm_pct"]
    say(f"\nLực = f(PWM%):  {poly_str(fp_['coeffs'])}   (x = PWM %)")
    say(f"                RMSE = {fp_['rmse']:.3f} N, R² = {fp_['r2']:.4f}")
    if res["force_vs_load"]:
        fl = res["force_vs_load"]
        say(f"Lực = f(Load):  RMSE = {fl['rmse']:.3f} N, R² = {fl['r2']:.4f}   ({stalled.sum()} điểm motor đứng yên)")
        c = res["load_vs_pwm_pct"]["coeffs"]
        say(f"Load ~ PWM%:    hệ số bậc 1 = {c[-2]:.3f} (1.0 = Load bằng đúng PWM%)")
    say(f"Dải hợp lệ: PWM {res['pwm_range'][0]}–{res['pwm_range'][1]}, "
        f"lực {res['force_range_N'][0]:.2f}–{res['force_range_N'][1]:.2f} N, Vin ≈ {res['vin_mean']:.1f} V, "
        f"{n_cycles} lượt, {len(pwm)} điểm")
    if hold:
        say(f"Lực worm tự giữ khi PWM = 0: {', '.join(f'{h:.2f}' for h in hold)} N")

    # ---- Bảng C để dán vào gripper_grip.ino (CAL_F_HOLD -> một hàng của CAL_F) ----
    def cfloat(v):
        s = f"{v:.4g}"
        return s if any(ch in s for ch in ".en") else s + ".0"

    n = len(t_pwm)
    fw = ["// ===== Dán vào gripper_grip.ino: CAL_F_HOLD thành một hàng của CAL_F, độ mở vào CAL_D =====",
          f"// Calib loadcell tại D = {CAL_D_MM:.0f} mm, Vin ~ {res['vin_mean']:.1f} V, {n_cycles} lượt, "
          f"{datetime.now():%Y-%m-%d %H:%M}",
          f"const float CAL_D_MM = {cfloat(CAL_D_MM)};",
          f"const int   CAL_N = {n};",
          f"const int   CAL_PWM[CAL_N]  = {{{', '.join(str(int(p)) for p in t_pwm)}}};",
          f"const float CAL_LOAD[CAL_N] = {{{', '.join(cfloat(x) for x in t_load)}}};",
          f"const float CAL_F[CAL_N]    = {{{', '.join(cfloat(x) for x in t_F)}}};"]
    if t_Fh is not None:
        fw += ["// Lực worm CÒN GIỮ sau khi tắt PWM (lực thật trên vật khi ST_HOLDING)",
               f"const float CAL_F_HOLD[CAL_N] = {{{', '.join(cfloat(x) for x in t_Fh)}}};"]
    say("")
    for line in fw:
        say(line)

    # ---- Lưu file kết quả ----
    with open(run_dir / "results.json", "w", encoding="utf-8") as fh:
        json.dump(res, fh, indent=2, ensure_ascii=False)
    (run_dir / "firmware_table.txt").write_text("\n".join(fw) + "\n", encoding="utf-8")
    with open(run_dir / "bang_ket_qua.csv", "w", newline="", encoding="utf-8-sig") as fh:   # utf-8-sig: Excel đọc đúng dấu
        w = csv.writer(fh)
        w.writerow(TXT["cols"])
        for t in table:
            w.writerow([t["pwm"], f"{t['pwm_pct']:.1f}", f"{t['load_pct']:.1f}", f"{t['force_mean_N']:.3f}",
                        f"{t['force_std_N']:.3f}",
                        "" if np.isnan(t["force_hold_N"]) else f"{t['force_hold_N']:.3f}",
                        "" if np.isnan(t["force_approach_N"]) else f"{t['force_approach_N']:.3f}", t["n"]])
    saved = ["raw_data.csv", "bang_ket_qua.csv", "results.json", "firmware_table.txt", "tom_tat.txt"]

    # ---- Biểu đồ cho báo cáo: mỗi hình một file ----
    try:
        import matplotlib
        if not SHOW_PLOT:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        say("\n(Chưa cài matplotlib -> không vẽ biểu đồ: pip install matplotlib)")
        say.save(run_dir / "tom_tat.txt")
        return
    setup_matplotlib()
    t_pct = t_pwm * 100 / PWM_FULL
    t_mean = np.array([t["force_mean_N"] for t in table])
    t_std = np.array([t["force_std_N"] for t in table])
    xs = np.linspace(pct.min(), pct.max(), 200)

    # Hình 1: lực theo PWM (từng lượt + trung bình ± std + đường hồi quy)
    fig, ax = plt.subplots(figsize=FIG_SIZE)
    markers = "os^Dvp*h"
    for i, c in enumerate(sorted(set(cyc), key=lambda v: (len(v), v))):
        s = cyc == c
        ax.scatter(pct[s], F[s], s=16, alpha=0.55, marker=markers[i % len(markers)],
                   label=TXT["cycle"].format(int(c) + 1 if c.isdigit() else c))
    if n_cycles > 1:
        ax.errorbar(t_pct, t_mean, yerr=t_std, fmt="none", ecolor="k", elinewidth=0.9, capsize=2.5,
                    label=TXT["mean_std"])
    ax.plot(xs, np.polyval(fp_["coeffs"], xs), "k-", lw=1.4,
            label=f"{TXT['fit'].format(POLY_DEG)}: R² = {fp_['r2']:.3f}")
    ax.set(xlabel=TXT["pwm_pct"], ylabel=TXT["force"], title=TXT["t1"])
    ax.text(0.98, 0.04, poly_str(fp_["coeffs"]), transform=ax.transAxes, ha="right", va="bottom",
            fontsize=FONT_SIZE - 1.5, bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="0.7"))
    ax.legend(loc="upper left")
    save_fig(fig, run_dir, "hinh1_luc_theo_pwm", saved)
    plt.close(fig)

    # Hình 2: lực khi ép và lực worm giữ sau khi tắt PWM
    if has_hold:
        t_h = np.array([t["force_hold_N"] for t in table])
        t_hs = np.array([t["force_hold_std_N"] for t in table])
        fig, ax = plt.subplots(figsize=FIG_SIZE)
        ax.errorbar(t_pct, t_mean, yerr=t_std, fmt="o-", ms=4, lw=1.2, capsize=2.5, color="tab:blue",
                    label=TXT["squeeze"])
        ax.errorbar(t_pct, t_h, yerr=t_hs, fmt="s--", ms=4, lw=1.2, capsize=2.5, color="tab:red",
                    label=TXT["hold"])
        ax.set(xlabel=TXT["pwm_pct"], ylabel=TXT["force"], title=TXT["t2"])
        ax.text(0.98, 0.04, TXT["ratio"].format(ratio.mean() * 100), transform=ax.transAxes,
                ha="right", va="bottom", fontsize=FONT_SIZE - 1.5,
                bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="0.7"))
        ax.legend(loc="upper left")
        save_fig(fig, run_dir, "hinh2_luc_ep_va_luc_giu", saved)
        plt.close(fig)

    # Hình 3: lực theo Present Load
    if res["force_vs_load"]:
        fl = res["force_vs_load"]
        fig, ax = plt.subplots(figsize=FIG_SIZE)
        ax.scatter(L[stalled], F[stalled], s=16, alpha=0.6, c="tab:orange", label=TXT["stalled"])
        xl = np.linspace(L[stalled].min(), L[stalled].max(), 200)
        ax.plot(xl, np.polyval(fl["coeffs"], xl), "k-", lw=1.4,
                label=f"{TXT['fit'].format(POLY_DEG)}: R² = {fl['r2']:.3f}")
        ax.set(xlabel=TXT["load"], ylabel=TXT["force"], title=TXT["t3"])
        ax.text(0.98, 0.04, poly_str(fl["coeffs"], x="L"), transform=ax.transAxes, ha="right", va="bottom",
                fontsize=FONT_SIZE - 1.5, bbox=dict(boxstyle="round,pad=0.3", fc="white", ec="0.7"))
        ax.legend(loc="upper left")
        save_fig(fig, run_dir, "hinh3_luc_theo_load", saved)
        plt.close(fig)

        # Hình 4: Present Load theo PWM
        fig, ax = plt.subplots(figsize=FIG_SIZE)
        ax.scatter(pct[stalled], L[stalled], s=16, alpha=0.6, c="tab:green", label=TXT["stalled"])
        lim = max(pct.max(), L[stalled].max()) * 1.05
        ax.plot([0, lim], [0, lim], "k--", lw=1, label=TXT["ideal"])
        ax.set(xlabel=TXT["pwm_pct"], ylabel=TXT["load"], title=TXT["t4"], xlim=(0, lim), ylim=(0, lim))
        ax.set_aspect("equal", adjustable="box")
        ax.legend(loc="upper left")
        save_fig(fig, run_dir, "hinh4_load_theo_pwm", saved)
        plt.close(fig)

    # Hình 5: toàn dải PWM (cả vùng trượt) - lực + vận tốc motor khi ép
    ra_pwm = col(rows_all, "goal_pwm")
    ra_F = col(rows_all, "force_N")
    ra_v = np.abs(col(rows_all, "velocity_rpm"))
    ra_c = np.array([r["cycle"] for r in rows_all])
    if len(ra_pwm) and np.isfinite(ra_v).any():
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(FIG_SIZE[0], FIG_SIZE[1] * 1.35), sharex=True)
        for i, c in enumerate(sorted(set(ra_c), key=lambda v: (len(v), v))):
            s = ra_c == c
            lab = TXT["cycle"].format(int(c) + 1 if c.isdigit() else c)
            a1.plot(ra_pwm[s] * 100 / PWM_FULL, ra_F[s], marker=markers[i % len(markers)], ms=4, lw=1, label=lab)
            a2.plot(ra_pwm[s] * 100 / PWM_FULL, ra_v[s], marker=markers[i % len(markers)], ms=4, lw=1, label=lab)
        if max_pwm:
            for x_ in (a1, a2):
                x_.axvspan(max_pwm * 100 / PWM_FULL, ra_pwm.max() * 100 / PWM_FULL * 1.02,
                           color="tab:red", alpha=0.08, label=TXT["skip"] if x_ is a1 else None)
        a1.set(ylabel=TXT["force"], title=TXT["t5"])
        a2.set(xlabel=TXT["pwm_pct"], ylabel=TXT["vel"])
        a1.legend(loc="lower right")  # góc dưới phải trống, không che điểm đo
        fig.tight_layout()
        save_fig(fig, run_dir, "hinh5_luc_va_van_toc_toan_dai", saved)
        plt.close(fig)

    # Hình 6: mô hình lý thuyết vs thực nghiệm (vùng tin cậy)
    fig, ax = plt.subplots(figsize=FIG_SIZE)
    xm = np.linspace(0, pct.max() * 1.05, 100)
    ax.plot(xm, np.mean(k_model) * xm * eta, "k-", lw=1.4, label=TXT["model"].format(eta * 100))
    ax.errorbar(t_pct, t_mean, yerr=t_std, fmt="o", ms=4, capsize=2.5, color="tab:blue", label=TXT["meas"])
    ax.set(xlabel=TXT["pwm_pct"], ylabel=TXT["force"], title=TXT["t6"], xlim=(0, None), ylim=(0, None))
    ax.legend(loc="upper left")
    save_fig(fig, run_dir, "hinh6_mo_hinh_va_thuc_nghiem", saved)
    plt.close(fig)

    # Ảnh tổng quan (xem nhanh)
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
    for c in sorted(set(cyc), key=lambda v: (len(v), v)):
        ax[0].scatter(pct[cyc == c], F[cyc == c], s=14, label=TXT["cycle"].format(int(c) + 1 if c.isdigit() else c))
    ax[0].plot(t_pct, t_F, "k-", label=TXT["lookup"])
    if t_Fh is not None:
        ax[0].scatter(pct, Fh, s=14, marker="x", c="gray", label=TXT["hold"])
        ax[0].plot(t_pct, t_Fh, "k--")
    ax[0].set(xlabel=TXT["pwm_pct"], ylabel=TXT["force"], title=TXT["t1"])
    ax[1].scatter(L[stalled], F[stalled], s=14, c="tab:orange", label=TXT["stalled"])
    ax[1].plot(t_load, t_F, "k-", label=TXT["lookup"])
    ax[1].set(xlabel=TXT["load"], ylabel=TXT["force"], title=TXT["t3"])
    ax[2].scatter(pct[stalled], L[stalled], s=14, c="tab:green")
    ax[2].plot([0, 100], [0, 100], "k--", lw=1, label=TXT["ideal"])
    ax[2].set(xlabel=TXT["pwm_pct"], ylabel=TXT["load"], title=TXT["t4"])
    for x in ax:
        x.legend()
    fig.tight_layout()
    fig.savefig(run_dir / "tong_quan.png", dpi=150)
    saved.append("tong_quan.png")

    say(f"\nĐã lưu vào {run_dir}:")
    for name in saved:
        say(f"  {name}")
    say.save(run_dir / "tom_tat.txt")
    if SHOW_PLOT:
        plt.show()


DEFAULT_PORT = "COM3"  # cổng dùng khi chạy không có tham số (vd. bấm Run/F5 trong VS Code)
AUTO_DEFAULT = True    # True: bấm F5 là chạy CALIB TỰ ĐỘNG luôn (False: điều khiển tay, bấm a để tự động)

if __name__ == "__main__":
    args = sys.argv[1:]
    auto = AUTO_DEFAULT or "--auto" in args
    args = [x for x in args if x != "--auto"]
    if "--d-mm" in args:                                    # --d-mm 30: phân tích lại dữ liệu cũ đo tại D = 30
        k = args.index("--d-mm")
        CAL_D_MM = float(args[k + 1])
        del args[k:k + 2]
    max_pwm = None                                          # --max-pwm 300: chỉ fit vùng tin cậy
    if "--max-pwm" in args:
        k = args.index("--max-pwm")
        max_pwm = int(args[k + 1])
        del args[k:k + 2]
    if not args:
        print(f"Không có tham số -> dùng cổng mặc định {DEFAULT_PORT}")
        args = [DEFAULT_PORT]
    if args[0] == "--file" and len(args) < 2:
        print(__doc__)
        sys.exit(1)
    run_dir = new_run_dir()
    if args[0] == "--file":
        rows = load_csv(args[1])
        shutil.copy(args[1], run_dir / "raw_data.csv")     # giữ bản dữ liệu thô cạnh kết quả
    else:
        rows = log_from_board(args[0], run_dir, auto)
    if rows:
        analyze(rows, run_dir, max_pwm)
    else:
        print("Không có dữ liệu")
        try:
            run_dir.rmdir()                                 # không đo được gì -> xoá thư mục rỗng
        except OSError:
            pass
