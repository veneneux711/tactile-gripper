"""
log_test.py - ghi log và vẽ kết quả TEST THÔNG SỐ CƠ KHÍ (firmware gripper_test):
hành trình thực tế, độ lặp lại điểm 0 khi home, vận tốc đóng/mở theo PWM.
(Lực kẹp đo bằng openrb150_grip_calib + log_and_fit.py, file riêng.)

Cách dùng:
    python log_test.py                 -> nối COM3, đợi home xong rồi tự gửi 't' (test tất cả), ghi tới khi board báo END
    python log_test.py COM5            -> cổng khác
    python log_test.py --manual        -> không tự gửi: gõ lệnh tay (h, m, p 5, v 350, a, t, x...), bấm q để kết thúc
    python log_test.py --file raw.csv  -> chỉ phân tích lại file vận tốc đã ghi

Kết quả lưu vào ket_qua/<ngày_giờ>/ cạnh script:
    raw_data.csv      dữ liệu vận tốc thô (run, pwm, dir, t_ms, D_mm, v_mm_s, rpm, vin, load_pct)
    serial_log.txt    toàn bộ dòng board gửi (có STROKE, HOMEPT, HOMEREP)
    bang_ket_qua.csv  mỗi PWM: thời gian đóng/mở toàn hành trình, v trung bình 15-70 mm, v cực đại, rpm (TB ± SD)
    tom_tat.txt       tóm tắt chữ để chép vào báo cáo (hành trình, lặp lại home, vận tốc)
    hinh_v1  D(t) khi đóng và mở, các mức PWM (lần đo đầu của mỗi PWM)
    hinh_v2  v(t) theo D khi đóng: thực nghiệm so với lý thuyết dD/dt = 2 L w cos(alpha)
    hinh_v3  vận tốc trung bình, thời gian đóng/mở theo PWM (TB ± SD)
"""
import csv
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "log_and_fit"))   # log_and_fit.py, hinh_vn.py
import log_and_fit as lf          # dùng chung cấu hình hình vẽ (font, kích cỡ, định dạng) với calib

L_MM, GEAR = 57.15, 20.0
RPM_NOLOAD = 61.0                 # XL430-W250 không tải ở 12 V (e-Manual; 57 là ở 11,1 V)
D1, D2 = 70.0, 15.0               # đoạn tính vận tốc trung bình (giống firmware)
DEFAULT_PORT = "COM3"
EXTRA = []                        # dòng STROKE / HOMEREP / ERR nhận được từ board (đưa vào tóm tắt)


def extra_summary():
    out = []
    for ln in EXTRA:
        f = ln.split(",")
        if f[0] == "STROKE" and len(f) >= 3:
            out.append(f"HÀNH TRÌNH thực tế (mở tới cữ cơ khí): D_max = {float(f[1]):.1f} mm "
                       f"({float(f[2]):.2f} vòng motor từ điểm 0); firmware giới hạn 85 mm.")
        elif f[0] == "HOMEREP" and len(f) >= 6:
            out.append(f"ĐỘ LẶP LẠI ĐIỂM 0: {f[1]} lần home, lệch tối đa {f[2]} tick (SD {f[3]} tick) "
                       f"= {float(f[4]):.2f} mm độ mở (SD {float(f[5]):.3f} mm).")
        elif f[0].startswith("ERR"):
            out.append(f"Lỗi board: {ln}")
    return out


def new_run_dir():
    d = Path(__file__).resolve().parent / "ket_qua" / datetime.now().strftime("%Y-%m-%d_%H%M%S")
    d.mkdir(parents=True, exist_ok=True)
    return d


def log_from_board(port, run_dir, auto=True):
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
    print(f">>> Kết quả lưu ở: {run_dir}")
    if auto:
        print(">>> Đợi board home xong rồi gửi 't' = test tất cả (bấm x để dừng khẩn, q để kết thúc)")
    header, rows, buf = None, [], b""
    fh = writer = None
    sent_a = False
    csv_path = run_dir / "raw_data.csv"
    log_fh = open(run_dir / "serial_log.txt", "w", encoding="utf-8")
    try:
        while True:
            for ch in keys():
                if ch in ("q", "Q"):
                    raise StopIteration
                ser.write(ch.encode("ascii", "ignore"))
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
                log_fh.write(line + "\n")
                if line.startswith(("STROKE,", "HOMEREP,", "ERR")):
                    log_fh.flush()
                    EXTRA.append(line)
                if auto and not sent_a and line.startswith("OK,HOME xong"):
                    sent_a = True
                    time.sleep(0.3)
                    ser.write(b"t\n")
                if line.startswith("HEADER,"):
                    if header is None:
                        header = line.split(",")[1:]
                        fh = open(csv_path, "w", newline="", encoding="utf-8")
                        writer = csv.DictWriter(fh, fieldnames=header)
                        writer.writeheader()
                elif line.startswith("DATA,") and header:
                    vals = line.split(",")[1:]
                    if len(vals) == len(header):
                        row = dict(zip(header, vals))
                        rows.append(row)
                        writer.writerow(row)
                elif line.startswith("SUM,"):
                    fh and fh.flush()
                elif line.startswith("END"):
                    print(f">>> Test xong: {len(rows)} mẫu vận tốc -> phân tích")
                    raise StopIteration
                elif line.startswith("# AUTO: dung"):
                    print(">>> Test dừng giữa chừng. Bấm q để phân tích phần đã đo.")
    except StopIteration:
        print("\nKết thúc ghi log.")
    except KeyboardInterrupt:
        print("\nCtrl+C -> dừng motor.")
    finally:
        try:
            ser.write(b"x")
            time.sleep(0.1)
        finally:
            ser.close()
            if fh:
                fh.close()
            log_fh.close()
    return rows


def load_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def theory_v(D, pwm, vin=12.0):
    """dD/dt lý thuyết (mm/s) khi motor quay không tải: w = rpm_noload * pwm/885 * vin/12 / GEAR."""
    rpm = RPM_NOLOAD * pwm / 885.0 * vin / 12.0
    w = rpm * 2 * np.pi / 60 / GEAR
    cos_a = np.sqrt(np.clip(1 - (D / (2 * L_MM)) ** 2, 0, 1))
    return 2 * L_MM * w * cos_a


def analyze(rows, run_dir):
    import matplotlib
    matplotlib.use("Agg" if not lf.SHOW_PLOT else matplotlib.get_backend())
    import matplotlib.pyplot as plt
    lf.setup_matplotlib()
    saved = []

    f = lambda k: np.array([float(r[k]) for r in rows])
    run, pwm, t, D, v, rpm, vin = f("run"), f("pwm").astype(int), f("t_ms") / 1000, f("D_mm"), f("v_mm_s"), f("rpm"), f("vin")
    dirs = np.array([r["dir"] for r in rows])
    pwms = sorted(set(pwm))
    runs = sorted(set(run))

    # ---- tổng hợp theo run / chiều ----
    recs = []
    for rn in runs:
        for dr in ("DONG", "MO"):
            m = (run == rn) & (dirs == dr)
            if m.sum() < 3:
                continue
            tt, DD, vv, rr = t[m], D[m], np.abs(v[m]), np.abs(rpm[m])
            closing = dr == "DONG"
            a, b = (D1, D2) if closing else (D2, D1)
            ia = np.argmax(DD <= a) if closing else np.argmax(DD >= a)
            ib = np.argmax(DD <= b) if closing else np.argmax(DD >= b)
            seg = slice(min(ia, ib), max(ia, ib) + 1)
            v_avg = abs(D1 - D2) / (tt[ib] - tt[ia]) if tt[ib] > tt[ia] else np.nan
            recs.append(dict(run=rn, pwm=int(pwm[m][0]), dir=dr, t_total=tt[-1] + (tt[-1] - tt[-2]),
                             v_avg=v_avg, v_max=np.nanmax(vv), rpm=np.nanmean(rr[seg]), vin=np.nanmean(vin[m])))

    # ---- bảng theo PWM ----
    table = []
    for p in pwms:
        row = {"pwm": p, "pwm_pct": round(p / 885 * 100, 1)}
        for dr, lab in (("DONG", "dong"), ("MO", "mo")):
            rs = [r for r in recs if r["pwm"] == p and r["dir"] == dr]
            for key in ("t_total", "v_avg", "v_max", "rpm"):
                vals = np.array([r[key] for r in rs], float)
                row[f"{key}_{lab}"] = np.nanmean(vals) if len(vals) else np.nan
                row[f"{key}_{lab}_sd"] = np.nanstd(vals) if len(vals) > 1 else 0.0
            row[f"n_{lab}"] = len(rs)
        row["rpm_ly_thuyet"] = RPM_NOLOAD * p / 885
        row["v_avg_ly_thuyet_dong"] = float(np.mean(theory_v(np.linspace(D2, D1, 200), p)))
        table.append(row)

    with open(run_dir / "bang_ket_qua.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(table[0].keys()))
        w.writeheader()
        for r in table:
            w.writerow({k: (round(x, 3) if isinstance(x, float) else x) for k, x in r.items()})

    # ---- hình 1: D(t) ----
    fig, ax = plt.subplots(1, 2, figsize=(lf.FIG_SIZE[0], lf.FIG_SIZE[1] * 0.85), sharey=True)
    colors = plt.cm.viridis(np.linspace(0.1, 0.9, len(pwms)))
    for p, c in zip(pwms, colors):
        for k, dr in enumerate(("DONG", "MO")):
            rn = min(run[(pwm == p) & (dirs == dr)], default=None)
            if rn is None:
                continue
            m = (run == rn) & (dirs == dr)
            ax[k].plot(t[m], D[m], color=c, lw=1.4, label=f"PWM {p} ({p / 885 * 100:.0f} %)")
    ax[0].set_title("Đóng"); ax[1].set_title("Mở")
    for a in ax:
        a.set_xlabel("Thời gian (s)")
    ax[0].set_ylabel("Độ mở D (mm)")
    ax[1].legend(fontsize=lf.FONT_SIZE - 2.5)
    fig.suptitle("Độ mở theo thời gian ở các mức PWM" if lf.FIG_TITLE else "")
    fig.tight_layout()
    lf.save_fig(fig, run_dir, "hinh_v1_D_t", saved)

    # ---- hình 2: v(D) khi đóng, so với lý thuyết ----
    fig, ax = plt.subplots(figsize=lf.FIG_SIZE)
    Dg = np.linspace(0, 85, 200)
    for p, c in zip(pwms, colors):
        m = (pwm == p) & (dirs == "DONG")
        if m.sum() < 3:
            continue
        # trung bình theo ô D 5 mm để bớt nhiễu sai phân
        bins = np.arange(0, 90, 5)
        idx = np.digitize(D[m], bins)
        xb = [D[m][idx == i].mean() for i in range(1, len(bins)) if (idx == i).sum() >= 2]
        yb = [np.abs(v[m][idx == i]).mean() for i in range(1, len(bins)) if (idx == i).sum() >= 2]
        ax.plot(xb, yb, "o-", color=c, ms=3.5, lw=1.2, label=f"PWM {p} thực nghiệm")
        ax.plot(Dg, theory_v(Dg, p), "--", color=c, lw=0.9, alpha=0.8)
    ax.plot([], [], "k--", lw=0.9, label="Lý thuyết không tải $2L\\omega\\cos\\alpha$")
    ax.set_xlabel("Độ mở D (mm)"); ax.set_ylabel("Vận tốc đóng |dD/dt| (mm/s)")
    ax.set_title("Vận tốc đóng theo độ mở: thực nghiệm và lý thuyết")
    ax.set_ylim(0, ax.get_ylim()[1] * 1.4)  # chừa chỗ phía trên cho legend, không che đường đo
    ax.legend(fontsize=lf.FONT_SIZE - 2.5, loc="upper center", ncol=2)
    fig.tight_layout()
    lf.save_fig(fig, run_dir, "hinh_v2_v_D", saved)

    # ---- hình 3: v_avg và t_total theo PWM ----
    fig, ax1 = plt.subplots(figsize=lf.FIG_SIZE)
    px = np.array([r["pwm"] for r in table]) / 885 * 100
    ax1.errorbar(px, [r["v_avg_dong"] for r in table], [r["v_avg_dong_sd"] for r in table], fmt="o-", color="tab:blue", capsize=3, label="v trung bình đóng (15–70 mm)")
    ax1.errorbar(px, [r["v_avg_mo"] for r in table], [r["v_avg_mo_sd"] for r in table], fmt="s-", color="tab:cyan", capsize=3, label="v trung bình mở (15–70 mm)")
    ax1.plot(px, [r["v_avg_ly_thuyet_dong"] for r in table], "k--", lw=0.9, label="Lý thuyết không tải")
    ax1.set_xlabel("PWM (%)"); ax1.set_ylabel("Vận tốc (mm/s)")
    ax2 = ax1.twinx()
    ax2.plot(px, [r["t_total_dong"] for r in table], "^:", color="tab:red", label="Thời gian đóng (khe hở 80→3 mm)")
    ax2.plot(px, [r["t_total_mo"] for r in table], "v:", color="tab:orange", label="Thời gian mở (khe hở 3→79 mm)")
    ax2.set_ylabel("Thời gian (s)"); ax2.grid(False)
    ax1.set_ylim(0, ax1.get_ylim()[1] * 1.4); ax2.set_ylim(0, ax2.get_ylim()[1] * 1.4)  # chừa chỗ cho legend
    h1, l1 = ax1.get_legend_handles_labels(); h2, l2 = ax2.get_legend_handles_labels()
    ax1.legend(h1 + h2, l1 + l2, fontsize=lf.FONT_SIZE - 2.5, loc="upper center", ncol=2)
    ax1.set_title("Vận tốc và thời gian đóng/mở theo PWM")
    fig.tight_layout()
    lf.save_fig(fig, run_dir, "hinh_v3_v_pwm", saved)

    # ---- tóm tắt ----
    lines = [f"TEST THÔNG SỐ CƠ KHÍ - {datetime.now():%Y-%m-%d %H:%M}"]
    lines += extra_summary() or ["(không có dữ liệu hành trình / lặp lại home trong lần này)"]
    lines += ["", f"VẬN TỐC ĐÓNG/MỞ: {len(runs)} lần đo; {len(rows)} mẫu; Vin TB {vin.mean():.1f} V", ""]
    lines.append(f"{'PWM':>5} {'%':>5} | {'t đóng (s)':>12} {'v TB đóng':>10} {'v max':>7} {'rpm':>6} | {'t mở (s)':>12} {'v TB mở':>9} | {'v LT':>6} {'rpm LT':>6}")
    for r in table:
        lines.append(f"{r['pwm']:>5} {r['pwm_pct']:>5.1f} | {r['t_total_dong']:>6.2f}±{r['t_total_dong_sd']:<5.2f} {r['v_avg_dong']:>10.1f} {r['v_max_dong']:>7.1f} {r['rpm_dong']:>6.1f} | "
                     f"{r['t_total_mo']:>6.2f}±{r['t_total_mo_sd']:<5.2f} {r['v_avg_mo']:>9.1f} | {r['v_avg_ly_thuyet_dong']:>6.1f} {r['rpm_ly_thuyet']:>6.1f}")
    top = table[-1]
    lines += ["", f"Ở PWM {top['pwm']} ({top['pwm_pct']:.0f} %): đóng hết hành trình trong {top['t_total_dong']:.2f} s, mở trong {top['t_total_mo']:.2f} s;",
              f"  vận tốc trung bình đoạn 15-70 mm: đóng {top['v_avg_dong']:.1f} mm/s, mở {top['v_avg_mo']:.1f} mm/s; cực đại {top['v_max_dong']:.1f} mm/s;",
              f"  motor quay {top['rpm_dong']:.1f} vòng/phút so với {top['rpm_ly_thuyet']:.1f} vòng/phút không tải theo datasheet "
              f"(= {top['rpm_dong'] / top['rpm_ly_thuyet'] * 100:.0f} %); tổn hao còn lại là ma sát trục vít / khớp.",
              "", "Hình: " + ", ".join(saved)]
    txt = "\n".join(lines)
    (run_dir / "tom_tat.txt").write_text(txt, encoding="utf-8")
    print("\n" + txt)
    if lf.SHOW_PLOT:
        plt.show()


if __name__ == "__main__":
    args = sys.argv[1:]
    auto = "--manual" not in args
    args = [x for x in args if x != "--manual"]
    run_dir = new_run_dir()
    if args and args[0] == "--file":
        rows = load_csv(args[1])
        shutil.copy(args[1], run_dir / "raw_data.csv")
    else:
        port = args[0] if args else DEFAULT_PORT
        rows = log_from_board(port, run_dir, auto)
    if rows:
        analyze(rows, run_dir)
    elif EXTRA:
        txt = "\n".join([f"TEST THÔNG SỐ CƠ KHÍ - {datetime.now():%Y-%m-%d %H:%M}"] + extra_summary())
        (run_dir / "tom_tat.txt").write_text(txt, encoding="utf-8")
        print("\n" + txt)
    else:
        print("Không có dữ liệu")
        try:
            run_dir.rmdir()
        except OSError:
            pass
