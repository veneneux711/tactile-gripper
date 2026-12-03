#!/usr/bin/env python3
"""Ghi log firmware gripper_kiem_chung (lệnh V, Y) và xử lý kết quả.

Chạy:  python3 python/log_kiem_chung.py [--port /dev/ttyACM0]
Gõ lệnh firmware ngay trong terminal (M1, H, W, V 30 5, Y 10 30 600, N, x ...).
Mỗi lần chạy tạo thư mục python/log_kiem_chung/ket_qua/<thời gian>/ gồm:
  terminal.log (mọi dòng), vf.csv (kiểm chứng lực), yt_<n>.csv (lực theo thời gian),
  và khi gõ 'q': tom_tat.txt + hình (F_đo theo F_đặt với y = x; F(t)/F(0)).
Xử lý lại một thư mục đã ghi:  python3 python/log_kiem_chung.py --phan-tich <thư mục>
"""
import argparse, os, sys, threading, time, csv, statistics as st
from datetime import datetime

def analyze(d):
    out = []
    vf = os.path.join(d, 'vf.csv')
    if os.path.exists(vf):
        rows = [r for r in csv.DictReader(open(vf))]
        if rows:
            out.append('KIEM CHUNG DOC LAP LUC DAT (%d diem)' % len(rows))
            for col, name in (('F_giu_N', 'luc giu 1 s sau tat PWM'), ('F_ep_N', 'luc khi ep')):
                out.append('\n== %s: e = F_do - F_dat ==' % name)
                out.append('%7s %4s %8s %8s %8s %8s %8s' % ('F_dat', 'n', 'TB_do', 'bias', 'SD', 'max|e|', 'RMSE'))
                allE = []
                for F in sorted({float(r['F_dat_N']) for r in rows}):
                    v = [float(r[col]) for r in rows if float(r['F_dat_N']) == F and r[col] not in ('nan', '')]
                    if not v: continue
                    e = [x - F for x in v]; allE += e
                    out.append('%7.2f %4d %8.3f %8.3f %8.3f %8.3f %8.3f' % (F, len(v), st.mean(v), st.mean(e),
                               st.stdev(v) if len(v) > 1 else 0, max(abs(x) for x in e), (sum(x*x for x in e)/len(e))**0.5))
                if allE:
                    out.append('TOAN BO: MAE %.3f N, RMSE %.3f N, bias %.3f N, max|e| %.3f N' % (
                        st.mean(abs(x) for x in allE), (sum(x*x for x in allE)/len(allE))**0.5, st.mean(allE), max(abs(x) for x in allE)))
            try:
                import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
                fig, ax = plt.subplots(figsize=(5, 4.5))
                fs = [float(r['F_dat_N']) for r in rows]
                ax.plot(fs, [float(r['F_giu_N']) for r in rows], 'o', ms=4, label='lực giữ (1 s sau tắt PWM)')
                ax.plot(fs, [float(r['F_ep_N']) for r in rows], 'x', ms=4, label='lực khi ép')
                m = max(fs) * 1.15; ax.plot([0, m], [0, m], 'k--', lw=1, label='y = x')
                ax.set_xlabel('Lực đặt (N)'); ax.set_ylabel('Lực đo bằng cảm biến lực (N)'); ax.grid(alpha=.3); ax.legend()
                fig.tight_layout(); fig.savefig(os.path.join(d, 'kiem_chung_luc.pdf')); fig.savefig(os.path.join(d, 'kiem_chung_luc.png'), dpi=150)
            except Exception as e:
                out.append('(khong ve duoc hinh: %s)' % e)
    yts = sorted(f for f in os.listdir(d) if f.startswith('yt_') and f.endswith('.csv'))
    if yts:
        out.append('\nLUC GIU THEO THOI GIAN: F(t)/F(t0) x 100%')
        try:
            import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(6, 4))
        except Exception:
            ax = None
        for f in yts:
            rows = [r for r in csv.DictReader(l for l in open(os.path.join(d, f)) if not l.startswith('#'))]
            if len(rows) < 2: continue
            t = [float(r['t_s']) for r in rows]; F = [float(r['F_N']) for r in rows]; F0 = F[0]
            def at(T):
                i = min(range(len(t)), key=lambda k: abs(t[k] - T))
                return F[i] / F0 * 100 if abs(t[i] - T) < 2 else float('nan')
            out.append('%s: F(0)=%.2f N; 10 s %.1f%%, 30 s %.1f%%, 60 s %.1f%%, 5 ph %.1f%%, 10 ph %.1f%%' % (
                f, F0, at(10), at(30), at(60), at(300), at(600)))
            if ax: ax.plot(t, [x / F0 * 100 for x in F], lw=1, label=f[3:-4])
        if ax:
            ax.set_xlabel('Thời gian sau khi tắt PWM (s)'); ax.set_ylabel('F(t)/F(0) (%)'); ax.grid(alpha=.3); ax.legend(fontsize=7)
            fig.tight_layout(); fig.savefig(os.path.join(d, 'luc_theo_thoi_gian.pdf')); fig.savefig(os.path.join(d, 'luc_theo_thoi_gian.png'), dpi=150)
    txt = '\n'.join(out)
    open(os.path.join(d, 'tom_tat.txt'), 'w').write(txt + '\n')
    print(txt)

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--phan-tich')
    a = ap.parse_args()
    if a.phan_tich: analyze(a.phan_tich); return
    import serial
    d = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ket_qua', datetime.now().strftime('%Y-%m-%d_%H%M%S'))
    os.makedirs(d)
    ser = serial.Serial(a.port, 115200, timeout=0.2)
    log = open(os.path.join(d, 'terminal.log'), 'w')
    vf = None; yt = None; ytn = 0; t0 = time.monotonic(); stop = False
    def reader():
        nonlocal vf, yt, ytn
        buf = b''
        while not stop:
            buf += ser.read(256)
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                s = line.decode('utf8', 'replace').strip()
                if not s: continue
                print('<< ' + s); log.write('%.3f\t%s\n' % (time.monotonic() - t0, s)); log.flush()
                p = s.split(',')
                if p[0] == 'VFHDR' and vf is None:
                    vf = open(os.path.join(d, 'vf.csv'), 'w'); vf.write(','.join(p[1:]) + '\n')
                elif p[0] == 'VF' and vf:
                    vf.write(','.join(p[1:]) + '\n'); vf.flush()
                elif p[0] == 'YTHDR':
                    ytn += 1; yt = open(os.path.join(d, 'yt_%d_%s.csv' % (ytn, p[1].replace('=', ''))), 'w')
                    yt.write('# ' + s + '\nt_s,F_N\n')
                elif p[0] == 'YT' and yt:
                    yt.write('%s,%s\n' % (p[1], p[2])); yt.flush()
                elif p[0] == 'YTEND' and yt:
                    yt.close(); yt = None
    th = threading.Thread(target=reader, daemon=True); th.start()
    print('Thu muc log: %s\nGo lenh firmware, "q" de ket thuc va tom tat.' % d)
    try:
        for line in sys.stdin:
            line = line.strip()
            if line == 'q': break
            ser.write((line + '\n').encode()); log.write('%.3f\t>> %s\n' % (time.monotonic() - t0, line))
    except KeyboardInterrupt:
        pass
    stop = True; time.sleep(0.3)
    for f in (vf, yt):
        if f: f.close()
    log.close()
    analyze(d)

if __name__ == '__main__':
    main()
