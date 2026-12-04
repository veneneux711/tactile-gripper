#!/usr/bin/env python3
"""Hiệu chuẩn loadcell dải 0-25 N bằng quả tạ (firmware HX711_Stream_OpenRB150).
Ghi:      python3 hieu_chuan_loadcell.py ghi [--port /dev/ttyACM0]     -> ket_qua/<thời gian>/raw.csv (Ctrl-C để dừng)
Phân tích: python3 hieu_chuan_loadcell.py phan-tich <thư mục> <khối lượng g theo thứ tự các mức, cách nhau bởi dấu phẩy>
  Tự tách các đoạn ổn định (>= 4 s, dao động nhỏ), gán khối lượng theo thứ tự, khớp raw = c0 + K*m (K: count/g),
  báo: K, sai số tuyến tính (% toàn thang), độ trễ (lên - xuống), độ lặp (giữa các chu kỳ), nhiễu điểm 0, độ phân giải (g)."""
import sys, os, csv, time, statistics as st
from datetime import datetime
G = 9.80665
HERE = os.path.dirname(os.path.abspath(__file__))

def ghi(port):
    import serial
    d = os.path.join(HERE, 'ket_qua', datetime.now().strftime('%Y-%m-%d_%H%M%S')); os.makedirs(d)
    s = serial.Serial(port, 115200, timeout=1); f = open(os.path.join(d, 'raw.csv'), 'w', buffering=1)
    f.write('t_s,raw\n'); t0 = time.time(); n = 0
    print(d, flush=True)
    try:
        while True:
            l = s.readline().decode(errors='ignore').strip()
            if l.startswith('R,'):
                f.write('%.3f,%s\n' % (time.time() - t0, l.split(',')[2])); n += 1
                if n % 50 == 0: print('%.1f s  raw=%s' % (time.time() - t0, l.split(',')[2]), flush=True)
    except KeyboardInterrupt:
        pass

def segments(T, R, win=4.0, tol=None):
    """Đoạn ổn định: cửa sổ trượt có (max-min) < tol; nối các cửa sổ liền nhau, bỏ 1 s đầu/cuối."""
    if tol is None:
        tol = 400  # count (~2 g với K~200)
    segs = []; i = 0; n = len(T)
    while i < n:
        j = i
        while j < n and T[j] - T[i] < win: j += 1
        if j >= n: break
        w = R[i:j]
        if max(w) - min(w) < tol:
            k = j
            while k < n and abs(R[k] - st.median(w)) < tol: k += 1
            a = next(x for x in range(i, k) if T[x] >= T[i] + 1.0)
            b = max(x for x in range(i, k) if T[x] <= T[k - 1] - 1.0)
            if b > a + 5: segs.append((T[a], T[b], st.mean(R[a:b + 1]), st.stdev(R[a:b + 1]), b - a + 1))
            i = k
        else:
            i += 1
    return segs

def phan_tich(d, masses):
    rows = list(csv.DictReader(open(os.path.join(d, 'raw.csv'))))
    T = [float(r['t_s']) for r in rows]; R = [int(r['raw']) for r in rows]
    segs = segments(T, R)
    out = ['%d đoạn ổn định tìm thấy, %d khối lượng khai báo' % (len(segs), len(masses))]
    for k, sgm in enumerate(segs):
        out.append('  %2d  t=%6.1f-%6.1f s  raw=%10.1f  sd=%6.1f  n=%d  m=%s' % (k, sgm[0], sgm[1], sgm[2], sgm[3], sgm[4], masses[k] if k < len(masses) else '?'))
    if len(segs) != len(masses):
        out.append('!! Số đoạn khác số khối lượng -> kiểm tra lại'); print('\n'.join(out)); return
    m = masses; y = [sg[2] for sg in segs]
    mm, my = st.mean(m), st.mean(y)
    K = sum((a - mm) * (b - my) for a, b in zip(m, y)) / sum((a - mm) ** 2 for a in m); c0 = my - K * mm
    res = [(b - (c0 + K * a)) / K for a, b in zip(m, y)]  # g
    FS = max(m)
    out.append('\nK = %.4f count/g  (c0 = %.1f);  K cũ (tới 350 g) = 200.8892' % (K, c0))
    out.append('Phần dư lớn nhất: %.2f g = %.3f %% toàn thang (%.0f g)' % (max(abs(r) for r in res), max(abs(r) for r in res) / FS * 100, FS))
    # trễ & lặp: gom theo khối lượng, phân biệt chiều lên/xuống theo thứ tự
    from collections import defaultdict
    up, down = defaultdict(list), defaultdict(list)
    for k in range(len(m)):
        prev = m[k - 1] if k else -1; nxt = m[k + 1] if k + 1 < len(m) else -1
        (up if (m[k] > prev or (k and m[k] == prev and m[k] > nxt)) else down)[m[k]].append(y[k])
    hys = [abs(st.mean(up[x]) - st.mean(down[x])) / K for x in up if x in down]
    if hys: out.append('Độ trễ lớn nhất (lên - xuống): %.2f g = %.3f %% toàn thang' % (max(hys), max(hys) / FS * 100))
    allm = defaultdict(list)
    for a, b in zip(m, y): allm[a].append(b)
    rep = [st.stdev(v) / K for v in allm.values() if len(v) > 1]
    if rep: out.append('Độ lặp (SD giữa các lần cùng mức): lớn nhất %.2f g' % max(rep))
    z = [sg[3] for sg, a in zip(segs, m) if a == 0]
    if z: out.append('Nhiễu điểm 0 (SD trong một đoạn): %.1f count = %.3f g' % (st.mean(z), st.mean(z) / K))
    out.append('Độ phân giải (1 count): %.4f g' % (1 / K))
    out.append('\nm (g) | F (N) | raw TB | dư (g)')
    for a, b, r in zip(m, y, res): out.append('%8.1f | %6.3f | %10.1f | %+6.2f' % (a, a * G / 1000, b, r))
    txt = '\n'.join(out); print(txt); open(os.path.join(d, 'tom_tat.txt'), 'w').write(txt + '\n')

def phan_tich_tu_dong(d, levels, K0=200.8892):
    """Khi giữa các bước có về 0: điểm 0 nội suy tuyến tính theo thời gian giữa các đoạn trống kề nhau (bù trôi điểm 0),
    mỗi đoạn có tải được gán mức gần nhất trong `levels` (|lệch| < 15 g theo K0)."""
    from collections import defaultdict
    rows = list(csv.DictReader(open(os.path.join(d, 'raw.csv'))))
    T = [float(r['t_s']) for r in rows]; R = [int(r['raw']) for r in rows]
    segs = segments(T, R)
    z0 = segs[0][2]
    zeros = [s for s in segs if abs(s[2] - z0) / K0 < 30]
    loads = [s for s in segs if abs(s[2] - z0) / K0 >= 30]
    def base(t):
        before = [z for z in zeros if z[1] <= t]; after = [z for z in zeros if z[0] >= t]
        if not before: return after[0][2]
        if not after: return before[-1][2]
        a, b = before[-1], after[0]; ta, tb = (a[0] + a[1]) / 2, (b[0] + b[1]) / 2
        return a[2] + (b[2] - a[2]) * ((t - ta) / (tb - ta) if tb > ta else 0)
    pts = []; out = []
    for s in loads:
        net = s[2] - base((s[0] + s[1]) / 2)
        m = min(levels, key=lambda L: abs(net / K0 - L))
        if abs(net / K0 - m) > 15: out.append('  bỏ đoạn t=%.0f s: %.1f g không khớp mức nào' % (s[0], net / K0)); continue
        pts.append(((s[0] + s[1]) / 2, m, net, s[3]))
    out.insert(0, '%d đoạn ổn định: %d đoạn trống (điểm 0), %d đoạn có tải dùng được' % (len(segs), len(zeros), len(pts)))
    m = [p[1] for p in pts]; y = [p[2] for p in pts]
    K = sum(a * b for a, b in zip(m, y)) / sum(a * a for a in m)          # qua gốc (đã trừ điểm 0)
    mm, my = st.mean(m), st.mean(y); K1 = sum((a - mm) * (b - my) for a, b in zip(m, y)) / sum((a - mm) ** 2 for a in m); c1 = my - K1 * mm
    FS = max(levels)
    res = [(b - K * a) / K for a, b in zip(m, y)]
    out.append('\nK (qua gốc) = %.4f count/g;  K (có hệ số tự do) = %.4f count/g, hệ số tự do %.1f count = %.2f g' % (K, K1, c1, c1 / K1))
    out.append('K cũ (quả cân tới 350 g) = %.4f count/g -> chênh %.2f %%' % (K0, (K0 / K - 1) * 100))
    out.append('Phi tuyến (phần dư lớn nhất so với đường qua gốc): %.2f g = %.3f %% toàn thang %.0f g' % (max(abs(r) for r in res), max(abs(r) for r in res) / FS * 100, FS))
    by = defaultdict(list)
    for a, b in zip(m, y): by[a].append(b / K)
    out.append('\nMức (g) | F (N) | n | TB đo (g) | sai số (g) | SD lặp (g)')
    for L in sorted(by):
        v = by[L]; out.append('%8.1f | %6.3f | %d | %9.2f | %+7.2f | %6.2f' % (L, L * G / 1000, len(v), st.mean(v), st.mean(v) - L, st.stdev(v) if len(v) > 1 else 0))
    # trễ: lên = mức lớn hơn mức có tải ngay trước, xuống = nhỏ hơn
    up, dn = defaultdict(list), defaultdict(list)
    for k in range(1, len(pts)):
        (up if pts[k][1] > pts[k - 1][1] else dn if pts[k][1] < pts[k - 1][1] else defaultdict(list))[pts[k][1]].append(pts[k][2] / K)
    hy = {L: st.mean(up[L]) - st.mean(dn[L]) for L in up if L in dn}
    if hy: out.append('\nĐộ trễ (TB lên - TB xuống): ' + ', '.join('%.0f g: %+.2f g' % (L, v) for L, v in sorted(hy.items())) + '; lớn nhất %.3f %% toàn thang' % (max(abs(v) for v in hy.values()) / FS * 100))
    zs = [z[3] for z in zeros]
    out.append('Nhiễu điểm 0 (SD trong đoạn trống): %.1f count = %.3f g = %.4f N' % (st.mean(zs), st.mean(zs) / K, st.mean(zs) / K * G / 1000))
    out.append('Trôi điểm 0 trong cả phiên (%.0f s): %.0f count = %.2f g' % (zeros[-1][1] - zeros[0][0], zeros[-1][2] - zeros[0][2], (zeros[-1][2] - zeros[0][2]) / K))
    out.append('Độ phân giải (1 count) = %.4f g; lấy mẫu ~%.1f Hz' % (1 / K, len(T) / (T[-1] - T[0])))
    txt = '\n'.join(out); print(txt); open(os.path.join(d, 'tom_tat.txt'), 'w').write(txt + '\n')
    try:
        import matplotlib; matplotlib.use('Agg'); matplotlib.rcParams['pdf.fonttype'] = 42; import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
        F = [a * G / 1000 for a in m]
        ax[0].plot(F, [b / K * G / 1000 for b in y], 'o', ms=4); ax[0].plot([0, max(F)], [0, max(F)], 'k--', lw=1)
        ax[0].set_xlabel('Lực chuẩn (N)'); ax[0].set_ylabel('Lực đo theo K mới (N)')
        ax[1].plot(F, [r * G for r in res], 'o', ms=4); ax[1].axhline(0, color='k', lw=1)
        ax[1].set_xlabel('Lực chuẩn (N)'); ax[1].set_ylabel('Phần dư (mN)')
        fig.tight_layout(); fig.savefig(os.path.join(d, 'hieu_chuan_loadcell.pdf'))
    except Exception as e:
        print('Không vẽ được hình:', e)

if __name__ == '__main__':
    if sys.argv[1] == 'ghi':
        ghi(sys.argv[sys.argv.index('--port') + 1] if '--port' in sys.argv else '/dev/ttyACM0')
    elif sys.argv[1] == 'tu-dong':
        phan_tich_tu_dong(sys.argv[2], [float(x) for x in sys.argv[3].split(',')])
    else:
        phan_tich(sys.argv[2], [float(x) for x in sys.argv[3].split(',')])
