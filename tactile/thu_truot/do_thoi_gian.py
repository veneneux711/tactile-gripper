"""Đo thời gian từng bước xử lý trên một đoạn video gốc đã ghi (Bảng tab:thoigianxuly trong báo cáo).

Dùng: python3 do_thoi_gian.py <thư mục lần thử> [--start 4500] [--n 400] [--ref 25]
Đọc raw.mjpg tuần tự (không nạp cả file), các bước chạy nối tiếp trên một luồng, không giao diện:
giải nén JPEG, nắn ảnh, chuyển ảnh xám, phát hiện + theo dõi marker, phát hiện trượt (gồm phần điều phối).
Tham chiếu được chốt --ref frame trước frame bắt đầu đo. Calibration: calib_gel.json trong thư mục lần thử nếu có.
"""
import argparse
import contextlib
import io
import os
import time

import cv2
import numpy as np

import os as _os, sys as _sys
_TACTILE = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))   # thu muc tactile/
for _d in ('camera', 'calib_gel_grid', 'chay_mode_c'):                     # module dung chung o cac thu muc con
    _sys.path.insert(0, _os.path.join(_TACTILE, _d))
import tactile_slip_detection as T
from calib_gel_grid import load_rectifier, DarkDotDetector, grid_roi, make_detector

ap = argparse.ArgumentParser()
ap.add_argument('src')
ap.add_argument('--start', type=int, default=4500)
ap.add_argument('--n', type=int, default=400)
ap.add_argument('--ref', type=int, default=25)
a = ap.parse_args()

here = os.path.dirname(os.path.abspath(__file__))
cpath = os.path.join(a.src, 'calib_gel.json')
calib, rect = load_rectifier(cpath if os.path.exists(cpath) else os.path.join(_TACTILE, 'calib_gel_grid', 'calib_gel.json'))
det = make_detector(calib)
lk = dict(winSize=(21, 21), maxLevel=1, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03))
tr = T.MarkerTracker(det, lk)
ses = T.SlipSession(T.HybridSlipDetector())

f = open(os.path.join(a.src, 'raw.mjpg'), 'rb')
buf = b''


def frames():
    global buf
    while True:
        i = buf.find(b'\xff\xd8')
        j = buf.find(b'\xff\xd9', i + 2) if i >= 0 else -1
        if i >= 0 and j >= 0:
            jpg, buf = buf[i:j + 2], buf[j + 2:]
            yield jpg
            continue
        chunk = f.read(1 << 22)
        if not chunk:
            return
        buf += chunk


R = {k: [] for k in ('giải nén', 'nắn ảnh', 'ảnh xám', 'marker', 'trượt')}
idx = 0
with contextlib.redirect_stdout(io.StringIO()):
    for jpg in frames():
        idx += 1
        if idx < a.start - a.ref - 5:
            continue
        t = time.perf_counter()
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        t1 = time.perf_counter()
        r = rect(img)
        t2 = time.perf_counter()
        g = 255 - cv2.cvtColor(r, cv2.COLOR_BGR2GRAY)
        t3 = time.perf_counter()
        if tr.pts is None:
            tr.init(g)
            continue
        pts, alive = tr.update(g)
        t4 = time.perf_counter()
        if idx == a.start - a.ref:
            ses.manual_reference(pts, alive)
        ses.step(time.monotonic(), pts, alive)
        t5 = time.perf_counter()
        if idx >= a.start:
            for k, v in zip(R, (t1 - t, t2 - t1, t3 - t2, t4 - t3, t5 - t4)):
                R[k].append(v * 1000)
        if idx >= a.start + a.n - 1:
            break
for k, v in R.items():
    print(f"{k:10s} trung vị {np.median(v):5.1f}  p95 {np.percentile(v, 95):5.1f} ms ({len(v)} frame)")
main = np.sum([R[k] for k in ('nắn ảnh', 'ảnh xám', 'marker', 'trượt')], axis=0)
print(f"vòng chính trung vị {np.median(main):.1f} ms")
