"""Phat lai mot lan thu truot da ghi (thu_truot.sh ghi raw.mjpg) qua thuat toan HIEN TAI, khong GUI.

Dung de so sanh cac phien ban thuat toan tren cung mot chuyen dong that.
Dung: python3 phat_lai_thu_truot.py <thu muc lan thu goc> <thu muc ket qua> [--ref t1,t2,...]
Lay tu lan thu goc: video raw.mjpg (+ .ts), pha bam phim va cac lan bam [s] (dong KEY_S trong log.csv).
Log cu chua co dong KEY_S thi dua thoi diem bam [s] bang --ref (giay, theo cot t cua log goc).
Bam [4] (nhac tay) bo tham chieu nhu chuong trinh chinh.
Ghi log.csv moi roi chay phan_tich_thu_truot.py.
"""
import argparse, csv, os, subprocess, sys
import cv2, numpy as np
import os as _os, sys as _sys
_TACTILE = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))   # thu muc tactile/
for _d in ('camera', 'calib_gel_grid', 'chay_mode_c'):                     # module dung chung o cac thu muc con
    _sys.path.insert(0, _os.path.join(_TACTILE, _d))
import tactile_slip_detection as T
from jetson_stream import RecordedStream
from calib_gel_grid import load_rectifier, DarkDotDetector, grid_roi, make_detector

ap = argparse.ArgumentParser()
ap.add_argument('src'); ap.add_argument('out')
ap.add_argument('--ref', default='')
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
allrows = list(csv.DictReader(open(os.path.join(a.src, 'log.csv'), encoding='utf-8')))
rows = [r for r in allrows if not r['status'].startswith(('SNAP', 'KEY'))]
lt = np.array([float(r['t']) for r in rows])
lphase = [r['phase'] for r in rows]
refs = [float(r['t']) for r in allrows if r['status'] == 'KEY_S']
if a.ref:
    refs = [float(x) for x in a.ref.split(',')]
if not refs:
    raise SystemExit("Khong biet luc bam [s]: log khong co dong KEY_S, hay dua --ref")
t0 = float(open(os.path.join(a.src, 't0_monotonic.txt')).read())

here = os.path.dirname(os.path.abspath(__file__))
# calibration dung luc ghi (luu trong thu muc lan thu); khong co thi dung calib_gel.json hien tai
cpath = os.path.join(a.src, 'calib_gel.json')
calib, rect = load_rectifier(cpath if os.path.exists(cpath) else os.path.join(_TACTILE, 'calib_gel_grid', 'calib_gel.json'))
det = make_detector(calib)
lk = dict(winSize=(21, 21), maxLevel=1, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03))
tr = T.MarkerTracker(det, lk)
hy = T.HybridSlipDetector(scales=(1, 5, 12), score_on=0.6, score_off=0.3, min_points=5)
ses = T.SlipSession(hy, min_points=5)
to_gray = lambda f: 255 - cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)

cap = RecordedStream(os.path.join(a.src, 'raw.mjpg'), realtime=False)
log = open(os.path.join(a.out, 'log.csv'), 'w', encoding='utf-8')
log.write("t,status,score,translation_px,rotation_deg,drift_px,pts_alive,pts_total,slip_events,is_slip,phase\n")
ri, prev_phase = 0, None
while True:
    ok, f = cap.read()
    if not ok:
        break
    t = cap.t_frame - t0
    g = to_gray(rect(f))
    if tr.pts is None:
        tr.init(g)
        continue
    pts, alive = tr.update(g)
    phase = lphase[min(np.searchsorted(lt, t), len(lt) - 1)]
    info = ses.step(cap.t_frame, pts, alive)       # chuong trinh goc: step truoc, xu ly phim sau
    log.write(f"{t:.3f},{info['status']},{info['score']:.3f},{info['translation_px']:.2f},"
              f"{info['rotation_deg']:.2f},{info['drift_px']:.2f},{int(alive.sum())},{len(pts)},"
              f"{ses.slip_events},{int(bool(info['is_slip']))},{phase}\n")
    if phase != prev_phase and phase == 'THA_TAY':
        ses.reset()
    prev_phase = phase
    while ri < len(refs) and t >= refs[ri]:
        ses.manual_reference(pts, alive)
        ri += 1
log.close()
subprocess.run([sys.executable, os.path.join(here, 'phan_tich_thu_truot.py'), a.out])
