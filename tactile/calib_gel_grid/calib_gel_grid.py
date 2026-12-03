"""Calibration camera IMX219 bang luoi marker 13x13 (buoc 3 mm) cua gel da lap trong cam bien.

Gel luc nghi (khong cham vat) duoc coi la mat phang chuan. Chuong trinh:
  1. lay trung binh nhieu khung de giam nhieu, tim tam marker (cham toi tren nen sang);
  2. gan chi so luoi (i, j) cho tung marker bang lan truyen BFS (chiu duoc meo ong kinh);
  3. uoc luong meo ong kinh (k1, k2) va tu the camera so voi mat gel bang cv2.calibrateCamera
     tren mot goc nhin (co dinh tam anh o giua khung, fx = fy);
  4. luu tham so ra JSON; chuong trinh phat hien truot dung no de nan anh thanh anh "nhin thang"
     voi ty le co dinh (px/mm), trong do marker nam dung tren luoi deu.
Kiem tra: tim lai marker tren anh da nan, do sai lech so voi luoi ly tuong.

Chay: python3 calib_gel_grid.py [--source jetson] [--out calib_gel.json]
     ngon tactile thu hai: python3 calib_gel_grid.py --source jetson::<cong cua ngon do> --thr 0.92 --out calib_gel2.json
     (anh kiem tra/anh goc lay ten theo --out: calib_gel2.json -> calib_kiem_tra2.jpg, calib_anh_goc2.jpg)
"""
import os
import argparse, json, time
import cv2, numpy as np
import os as _os, sys as _sys
_TACTILE = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))   # thu muc tactile/
for _d in ('camera', 'calib_gel_grid', 'chay_mode_c'):                     # module dung chung o cac thu muc con
    _sys.path.insert(0, _os.path.join(_TACTILE, _d))
from jetson_stream import open_source

GRID, PITCH_MM = 13, 3.0


DOT_THR = 0.82   # nguong mac dinh; cam bien co gel kem trong hon co the dung nguong rieng (--thr khi calibration)


def detect(gray, dot_px=30.0, thr=DOT_THR):
    """Tim cham toi tren nen sang khong deu.

    Nen uoc luong bang morphological closing (xoa cac cham nho hon kernel); chia anh cho nen ra do
    tuong phan tuong doi nen khong phu thuoc sang toi tung vung. Nguong thr tren anh chuan hoa, loc
    theo dien tich, ty le khung bao va do lap day; tam tinh theo trong so do toi (subpixel).
    dot_px: duong kinh cham uoc luong (pixel). Tra ve (tam [N,2], duong kinh [N]).
    """
    k = int(2 * dot_px) | 1
    g = cv2.GaussianBlur(gray, (0, 0), max(0.8, dot_px / 8))
    bg = cv2.morphologyEx(g, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (k, k)))
    norm = (g.astype(np.float32) + 1) / (bg.astype(np.float32) + 1)
    n, lab, st, _ = cv2.connectedComponentsWithStats((norm < thr).astype(np.uint8), connectivity=8)
    if n <= 1:
        return np.zeros((0, 2)), np.zeros(0)
    w = np.clip(1 - norm, 0, None).ravel()
    L = lab.ravel()
    ys, xs = np.indices(lab.shape)
    sw = np.bincount(L, w, n)
    sx = np.bincount(L, w * xs.ravel(), n)
    sy = np.bincount(L, w * ys.ravel(), n)
    area = st[:, 4].astype(float)
    bw, bh = st[:, 2], st[:, 3]
    a_dot = np.pi * dot_px ** 2 / 4
    fill = area / np.maximum(bw * bh, 1)                      # hinh tron ~ 0,785
    ok = ((area >= 0.2 * a_dot) & (area <= 3 * a_dot) & (np.maximum(bw, bh) <= 2.5 * np.minimum(bw, bh))
          & (fill > 0.5) & (sw > 0))
    ok[0] = False                                             # nhan 0 = nen
    pts = np.stack([sx[ok] / sw[ok], sy[ok] / sw[ok]], 1)
    dia = 2 * np.sqrt(area[ok] / np.pi)
    if len(dia):
        keep = dia > 0.5 * np.median(dia)
        pts, dia = pts[keep], dia[keep]
    return pts, dia


class DarkDotDetector:
    """Thay cv2.SimpleBlobDetector trong MarkerTracker cho marker toi tren nen sang.

    MarkerTracker dua vao anh xam DA DAO (marker sang) nen o day dao lai truoc khi tim.
    Tra ve list cv2.KeyPoint nhu SimpleBlobDetector.
    """
    raw = True          # MarkerTracker bo qua CLAHE (CLAHE lam mat ~1/3 so cham tren anh mo)

    def __init__(self, dot_px, roi=None, thr=DOT_THR):
        self.dot_px = float(dot_px)
        self.roi = roi  # (x0, y0, x1, y1) pixel: chi nhan cham trong vung luoi gel (bo cham tren vanh/vo)
        self.thr = float(thr)  # nguong do sang tuong doi rieng cua tung cam bien (luu trong file calibration)

    def detect(self, img_inverted):
        if self.roi is None:
            pts, dia = detect(255 - img_inverted, dot_px=self.dot_px, thr=self.thr)
        else:
            # chi xu ly vung luoi (nhanh hon) + le 1 cham de nen o mep vung van dung
            h, w = img_inverted.shape[:2]
            x0, y0, x1, y1 = self.roi
            pad = int(self.dot_px)
            cx0, cy0 = max(0, int(x0) - pad), max(0, int(y0) - pad)
            cx1, cy1 = min(w, int(x1) + pad + 1), min(h, int(y1) + pad + 1)
            pts, dia = detect(255 - img_inverted[cy0:cy1, cx0:cx1], dot_px=self.dot_px, thr=self.thr)
            if len(pts):
                pts = pts + (cx0, cy0)
                m = (pts[:, 0] >= x0) & (pts[:, 0] <= x1) & (pts[:, 1] >= y0) & (pts[:, 1] <= y1)
                pts, dia = pts[m], dia[m]
        return [cv2.KeyPoint(float(x), float(y), float(d)) for (x, y), d in zip(pts, dia)]


def make_detector(calib):
    """Bo tim cham cho mot cam bien theo file calibration cua no (co cham, vung luoi, nguong rieng neu co)."""
    return DarkDotDetector(calib['dot_ratio'] * calib['pitch_mm'] * calib['px_per_mm'], roi=grid_roi(calib),
                           thr=calib.get('dot_thr', DOT_THR))


def grid_roi(calib, pad_pitch=0.6):
    """Vung pixel tren anh da nan bao luoi marker, noi them pad_pitch x buoc luoi moi phia."""
    ppmm, (x0, y0) = calib['px_per_mm'], rect_origin(calib)
    lo = -pad_pitch * calib['pitch_mm']
    hi = (calib['grid'] - 1 + pad_pitch) * calib['pitch_mm']
    return ((lo - x0) * ppmm, (lo - y0) * ppmm, (hi - x0) * ppmm, (hi - y0) * ppmm)


def assign_grid(pts):
    """Gan chi so luoi nguyen (i, j) cho cac diem; tra ve (pts, ij) hoac None."""
    if len(pts) < 20:
        return None
    D = np.linalg.norm(pts[:, None] - pts[None], axis=2)
    np.fill_diagonal(D, np.inf)
    d = np.median(D.min(1))
    nb = np.argsort(D, 1)[:, :4]
    V = (pts[nb] - pts[:, None]).reshape(-1, 2)
    L = np.linalg.norm(V, axis=1)
    V = V[(L > 0.7 * d) & (L < 1.3 * d)]
    th = np.degrees(np.arctan2(V[:, 1], V[:, 0])) % 180
    h, _ = np.histogram(th, 180, (0, 180))
    h = np.convolve(np.r_[h[-5:], h, h[:5]], np.ones(5), 'same')[5:-5]
    a1 = int(np.argmax(h))
    dist = np.minimum(abs(np.arange(180) - a1), 180 - abs(np.arange(180) - a1))
    h2 = h.copy(); h2[dist < 45] = 0
    a2 = int(np.argmax(h2))

    def axis(a):
        m = np.minimum(abs(th - a), 180 - abs(th - a)) < 10
        w = V[m].copy()
        ref = np.array([np.cos(np.radians(a)), np.sin(np.radians(a))])
        w[w @ ref < 0] *= -1
        return np.median(w, 0)

    u, v = axis(a1), axis(a2)
    seed = int(np.argmin(np.linalg.norm(pts - pts.mean(0), axis=1)))
    coord, lu, lv, taken, q = {seed: (0, 0)}, {seed: u}, {seed: v}, {(0, 0)}, [seed]
    while q:
        k = q.pop(0); i, j = coord[k]
        for du, dv, vec, which in ((1, 0, lu[k], 'u'), (-1, 0, -lu[k], 'u'),
                                   (0, 1, lv[k], 'v'), (0, -1, -lv[k], 'v')):
            c = (i + du, j + dv)
            if c in taken:
                continue
            e = np.linalg.norm(pts - (pts[k] + vec), axis=1)
            m = int(np.argmin(e))
            if e[m] > 0.3 * d or m in coord:
                continue
            coord[m] = c; taken.add(c)
            step = pts[m] - pts[k]
            if which == 'u':
                lu[m], lv[m] = step * du, lv[k]
            else:
                lv[m], lu[m] = step * dv, lu[k]
            q.append(m)
    idx = list(coord.keys())
    ij = np.array([coord[k] for k in idx], np.float64)
    P = pts[idx]
    # diem nhieu ngoai mep gel co the keo dai luoi qua 13 hang/cot: giu cua so 13x13 chua nhieu diem nhat
    for a in range(2):
        lo = ij[:, a].min()
        if np.ptp(ij[:, a]) > GRID - 1:
            starts = np.arange(lo, ij[:, a].max() - (GRID - 1) + 1)
            best = max(starts, key=lambda s0: np.sum((ij[:, a] >= s0) & (ij[:, a] <= s0 + GRID - 1)))
            m = (ij[:, a] >= best) & (ij[:, a] <= best + GRID - 1)
            ij, P = ij[m], P[m]
    # chuan hoa huong: i tang theo x anh, j tang theo y anh
    A = np.linalg.lstsq(np.c_[ij, np.ones(len(ij))], P, rcond=None)[0]   # dong 0: huong i, dong 1: huong j
    if abs(A[0, 0]) < abs(A[0, 1]):                                     # truc i nam doc -> doi cho
        ij = ij[:, ::-1]
        A = np.linalg.lstsq(np.c_[ij, np.ones(len(ij))], P, rcond=None)[0]
    if A[0, 0] < 0:
        ij[:, 0] *= -1
    if A[1, 1] < 0:
        ij[:, 1] *= -1
    ij -= ij.min(0)
    return P, ij


def grab_average(cap, n):
    acc = None
    for _ in range(5):                      # bo vai khung dau
        cap.read()
    for _ in range(n):
        ok, f = cap.read()
        if not ok:
            raise RuntimeError('khong doc duoc khung tu camera')
        acc = f.astype(np.float32) if acc is None else acc + f
    return (acc / n).astype(np.uint8)


def rect_origin(calib):
    """Toa do mm (tren mat gel, goc = marker (0,0)) cua goc tren-trai anh da nan."""
    if 'rect_origin_mm' in calib:
        return calib['rect_origin_mm']
    return [-calib['margin_mm'], -calib['margin_mm']]       # file calib cu: o vuong quanh luoi


def rect_wh(calib):
    r = calib['rect_size']
    return (r, r) if isinstance(r, int) else tuple(r)


def full_view_rect(K, dist, rvec, tvec, w, h, ppmm, limit_mm=30.0):
    """Hinh chu nhat tren mat gel bao toan bo khung anh camera (tam nhin toi da).
    Chieu cac diem tren vien anh goc nguoc ve mat Z = 0; gioi han +-limit_mm quanh luoi de an toan."""
    t = np.linspace(0, 1, 60)
    border = np.concatenate([np.c_[t * (w - 1), np.zeros_like(t)], np.c_[t * (w - 1), np.full_like(t, h - 1)],
                             np.c_[np.zeros_like(t), t * (h - 1)], np.c_[np.full_like(t, w - 1), t * (h - 1)]])
    ray = cv2.undistortPoints(border.reshape(-1, 1, 2).astype(np.float64), K, dist).reshape(-1, 2)
    R, _ = cv2.Rodrigues(np.asarray(rvec, np.float64))
    tv = np.asarray(tvec, np.float64).ravel()
    d = R.T @ np.c_[ray, np.ones(len(ray))].T                # huong tia trong he toa do gel
    o = -R.T @ tv                                            # tam camera trong he toa do gel
    s = -o[2] / d[2]
    P = (o[:, None] + d * s).T[:, :2]
    c = (GRID - 1) * PITCH_MM / 2
    lo = np.maximum(P.min(0), c - limit_mm)
    hi = np.minimum(P.max(0), c + limit_mm)
    W, H = int(np.ceil((hi[0] - lo[0]) * ppmm)), int(np.ceil((hi[1] - lo[1]) * ppmm))
    return [float(lo[0]), float(lo[1])], [W, H]


def build_maps(calib):
    """Ban do remap: pixel anh da nan (u, v) -> pixel anh goc."""
    K, dist = np.array(calib['K']), np.array(calib['dist'])
    rvec, tvec = np.array(calib['rvec']), np.array(calib['tvec'])
    ppmm = calib['px_per_mm']
    x0, y0 = rect_origin(calib)
    W, H = rect_wh(calib)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    X = x0 + (u + 0.5) / ppmm                               # toa do mm tren mat gel (tam pixel)
    Y = y0 + (v + 0.5) / ppmm
    obj = np.stack([X.ravel(), Y.ravel(), np.zeros(X.size)], 1)
    img, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    img = img.reshape(H, W, 2).astype(np.float32)
    return img[..., 0], img[..., 1]


def load_rectifier(path):
    calib = json.load(open(path, encoding='utf-8'))
    mx, my = build_maps(calib)
    return calib, (lambda frame: cv2.remap(frame, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT))


def grid_error(pts, ij, ppmm, origin):
    """Sai lech (mm) giua tam marker tren anh da nan va luoi ly tuong, sau khi bo tinh tien chung.
    Bo cac diem lech > 1/3 buoc luoi (nhan nham cham khac, khong phai sai so nan anh)."""
    ideal = (ij * PITCH_MM - np.asarray(origin)) * ppmm - 0.5
    e = pts - ideal
    e -= np.median(e, 0)
    r = np.linalg.norm(e, axis=1) / ppmm
    return r[r < PITCH_MM / 3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', default='jetson')
    ap.add_argument('--frames', type=int, default=15, help='so khung lay trung binh')
    ap.add_argument('--px-per-mm', type=float, default=40.0 / PITCH_MM,
                    help='ty le anh da nan; mac dinh 13,33 px/mm -> khoang cach marker 40 px')
    ap.add_argument('--view', choices=['full', 'grid'], default='full',
                    help='full: anh nan bao toan bo tam nhin camera (mac dinh); grid: chi o vuong quanh luoi + margin')
    ap.add_argument('--margin-mm', type=float, default=2.0, help='le quanh luoi khi --view grid')
    ap.add_argument('--thr', type=float, default=DOT_THR,
                    help='nguong do sang tuong doi cua cham (anh/nen); mac dinh 0,82. Gel kem trong (cham nhat) -> tang len, vd 0,86. '
                         'Duoc luu vao file calibration va dung ca khi chay that.')
    ap.add_argument('--out', default='calib_gel.json', help='ten file; ten tro khong co thu muc thi luu trong tactile/calib_gel_grid/')
    args = ap.parse_args()
    here = _os.path.dirname(_os.path.abspath(__file__))
    if not _os.path.dirname(args.out):
        args.out = _os.path.join(here, args.out)
    kq = _os.path.join(here, 'ket_qua')                  # anh goc / anh kiem tra cua calibration

    # hau to anh theo ten file --out: calib_gel.json -> '', calib_gel2.json -> '2'
    import os, re
    m = re.match(r'calib_gel(.*)\.json$', os.path.basename(args.out))
    suffix = m.group(1) if m else '_' + os.path.splitext(os.path.basename(args.out))[0]
    cap = open_source(args.source)
    img = grab_average(cap, args.frames)
    cap.release()
    h, w = img.shape[:2]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    pts, dia = detect(gray, thr=args.thr)
    if len(dia):
        pts, dia = detect(gray, dot_px=float(np.median(dia)), thr=args.thr)   # chay lai voi co cham do duoc
    res = assign_grid(pts)
    if res is None:
        raise SystemExit('Khong gan duoc luoi marker (%d blob). Kiem tra anh sang / vi tri gel.' % len(pts))
    P, ij = res
    nn = np.linalg.norm(P[:, None] - P[None], axis=2); np.fill_diagonal(nn, np.inf)
    dot_ratio = float(np.median(dia) / np.median(nn.min(1)))    # duong kinh cham / khoang cach marker
    print('marker gan duoc luoi: %d / %d, pham vi i %d..%d, j %d..%d'
          % (len(P), GRID * GRID, ij[:, 0].min(), ij[:, 0].max(), ij[:, 1].min(), ij[:, 1].max()))
    if len(P) < 0.85 * GRID * GRID:
        raise SystemExit('Qua it marker de calibration (can >= 85%).')

    obj = np.c_[ij * PITCH_MM, np.zeros(len(ij))].astype(np.float32)
    f0 = 840.0                                    # tieu cu uoc luong (px) tu lan calibration cam tay truoc
    K0 = np.array([[f0, 0, w / 2], [0, f0, h / 2], [0, 0, 1]])
    flags = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_FIX_ASPECT_RATIO |
             cv2.CALIB_ZERO_TANGENT_DIST | cv2.CALIB_FIX_K3)
    # lap: calibrate -> bo diem chieu lai lech > max(3 x trung vi, 1/8 khoang cach marker) -> calibrate lai
    keep = np.ones(len(P), bool)
    for it in range(4):
        rms, K, dist, rv, tv = cv2.calibrateCamera([obj[keep]], [P[keep].astype(np.float32).reshape(-1, 1, 2)],
                                                   (w, h), K0.copy(), np.zeros(5), flags=flags)
        pr, _ = cv2.projectPoints(obj, rv[0], tv[0], K, dist)
        err = np.linalg.norm(pr.reshape(-1, 2) - P, axis=1)
        new = err < max(3 * np.median(err[keep]), np.median(nn.min(1)) / 8)
        if (new == keep).all():
            break
        keep = new
    print('loai %d diem ngoai lai (marker nhan nham / bi vanh gel che)' % int((~keep).sum()))
    P, ij, obj = P[keep], ij[keep], obj[keep]
    rvec, tvec = rv[0], tv[0]
    # so sanh: chi dung homography (khong sua meo) -> phan meo ong kinh la bao nhieu
    Hm, _ = cv2.findHomography(ij * PITCH_MM, P)
    hp = cv2.perspectiveTransform((ij * PITCH_MM).reshape(-1, 1, 2), Hm).reshape(-1, 2)
    rms_h = float(np.sqrt(np.mean(np.sum((hp - P) ** 2, 1))))
    print('sai so chieu lai: chi phoi canh %.2f px | phoi canh + meo ong kinh %.2f px' % (rms_h, rms))
    print('K: f = %.1f px, tam (%.0f, %.0f); meo k1 = %.4f, k2 = %.4f; gel cach camera %.1f mm'
          % (K[0, 0], K[0, 2], K[1, 2], dist.ravel()[0], dist.ravel()[1], float(np.linalg.norm(tvec))))

    ppmm, margin = args.px_per_mm, args.margin_mm
    if args.view == 'full':
        origin, wh = full_view_rect(K, dist, rvec, tvec, w, h, ppmm)
    else:
        n = int(round(((GRID - 1) * PITCH_MM + 2 * margin) * ppmm))
        origin, wh = [-margin, -margin], [n, n]
    W, H = wh
    print('anh nan: %dx%d px, phu mat gel tu (%.1f, %.1f) toi (%.1f, %.1f) mm (luoi marker 0..36 mm)'
          % (W, H, origin[0], origin[1], origin[0] + W / ppmm, origin[1] + H / ppmm))
    calib = dict(image_size=[w, h], K=K.tolist(), dist=dist.ravel().tolist(),
                 rvec=rvec.ravel().tolist(), tvec=tvec.ravel().tolist(),
                 grid=GRID, pitch_mm=PITCH_MM, px_per_mm=ppmm, rect_origin_mm=origin, rect_size=[W, H], view=args.view,
                 rms_px=float(rms), rms_homography_only_px=rms_h, n_markers=int(len(P)), dot_ratio=dot_ratio,
                 note='luoi marker cua gel luc nghi lam mat phang chuan; 1 goc nhin; '
                      'co dinh tam anh, fx=fy, khong meo tiep tuyen, k3=0')

    # kiem tra tren anh da nan
    mx, my = build_maps(calib)
    rect = cv2.remap(img, mx, my, cv2.INTER_LINEAR)
    rg = cv2.cvtColor(rect, cv2.COLOR_BGR2GRAY)
    dot_rect = dot_ratio * PITCH_MM * ppmm                # duong kinh cham tren anh da nan (px)
    p2, _ = detect(rg, dot_px=dot_rect, thr=args.thr)
    r2 = assign_grid(p2)
    if r2 is not None:
        e = grid_error(r2[0], r2[1], ppmm, origin)
        calib['check_rect'] = dict(n=int(len(e)), mean_mm=float(e.mean()), p95_mm=float(np.percentile(e, 95)),
                                   max_mm=float(e.max()), mean_px=float(e.mean() * ppmm))
        print('anh da nan: %d marker, lech so voi luoi deu trung binh %.3f mm (%.2f px), 95%% duoi %.3f mm, lon nhat %.3f mm'
              % (len(e), e.mean(), e.mean() * ppmm, np.percentile(e, 95), e.max()))
        # cung phep do tren anh goc chi nan phoi canh (cach cu) de so sanh
        Hc = cv2.findHomography(P, (ij * PITCH_MM - np.asarray(origin)) * ppmm - 0.5)[0]
        old = cv2.warpPerspective(img, Hc, (W, H))
        p3, _ = detect(cv2.cvtColor(old, cv2.COLOR_BGR2GRAY), dot_px=dot_rect, thr=args.thr)
        r3 = assign_grid(p3)
        if r3 is not None:
            e3 = grid_error(r3[0], r3[1], ppmm, origin)
            calib['check_perspective_only'] = dict(n=int(len(e3)), mean_mm=float(e3.mean()),
                                                   p95_mm=float(np.percentile(e3, 95)), max_mm=float(e3.max()))
            print('chi nan phoi canh:  %d marker, lech trung binh %.3f mm, 95%% duoi %.3f mm, lon nhat %.3f mm'
                  % (len(e3), e3.mean(), np.percentile(e3, 95), e3.max()))
        # anh minh hoa: luoi ly tuong (xanh) chong len hai anh
        def overlay(im):
            o = im.copy()
            for k in range(GRID):
                cx = int(round((k * PITCH_MM - origin[0]) * ppmm))
                cy = int(round((k * PITCH_MM - origin[1]) * ppmm))
                cv2.line(o, (cx, 0), (cx, H - 1), (0, 200, 0), 1)
                cv2.line(o, (0, cy), (W - 1, cy), (0, 200, 0), 1)
            return o
        os.makedirs(kq, exist_ok=True)
        cv2.imwrite(os.path.join(kq, 'calib_kiem_tra%s.jpg' % suffix), np.hstack([overlay(old), overlay(rect)]))
        print('da luu ket_qua/calib_kiem_tra%s.jpg (trai: chi nan phoi canh, phai: sua meo + nan phoi canh)' % suffix)
    os.makedirs(kq, exist_ok=True)
    cv2.imwrite(os.path.join(kq, 'calib_anh_goc%s.jpg' % suffix), img)
    if args.thr != DOT_THR:
        calib['dot_thr'] = args.thr
    json.dump(calib, open(args.out, 'w', encoding='utf-8'), indent=2)
    print('da luu', args.out)


if __name__ == '__main__':
    main()
