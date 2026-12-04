import argparse
import queue
import sys
import threading
import time

import cv2
import numpy as np

from collections import deque

import os as _os, sys as _sys
_TACTILE = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))   # thu muc tactile/
for _d in ('camera', 'calib_gel_grid', 'chay_mode_c'):                     # module dung chung o cac thu muc con
    _sys.path.insert(0, _os.path.join(_TACTILE, _d))
from jetson_stream import open_source
from calib_gel_grid import load_rectifier, DarkDotDetector, rect_wh, grid_roi, make_detector

# Các phép tính tịnh tiến, xoay và tích luỹ chỉ dùng vùng tiếp xúc: CONTACT_FRAC số marker dịch chuyển nhiều nhất
# trong cửa sổ đang xét. Gel dán chặt vào cửa sổ acrylic chỉ biến dạng ở dưới vật; lấy trung bình cả lưới thì
# tín hiệu trượt bị loãng theo tỷ lệ diện tích tiếp xúc.
CONTACT_FRAC = 0.25
# Tịnh tiến trung bình của vùng tiếp xúc trong cửa sổ k frame đạt TRANS_NORM_PX x sqrt(k) pixel (cùng hướng)
# coi là chắc chắn trượt; sqrt(k) theo lập luận nhiễu tích luỹ kiểu bước ngẫu nhiên.
TRANS_NORM_PX = 1.0
# Ngưỡng góc xoay: thay đổi ROT_NORM_DEG độ trong cửa sổ dài nhất (k = max(scales)) coi là chắc chắn trượt xoay.
# Cửa sổ ngắn hơn dùng ngưỡng nhỏ hơn theo sqrt(k / k_max), cùng lập luận nhiễu tích luỹ như phần tịnh tiến.
ROT_NORM_DEG = 0.6
# Dịch chuyển tích luỹ của vùng tiếp xúc so với mốc (frame chốt lúc kẹp xong, hoặc lần đặt lại gần nhất): đạt
# CUM_RATIO x khoảng cách marker (cùng hướng) coi là chắc chắn đã trượt. Bắt được kiểu trượt từng chút một.
CUM_RATIO = 0.05
# Góc xoay tích luỹ của vùng tiếp xúc so với cùng mốc (Procrustes trên các marker dời nhiều nhất kể từ mốc): đạt
# CUM_ROT_DEG độ coi là chắc chắn đã trượt xoay. Bắt kiểu xoay chậm: phần xoay theo cửa sổ (ROT_NORM_DEG trong
# ~0,7 s) bỏ sót khi tốc độ xoay dưới ~0,8 độ/s, còn tích luỹ tịnh tiến gần bằng 0 vì véc-tơ quanh tâm xoay triệt tiêu.
CUM_ROT_DEG = 1.5
# Bộ chặn ấn: lực pháp tuyến thay đổi làm vùng tiếp xúc giãn ra hoặc co lại, kéo theo marker dịch chuyển vài pixel
# dù vật không trượt. Hệ số giãn nở của phép biến đổi affine (bình phương tối thiểu trên mọi marker) giữa hai
# frame trong cửa sổ bất kỳ vượt PRESS_DIV thì không tính điểm trượt; hết giãn nở PRESS_QUIET_S giây thì đặt lại
# mốc tích luỹ về trạng thái mới của gel.
PRESS_DIV = 0.004
PRESS_QUIET_S = 0.6
SETTLE_S = 0.5            # chờ gel ổn định sau khi kẹp xong / sau khi siết rồi mới chốt
REACT_TIMEOUT_S = 2.0     # báo trượt mà firmware không siết trong khoảng này -> vẫn chốt lại mốc tích luỹ
# Phát hiện mất vật (V2.1): trong lúc giữ vật, nếu trường marker trở về gần mốc nghỉ (lấy lúc gõ lệnh kẹp C, gripper
# còn mở) ở MỌI ngón liên tục LOST_HOLD_S -> vật đã rời ngón -> gửi O (firmware báo STATE,IDLE và mở hết, như fail safe).
LOST_RATIO = 0.35         # dịch chuyển (phân vị 90) so với mốc nghỉ < 35 % mức lúc chốt tham chiếu ...
LOST_MAX_PX = 0.6         # ... và < 0,6 pixel
LOST_HOLD_S = 0.3         # ... liên tục ít nhất bấy nhiêu giây ở mọi ngón

# Mất ảnh gel (gel bị che, tắt/thiếu sáng): ít marker còn bám thì kết quả không tin được
MIN_ALIVE_RATIO = 0.5     # marker còn bám < 50 % số marker lúc chốt tham chiếu -> không xét trượt (TRACKING_LOST)
FIT_MIN_RATIO = 0.3       # Lucas-Kanade bám được < 30 % marker (ảnh gel tối / bị che): không tin điểm nào, tìm lại mọi
                          # marker quanh vị trí ở frame tốt gần nhất (khi ảnh có lại thì ghép lại đúng ID)
ANCHOR_RATIO = 0.8        # frame có >= 80 % marker còn bám (và độ sáng không đổi đột ngột) là frame tốt
LIGHT_JUMP = 0.08         # độ sáng trung bình ảnh gel lệch > 8 % so với trung bình trượt -> ánh sáng đang đổi đột ngột
LIGHT_ALPHA = 0.2         # hệ số trung bình trượt của độ sáng (cập nhật mỗi frame)


class MarkerTracker:
    """
    Theo dõi marker có ID cố định.
    - Lucas-Kanade frame-to-frame, kiểm tra forward-backward để loại điểm theo dõi sai.
    - Mỗi frame phát hiện lại blob và ghép với vị trí dự đoán của từng ID (nearest neighbour, mỗi blob một ID):
      vị trí lấy theo tâm blob nên không trôi tích luỹ, và marker bị mất được tìm lại.
    - Marker bị mất được dự đoán vị trí bằng similarity transform ước lượng từ các marker còn lại.
    """

    def __init__(self, detector, lk_params, fb_thresh=1.0, match_ratio=0.4, max_step_ratio=0.45):
        self.detector = detector
        self.max_step_ratio = max_step_ratio  # buoc LK toi da trong 1 frame = max_step_ratio * khoang cach marker
        self.lk_params = lk_params
        self.fb_thresh = fb_thresh          # sai số forward-backward tối đa (pixel)
        self.match_ratio = match_ratio      # bán kính ghép = match_ratio * khoảng cách marker
        self.pts = None                     # (N, 2) vị trí hiện tại theo ID
        self.alive = None                   # (N,) bool
        self.ref = None                     # (N, 2) vị trí lúc phát hiện (dùng để dự đoán marker bị mất)
        self.prev_gray = None
        self.spacing = 25.0                 # khoảng cách trung vị giữa hai marker kề nhau (pixel)
        self.match_radius = 10.0

    def _detect(self, gray):
        img = gray if getattr(self.detector, 'raw', False) else preprocess_for_detection(gray)
        kps = self.detector.detect(img)
        return np.array([kp.pt for kp in kps], dtype=np.float32).reshape(-1, 2)

    def init(self, gray):
        """Phát hiện marker, gán ID 0..N-1. Trả về số marker."""
        blobs = self._detect(gray)
        self.prev_gray = gray.copy()
        if len(blobs) == 0:
            self.pts = None
            self.alive = None
            return 0
        self.pts = blobs.copy()
        self.ref = blobs.copy()
        self.anchor = blobs.copy()          # vị trí marker ở frame tốt gần nhất
        self.alive = np.ones(len(blobs), dtype=bool)
        if len(blobs) >= 2:
            d = np.linalg.norm(blobs[:, None, :] - blobs[None, :, :], axis=2)
            np.fill_diagonal(d, np.inf)
            self.spacing = float(np.median(d.min(axis=1)))
            self.match_radius = self.match_ratio * self.spacing
        return len(blobs)

    def update(self, gray, light_change=False):
        n = len(self.pts)
        lk_pos = self.pts.copy()
        lk_ok = np.zeros(n, dtype=bool)

        # 1. Lucas-Kanade + forward-backward check cho các marker đang sống
        idx = np.flatnonzero(self.alive)
        if len(idx):
            p0 = self.pts[idx].reshape(-1, 1, 2)
            p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, p0, None, **self.lk_params)
            p0b, st_b, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev_gray, p1, None, **self.lk_params)
            fb = np.linalg.norm((p0b - p0).reshape(-1, 2), axis=1)
            # Luoi marker tuan hoan: LK co the nhay sang marker ke ben ma van qua kiem tra forward-backward.
            # Mot frame khong the dich qua nua khoang cach marker -> buoc nhay lon hon bi loai.
            step = np.linalg.norm((p1 - p0).reshape(-1, 2), axis=1)
            ok = (st.ravel() == 1) & (st_b.ravel() == 1) & (fb < self.fb_thresh) & (step < self.max_step_ratio * self.spacing)
            lk_pos[idx] = p1.reshape(-1, 2)
            lk_ok[idx] = ok

        # 2. Dự đoán vị trí cho marker không theo dõi được. Ảnh gel tối / bị che / đổi sáng đột ngột: vài điểm LK còn
        #    lại thường bám nhầm nhiễu -> bỏ hết, dự đoán mọi marker ở vị trí frame tốt gần nhất (anchor).
        if light_change or lk_ok.sum() < max(3, FIT_MIN_RATIO * n):
            lk_ok[:] = False
            pred = self.anchor.copy()
        else:
            pred = np.where(lk_ok[:, None], lk_pos, self.pts)
        has_pred = np.ones(n, dtype=bool)
        if lk_ok.sum() >= max(3, FIT_MIN_RATIO * n) and (~lk_ok).any():
            M, _ = cv2.estimateAffinePartial2D(self.ref[lk_ok], lk_pos[lk_ok],
                                               method=cv2.RANSAC, ransacReprojThreshold=2.5)
            if M is not None:
                lost = ~lk_ok
                pred[lost] = self.ref[lost] @ M[:, :2].T + M[:, 2]

        # 3. Ghép với blob phát hiện ở frame hiện tại (greedy theo khoảng cách, mỗi blob một ID)
        new_pos = np.where(lk_ok[:, None], lk_pos, np.nan)
        matched = np.zeros(n, dtype=bool)
        blobs = self._detect(gray)
        ids = np.flatnonzero(has_pred)
        if len(blobs) and len(ids):
            d = np.linalg.norm(pred[ids][:, None, :] - blobs[None, :, :], axis=2)
            used_i, used_b = set(), set()
            for flat in np.argsort(d, axis=None):
                i, b = divmod(int(flat), len(blobs))
                if d[i, b] > self.match_radius:
                    break
                if i in used_i or b in used_b:
                    continue
                used_i.add(i)
                used_b.add(b)
                new_pos[ids[i]] = blobs[b]
                matched[ids[i]] = True

        alive = lk_ok | matched
        # Hai ID cung bam vao mot marker (doi ID): giu ID co vi tri du doan gan hon, ID kia coi nhu mat
        # (se duoc tim lai bang du doan o cac frame sau).
        ia = np.flatnonzero(alive)
        if len(ia) >= 2:
            P = new_pos[ia]
            dd = np.linalg.norm(P[:, None] - P[None], axis=2)
            np.fill_diagonal(dd, np.inf)
            close = np.argwhere(np.triu(dd < 0.5 * self.spacing))
            for a, b in close:
                ida, idb = ia[a], ia[b]
                if alive[ida] and alive[idb]:
                    ea = np.linalg.norm(new_pos[ida] - self.pts[ida])
                    eb = np.linalg.norm(new_pos[idb] - self.pts[idb])
                    alive[idb if eb >= ea else ida] = False
        self.alive = alive
        self.pts = np.where(self.alive[:, None], new_pos, self.pts).astype(np.float32)
        if not light_change and alive.sum() >= ANCHOR_RATIO * n:
            self.anchor = np.where(alive[:, None], self.pts, self.anchor)
        self.prev_gray = gray.copy()
        return self.pts, self.alive


class HybridSlipDetector:
    def __init__(self, scales=(1, 5, 12), score_on=0.6, score_off=0.3, min_points=5):
        """
        Bản Hybrid kết hợp Multi-scale Temporal (tịnh tiến + xoay) + MRVL.
        Làm việc trên marker có ID cố định (MarkerTracker); marker mất chỉ bị bỏ khỏi phép tính, không xoá lịch sử.
        """
        self.scales = scales
        self.k_max = max(scales)
        self.min_points = min_points
        # Mỗi phần tử: (D_t [N, 2], NaN với marker không hợp lệ; theta_t [rad] hoặc NaN)
        self.hist = deque(maxlen=self.k_max + 1)

        # Ngưỡng kích hoạt Hysteresis
        self.score_on = score_on
        self.score_off = score_off

        # Bộ lọc mượt EMA (Tăng nhanh, giảm chậm)
        self.alpha_up = 0.6
        self.alpha_down = 0.15
        self.smoothed_score = 0.0

        # Trạng thái
        self.is_slip = False
        self.reference_set = False
        self.n_ref = 0                     # số marker còn bám lúc chốt tham chiếu
        self.p_ref = None          # vị trí marker trong frame chốt lúc kẹp xong (cố định trong suốt lần giữ vật)
        self.base_D = None         # mốc của thành phần tích luỹ (= 0 lúc chốt; đặt lại sau mỗi lần siết / báo trượt)
        self.cum_norm = 2.0        # pixel, = CUM_RATIO x khoảng cách marker

    def reset(self):
        self.reference_set = False
        self.n_ref = 0
        self.p_ref = None
        self.base_D = None
        self.hist.clear()
        self.smoothed_score = 0.0
        self.is_slip = False

    def set_reference(self, points, alive):
        """Chốt frame tham chiếu khi gripper đã kẹp xong. Marker đang mất lúc chốt không được dùng."""
        self.p_ref = np.where(alive[:, None], points, np.nan).astype(np.float64)
        self.base_D = np.zeros_like(self.p_ref)
        ok = self.p_ref[~np.isnan(self.p_ref[:, 0])]
        if len(ok) >= 2:
            d = np.linalg.norm(ok[:, None, :] - ok[None, :, :], axis=2)
            np.fill_diagonal(d, np.inf)
            self.cum_norm = CUM_RATIO * float(np.median(d.min(axis=1)))
        self.reference_set = True
        self.n_ref = int(alive.sum())
        self.hist.clear()
        self.smoothed_score = 0.0
        self.is_slip = False
        print(f"[HYBRID] Chốt tham chiếu: {int(alive.sum())} marker, ngưỡng tích luỹ {self.cum_norm:.1f} px")

    def rebaseline(self, points, alive):
        """Đặt lại mốc tích luỹ về vị trí hiện tại (sau khi firmware siết, hoặc đã báo trượt mà không siết).
        Frame tham chiếu lúc kẹp vẫn giữ nguyên; lịch sử đa thang thời gian bị xoá vì có biến dạng do siết."""
        if not self.reference_set:
            return
        valid = alive & ~np.isnan(self.p_ref[:, 0])
        self.base_D = np.where(valid[:, None], points - self.p_ref, np.nan)
        self.hist.clear()
        self.smoothed_score = 0.0
        self.is_slip = False

    @staticmethod
    def _compute_mrvl(vectors):
        """Tính độ đồng hướng (Mean Resultant Vector Length) từ 0.0 đến 1.0"""
        mags = np.linalg.norm(vectors, axis=1)
        total_mag = np.sum(mags)
        if total_mag < 1e-6:
            return 0.0

        weights = mags / total_mag
        angles = np.arctan2(vectors[:, 1], vectors[:, 0])
        cs = np.sum(weights * np.cos(angles))
        sn = np.sum(weights * np.sin(angles))
        return float(np.sqrt(cs**2 + sn**2))

    @staticmethod
    def _contact(vectors):
        """Chỉ số các véc-tơ thuộc vùng tiếp xúc: CONTACT_FRAC véc-tơ dài nhất (ít nhất 5)."""
        n = max(5, int(round(CONTACT_FRAC * len(vectors))))
        return np.argsort(np.linalg.norm(vectors, axis=1))[-n:]

    @staticmethod
    def _divergence(P_old, P_now):
        """Hệ số giãn nở của phép biến đổi affine P_old -> P_now (bình phương tối thiểu): (a11 + a22) / 2 - 1."""
        X = np.c_[P_old, np.ones(len(P_old))]
        M, *_ = np.linalg.lstsq(X, P_now, rcond=None)
        return float((M[0, 0] + M[1, 1]) / 2.0 - 1.0)

    def _rotation(self, points, valid):
        """Góc xoay (rad) và hệ số tỷ lệ của similarity transform tham chiếu -> hiện tại (RANSAC)."""
        if valid.sum() < 4:
            return np.nan, 1.0
        M, _ = cv2.estimateAffinePartial2D(self.p_ref[valid].astype(np.float32),
                                           points[valid].astype(np.float32),
                                           method=cv2.RANSAC, ransacReprojThreshold=2.5)
        if M is None:
            return np.nan, 1.0
        return float(np.arctan2(M[1, 0], M[0, 0])), float(np.hypot(M[0, 0], M[1, 0]))

    @staticmethod
    def _incremental_rotation(P_old, P_now):
        """Góc xoay (rad) giữa hai tập điểm cùng ID, nghiệm bình phương tối thiểu (Procrustes 2D) trên mọi điểm.
        Không dùng RANSAC: khi gel bị xoắn không đều, RANSAC chọn tập inlier khác nhau mỗi frame làm góc nhảy
        khoảng 1 độ dù không có chuyển động (thử trên cảm biến thật, lần 2)."""
        a = P_old - P_old.mean(axis=0)
        b = P_now - P_now.mean(axis=0)
        cross = float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]))
        dot = float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1]))
        return float(np.arctan2(cross, dot))

    def _smooth(self, raw_score):
        alpha = self.alpha_up if raw_score >= self.smoothed_score else self.alpha_down
        self.smoothed_score = alpha * raw_score + (1.0 - alpha) * self.smoothed_score
        if self.is_slip:
            if self.smoothed_score < self.score_off:
                self.is_slip = False
        else:
            if self.smoothed_score > self.score_on:
                self.is_slip = True

    def update(self, points, alive, scoring=True):
        """Cập nhật mỗi frame ảnh. points: (N, 2) theo ID, alive: (N,) bool.
        scoring=False: chỉ cập nhật lịch sử và kiểm tra giãn nở (đang chờ gel ổn định sau khi ấn)."""
        if not self.reference_set or self.p_ref is None:
            return {"is_slip": False, "score": 0.0, "status": "WAIT_FOR_CLAMP", "translation_px": 0.0,
                    "rotation_deg": 0.0, "rotation_total_deg": 0.0, "drift_px": 0.0, "scale_press": 1.0}

        valid = alive & ~np.isnan(self.p_ref[:, 0])
        D_t = np.where(valid[:, None], points - self.p_ref, np.nan)

        # 1. Góc xoay tổng so với tham chiếu (chỉ để hiển thị); phần dùng để quyết định là góc xoay giữa hai frame
        #    trong từng cửa sổ thời gian (bình phương tối thiểu, mục 2)
        theta, scale = self._rotation(points, valid)
        P_t = np.where(valid[:, None], points, np.nan).astype(np.float64)
        self.hist.append((D_t, P_t))

        # 2. ĐA THANG THỜI GIAN trên vùng tiếp xúc: tịnh tiến (+ MRVL) và xoay; giãn nở trên mọi marker (bộ chặn ấn)
        best_scale_score, best_t_mag = 0.0, 0.0
        best_rot_term, best_rot_deg = 0.0, 0.0
        max_div = 0.0
        for k in self.scales:
            if len(self.hist) <= k:
                continue
            D_old, P_old = self.hist[-1 - k]

            both = ~np.isnan(D_t[:, 0]) & ~np.isnan(D_old[:, 0])
            if both.sum() >= self.min_points:
                max_div = max(max_div, abs(self._divergence(P_old[both], P_t[both])))
                dD = D_t[both] - D_old[both]
                c = self._contact(dD)
                t_mag = float(np.linalg.norm(np.mean(dD[c], axis=0)))
                R = self._compute_mrvl(dD[c])
                scale_score = min(t_mag / (TRANS_NORM_PX * np.sqrt(k)), 1.0) * R
                if scale_score > best_scale_score:
                    best_scale_score, best_t_mag = scale_score, t_mag

                d_theta = abs(np.degrees(self._incremental_rotation(P_old[both][c], P_t[both][c])))
                rot_term = min(d_theta / (ROT_NORM_DEG * np.sqrt(k / self.k_max)), 1.0)
                if rot_term > best_rot_term:
                    best_rot_term, best_rot_deg = rot_term, d_theta

        if max_div > PRESS_DIV or not scoring:
            # đang ấn (lực pháp tuyến thay đổi) hoặc đang chờ gel ổn định sau khi ấn: không tính điểm
            return {"is_slip": False, "score": 0.0, "status": "PRESSING", "pressing": max_div > PRESS_DIV,
                    "translation_px": best_t_mag, "rotation_deg": best_rot_deg, "drift_px": 0.0,
                    "rotation_total_deg": 0.0 if np.isnan(theta) else float(np.degrees(theta)),
                    "scale_press": scale, "divergence": max_div}

        # 3. TÍCH LUỸ của vùng tiếp xúc so với mốc (frame chốt lúc kẹp, hoặc lần đặt lại gần nhất)
        cum_term, drift = 0.0, 0.0
        cum_rot_term, cum_rot_deg = 0.0, 0.0
        D_cum = D_t - self.base_D
        okc = ~np.isnan(D_cum[:, 0])
        if okc.sum() >= self.min_points:
            v = D_cum[okc]
            c = self._contact(v)
            drift = float(np.linalg.norm(np.mean(v[c], axis=0)))
            cum_term = min(drift / self.cum_norm, 1.0) * self._compute_mrvl(v[c])
            # xoay tích luỹ: vị trí lúc đặt mốc = p_ref + base_D
            P_base = (self.p_ref + self.base_D)[okc]
            cum_rot_deg = abs(np.degrees(self._incremental_rotation(P_base[c], P_t[okc][c])))
            cum_rot_term = min(cum_rot_deg / CUM_ROT_DEG, 1.0)

        # 4. FUSION + EMA + Hysteresis (luôn cập nhật, kể cả lúc chưa đủ lịch sử)
        raw_score = max(best_scale_score, best_rot_term, cum_term, cum_rot_term)
        self._smooth(raw_score)

        return {
            "is_slip": self.is_slip,
            "score": float(self.smoothed_score),
            "translation_px": best_t_mag,
            "rotation_deg": best_rot_deg,
            "drift_px": drift,
            "rotation_cum_deg": cum_rot_deg,
            "rotation_total_deg": 0.0 if np.isnan(theta) else float(np.degrees(theta)),
            "scale_press": scale,
            "pressing": False,
            "divergence": max_div,
            "status": "SLIPPING" if self.is_slip else "STABLE"
        }


class SlipSession:
    """
    Phối hợp chương trình xử lý ảnh với firmware gripper_grip (dòng Serial) và giữ toàn bộ logic thời gian:
      STATE,HOLD          -> chờ SETTLE_S cho gel ổn định rồi CHỐT frame tham chiếu (cố định trong cả lần giữ vật)
      STATE,IDLE/NOT_HOMED-> bỏ tham chiếu
      SQZ,START ... END   -> không cập nhật trong lúc siết; sau END chờ SETTLE_S rồi đặt lại mốc tích luỹ
      báo trượt (cạnh lên)-> gửi "T"; nếu REACT_TIMEOUT_S mà firmware không siết thì vẫn đặt lại mốc
      gel giãn nở (ấn)    -> không tính điểm; hết giãn nở PRESS_QUIET_S thì đặt lại mốc tích luỹ
    Không có Serial: chốt bằng phím 's', và sau mỗi lần báo trượt mốc tích luỹ tự đặt lại sau REACT_TIMEOUT_S.
    """

    def __init__(self, detector, min_points=5, send=None):
        self.det = detector
        self.min_points = min_points
        self.send = send                   # hàm gửi một dòng lệnh xuống firmware (None = không có Serial)
        self.t_ref = None                  # thời điểm sẽ chốt tham chiếu
        self.t_rebase = None               # thời điểm sẽ đặt lại mốc tích luỹ
        self.squeezing = False
        self.settling = False              # đang chờ gel ổn định sau khi siết: không cập nhật
        self.t_press = None                # đang ấn / chờ gel ổn định sau khi ấn: đặt lại mốc lúc này
        self.prev_slip = False
        self.slip_events = 0
        self.rest = None                   # trường marker lúc chưa chạm vật (mốc nghỉ) và mức biến dạng lúc kẹp
        self.want_rest = False
        self.load_px = None
        self.lost = False
        self.lost_px = None
        self.was_lost = False              # vừa mất ảnh gel (TRACKING_LOST): khi có lại thì chờ ổn định, đặt lại mốc

    def reset(self):
        self.det.reset()
        self.t_ref = self.t_rebase = self.t_press = None
        self.squeezing = self.settling = self.prev_slip = False
        self.load_px = None
        self.lost = False
        self.was_lost = False

    def mark_rest(self):
        """Người vận hành vừa gõ lệnh kẹp (gripper còn mở): lấy frame kế tiếp làm mốc nghỉ."""
        self.want_rest = True

    def _from_rest(self, pts, alive):
        """Phân vị 90 độ dời marker so với mốc nghỉ (pixel), None nếu chưa có mốc nghỉ."""
        if self.rest is None:
            return None
        rp, ra = self.rest
        ok = alive & ra
        if ok.sum() < self.min_points:
            return None
        return float(np.percentile(np.linalg.norm(pts[ok] - rp[ok], axis=1), 90))

    def manual_reference(self, pts, alive):
        self.reset()
        self.det.set_reference(pts, alive)

    def on_line(self, line, now):
        line = line.strip()
        if line == "STATE,HOLD":
            self.reset()
            self.t_ref = now + SETTLE_S
        elif line.startswith("STATE,"):
            self.reset()
        elif line.startswith("SQZ,START"):
            self.squeezing = True
            self.t_rebase = self.t_press = None
        elif line.startswith("SQZ,END"):
            self.squeezing = False
            self.settling = True
            self.t_rebase = now + SETTLE_S

    def step(self, now, pts, alive, light_change=False):
        """Gọi mỗi frame. Trả về dict kết quả (status có thêm SETTLING / SQUEEZING / PRESSING / TRACKING_LOST).
        light_change: độ sáng ảnh gel đổi đột ngột (tắt/bật đèn, bị che) -> vị trí marker frame này không tin được,
        xử lý như mất ảnh gel."""
        if light_change:
            alive = np.zeros_like(alive)
        n_ok = int(alive.sum())
        idle = {"is_slip": False, "score": 0.0, "translation_px": 0.0, "rotation_deg": 0.0,
                "drift_px": 0.0, "rotation_total_deg": 0.0, "scale_press": 1.0}

        if self.want_rest and n_ok >= self.min_points:
            self.rest = (pts.copy(), alive.copy())
            self.want_rest = False
        if self.t_ref is not None and now >= self.t_ref and n_ok >= self.min_points:
            self.det.set_reference(pts, alive)
            self.t_ref = None
            self.load_px = self._from_rest(pts, alive)
        if self.t_rebase is not None and now >= self.t_rebase and not self.squeezing and n_ok >= self.min_points:
            self.det.rebaseline(pts, alive)
            self.t_rebase = None
            self.settling = False
            self.prev_slip = False

        # cờ mất vật cho vòng chính (cần MỌI ngón cùng báo liên tục); một ngón báo thì vẫn xét trượt bình thường
        self.lost = False
        self.lost_px = None
        if self.load_px and self.det.reference_set and not self.squeezing and n_ok >= self.min_points:
            d = self._from_rest(pts, alive)
            self.lost_px = d
            self.lost = d is not None and d < LOST_RATIO * self.load_px and d < LOST_MAX_PX
        if self.t_ref is not None:
            return dict(idle, status="SETTLING")
        if not self.det.reference_set:
            return dict(idle, status="WAIT_FOR_CLAMP")
        if self.squeezing:
            return dict(idle, status="SQUEEZING")
        if self.settling:
            return dict(idle, status="SETTLING")
        if n_ok < max(self.min_points, MIN_ALIVE_RATIO * self.det.n_ref):
            self.was_lost = True
            self.t_press = self.t_rebase = None
            return dict(idle, status="TRACKING_LOST")
        if self.was_lost:
            # ảnh gel có lại: chờ SETTLE_S cho marker được ghép lại hết rồi đặt lại mốc tích luỹ
            self.was_lost = False
            self.settling = True
            self.t_rebase = now + SETTLE_S
            return dict(idle, status="SETTLING")

        if self.t_press is not None:
            # chờ gel ổn định sau khi ấn: vẫn kiểm tra giãn nở, hết PRESS_QUIET_S thì đặt lại mốc tích luỹ
            info = self.det.update(pts, alive, scoring=False)
            if info["pressing"]:
                self.t_press = now + PRESS_QUIET_S
            elif now >= self.t_press:
                self.det.rebaseline(pts, alive)
                self.t_press = None
                self.prev_slip = False
            return dict(idle, status="PRESSING")

        info = self.det.update(pts, alive)
        if info.get("pressing"):
            self.t_press = now + PRESS_QUIET_S
            self.t_rebase = None
            self.prev_slip = False
            return dict(idle, status="PRESSING")
        if info["is_slip"] and not self.prev_slip:            # cạnh lên: báo firmware một lần
            self.slip_events += 1
            if self.send is not None:
                self.send("T")
            self.t_rebase = now + REACT_TIMEOUT_S
        self.prev_slip = info["is_slip"]
        return info


def get_blob_detector():
    # Khởi tạo bộ tham số cho BlobDetector
    params = cv2.SimpleBlobDetector_Params()

    # Quét ngưỡng để bắt marker
    params.minThreshold = 50
    params.maxThreshold = 255
    params.thresholdStep = 10

    # Lọc theo màu sắc (chấm trắng)
    params.filterByColor = True
    params.blobColor = 255

    # Lọc theo diện tích (loại bỏ nhiễu nhỏ)
    params.filterByArea = True
    params.minArea = 20
    params.maxArea = 500

    # Lọc theo độ tròn (tăng độ tròn để loại bóng lóa)
    params.filterByCircularity = True
    params.minCircularity = 0.65

    # Lọc theo tỷ lệ quán tính
    params.filterByInertia = True
    params.minInertiaRatio = 0.4

    params.filterByConvexity = False

    return cv2.SimpleBlobDetector_create(params)


def preprocess_for_detection(gray):
    """
    Tiền xử lý ảnh grayscale: tăng tương phản để marker rõ hơn.
    """
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    enhanced = clahe.apply(gray)
    # Không dùng blur mạnh ở đây vì làm mờ marker nhỏ
    return enhanced


def order_points(pts):
    """
    Sắp xếp 4 điểm theo thứ tự: Trên-Trái, Trên-Phải, Dưới-Phải, Dưới-Trái.
    """
    rect = np.zeros((4, 2), dtype=np.float32)
    s = pts.sum(axis=1)
    rect[0] = pts[np.argmin(s)]
    rect[2] = pts[np.argmax(s)]
    d = np.diff(pts, axis=1)
    rect[1] = pts[np.argmin(d)]
    rect[3] = pts[np.argmax(d)]
    return rect


def auto_detect_gel_pad(gray, detector, padding=20):
    """
    Tự động phát hiện vùng gel pad dựa trên vị trí các marker.
    Tìm minAreaRect bao quanh tất cả marker sau đó mở rộng thêm padding.
    """
    processed_gray = preprocess_for_detection(gray)
    keypoints = detector.detect(processed_gray)

    if len(keypoints) < 4:
        return None

    # Lấy tọa độ tất cả marker
    pts = np.array([kp.pt for kp in keypoints], dtype=np.float32)

    # Loại bỏ điểm rác (outliers) bên ngoài vùng gel pad bằng phân tích khoảng cách
    median_pt = np.median(pts, axis=0)
    dists = np.linalg.norm(pts - median_pt, axis=1)

    q1 = np.percentile(dists, 25)
    q3 = np.percentile(dists, 75)
    iqr = q3 - q1
    threshold = q3 + 1.5 * iqr

    valid_pts = pts[dists <= threshold]
    if len(valid_pts) < 4:
        valid_pts = pts

    # Tìm hình chữ nhật xoay nhỏ nhất bao quanh các marker hợp lệ
    rect = cv2.minAreaRect(valid_pts)

    # Mở rộng thêm padding bằng cách tăng chiều rộng và chiều cao của rect
    padded_rect = (rect[0], (rect[1][0] + padding * 2, rect[1][1] + padding * 2), rect[2])
    box = cv2.boxPoints(padded_rect)  # 4 góc của hình chữ nhật xoay

    src_points = order_points(box)
    return src_points


def screen_size(default=(1366, 768)):
    """Kich thuoc man hinh X (xrandr); khong lay duoc thi tra ve default."""
    import re, subprocess
    try:
        out = subprocess.run(["xrandr", "--current"], capture_output=True, text=True, timeout=2).stdout
        m = re.search(r"current (\d+) x (\d+)", out)
        if m:
            return int(m.group(1)), int(m.group(2))
    except (OSError, subprocess.SubprocessError):
        pass
    return default


def pad_to_width(img, display_w):
    w = img.shape[1]
    if w >= display_w:
        return img
    pad_left = (display_w - w) // 2
    return cv2.copyMakeBorder(img, 0, 0, pad_left, display_w - w - pad_left,
                              cv2.BORDER_CONSTANT, value=(0, 0, 0))


def open_serial(port, baud, lines):
    """Mở Serial tới firmware gripper_grip. Mỗi dòng nhận được đưa vào hàng đợi `lines` và in ra màn hình;
    mỗi dòng gõ ở console được chuyển xuống firmware. Trả về hàm gửi một dòng."""
    import serial                                    # pyserial
    ser = serial.Serial(port, baud, timeout=0.1)
    lock = threading.Lock()

    def send(cmd):
        with lock:
            ser.write((cmd + "\n").encode())
        print(f">> {cmd}")

    def reader():
        buf = b""
        while True:
            try:
                buf += ser.read(256)
            except Exception:
                return
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode(errors="replace").strip()
                if text:
                    print(f"<< {text}")
                    lines.put(text)

    def console():
        for text in sys.stdin:
            if text.strip():
                for cb in ON_USER_CMD:
                    cb(text.strip())
                send(text.strip())

    threading.Thread(target=reader, daemon=True).start()
    threading.Thread(target=console, daemon=True).start()
    return send


class TeeTerminal:
    """Ghi mọi dòng in ra console kèm thời điểm (giây, cùng gốc t0 với log.csv) vào terminal.log,
    để ghép video terminal đồng bộ với hình camera (ghep_video.py)."""

    def __init__(self, stream, path, t0):
        self.stream, self.t0 = stream, t0
        self.f = open(path, "w", encoding="utf-8")
        self.buf = ""
        self.lock = threading.Lock()

    def write(self, text):
        self.stream.write(text)
        with self.lock:
            self.buf += text
            while "\n" in self.buf:
                line, self.buf = self.buf.split("\n", 1)
                self.f.write(f"{time.monotonic() - self.t0:.3f}\t{line}\n")
            self.f.flush()

    def flush(self):
        self.stream.flush()


class GuiRecorder:
    """Ghi ảnh cửa sổ chính (đúng như hiển thị, chưa thu nhỏ) thành gui.mjpg + gui.ts (thời điểm từng frame).
    Nén JPEG trong luồng riêng; hàng đợi đầy thì bỏ frame để không làm chậm vòng xử lý."""

    def __init__(self, log_dir, t0):
        import os
        self.t0 = t0
        self.f = open(os.path.join(log_dir, "gui.mjpg"), "wb")
        self.ts = open(os.path.join(log_dir, "gui.ts"), "w", buffering=1)   # ghi ngay: tắt bằng Ctrl+C vẫn đủ
        self.q = queue.Queue(maxsize=8)
        threading.Thread(target=self._run, daemon=True).start()

    def add(self, img, now):
        try:
            self.q.put_nowait((img, now))
        except queue.Full:
            pass

    def _run(self):
        while True:
            item = self.q.get()
            if item is None:
                break
            img, now = item
            ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if ok:
                off = self.f.tell()
                self.f.write(buf.tobytes())
                self.f.flush()
                self.ts.write(f"{now - self.t0:.4f}\t{off}\t{len(buf)}\n")
        self.f.close()
        self.ts.close()

    def close(self):
        self.q.put(None)


# Hai ngón tactile cùng báo trượt (cùng một lần vật tuột) trong khoảng này chỉ gửi một lệnh T;
# firmware gửi SQZ,START sau 38--121 ms (đo ở chay_mode_c/ket_qua/lan_3) nên hai ngón đều ngừng xét trượt trong lúc siết.
T_DEDUP_S = 0.5
ON_USER_CMD = []          # hàm gọi khi người vận hành gõ một lệnh firmware (để lấy mốc nghỉ lúc gõ C)


class SlipSender:
    """Bọc hàm gửi Serial: các lệnh khác gửi nguyên, lệnh T bỏ nếu vừa gửi T trong T_DEDUP_S."""

    def __init__(self, send):
        self.send = send
        self.t_last = -1e9
        self.sent_T = 0
        self.lock = threading.Lock()      # hai ngón chạy trên hai luồng

    def __call__(self, cmd):
        if cmd == "T":
            with self.lock:
                now = time.monotonic()
                if now - self.t_last < T_DEDUP_S:
                    return
                self.t_last = now
                self.sent_T += 1
        self.send(cmd)


def hstack_pad(imgs):
    """Ghép ngang các ảnh, đệm đen phía dưới cho cùng chiều cao; ảnh xám được đổi sang BGR khi trộn."""
    if len(imgs) == 1:
        return imgs[0]
    h = max(i.shape[0] for i in imgs)
    out = []
    for i in imgs:
        if i.ndim == 2:
            i = cv2.cvtColor(i, cv2.COLOR_GRAY2BGR)
        if i.shape[0] < h:
            i = cv2.copyMakeBorder(i, 0, h - i.shape[0], 0, 10, cv2.BORDER_CONSTANT, value=(0, 0, 0))
        else:
            i = cv2.copyMakeBorder(i, 0, 0, 0, 10, cv2.BORDER_CONSTANT, value=(0, 0, 0))
        out.append(i)
    return cv2.hconcat(out)


class Finger:
    """Một ngón tactile: nguồn ảnh, nắn ảnh, theo dõi marker, phát hiện trượt, log riêng."""
    STATUS_COLORS = {"SLIPPING": (0, 0, 255), "TRACKING_LOST": (0, 0, 255), "SQUEEZING": (255, 128, 0),
                     "SETTLING": (255, 128, 0), "PRESSING": (255, 128, 0), "WAIT_FOR_CLAMP": (0, 255, 255)}

    def __init__(self, name, cap, warp, warp_w, warp_h, to_gray, tracker, hybrid, log_f):
        self.name, self.cap, self.warp, self.to_gray = name, cap, warp, to_gray
        self.warp_w, self.warp_h = warp_w, warp_h
        self.display_w = max(warp_w, 350)
        self.tracker, self.hybrid, self.log_f = tracker, hybrid, log_f
        self.session = None
        self.last_gray = None
        self.light_avg = None              # trung bình trượt độ sáng ảnh gel

    def release(self):
        if self.log_f:
            self.log_f.close()
        self.cap.release()

    def process(self, frame_full, now, t0, phase, log_dir, multi):
        frame = self.warp(frame_full)
        frame_gray = self.to_gray(frame)
        self.last_gray = frame_gray
        tracker, hybrid, session = self.tracker, self.hybrid, self.session
        label = (self.name + ": ") if multi else ""
        if tracker.pts is None:
            img = frame.copy()
            cv2.putText(img, label + "NO MARKERS", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
            panel = np.zeros((80, self.display_w, 3), dtype=np.uint8)
            cv2.putText(panel, "[r] Reset Tracking", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            return cv2.vconcat([pad_to_width(img, self.display_w), panel]), frame_gray

        # Độ sáng ảnh gel đổi đột ngột: Lucas-Kanade và phát hiện blob có thể cho vị trí sai đồng loạt ở frame này
        light = float(frame_gray[::4, ::4].mean())
        light_change = self.light_avg is not None and abs(light - self.light_avg) > LIGHT_JUMP * self.light_avg
        self.light_avg = light if self.light_avg is None else (1 - LIGHT_ALPHA) * self.light_avg + LIGHT_ALPHA * light

        # ----- BƯỚC 1: TRACKING (LK + forward-backward + ghép blob theo ID) -----
        pts, alive = tracker.update(frame_gray, light_change)
        num_points = int(alive.sum())

        # ----- BƯỚC 2: PHÁT HIỆN TRƯỢT + PHỐI HỢP FIRMWARE -----
        info = session.step(now, pts, alive, light_change)
        is_slip = info["is_slip"]
        score = info["score"]

        # ----- BƯỚC 3: VẼ GIAO DIỆN -----
        ref = hybrid.p_ref if hybrid.reference_set else tracker.ref
        mask = np.zeros_like(frame)
        color = (0, 0, 255) if is_slip else (0, 255, 0)
        for i in np.flatnonzero(alive):
            if np.isnan(ref[i, 0]):
                continue
            a, b = pts[i]
            c, d = ref[i]
            mask = cv2.arrowedLine(mask, (int(c), int(d)), (int(a), int(b)), color, 2, tipLength=0.3)
            frame = cv2.circle(frame, (int(a), int(b)), 3, (0, 0, 255), -1)
            frame = cv2.circle(frame, (int(c), int(d)), 2, (255, 0, 0), -1)
        img = cv2.add(frame, mask)

        status = info["status"]
        if status == "STABLE" and score > hybrid.score_off:
            status = "WARNING"
        status_color = self.STATUS_COLORS.get(status, (0, 165, 255) if status == "WARNING" else (0, 255, 0))

        panel = np.zeros((110, self.display_w, 3), dtype=np.uint8)
        cv2.putText(panel, label + status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)
        info_text = (f"S:{score:.2f} T:{info['translation_px']:.1f} dR:{info['rotation_deg']:.1f} "
                     f"Drift:{info['drift_px']:.1f}px Pts:{num_points}/{len(pts)}")
        cv2.putText(panel, info_text, (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
        cv2.putText(panel, f"[s] Set Grip | [r] Reset | slip events: {session.slip_events}", (10, 85),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (150, 150, 150), 1)
        if log_dir:
            cv2.putText(panel, f"pha: {phase}  [1]giu [2]van [3]keo [4]tha", (10, 105),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, (0, 255, 255), 1)
        if self.log_f:
            self.log_f.write(f"{now - t0:.3f},{status},{score:.3f},{info['translation_px']:.2f},"
                             f"{info['rotation_deg']:.2f},{info['drift_px']:.2f},{num_points},{len(pts)},"
                             f"{session.slip_events},{int(bool(is_slip))},{phase}\n")
        return cv2.vconcat([pad_to_width(img, self.display_w), panel]), frame_gray


def setup_finger(name, source, calib_name, suffix, args, lk_params, log_dir, min_points):
    """Mở nguồn ảnh, nạp calibration, tìm marker cho một ngón. Lỗi thì in lý do và trả về None."""
    import os
    rec_path = os.path.join(log_dir, f"raw{suffix}.mjpg") if (args.record and log_dir) else None
    try:
        cap = open_source(source, record=rec_path) if str(source).startswith("jetson") else open_source(source)
    except OSError as e:
        print(f"{name}: {e}")
        return None
    if not cap.isOpened():
        print(f"{name}: Không thể mở camera!")
        return None
    detector = get_blob_detector()
    ret, first_frame = cap.read()
    if not ret:
        print(f"{name}: Không thể đọc frame từ camera!")
        cap.release()
        return None

    # Bộ phát hiện blob tìm chấm SÁNG; marker tối thì đảo ảnh xám trước khi phát hiện và theo dõi
    to_gray = ((lambda f: cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)) if args.light_markers
               else (lambda f: 255 - cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)))
    first_gray = to_gray(first_frame)

    rectify = None
    if calib_name:
        cpath = calib_name if os.path.exists(calib_name) else os.path.join(_TACTILE, 'calib_gel_grid', calib_name)   # mac dinh: tactile/calib_gel_grid/
        if not os.path.exists(cpath):
            print(f"{name}: Khong thay file calibration {calib_name}: chay calib_gel_grid.py truoc, hoac dung --calib \"\".")
            cap.release()
            return None
        calib, rectify = load_rectifier(cpath)
        if log_dir:                         # lưu calibration đang dùng cùng log để phát lại đúng về sau
            import shutil
            shutil.copy(cpath, os.path.join(log_dir, f"calib_gel{suffix}.json"))
        warp_w, warp_h = rect_wh(calib)
        if not args.light_markers:
            # marker toi, anh mo: bo tim cham theo do tuong phan tuong doi (calib_gel_grid.detect)
            detector = make_detector(calib)       # nguong rieng cua cam bien neu file calibration co dot_thr
        print(f"{name}: calibration {calib_name}: sua meo ong kinh + nan ve mat gel, {calib['px_per_mm']:.2f} px/mm, "
              f"anh {warp_w}x{warp_h} (sai so luc calib {calib.get('check_rect', {}).get('mean_mm', float('nan')):.3f} mm)")
        warp = rectify
    else:
        print(f"\n=== {name}: TU DONG PHAT HIEN VUNG GEL PAD ===")
        src_points = auto_detect_gel_pad(first_gray, detector)
        if src_points is None:
            print("Khong the tu dong tim thay vung gel pad (chua du 4 marker)! Vui long kiem tra lai anh sang va camera.")
            cap.release()
            return None
        print("4 goc gel pad (tu dong bang marker):")
        for label, pt in zip(["TL", "TR", "BR", "BL"], src_points):
            print(f"  {label}: ({pt[0]:.0f}, {pt[1]:.0f})")
        width_top = np.linalg.norm(src_points[1] - src_points[0])
        width_bot = np.linalg.norm(src_points[2] - src_points[3])
        height_left = np.linalg.norm(src_points[3] - src_points[0])
        height_right = np.linalg.norm(src_points[2] - src_points[1])
        warp_w = int(max(width_top, width_bot))
        warp_h = int(max(height_left, height_right))
        dst_points = np.array([[0, 0], [warp_w - 1, 0], [warp_w - 1, warp_h - 1], [0, warp_h - 1]], dtype=np.float32)
        M = cv2.getPerspectiveTransform(src_points, dst_points)
        print(f"Perspective transform: {warp_w}x{warp_h} pixels")
        warp = lambda f: cv2.warpPerspective(f, M, (warp_w, warp_h))

    warped_gray = to_gray(warp(first_frame))
    tracker = MarkerTracker(detector, lk_params)
    n = tracker.init(warped_gray)
    print(f"{name}: Da phat hien {n} marker trong vung da nan thang (khoang cach {tracker.spacing:.1f} px, "
          f"ban kinh ghep {tracker.match_radius:.1f} px).")
    if n == 0:
        print(f"{name}: Khong tim thay marker nao sau khi nan thang! Kiem tra lai camera va gel pad.")
        cap.release()
        return None
    hybrid = HybridSlipDetector(scales=(1, 5, 12), score_on=0.6, score_off=0.3, min_points=min_points)
    log_f = None
    if log_dir:
        log_f = open(os.path.join(log_dir, f"log{suffix}.csv"), "w", encoding="utf-8")
        log_f.write("t,status,score,translation_px,rotation_deg,drift_px,pts_alive,pts_total,slip_events,is_slip,phase\n")
    f = Finger(name, cap, warp, warp_w, warp_h, to_gray, tracker, hybrid, log_f)
    f.last_gray = warped_gray
    return f


def main():
    # ============================================================
    # CẤU HÌNH — Chỉnh sửa tại đây hoặc qua tham số dòng lệnh
    # ============================================================
    ap = argparse.ArgumentParser(description="Phát hiện trượt bằng tactile sensor (V2.1, Jetson + IMX219, một hoặc hai ngón tactile)")
    ap.add_argument("--camera", default="jetson",
                    help="nguồn ảnh: jetson (luồng IMX219 tại 127.0.0.1:5000), jetson:HOST:PORT, "
                         "hoặc chỉ số camera USB (0, 1, 2 ...)")
    ap.add_argument("--calib", default="calib_gel.json",
                    help="file calibration của calib_gel_grid.py: sửa méo ống kính + nắn ảnh về mặt gel "
                         "(tỷ lệ cố định px/mm). Đặt rỗng (--calib \"\") để dùng cách tự tìm vùng gel cũ")
    ap.add_argument("--camera2", default=None,
                    help="cấu hình hai ngón tactile: nguồn ảnh của ngón thứ hai, vd jetson::5001 "
                         "(bỏ trống = chỉ một camera như trước)")
    ap.add_argument("--calib2", default="calib_gel2.json",
                    help="file calibration của ngón thứ hai (calib_gel_grid.py --source jetson::<cổng> --thr 0.92 --out calib_gel2.json)")
    ap.add_argument("--record", action="store_true",
                    help="cung voi --log: ghi video goc (raw.mjpg) va anh cua so (gui.mjpg) de phan tich / phat lai sau; mac dinh khong ghi video")
    ap.add_argument("--light-markers", action="store_true",
                    help="marker sáng trên nền tối (cảm biến cũ); mặc định marker tối trên nền sáng")
    ap.add_argument("--port", default=None,
                    help="cổng Serial của gripper_grip (vd /dev/ttyACM0). Mới cấp nguồn: firmware chờ cổng được mở, hỏi bộ ngón (M1/M2) rồi tự home sau 3 s; mở lại cổng không làm firmware khởi động lại. "
                         "Khi có cổng: gõ lệnh firmware (G 12, R, ...) ngay trong console này.")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--log", default=None,
                    help="thư mục ghi log.csv từng frame; phím [p] lưu ảnh cửa sổ vào thư mục này")
    ap.add_argument("--thoat-khi-m1", action="store_true",
                    help="firmware báo đã chọn bộ ngón 1 (OK,BO_NGON=1, sau lệnh M1) thì thoát với mã 3 "
                         "(dieu_khien_gripper.py dùng để tắt camera và quay về cửa sổ Serial)")
    args = ap.parse_args()
    log_dir = None
    snap_n = 0
    if args.log:
        import os
        log_dir = args.log
        os.makedirs(log_dir, exist_ok=True)
    t0 = time.monotonic()
    gui_rec = None
    if log_dir:
        open(os.path.join(log_dir, "t0_monotonic.txt"), "w").write("%.4f\n" % t0)
        sys.stdout = TeeTerminal(sys.stdout, os.path.join(log_dir, "terminal.log"), t0)
        if args.record:                                      # ảnh cửa sổ (gui.mjpg) chỉ ghi khi bật --record, như video gốc
            gui_rec = GuiRecorder(log_dir, t0)
    PHASES = {ord('1'): "GIU_YEN", ord('2'): "VAN_XOAY", ord('3'): "KEO_CHAM", ord('4'): "THA_TAY"}
    phase = "-"

    MIN_TRACKING_POINTS = 5   # Số điểm tối thiểu để kết quả tin cậy
    WINDOW = 'Tactile Slip Detection V2.1'

    # Thông số cho thuật toán Lucas-Kanade Optical Flow
    lk_params = dict(
        winSize=(21, 21),
        maxLevel=1 if args.calib else 3,   # luoi 13x13 day: tang pyramid cao (anh thu 8 lan) lam LK nhay sang marker ke ben
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03)
    )

    # ============================================================
    # KHỞI TẠO: mỗi ngón tactile một camera, một calibration, một bộ theo dõi và một bộ phát hiện trượt
    # ============================================================
    import os
    specs = [("Ngon 1", args.camera, args.calib, "")]
    if args.camera2:
        specs.append(("Ngon 2", args.camera2, args.calib2, "2"))
    fingers = []
    for name, source, calib_name, suffix in specs:
        f = setup_finger(name, source, calib_name, suffix, args, lk_params, log_dir, MIN_TRACKING_POINTS)
        if f is None:
            for g in fingers:
                g.release()
            return
        fingers.append(f)
    multi = len(fingers) > 1
    print("========================================\n")

    serial_lines = queue.Queue()
    send = None
    sender = None
    if args.port:
        sender = SlipSender(open_serial(args.port, args.baud, serial_lines))
        send = sender
        print(f"Serial {args.port}: tu chot tham chieu khi firmware bao STATE,HOLD; bao truot -> gui T.")
        print("Firmware moi cap nguon: gui M1/M2, firmware tu home sau 3 s. Go lenh firmware (vd: C 2 30) trong console nay.")
        if multi:
            print(f"Hai ngon: ngon nao bao truot cung gui T; hai lan bao cach nhau duoi {T_DEDUP_S:.1f} s chi gui mot T.")
    for f in fingers:
        f.session = SlipSession(f.hybrid, min_points=MIN_TRACKING_POINTS, send=send)
    ON_USER_CMD.append(lambda cmd: [f.session.mark_rest() for f in fingers] if cmd[:1].upper() == "C" else None)
    lost_sent = False
    t_lost = None
    da_chon_m1 = False

    print("=== HUONG DAN SU DUNG (cua so anh) ===")
    print("  [r] - Reset: Tim lai marker" + (" (ca hai ngon)" if multi else ""))
    print("  [s] - Set Reference: Chot frame tham chieu bang tay (khi khong dung Serial)")
    print("  [q] - Thoat")
    print("========================\n")

    sum_w = sum(f.display_w for f in fingers)
    max_h = max(f.warp_h for f in fingers)
    # Thu nho CHI phan hien thi cho vua man hinh (xu ly van o do phan giai day du)
    scr_w, scr_h = screen_size()
    disp_scale = min(1.0, (scr_h - 130) / (max_h + 110), (scr_w - 40) / (2 * sum_w + 20))
    def show(name, img):
        if disp_scale < 1.0:
            img = cv2.resize(img, None, fx=disp_scale, fy=disp_scale, interpolation=cv2.INTER_AREA)
        cv2.imshow(name, img)
    cv2.namedWindow(WINDOW)
    cv2.namedWindow('Grayscale (Marker Detection)')
    cv2.moveWindow(WINDOW, 10, 40)
    cv2.moveWindow('Grayscale (Marker Detection)', 10 + int(sum_w * disp_scale) + 10, 40)
    if disp_scale < 1.0:
        print(f"Man hinh {scr_w}x{scr_h}: hien thi thu nho {disp_scale:.2f} lan (xu ly van o do phan giai day du).")

    pool = None
    if multi:
        from concurrent.futures import ThreadPoolExecutor
        pool = ThreadPoolExecutor(max_workers=len(fingers))

    def all_logs(tag):
        for f in fingers:
            if f.log_f:
                f.log_f.write(f"{now - t0:.3f},{tag},,,,,,,,,{phase}\n")

    # ============================================================
    # VÒNG LẶP CHÍNH
    # ============================================================
    while True:
        frames = []
        for f in fingers:
            ret, frame_full = f.cap.read()
            if not ret:
                break
            frames.append(frame_full)
        if len(frames) < len(fingers):
            break
        now = time.monotonic()

        while not serial_lines.empty():
            line = serial_lines.get()
            for f in fingers:
                f.session.on_line(line, now)
            if line.startswith("STATE,"):
                lost_sent = False
            if args.thoat_khi_m1 and line.startswith("OK,BO_NGON=1"):
                da_chon_m1 = True
        if da_chon_m1:
            print("Firmware da chon bo ngon 1 (2 ngon cung) -> tat camera.")
            break
        # mất vật: mọi ngón về gần mốc nghỉ liên tục LOST_HOLD_S -> mở hết (firmware báo STATE,IDLE)
        if all(f.session.lost for f in fingers):
            t_lost = t_lost if t_lost is not None else now
        else:
            t_lost = None
        if send is not None and not lost_sent and t_lost is not None and now - t_lost >= LOST_HOLD_S:
            vals = ", ".join(f"{f.session.lost_px:.2f}/{f.session.load_px:.2f} px" for f in fingers)
            print(f"[HYBRID] MAT VAT: marker moi ngon ve gan moc nghi ({vals}, hien tai/luc kep) -> gui O: mo het")
            send("O")
            lost_sent = True

        if pool is None:
            results = [fingers[0].process(frames[0], now, t0, phase, log_dir, multi)]
        else:   # hai ngón xử lý song song (OpenCV nhả GIL trong remap, phát hiện marker, LK)
            futs = [pool.submit(f.process, fr, now, t0, phase, log_dir, multi) for f, fr in zip(fingers, frames)]
            results = [fu.result() for fu in futs]
        displays = [r[0] for r in results]
        grays = [r[1] for r in results]
        final_display = hstack_pad(displays)
        show(WINDOW, final_display)
        if gui_rec:
            gui_rec.add(final_display, now)
        show('Grayscale (Marker Detection)', hstack_pad(grays))

        # ----- XỬ LÝ PHÍM BẤM -----
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        elif key in PHASES and log_dir:
            phase = PHASES[key]
            print(f"[{now - t0:7.2f} s] PHA: {phase}")
            if phase == "THA_TAY":
                # Nhấc tay = nhả vật: giống STATE,IDLE từ firmware, bỏ tham chiếu, chờ [s] lần kẹp sau.
                # Không bỏ thì gel bật về sau khi nhấc tay bị tính là trượt.
                for f in fingers:
                    f.session.reset()
        elif key == ord('p') and log_dir:
            snap_n += 1
            fn = os.path.join(log_dir, f"snap_{snap_n:02d}.png")
            # cv2.imwrite không ghi được đường dẫn có dấu trên Windows (trả về False, không báo lỗi)
            ok, buf = cv2.imencode(".png", final_display)
            if ok:
                buf.tofile(fn)
            if ok and os.path.isfile(fn):
                all_logs(f"SNAP_{snap_n:02d}")
                print(f"Da luu {fn}")
            else:
                print(f"LOI: khong luu duoc {fn}")
        elif key == ord('r'):
            for f in fingers:
                n = f.tracker.init(f.last_gray)   # ảnh xám gốc (frame đã bị vẽ chấm / mũi tên)
                f.session.reset()
                print(f"RESET {f.name}: Da phat hien {n} marker." if n > 0 else f"RESET {f.name}: Khong tim thay marker nao!")
            all_logs("KEY_R")
        elif key == ord('s'):
            ok_all = all(f.tracker.pts is not None and f.tracker.alive.sum() >= MIN_TRACKING_POINTS for f in fingers)
            if ok_all:
                for f in fingers:
                    f.session.manual_reference(f.tracker.pts, f.tracker.alive)
                all_logs("KEY_S")   # phat_lai_thu_truot.py chốt tham chiếu đúng các thời điểm này
            else:
                print("SET REFERENCE: Khong du marker de chot!")

    if pool is not None:
        pool.shutdown()
    for f in fingers:
        f.release()
    if gui_rec:
        gui_rec.close()
        time.sleep(0.5)
    cv2.destroyAllWindows()
    print("Da thoat chuong trinh.")
    return 3 if da_chon_m1 else 0


if __name__ == '__main__':
    try:
        rc = main() or 0
    except KeyboardInterrupt:
        rc = 0
    # Camera, log và cửa sổ đã đóng trong main(). Thoát ngay, bỏ bước dọn dẹp của trình thông dịch: luồng nền của
    # thư viện camera đôi khi làm tiến trình bị abort ở bước này, làm sai mã thoát (dieu_khien_gripper.py cần mã 3).
    sys.stdout.flush()
    _os._exit(rc)
