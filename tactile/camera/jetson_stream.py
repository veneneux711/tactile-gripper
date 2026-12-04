"""Doc luong JPEG cua camera IMX219 (gst-launch ... nvjpegenc ! tcpserversink).

Mot luong rieng rut het du lieu TCP lien tuc va chi giu khung JPEG moi nhat, nen
chuong trinh xu ly cham hon camera cung khong lam du lieu don lai (khong tre dan).
Giao dien giong cv2.VideoCapture: isOpened(), read() -> (ok, frame BGR), release().
"""
import socket
import threading
import mmap
import time

import cv2
import numpy as np


class JetsonStream:
    def __init__(self, host='127.0.0.1', port=5000, timeout=5.0, record=None):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(5.0)
        # record: ghi moi khung JPEG goc (noi tiep) vao file + thoi diem nhan (time.monotonic) vao file .ts
        self.rec = open(record, 'wb') if record else None
        self.rec_ts = open(record + '.ts', 'w') if record else None
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.latest, self.seq, self._read_seq = None, 0, 0
        self.lock = threading.Lock()
        self.cond = threading.Condition(self.lock)
        self.alive = True
        self._th = threading.Thread(target=self._reader, daemon=True)
        self._th.start()

    def _reader(self):
        buf = bytearray()
        try:
            while self.alive:
                try:
                    d = self.sock.recv(1 << 20)
                except OSError:
                    break
                if not d:
                    break
                buf += d
                last = None
                while True:
                    a = buf.find(b'\xff\xd8')
                    if a < 0:
                        buf.clear(); break
                    b = buf.find(b'\xff\xd9', a + 2)
                    if b < 0:
                        del buf[:a]; break
                    last = bytes(buf[a:b + 2]); del buf[:b + 2]
                    if self.rec is not None:
                        self.rec.write(last)
                        self.rec_ts.write('%.4f %d\n' % (time.monotonic(), len(last)))
                if last is not None:
                    # giai nen ngay trong luong doc (chay song song voi xu ly), chi khung moi nhat
                    img = cv2.imdecode(np.frombuffer(last, np.uint8), cv2.IMREAD_COLOR)
                    if img is not None:
                        with self.cond:
                            self.latest, self.seq = img, self.seq + 1
                            self.cond.notify_all()
        finally:
            self.alive = False
            if self.rec is not None:
                self.rec.close(); self.rec_ts.close()
            with self.cond:
                self.cond.notify_all()

    def isOpened(self):
        return self.alive

    def read(self, timeout=2.0):
        """Cho toi khi co khung moi hon lan doc truoc; tra ve (ok, anh BGR)."""
        with self.cond:
            end = time.monotonic() + timeout
            while self.alive and self.seq == self._read_seq:
                left = end - time.monotonic()
                if left <= 0:
                    return False, None
                self.cond.wait(left)
            if self.latest is None:
                return False, None
            img, self._read_seq = self.latest, self.seq
        return True, img

    def release(self):
        self.alive = False
        try:
            self.sock.shutdown(socket.SHUT_RDWR)   # đánh thức recv() đang chờ trong luồng đọc
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass
        self._th.join(timeout=2.0)   # chờ luồng đọc đóng file ghi video (raw.mjpg) trước khi chương trình thoát


class RecordedStream:
    """Phat lai file da ghi bang JetsonStream(record=...) theo dung nhip thoi gian luc ghi."""
    def __init__(self, path, realtime=True):
        self._f = open(path, 'rb')
        self.data = mmap.mmap(self._f.fileno(), 0, access=mmap.ACCESS_READ)   # khong nap ca file vao RAM
        rows = [l.split() for l in open(path + '.ts')]
        self.ts = [float(r[0]) for r in rows]
        self.off = np.cumsum([0] + [int(r[1]) for r in rows])
        self.i, self.realtime, self.t_start = 0, realtime, None

    def isOpened(self):
        return self.i < len(self.ts)

    def read(self):
        if self.i >= len(self.ts):
            return False, None
        if self.realtime:
            if self.t_start is None:
                self.t_start = time.monotonic() - self.ts[self.i]
            wait = self.ts[self.i] + self.t_start - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        jpg = self.data[self.off[self.i]:self.off[self.i + 1]]
        self.t_frame = self.ts[self.i]
        self.i += 1
        return True, cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)

    def seek(self, t):
        """Nhay toi frame dau tien co thoi diem ghi >= t (cung dong ho voi file .ts)."""
        self.i = int(np.searchsorted(self.ts, t))
        self.t_start = None

    def release(self):
        self.data.close()
        self._f.close()


def open_source(source, record=None):
    """'jetson' / 'jetson:HOST:PORT' -> JetsonStream; 'file:PATH' -> phat lai; so nguyen -> cv2.VideoCapture."""
    s = str(source)
    if s.startswith('file:'):
        return RecordedStream(s[5:])
    if s.startswith('jetson'):
        parts = s.split(':')
        port = int(parts[2]) if len(parts) > 2 else 5000
        if len(parts) > 1 and parts[1]:
            return JetsonStream(parts[1], port, record=record)
        # service imx219-stream phat o 127.0.0.1; lenh chay tay cu phat o 192.168.55.1
        for host in ('127.0.0.1', '192.168.55.1'):
            try:
                return JetsonStream(host, port, timeout=1.0, record=record)
            except OSError:
                pass
        raise OSError('khong ket noi duoc luong camera o cong %d (service imx219-stream da chay chua?)' % port)
    return cv2.VideoCapture(int(s))
