#!/usr/bin/env python3
"""Cửa sổ Serial cho gripper_grip; chọn bộ ngón 2 (hai ngón tactile) thì tự bật hai camera.

Dùng:  python3 ~/do_an/dieu_khien_gripper.py [--port /dev/ttyACM0] [--record]
- Khi mở, gửi "?" để firmware in danh sách lệnh. Gõ lệnh firmware như Serial Monitor (M1, M2, H, G 12, F 2 40, R, O, ?...).
- Khi firmware báo "OK,BO_NGON=2" (gửi M2), chương trình nhả cổng Serial và chạy
  chay_mode_c.sh: hai camera, nối lại Serial, ghi log (video chỉ khi --record). Gõ tiếp lệnh trong cùng terminal.
- Bộ ngón 1 (hai ngón cứng): chỉ là cửa sổ Serial, không mở camera.
Thoát: Ctrl+C.
"""
import argparse
import os
import select
import sys
import threading
import time

import serial

ap = argparse.ArgumentParser()
ap.add_argument('--port', default='/dev/ttyACM0')
ap.add_argument('--baud', type=int, default=115200)
ap.add_argument('--record', action='store_true', help='ghi video gốc + ảnh cửa sổ khi bật hai camera')
args = ap.parse_args()

here = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'tactile', 'chay_mode_c')
ser = serial.Serial(args.port, args.baud, timeout=0.1)
bat_cam = threading.Event()
da_nhan = threading.Event()                        # da nhan dong nao tu firmware chua
print(f'Serial {args.port}. Go lenh roi Enter. M1 = 2 ngon cung, M2 = 2 ngon tactile (tu bat hai camera). Ctrl+C de thoat.')


def doc():
    buf = b''
    while not bat_cam.is_set():
        try:
            buf += ser.read(256)
        except serial.SerialException:
            return
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            line = raw.decode(errors='replace').strip()
            if line:
                da_nhan.set()
                print('<< ' + line, flush=True)
            if line.startswith('OK,BO_NGON=2'):
                bat_cam.set()
                return


threading.Thread(target=doc, daemon=True).start()
time.sleep(1.0)
if not da_nhan.is_set():                          # firmware dang chay san (khong in loi chao) -> xin danh sach lenh
    ser.write(b'?\n')
try:
    while not bat_cam.is_set():
        # đọc bàn phím không chặn, để kịp nhận ra lúc firmware báo bộ ngón 2
        r, _, _ = select.select([sys.stdin], [], [], 0.1)
        if r:
            text = sys.stdin.readline()
            if not text:
                break
            if text.strip():
                ser.write((text.strip() + '\n').encode())
except KeyboardInterrupt:
    ser.close()
    sys.exit(0)

if bat_cam.is_set():
    time.sleep(0.2)
    ser.close()
    print('\n=== M2 (hai ngon tactile): bat hai camera, noi lai Serial ===', flush=True)
    cmd = [os.path.join(here, 'chay_mode_c.sh')] + (['--record'] if args.record else [])
    os.execv(cmd[0], cmd)
