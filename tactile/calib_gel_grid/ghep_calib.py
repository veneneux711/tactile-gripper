#!/usr/bin/env python3
"""Tự ghép file calibration với camera đang cắm ở từng cổng (phòng khi cáp CSI bị cắm đổi chỗ).

So ảnh hiện tại của cổng 5000 và 5001 với ảnh gel lúc calibration (ket_qua/calib_anh_goc.jpg cho calib_gel.json,
ket_qua/calib_anh_goc2.jpg cho calib_gel2.json) bằng tương quan ảnh xám thu nhỏ; chọn cách ghép có tổng tương quan lớn hơn.
In ra một dòng: "<calib cho cổng 5000> <calib cho cổng 5001>" để chay_mode_c.sh dùng. Thông tin chi tiết in ra stderr.
"""
import os
import sys

import cv2
import numpy as np

import os as _os, sys as _sys
_TACTILE = _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__)))   # thu muc tactile/
for _d in ('camera', 'calib_gel_grid', 'chay_mode_c'):                     # module dung chung o cac thu muc con
    _sys.path.insert(0, _os.path.join(_TACTILE, _d))
from jetson_stream import JetsonStream

here = os.path.dirname(os.path.abspath(__file__))
os.chdir(here)


def z(im):
    g = cv2.resize(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), (410, 308)).astype(np.float32)
    return (g - g.mean()) / (g.std() + 1e-6)


refs = {'calib_gel.json': z(cv2.imread('ket_qua/calib_anh_goc.jpg')), 'calib_gel2.json': z(cv2.imread('ket_qua/calib_anh_goc2.jpg'))}
cur = {}
for port in (5000, 5001):
    cap = JetsonStream(port=port)
    ok, im = cap.read(3)
    cap.release()
    if not ok:
        sys.exit(f'cong {port}: khong co anh')
    cur[port] = z(im)
c = {(p, k): float((cur[p] * r).mean()) for p in cur for k, r in refs.items()}
thang = c[(5000, 'calib_gel.json')] + c[(5001, 'calib_gel2.json')]
cheo = c[(5000, 'calib_gel2.json')] + c[(5001, 'calib_gel.json')]
pair = ('calib_gel.json', 'calib_gel2.json') if thang >= cheo else ('calib_gel2.json', 'calib_gel.json')
print(' '.join(f'{p}~{k}:{v:.2f}' for (p, k), v in c.items()), file=sys.stderr)
if thang < cheo:
    print('Hai camera dang cam doi cong so voi luc calibration -> tu doi file calibration.', file=sys.stderr)
print(*pair)
