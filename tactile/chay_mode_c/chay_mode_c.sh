#!/bin/bash
# Chay che do C voi hai ngon tactile: hien hai camera (CAM 1 = CSI0, CAM 2 = CSI1), noi Serial gripper,
# ghi log vao ket_qua/lan_N (khong ghi video; them --record de ghi video goc + anh cua so).
# Dung: ./chay_mode_c.sh [--record] [--thoat-khi-m1]   (tham so them duoc chuyen cho tactile_slip_detection.py)
# Trong terminal nay: go lenh firmware (M2 -> chon bo ngon tactile; H home; C 2 30; R; O ...). q tren cua so anh de thoat.
cd "$(dirname "$0")"
mkdir -p ket_qua
# so lan moi = so lon nhat hien co + 1 (khong dung lai so cua thu muc da chuyen di)
n=$(( $(ls -d ket_qua/lan_* 2>/dev/null | sed 's/.*lan_//' | sort -n | tail -1) + 1 ))
D="$PWD/ket_qua/lan_$n"
echo "Log -> $D"
echo "Go lenh firmware ngay trong terminal nay (? = danh sach lenh; M2 = hai ngon tactile)."
read C1 C2 < <(python3 ../calib_gel_grid/ghep_calib.py 2> >(grep -vi "egl\|nvbuf" >&2))
[ -z "$C2" ] && { echo "Khong ghep duoc calibration (camera khong co anh?)"; exit 1; }
echo "Cong 5000 (Ngon 1) dung $C1, cong 5001 (Ngon 2) dung $C2"
./run_tactile.sh --camera jetson::5000 --calib "$C1" --camera2 jetson::5001 --calib2 "$C2" \
  --port /dev/ttyACM0 --log "$D" "$@"
