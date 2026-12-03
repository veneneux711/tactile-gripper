#!/bin/bash
# Thu phat hien truot bang ngon tay (cam bien chua gan len gripper), giong lan thu 3 cua V1.7.
# Dung: ./thu_truot.sh            -> ghi vao ket_qua/lan_1, lan_2, ... roi tu phan tich khi thoat
cd "$(dirname "$0")"
mkdir -p ket_qua
n=1; while [ -e "ket_qua/lan_$n" ]; do n=$((n + 1)); done
D="$PWD/ket_qua/lan_$n"
cat <<EOF

=== THU TRUOT -> $D ===   (cam bien 2: ./thu_truot.sh --camera jetson::<cong> --calib calib_gel2.json; python3 ../calib_gel_grid/ghep_calib.py cho biet cong)
Click vao cua so anh truoc khi bam phim. Quy trinh giong muc thu nghiem trong bao cao, 3 vong:
  1. Gel khong cham gi, doi cua so hien du marker.
  2. An ngon tay len gel (luc vua phai), GIU NGUYEN, bam [s] chot tham chieu.
  3. Bam [1] (giu yen) ~15 s; trong luc nay AN MANH THEM roi NHE LAI 2 lan, khong xe dich tay.
  4. Bam [2] roi VAN ngon tay tai cho ~1-2 s, dung lai, bam [1] giu yen ~10 s.
  5. Bam [3] roi KEO ngon tay sang ngang ~1 s, dung lai, bam [1] giu yen ~10 s.
  6. Bam [4] roi nhac tay.
  Lap lai buoc 2-6 thanh 3 vong; vong cuoi KEO THAT NHE, chi vua du truot.
  [p] luu anh cua so, [q] thoat -> tu phan tich.

EOF
../chay_mode_c/run_tactile.sh --log "$D" --record "$@"
echo
python3 phan_tich_thu_truot.py "$D"
