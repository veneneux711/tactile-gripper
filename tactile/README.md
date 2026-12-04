# Tactile sensor: phát hiện trượt trên Jetson Orin NX + IMX219

Gel silicone có lưới 13×13 marker (bước 3 mm), camera IMX219 (CSI) cách gel 27 mm, LED COB nhét trong hốc quanh miệng hộp; cấu tạo từ ngoài vào: gel marker -> cửa sổ acrylic -> nắp -> hộp (camera trong hộp).

## Các thư mục và file

Mỗi chương trình nằm trong thư mục riêng; kết quả các lần chạy nằm trong `ket_qua/` cạnh chương trình đó. Các module dùng chung (`jetson_stream.py`, `calib_gel_grid.py`, `tactile_slip_detection.py`) được các script ở thư mục khác tự thêm vào đường dẫn import, nên chạy từ thư mục nào cũng được.

**`camera/`** — luồng camera (không sinh kết quả)

| File | Việc |
|---|---|
| `imx219-stream.service`, `imx219-stream-2cam.service` | systemd user service (đã cài vào `~/.config/systemd/user/`, enable, linger): IMX219 1640×1232 → JPEG → `127.0.0.1:5000` (bản hai camera thêm cổng 5001). Tự chạy khi khởi động. |
| `jetson_stream.py` | Đọc luồng JPEG trong luồng riêng, chỉ giải nén frame mới nhất; ghi video gốc (`--record`); `RecordedStream` phát lại video đã ghi. |

**`calib_gel_grid/`** — calibration camera

| File | Việc |
|---|---|
| `calib_gel_grid.py` | Calibration bằng lưới marker của gel lúc nghỉ (sửa méo k1, k2 + tư thế camera), nắn ảnh về mặt gel 13,33 px/mm, giữ toàn bộ tầm nhìn; bộ dò chấm tối. Ghi `calib_gel.json` (cạnh script) và ảnh gốc / ảnh kiểm tra vào `ket_qua/`. |
| `ghep_calib.py` | So ảnh hiện tại của cổng 5000/5001 với ảnh gốc trong `ket_qua/` để ghép đúng file calibration cho từng camera (`chay_mode_c.sh` gọi). |
| `calib_gel.json`, `calib_gel2.json` | File calibration của hai cảm biến; tên file không kèm thư mục (`--calib calib_gel2.json`) được tìm ở đây. |
| `ket_qua/` | `calib_anh_goc*.jpg`, `calib_kiem_tra*.jpg` của các lần calibration. |

**`chay_mode_c/`** — chương trình phát hiện trượt, chạy chế độ C

| File | Việc |
|---|---|
| `tactile_slip_detection.py` | Chương trình phát hiện trượt. Mặc định `--camera jetson --calib calib_gel.json`. Theo dõi: LK 1 tầng, giới hạn bước 0,45 khoảng cách marker, xử lý hai ID trùng một chấm. Phím `4` (nhấc tay) bỏ tham chiếu như `STATE,IDLE`. Log ghi cả lần bấm `s`, `r` (`KEY_S`, `KEY_R`). V2.1: tịnh tiến, xoay, tích luỹ chỉ tính trên vùng tiếp xúc (25 % marker dịch nhiều nhất); bộ chặn ấn (giãn nở affine > 0,004 -> `PRESSING`, hết 0,6 s thì đặt lại mốc). |
| `run_tactile.sh` | Chạy `tactile_slip_detection.py` trên desktop Jetson (đặt `DISPLAY=:0`). |
| `chay_mode_c.sh` | Chạy chế độ C hai ngón tactile bằng một lệnh: hai camera (`calib_gel.json`, `calib_gel2.json`), Serial `/dev/ttyACM0`, log vào `ket_qua/lan_N` (không ghi video; `--record` để ghi video gốc + ảnh cửa sổ). |
| `ket_qua/lan_N/` | Log các lần chạy chế độ C (`log.csv`, `log2.csv`, `terminal.log`, `doi_chung_ABC.csv` nếu là phép đối chứng). |

**`thu_truot/`** — thử phát hiện trượt bằng ngón tay (cảm biến đặt độc lập)

| File | Việc |
|---|---|
| `thu_truot.sh` | Thử trượt theo pha (phím 1–4), ghi log + video gốc vào `ket_qua/lan_N`, rồi phân tích. |
| `phan_tich_thu_truot.py` | `tom_tat.txt`, `ket_qua.png/pdf` cho một lần thử. |
| `phat_lai_thu_truot.py` | Chạy lại video đã ghi qua chương trình hiện tại, đúng các lần bấm phím. |
| `do_thoi_gian.py` | Đo thời gian từng bước xử lý trên video gốc đã ghi (Bảng tab:thoigianxuly). |
| `ket_qua/lan_N/` | Log các lần thử. |

## Số liệu trong báo cáo

- Calibration (Bảng tab:calibcam, `calib_gel.json`, cũng chép vào `thu_truot/ket_qua/lan_3`, `lan_4`): 158 marker, 0,079 mm (95 % < 0,18, lớn nhất 0,27 mm), chỉ nắn phối cảnh 0,085 mm; RMS 2,98 / 3,27 px; f = 782 px, k1 = 0,062, k2 = -0,059, tz = 35,3 mm; ảnh nắn 800×689. Nắn frame gel nghỉ của lan_4 bằng calib này: 0,080 mm. Kiểm tra trực tiếp 10 s gel đứng yên: 159/160 marker, điểm trượt lớn nhất 0,03.
- Calibration cảm biến 2 (`calib_gel2.json`, gel đổ riêng, camera NoIR; đo khi ngón này cắm ở CAM 1 = CSI0, cổng 5000 — `ghep_calib.py`/`chay_mode_c.sh` tự ghép file calibration theo ảnh nên cắm cổng nào cũng được): `python3 calib_gel_grid/calib_gel_grid.py --source jetson --thr 0.92 --out calib_gel2.json`. Ngưỡng tìm chấm riêng 0,92 (chấm nhạt: ở tâm chấm độ sáng thấp hơn nền trung vị 21 % so với 42 % ở cảm biến 1; ngưỡng 0,88 chỉ gán 137/169, 0,90 gán 140/169, chưa đủ 85 %). Kết quả: 155 marker, lệch trung bình 0,072 mm, 95 % < 0,135 mm, lớn nhất 0,22 mm; gel đứng yên 13 s (video ghi trực tiếp, chạy lại qua chương trình): 158/158 marker, không báo trượt, điểm trượt lớn nhất 0,33. Bản trước khi thay đèn LED ở `~/do_an_khong_dung/calib_gel2_truoc_thay_led/`. `--thr` lưu vào file calibration (`dot_thr`); mọi chương trình đọc ngưỡng qua `make_detector(calib)`, file không có `dot_thr` dùng 0,82.
- Mỗi lần chạy có `--log`, chương trình chép file calibration đang dùng vào thư mục log; `phat_lai_thu_truot.py`, `do_thoi_gian.py` ưu tiên file này.
- Thời gian xử lý (Bảng tab:thoigianxuly): `python3 thu_truot/do_thoi_gian.py thu_truot/ket_qua/lan_3` (400 frame từ frame 4500, các bước nối tiếp một luồng, không giao diện):
  giải nén 16,1 ms, remap 4,4, xám 0,5, phát hiện + theo dõi 19,2, phát hiện trượt (gồm điều phối) 2,2 ms.
- `thu_truot/ket_qua/lan_3` = "lần 1" trong báo cáo (dữ liệu chọn ngưỡng), `thu_truot/ket_qua/lan_4` = "lần 2" (kiểm chứng). Số liệu V2.0 trong báo cáo: `*/phat_lai/`.
  - Lần 1 chạy trực tiếp với V1.9 (`lan_3/tom_tat.txt`): giữ yên 116,7 s, không báo; vặn 0/3; kéo 0/3.
  - Lần 1 chạy lại V2.0 (`lan_3/phat_lai/`): giữ yên 3 lần báo (91,3 s gel trôi; 231,9 và 233,2 s quanh cú xoay giật); vặn 3/3 sau 4,07 / 2,70 / 1,53 s; kéo 3/3 sau 0,53 / 0,30 / 1,23 s; 153/154 marker.
  - Lần 2 chạy lại V2.0 (`lan_4/phat_lai/`): giữ yên 148,7 s, 1 lần báo (705,5 s, đuôi pha vặn); vặn 3/3 sau 1,73 / 1,47 / 1,87 s; kéo 3/3 sau 2,23 / 2,03 / 2,10 s; 154/155 marker.
  - Lần 2 lúc chạy trực tiếp (`lan_4/tom_tat.txt`): 6/6, giữ yên 2 lần báo (thêm 692,9 s lúc bắt đầu ấn thêm); 29,2 frame/s kèm giao diện.
- Cảm biến 2 (CAM 2, `calib_gel2.json`; lúc thử trượt dùng calibration và ngưỡng 0,88 trước khi thay đèn LED), chạy trực tiếp: `thu_truot/ket_qua/cam2_lan_1` (đủ quy trình 3 vòng; vòng 1 quên bấm phím giữ yên trước khi vặn): giữ yên 71,8 s không báo; vặn 2/3 (1,01; 1,28 s; lần 3 góc xoay chỉ 0,16°, điểm 0,58); kéo 3/3 (1,44; 1,77; 1,25 s); 150–151/151 marker. `thu_truot/ket_qua/cam2_lan_3` (chỉ vặn): vặn 3/3 (1,20; 0,96; 1,59 s), giữ yên 47,1 s 2 lần báo (19,7 s xoay ~0,5° trong 0,3 s; 36,5 s lúc bắt đầu ấn), 149/149 marker. `cam2_lan_2` thao tác lệch phím, không dùng.
- Ngưỡng V2.0 chọn bằng lưới 640 tổ hợp trên vị trí marker trích từ video lần 1. Trích lại bằng `calib_gel.json` hiện tại: tổ hợp đang dùng 6/6, 3 lần báo nhầm; tốt nhất 2 lần (24 tổ hợp); không có bộ chặn ấn tốt nhất 7 lần. Số mô tả ở mục thuật toán (cả lưới 0,5–1,3 px, dưới ngón 4,5–8 px khi kéo; giãn nở 0,010–0,014 khi ấn, < 0,003 khi kéo, vặn vượt 0,004 ở 0,3 % frame) cũng tính trên dữ liệu trích này.

## Phát hiện mất vật (V2.1)
Lúc gõ `C` (ngón còn mở), mỗi ngón lưu mốc nghỉ; lúc chốt tham chiếu ghi mức biến dạng do vật (phân vị 90 độ dời so với mốc nghỉ). Trong lúc giữ (trừ lúc đang siết), mỗi frame: nếu mọi ngón có độ dời < 35 % mức lúc kẹp và < 0,6 px liên tục 0,3 s (`LOST_RATIO`, `LOST_MAX_PX`, `LOST_HOLD_S`) -> in `[HYBRID] MAT VAT`, gửi `O` (firmware gửi `STATE,IDLE`, mở hết). Bắt được cả lúc rút vật từ từ rồi rơi, không cần có báo trượt. Lý do: fail safe firmware chỉ kiểm tra khi động cơ quay > 0,4 vòng lúc siết; vật bị kéo ra trước lần siết ở lực nhỏ (PWM < 160) thì ngón không nhúc nhích. Thử trực tiếp `chay_mode_c/ket_qua/lan_3`: quả cân 200 g rút dần tới khi rơi -> `MAT VAT` 2,1 s sau lần siết cuối, mở hết. Kiểm chứng bằng chạy lại `chay_mode_c/ket_qua/lan_1` (bản V2.0 lúc ghi chưa có bước này): suốt lúc giữ vật không báo nhầm; vật bị kéo ra 249,0–249,5 s, nhận ra lúc 250,61 s.

## Chế độ C của firmware

`C <N> <mm>`: kẹp như `F` với lực/bề rộng người dùng nhập, rồi chương trình này sửa sai.
Chỉ ở chế độ C firmware mới gửi `STATE,HOLD` (chốt tham chiếu sau 0,5 s), `STATE,IDLE`/`STATE,NOT_HOMED`
(bỏ tham chiếu), `SQZ,START`/`SQZ,END` (đang siết lại sau báo trượt; chế độ C không siết định kỳ); chương trình gửi `T` khi báo trượt -> firmware tăng 0,5 N.
Fail safe: siết lại mà 2 ngón đóng về khe hở 0 (vật tuột), hoặc đã ở lực tối đa mà vẫn báo trượt -> thoát C (`STATE,IDLE`), mở hết như `O`, về idle.
Lúc kẹp (`C` và `F`): chạy nhanh tới gần bề rộng khai báo mà bị chặn -> `ERR,VAT QUA KICH CO`, mở hết; tiến vào tới khe hở 50 % bề rộng khai báo mà chưa chạm vật (vd. khai báo 40 mm -> dừng ở 20 mm), hoặc kẹp xong mà bề rộng <= 50 % -> `ERR,CHUA GAP DUOC VAT`, mở hết. `khong co vat (2 ngon cham nhau)` (chế độ không biết bề rộng) giờ cũng mở hết.
Firmware xử lý Backspace (xoá ký tự trước) và bỏ qua mã phím ESC/mũi tên, nên gõ tay trong miniterm `--echo` an toàn.
Hạn chế: gắp lệch làm vật lắc lư -> báo trượt liên tục, lực tăng tới lực lớn nhất tại độ mở đó (vật giòn có thể vỡ).
`F`, `G`, `W` dành cho hai ngón cứng, không gửi các dòng trên.

## Chạy

```bash
systemctl --user status imx219-stream     # luồng camera
python3 calib_gel_grid/calib_gel_grid.py # calibration lại (gel nghỉ, không chạm)
./thu_truot/thu_truot.sh                  # thử trượt bằng ngón tay
./chay_mode_c/run_tactile.sh --port /dev/ttyACM0   # nối gripper_grip; gõ  C <N> <mm>  (vd. C 2 30) ở console
python3 thu_truot/phat_lai_thu_truot.py thu_truot/ket_qua/lan_3 thu_truot/ket_qua/lan_3/phat_lai
```

### Hai ngón tactile

Offset $D_0$ của bộ má kẹp (lệnh `Z` của `gripper_grip`): home với hai ngón cứng, thay má kẹp (không tắt nguồn, worm tự hãm giữ vị trí), gửi `Z`: cơ cấu đóng về điểm 0 encoder rồi dừng và in `ZERO,...,D_co_cau=...`. Đo khe hở thật g giữa hai mặt ngón: offset = D_co_cau - g -> gửi `M2 <offset>` và sửa `OFFSET_TACTILE_MM` trong firmware. Gửi `O` để mở ra.

Gripper giờ có hai cấu hình: hai ngón cứng, hoặc hai ngón tactile (mỗi ngón một camera IMX219, CSI0 và CSI1).

```bash
# 1. Gắn camera thứ hai, chuyển service sang bản hai camera (một tiến trình gst, cổng 5000 và 5001), rồi reboot
cp camera/imx219-stream-2cam.service ~/.config/systemd/user/
systemctl --user disable imx219-stream && systemctl --user enable imx219-stream-2cam && sudo reboot
# 2. Calibration từng ngón (gel nghỉ)
#    (cổng 5000 = CSI0, 5001 = CSI1; ngón nào cắm cổng nào cũng được, chay_mode_c.sh tự ghép file calibration theo ảnh)
python3 calib_gel_grid/calib_gel_grid.py --source jetson::<cổng ngón 1> --out calib_gel.json              # -> calib_gel_grid/ket_qua/calib_kiem_tra.jpg
python3 calib_gel_grid/calib_gel_grid.py --source jetson::<cổng ngón 2> --thr 0.92 --out calib_gel2.json  # -> calib_gel_grid/ket_qua/calib_kiem_tra2.jpg
# 3. Chạy hai ngón
./chay_mode_c/chay_mode_c.sh
```
Ngón nào báo trượt cũng gửi `T`; ngón kia báo trong 0,5 s sau đó thì không gửi thêm. Log: `log.csv` (ngón 1), `log2.csv` (ngón 2); video gốc `raw.mjpg`, `raw2.mjpg`.
Bỏ `--camera2` thì chạy một camera như cũ. Quay lại một camera: bật lại `imx219-stream`, tắt `imx219-stream-2cam`, reboot.

## Quy trình vận hành (một camera; với hai ngón tactile xem mục trên)

1. **Bật Jetson.** Tự đăng nhập desktop, service camera tự chạy (`systemctl --user status imx219-stream`).
   Chương trình báo không kết nối được luồng camera / service báo `NvBufSurfaceFromFd Failed` -> khởi động lại Jetson
   (L4T R35.6.4 + IMX219: chỉ phiên Argus đầu tiên sau khởi động lấy được ảnh; service đặt `Restart=no` vì lý do này).
2. **Calibration camera** (mới lắp cảm biến, hoặc camera/gel bị xê dịch): gel không chạm vật, `python3 calib_gel_grid/calib_gel_grid.py`.
   Đạt khi gán được >= 85 % marker (144/169) và trên `calib_gel_grid/ket_qua/calib_kiem_tra.jpg` marker nằm trên giao điểm lưới xanh.
3. **Nối gripper:** cáp USB OpenRB-150 -> Jetson (`/dev/ttyACM0`), cấp nguồn động cơ.
4. **Chạy:** `./chay_mode_c/run_tactile.sh --port /dev/ttyACM0` (thêm `--log <thư mục>` để ghi log, `--record` để ghi video gốc).
   Chương trình kết nối luồng camera (`127.0.0.1:5000`), nạp `calib_gel.json`, tìm marker, mở Serial 115200. Firmware mới cấp nguồn thì hỏi bộ ngón (gửi `M1`/`M2`) rồi tự home sau 3 s; đang chạy sẵn thì giữ nguyên trạng thái (mở cổng không khởi động lại OpenRB-150).
5. **Kiểm tra trước khi kẹp:** trạng thái `WAIT_FOR_CLAMP`, số marker gần đủ (các lần thử: 156–157). Thiếu nhiều -> bấm `r` khi gel không chạm vật.
6. **Kẹp:** đặt vật, gõ `C <N> <mm>` trong terminal. Firmware kẹp như `F`, gửi `STATE,HOLD`; sau 0,5 s giao diện chuyển `STABLE`.
7. **Giữ vật:** mỗi lần báo trượt terminal hiện `>> T`, rồi `SQZ,START` / `SQZ,END`. Fail safe: firmware in `ERR,FAILSAFE ...`, mở hết, gửi `STATE,IDLE`.
8. **Nhả:** `R` (mở thêm 10 mm) hoặc `O` (mở hết) -> `STATE,IDLE`, chương trình bỏ tham chiếu.
9. **Thoát:** `q` trong cửa sổ ảnh.

Phím trong cửa sổ ảnh: `r` tìm lại marker, `s` chốt tham chiếu bằng tay, `q` thoát; khi có `--log`: `1`–`4` đánh dấu pha
(giữ yên / vặn / kéo / nhấc tay, phím 4 bỏ tham chiếu như `STATE,IDLE`), `p` lưu ảnh cửa sổ.
`log.csv`: t, status, score, translation_px, rotation_deg, drift_px, pts_alive, pts_total, slip_events, is_slip, phase
(dòng `KEY_S`/`KEY_R`/`SNAP_nn` đánh dấu lần bấm phím). Terminal: `<<` dòng firmware gửi lên, `>>` dòng gửi xuống.

## Video

Mặc định chương trình không ghi video. Mọi lần chạy có `--log <thư mục>` ghi `terminal.log` (mỗi dòng console kèm thời điểm)
và `log.csv`; thêm `--record` thì ghi thêm video gốc (`raw.mjpg`, khoảng 1,5 GB/phút) và ảnh cửa sổ (`gui.mjpg` + `gui.ts`, khoảng 2 MB/s).
Công cụ quay màn hình và ghép video trình chiếu (`quay_man_hinh.sh`, `ghep_video.py`) và các script vẽ hình cho báo cáo
không nằm trong thư mục mã nguồn này (để ở `~/do_an_ngoai_ban_nop/cong_cu_bao_cao/`). Các công cụ kiểm tra không dùng trong báo cáo
(`xem_cam.py` xem camera, `do_net.py` lấy nét) để ở `~/do_an_ngoai_ban_nop/cong_cu_khac/`.
Cửa sổ Serial chọn bộ ngón (`M2` tự chạy `chay_mode_c.sh --thoat-khi-m1`, gõ lại `M1` thì tắt camera): `python3 ~/do_an/dieu_khien_gripper.py`.

Lỗi `NvBufSurfaceFromFd Failed`: reboot Jetson (chỉ phiên camera đầu tiên sau khởi động chạy được).
Video gốc khoảng 1,5 GB/phút.

