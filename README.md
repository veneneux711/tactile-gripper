# Thiết kế và chế tạo tay gắp robot tích hợp cảm biến xúc giác để phát hiện trượt khi gắp vật

Đồ án tốt nghiệp, ngành Kỹ thuật Robot, Trường Đại học Công nghệ – ĐHQGHN.
Sinh viên: Phạm Văn Bách (22027539). Cán bộ hướng dẫn: TS. Nguyễn Quang Định.

Gripper hai ngón song song (cơ cấu hình bình hành, trục vít – bánh vít tự hãm in 3D) dẫn động bằng Dynamixel XL430-W250-T
qua OpenRB-150. Lực kẹp điều khiển open-loop theo bảng calibration đo bằng loadcell. Gripper có hai cấu hình má kẹp:
hai ngón cứng, hoặc hai ngón tactile sensor (gel silicone có lưới 13×13 marker, camera IMX219, xử lý trên Jetson Orin NX)
để phát hiện trượt và tự tăng lực (chế độ C).

Bảng đối chiếu từng kết quả trong báo cáo với thư mục dữ liệu, phần mềm nhúng đã nạp, cấu hình cơ khí và ngày đo: [`BANG_DOI_CHIEU_DU_LIEU.md`](BANG_DOI_CHIEU_DU_LIEU.md).

## Chạy nhanh

```bash
python3 ~/do_an/dieu_khien_gripper.py            # thêm --record để ghi video khi dùng hai ngón tactile
```

Mở cửa sổ Serial tới `gripper_grip` (cổng `/dev/ttyACM0`). Gõ `M1` (hai ngón cứng) rồi các lệnh `G`, `F`, `W`, `R`, `O`…;
gõ `M2` (hai ngón tactile) thì chương trình tự chạy `tactile/chay_mode_c/chay_mode_c.sh` (hai camera, ghi log), gõ tiếp `C <N> <mm>` trong cùng terminal.
Đang bật camera mà gõ `M1` thì chương trình camera tự tắt và quay về cửa sổ Serial thường; `q` trên cửa sổ ảnh để thoát hẳn.
Trước khi home (sau `M1`/`M2`), kiểm tra giữa hai ngón không có vật.

## Cấu trúc thư mục

Mỗi chương trình nằm trong một thư mục riêng cùng tên; kết quả các lần chạy của chương trình đó nằm trong `ket_qua/` ngay bên cạnh (mỗi lần chạy một thư mục con, đặt tên theo thời gian hoặc `lan_N`).

| Thư mục | Nội dung | Chương trong báo cáo |
|---|---|---|
| `bao_cao/` | Báo cáo: `ĐATN_Phạm Văn Bách_K67.pdf`, mã nguồn LaTeX `main.tex` và hình `hinh/` (biên dịch bằng pdfLaTeX) | toàn bộ |
| `firmware/` | Chương trình Arduino cho OpenRB-150 (xem bảng dưới) | 3, 4 |
| `tactile/` | Phần mềm tactile sensor trên Jetson: `camera/`, `calib_gel_grid/`, `chay_mode_c/`, `thu_truot/`. Hướng dẫn chi tiết: `tactile/README.md` | 2, 3, 4 |
| `python/` | Ghi log và xử lý số liệu calibration lực kẹp và đo thông số cơ khí, mỗi script một thư mục (xem bảng dưới) | 3, 4 |
| `matlab/` | Mô hình lực kẹp theo góc và theo PWM, mặt lực F(PWM, khe hở) | 2, 4 |
| `slw_part/` | Thiết kế CAD SolidWorks: gripper (`dynamixel ver/`, lắp ráp `gripper dynamixel 6.SLDASM`, có bản vẽ `.SLDDRW`), vật thử (`test items/`: cốc, thanh đòn) và tactile sensor (`tactile_slw/`, lắp ráp `Assem3.SLDASM`) | 2 |
| `dieu_khien_gripper.py` | Cửa sổ Serial chọn bộ má kẹp `M1` / `M2` (mục Chạy nhanh) | Phụ lục |
| `archive/` | Số liệu, log, hình và kết quả của các lần đo, chạy thử và phiên bản cũ không dùng trong báo cáo (không gồm video); xem `archive/README.md` | không dùng |

### firmware/

| Thư mục | Vai trò |
|---|---|
| `gripper_grip/` | Firmware chạy thực tế: home, điều khiển lực open-loop theo ba bảng calibration, bốn chế độ kẹp (`W`, `G`, `F`, `C`), giám sát nhảy răng, giao tiếp với chương trình phát hiện trượt, chọn bộ má kẹp (`M1`/`M2`), lệnh `Z` đo offset bộ má kẹp |
| `openrb150_grip_calib/` | Calibration lực kẹp theo PWM bằng loadcell, mỗi mức PWM đo độc lập như một lần kẹp |
| `gripper_test/` | Đo vận tốc đóng/mở, hành trình tới mechanical stop, độ lặp vị trí home bằng encoder |
| `gripper_kiem_chung/` | Firmware đo kiểm (chỉ dùng trên bàn đo): kiểm chứng độc lập lực đặt (`V`), lực giữ theo thời gian (`Y`), đo bù biến dạng; dùng chung bảng lực với `gripper_grip` |
| `HX711_Calib_OpenRB150/` | Calibration loadcell bằng quả cân chuẩn |
| `HX711_Stream_OpenRB150/` | Đọc thô HX711 liên tục (`R,<ms>,<raw>`) cho `python/hieu_chuan_loadcell/hieu_chuan_loadcell.py` |

Biên dịch và nạp bằng Arduino IDE hoặc `arduino-cli` với board `OpenRB-150:samd:OpenRB-150` (thư viện Dynamixel2Arduino).
Lệnh của `gripper_grip` gõ qua Serial 115200 baud, gửi `?` để xem danh sách.

Khi khởi động, firmware chờ chọn bộ má kẹp rồi mới home: gửi `M1` (hai ngón cứng, offset 5 mm) hoặc `M2` (hai ngón tactile, offset 24 mm = 12 mm mỗi ngón, khe hở lớn nhất 66 mm). Khi đang chạy cũng dùng `M1` / `M2`; `M2 <mm>` nhập tạm offset tactile (mất khi tắt nguồn). Lệnh `M` của firmware đo kiểm `gripper_test` (mechanical stop) là firmware khác.
Kiểm tra offset một bộ má kẹp: chọn `1`, home với hai ngón cứng, không tắt nguồn, thay má kẹp, gửi `Z`, đo khe hở thật g bằng thước kẹp; offset = `D_co_cau` (firmware in ra) - g.

### python/

```
python/
├── log_and_fit/            log_and_fit.py, hinh_vn.py  + ket_qua/   hiệu chuẩn lực kẹp theo PWM (với openrb150_grip_calib)
├── log_kiem_chung/         log_kiem_chung.py           + ket_qua/   kiểm chứng lực đặt, lực giữ theo thời gian (với gripper_kiem_chung)
├── hieu_chuan_loadcell/    hieu_chuan_loadcell.py      + ket_qua/   hiệu chuẩn cảm biến lực 0–24 N (với HX711_Stream_OpenRB150)
├── log_test/               log_test.py                 + ket_qua/   vận tốc, hành trình bằng encoder (với gripper_test)
├── do_vi_tri/              do_vi_tri.py                + ket_qua/   khe hở má kẹp đo bằng thước cặp, độ lặp vị trí gốc
└── thu_tai/                ghi_serial.py               + ket_qua/   ghi log Serial có mốc thời gian (thử tải 0,5 kg, độ song song dưới tải; với gripper_grip)
```

```bash
pip install pyserial numpy matplotlib
python log_and_fit/log_and_fit.py <cổng>                  # calibration lực kẹp (chạy trên Windows: dùng msvcrt)
python log_and_fit/log_and_fit.py --file <raw_data.csv>   # chỉ fit và vẽ lại từ dữ liệu đã ghi
python log_test/log_test.py <cổng>                        # đo thông số cơ khí với gripper_test
```
Mỗi lần chạy tạo một thư mục trong `ket_qua/` của script đó, gồm dữ liệu thô, bảng kết quả, bảng dán vào firmware và hình.
`hinh_vn.py`: phông chữ tiếng Việt cho hình do `log_and_fit.py` vẽ (`log_test.py` dùng lại qua `../log_and_fit`).
Các script chỉ dùng để vẽ hình cho báo cáo không nằm ở đây.

### tactile/

```
tactile/
├── camera/            jetson_stream.py, imx219-stream*.service   (luồng camera; không có kết quả)
├── calib_gel_grid/    calib_gel_grid.py, ghep_calib.py, calib_gel.json, calib_gel2.json + ket_qua/ (ảnh calibration)
├── chay_mode_c/       chay_mode_c.sh, tactile_slip_detection.py, run_tactile.sh + ket_qua/lan_N
└── thu_truot/         thu_truot.sh, phan_tich_thu_truot.py, phat_lai_thu_truot.py, do_thoi_gian.py + ket_qua/lan_N
```

```bash
python3 calib_gel_grid/calib_gel_grid.py                  # calibration camera (gel không chạm vật)
./chay_mode_c/run_tactile.sh --port /dev/ttyACM0          # phát hiện trượt, nối với gripper_grip; gõ  C <N> <mm>
./chay_mode_c/chay_mode_c.sh                              # hai ngón tactile; log vào chay_mode_c/ket_qua/lan_N
```
Dữ liệu thử nghiệm dùng trong báo cáo: `thu_truot/ket_qua/lan_3` (dữ liệu chọn ngưỡng, "lần 1" trong báo cáo) và `thu_truot/ket_qua/lan_4`
(kiểm chứng, "lần 2"), thử trên cảm biến đặt độc lập (log). Thử chế độ C và đối chứng A/B/C: `chay_mode_c/ket_qua/lan_N`.

## Phần cứng

| Thành phần | Mô tả |
|---|---|
| Động cơ | Dynamixel XL430-W250-T, chế độ PWM, nguồn 12 V riêng |
| Bộ điều khiển | ROBOTIS OpenRB-150 |
| Bộ truyền | Trục vít 1 mối – bánh vít 20 răng, đều in 3D PET-CF |
| Cơ cấu kẹp | Hai cơ cấu hình bình hành, L = 57,15 mm, in 3D PLA |
| Loadcell (chỉ khi calibration) | Loadcell 10 kg + HX711 (DT → D4, SCK → D3) |
| Tactile sensor | Gel Solaris + marker Dragon Skin 10, cửa sổ acrylic, LED COB (5 V từ Jetson), camera IMX219 qua CSI |
| Máy tính nhúng | NVIDIA Jetson Orin NX, Python 3 + OpenCV |
