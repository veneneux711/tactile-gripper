# Thiết kế và điều khiển lực kẹp tay gắp song song hai ngón dẫn động bằng trục vít – bánh vít

Đồ án tốt nghiệp, ngành Kỹ thuật Robot, Trường Đại học Công nghệ – ĐHQGHN.
Sinh viên: Phạm Văn Bách (22027539). Cán bộ hướng dẫn: TS. Nguyễn Quang Định.

Gripper hai ngón song song (cơ cấu hình bình hành, trục vít – bánh vít tự hãm in 3D) dẫn động bằng Dynamixel XL430-W250-T
qua OpenRB-150. Lực kẹp điều khiển open-loop theo bảng calibration đo bằng loadcell. Gripper có hai cấu hình má kẹp:
hai ngón cứng, hoặc hai ngón tactile sensor (gel silicone có lưới 13×13 marker, camera IMX219, xử lý trên Jetson Orin NX)
để phát hiện trượt và tự tăng lực (chế độ C).

## Cấu trúc thư mục

| Thư mục | Nội dung | Chương trong báo cáo |
|---|---|---|
| `bao_cao/` | Báo cáo: `ĐATN_Phạm Văn Bách_K67.pdf`, mã nguồn LaTeX `main.tex` và hình `hinh/` (biên dịch bằng pdfLaTeX) | toàn bộ |
| `firmware/` | Chương trình Arduino cho OpenRB-150 (xem bảng dưới) | 3, 4 |
| `tactile/` | Phần mềm tactile sensor trên Jetson: luồng camera, calibration camera, phát hiện trượt, dữ liệu thử nghiệm. Hướng dẫn chi tiết: `tactile/README.md` | 5 |
| `python/` | Ghi log và xử lý số liệu calibration lực kẹp và đo thông số cơ khí; kết quả trong `calib_results/`, `test_results/` | 4 |
| `matlab/` | Mô hình lực kẹp theo góc và theo PWM, mặt lực F(PWM, khe hở) | 2, 3 |
| `slw_part/` | Thiết kế CAD SolidWorks: gripper (`dynamixel_ver_slw/`, lắp ráp `gripper dynamixel 6.SLDASM`) và tactile sensor (`tactile_slw/`, lắp ráp `Assem3.SLDASM`) | 2, 5 |

### firmware/

| Thư mục | Vai trò |
|---|---|
| `gripper_grip/` | Firmware chạy thực tế: home, điều khiển lực open-loop theo ba bảng calibration, bốn chế độ kẹp (`W`, `G`, `F`, `C`), giám sát nhảy răng, giao tiếp với chương trình phát hiện trượt, chọn bộ má kẹp (`M1`/`M2`), lệnh `Z` đo offset bộ má kẹp |
| `openrb150_grip_calib/` | Calibration lực kẹp theo PWM bằng loadcell, mỗi mức PWM đo độc lập như một lần kẹp |
| `gripper_test/` | Đo vận tốc đóng/mở, hành trình tới mechanical stop, độ lặp vị trí home bằng encoder |
| `HX711_Calib_OpenRB150/` | Calibration loadcell bằng quả cân chuẩn |

Biên dịch và nạp bằng Arduino IDE hoặc `arduino-cli` với board `OpenRB-150:samd:OpenRB-150` (thư viện Dynamixel2Arduino).
Lệnh của `gripper_grip` gõ qua Serial 115200 baud, gửi `?` để xem danh sách.

Khi khởi động, firmware chờ chọn bộ má kẹp rồi mới home: gửi `M1` (hai ngón cứng, offset 5 mm) hoặc `M2` (hai ngón tactile, offset 24 mm = 12 mm mỗi ngón, khe hở lớn nhất 66 mm). Khi đang chạy cũng dùng `M1` / `M2`; `M2 <mm>` nhập tạm offset tactile (mất khi tắt nguồn). Lệnh `M` của firmware đo kiểm `gripper_test` (mechanical stop) là firmware khác.
Kiểm tra offset một bộ má kẹp: chọn `1`, home với hai ngón cứng, không tắt nguồn, thay má kẹp, gửi `Z`, đo khe hở thật g bằng thước kẹp; offset = `D_co_cau` (firmware in ra) - g.

### python/

```bash
pip install pyserial numpy matplotlib
python log_and_fit.py <cổng>                        # calibration lực kẹp với openrb150_grip_calib (chạy trên Windows: dùng msvcrt)
python log_and_fit.py --file <raw_data.csv>         # chỉ fit và vẽ lại từ dữ liệu đã ghi
python log_test.py <cổng>                           # đo thông số cơ khí với gripper_test
```
Mỗi lần chạy tạo một thư mục kết quả gồm dữ liệu thô, bảng kết quả, bảng dán vào firmware và hình.

### tactile/

```bash
python3 calib_gel_grid.py                           # calibration camera (gel không chạm vật)
./run_tactile.sh --port /dev/ttyACM0                # phát hiện trượt, nối với gripper_grip; gõ  C <N> <mm>
./chay_mode_c.sh                                    # hai ngón tactile (tự ghép calibration theo cổng camera)
```
Dữ liệu thử nghiệm dùng trong báo cáo: `thu_truot/lan_3` (dữ liệu chọn ngưỡng, "lần 1" trong báo cáo) và `thu_truot/lan_4`
(kiểm chứng, "lần 2"), thử trên cảm biến đặt độc lập, gồm log và video gốc. Video gốc phát lại được bằng
`phat_lai_thu_truot.py`.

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
