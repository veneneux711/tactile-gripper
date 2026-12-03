# firmware/

Chương trình Arduino cho OpenRB-150. Mỗi chương trình một thư mục, chỉ chứa mã nguồn `.ino`.

Bo mạch không có bộ nhớ ghi file: firmware chỉ in số liệu qua Serial (USB, 115200 baud). Chương trình trên Jetson/máy tính
nhận dữ liệu và lưu vào thư mục `ket_qua/` đặt cạnh chính chương trình đó. Vì vậy thư mục `firmware/` không có `ket_qua/`.

| Firmware | Chương trình nhận dữ liệu | Kết quả nằm ở |
|---|---|---|
| `openrb150_grip_calib/` | `python/log_and_fit/log_and_fit.py` | `python/log_and_fit/ket_qua/` |
| `gripper_test/` | `python/log_test/log_test.py` | `python/log_test/ket_qua/` |
| `gripper_kiem_chung/` | `python/log_kiem_chung/log_kiem_chung.py`; `python/do_vi_tri/do_vi_tri.py` | `python/log_kiem_chung/ket_qua/`; `python/do_vi_tri/ket_qua/` |
| `gripper_grip/` | `tactile/chay_mode_c/` (chương trình phát hiện trượt, chế độ C); `python/do_vi_tri/do_vi_tri.py` | `tactile/chay_mode_c/ket_qua/`; `python/do_vi_tri/ket_qua/` |
| `HX711_Stream_OpenRB150/` | `python/hieu_chuan_loadcell/hieu_chuan_loadcell.py` | `python/hieu_chuan_loadcell/ket_qua/` |
| `HX711_Calib_OpenRB150/` | Serial Monitor (gõ lệnh tay, đọc hệ số K bằng quả cân) | không ghi file |

`gripper_grip` là firmware vận hành; các firmware còn lại chỉ dùng trên bàn đo.

Biên dịch và nạp: Arduino IDE hoặc `arduino-cli compile --fqbn OpenRB-150:samd:OpenRB-150 -u -p /dev/ttyACM0 <thư mục>`
(thư viện Dynamixel2Arduino). Gửi `?` qua Serial để xem danh sách lệnh của từng firmware.
