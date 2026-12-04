CÁC LẦN ĐO CẦN HIỆU CHUẨN LẠI (chưa dùng trong báo cáo / firmware)
Ngày tạo: 2026-11-12

2026-11-12_122212_D62.3_lan_dau
  Calib 3 lượt PWM 160-300 tại độ mở cơ cấu D = 62.3 mm (ngón thứ ba).
  Độ lặp kém: lệch giữa 3 lượt tới 1.15 N (điểm đầu lượt 1 chỉ 8.6 N).

2026-11-12_123434_D62.3_do_lai
  Đo lại cùng bố trí. Độ lặp tốt (0.06-0.14 N).
  Lực giữ (N), PWM 160..300: 11.21 11.93 12.76 14.30 15.42 15.55 16.11 16.78
  Thấp hơn dự báo 1/cos(alpha) từ bảng D = 23.2 mm từ 9 % đến 20 %.
  Động cơ quay chậm 1.8-3.4 rpm khi ép ở PWM 160 và 220 (cả 3 lượt), đứng yên ở 280-300.

Lý do để riêng:
  Mỗi độ mở đã đo bằng một ngón khác nhau, nên chưa tách được ảnh hưởng của độ mở
  khỏi ảnh hưởng của hình dạng ngón / vị trí điểm tì (ma sát chốt khi điểm tì xa thanh truyền).

Cần làm:
  Hiệu chuẩn lại D = 62.3 mm (và các độ mở khác) bằng CÙNG ngón gốc, dùng miếng đệm để giữ
  cố định vị trí điểm tì; nếu kết quả ổn, chép bảng lực giữ vào CAL_D / CAL_F trong
  firmware\gripper_grip\gripper_grip.ino và cập nhật báo cáo.
