# PHẦN HIỆU CHỈNH

Các việc còn mở, chưa đưa vào báo cáo. Báo cáo hiện đã ghi các điểm này là hạn chế (Mục 6.3) hoặc hướng phát triển (Mục 6.4), nên không bắt buộc làm trước khi nộp. Làm xong mục nào thì cập nhật báo cáo, slide, tài liệu hỏi đáp và zip Overleaf, rồi xoá mục đó khỏi file này.

> Lưu ý: các mục 1–N phía dưới được viết theo bố cục 6 chương cũ; từ phiên sửa 2026-12-01 báo cáo có 7 chương (kết quả đo ở Chương 6, kết luận ở Chương 7), nên số mục/bảng cũ cần dò lại khi làm.

Bản cũ của file này (các mục đã xong hoặc đã bỏ) và các lần đo D = 62,3 mm, chương trình V1.7: `~/đồ án - không dùng/can_hieu_chinh_cu_2026-11-30/`.

## 1. Đo lại vận tốc với hành trình hiện tại

- **Vì sao:** `firmware/gripper_test/gripper_test.ino` hiện mở tới D = 90 mm (khe hở 85 mm). Số liệu trong báo cáo lấy từ `python/test_results/2026-11-11_170714`, đo khi firmware còn giới hạn D = 85 mm (khe hở 80 mm).
- **Cần làm:**
  1. Nạp `gripper_test`, gửi lệnh `T`, ghi lại bằng `python3 python/log_test.py`.
  2. Thay số trong Bảng 4.6 và Hình 4.10. Sửa chú giải "khe hở 80→3 mm" thành "85→3 mm".
  3. Cập nhật các con số 2,45 s, 33,6 mm/s và 6–34 mm/s ở Mục 2.4, Mục 4.12, Bảng 6.1, Mục 6.2 và slide.

## 2. Kiểm chứng tải trọng gắp bằng tải thật

- **Vì sao:** con số 0,25–0,7 kg ở Mục 6.1 và Bảng 6.1 hiện mới tính từ lực kẹp theo công thức (6.1), giả định μ = 0,25–0,5.
- **Cần làm:**
  1. Gắp vật có khối lượng biết trước (hoặc treo thêm tải) ở vài mức lực.
  2. Ghi khối lượng lớn nhất giữ được với má nhựa, và với má tactile nếu thử.
  3. Thay phần "tính từ lực kẹp" bằng số đo.

## 3. Tách nguyên nhân tổn hao tăng theo độ mở

- **Vì sao:** tại D = 63,2 mm, lực thấp hơn dự báo 1/cos α 9–20%. Các nguyên nhân nêu ở Mục 4.8 mới là giả thuyết, vì mỗi độ mở đo bằng một ngón in khác nhau.
- **Cần làm:**
  1. Calibrate nhiều độ mở bằng cùng một ngón, dùng miếng đệm giữ cố định điểm tì.
  2. Tách ảnh hưởng của ngón, độ mở và vị trí răng.
     - Hướng người dùng đề xuất (2026-12-01): điểm tì lệch tâm khi ngón dài thêm. Lệch dọc phương kẹp không đổi lực (định luật 3, hai ngón đối xứng qua bánh vít); lệch theo chiều cao / dọc ngón tạo mô-men lật -> tăng ma sát chốt + sai số loadcell lệch tâm. Dữ liệu lần 5 không đơn điệu theo D (43,2 cao hơn luật, 53,2 / 63,2 thấp hơn) nên chưa phải nguyên nhân chính. Thử: cùng D, dời điểm tì (cần miếng đệm hoặc ngón in có điểm tì lệch ±10 mm), đo PWM 200/240/280 × vài lần.
  3. Nếu kết quả ổn, cập nhật CAL_D / CAL_F trong `firmware/gripper_grip/gripper_grip.ino`, Mục 4.7, Mục 4.8 và Mục 6.3.

### 3a. Bảng D = 33,2 mm (đã đo, CHƯA đưa vào báo cáo / firmware)

- **Dữ liệu:** `python/calib_results/2026-12-01_123031` (lần 1) và `2026-12-01_144305` (lần 2), ngón D0 = 3 mm + loadcell, 3 lượt PWM 60–300.
- **Hiện tượng:**
  1. PWM 140–180: lần 2 thấp hơn lần 1 14–16 % (~1,2 N), trong khi SD trong một lần chỉ 0,05–0,2 N -> dải quanh PWM 160 (vừa thắng ma sát nghỉ) không lặp giữa các lần.
  2. PWM ≥ 240: hai lần khớp ≤ 1 %, thấp hơn bảng D 23,2 quy đổi bằng 1/cos α (+2,3 %) chỉ 1–7 % -> bản thân 33,2 gần đúng luật; bất thường thật là D 23,2 và 33,2 cùng bão hoà ~14 N còn D 43,2 vẫn tăng tới 18 N (luật chỉ dự báo +5,7 %).
  3. Present Load như nhau ở mọi D (27–33 % tại PWM 240–300); lực tỷ lệ với độ vượt điểm chạm (~33–37 N/vòng) ở mọi D; ở D 23,2/33,2 motor ngừng tiến sau PWM 260 (0,41 -> 0,43 vòng), ở D 43,2 tiến tới 0,49 vòng -> momen tăng thêm bị giữ lại trước loadcell.
- **Đối chứng:** đo lặp ở D 43,2 (`2026-12-01_125645` và `2026-12-01_151154`, lần 2 ghi nhầm 53,2, đã phân tích lại) khớp ±4 % ở mọi PWM 80–300, kể cả dải 140–180 (−1 đến −4 %) -> độ không lặp 14–16 % chỉ thấy ở D 33,2.
- **Đã loại trừ:** chạm ngoài loadcell (lệnh `g` của openrb150_grip_calib ép PWM 300, giữ 13,9 N, kiểm tra bằng mắt + giấy: không có chỗ chạm nào khác).
- **Giả thuyết còn lại:** ma sát bộ trục vít – bánh vít thay đổi theo vị trí ăn khớp (bánh vít in 3D lệch tâm / mòn không đều; vùng D nhỏ dùng nhiều nhất nên mòn nhiều nhất).
- **Cần làm:**
  1. Tháo loadcell, chạy tự do ở PWM thấp cố định, ghi vận tốc theo vị trí cả hành trình; vận tốc tụt ở vùng D 20–35 mm -> xác nhận.
  2. Nếu xác nhận: đưa bảng 33,2 (trung bình 2 lần) vào CAL_D/CAL_F, nêu trong báo cáo là đặc tính bộ truyền in 3D và bảng trôi theo độ mòn; nếu không: tìm nguyên nhân khác trước khi dùng.

## 4. Trôi bảng calibration giữa các lần đo

- **Vì sao:** lần 4 thấp hơn lần 3 khoảng 4–10% mà chưa rõ nguyên nhân (Mục 4.7, Mục 6.3).
- **Cần làm:**
  1. Calibrate lại tại D = 23,2 mm sau một thời gian vận hành.
  2. So với lần 4, xem độ trôi có tăng theo độ mòn răng không.
  3. Đặt quy trình calibrate định kỳ nếu cần.

## 5. Chế độ C trên nhiều vật và trường hợp gắp lệch

- **Vì sao:** chế độ C mới thử với hai vật (quả cân 200 g, chai xịt 293 g). Khi vật bị gắp lệch và lắc lư, chương trình báo trượt liên tiếp và lực chỉ tăng (Mục 5.8, Mục 6.3).
- **Cần làm:**
  1. Thử chế độ C với thêm vật: nhẹ, dễ vỡ, trơn, nhiều hình dạng.
  2. Chọn lại ngưỡng trên dữ liệu kẹp vật thật thay cho ngón tay.
  3. Phân biệt dao động qua lại (hướng dịch chuyển đổi dấu) với trượt một chiều.
  4. Đặt lực tối đa theo vật.
  5. Cập nhật Bảng 5.8, Mục 6.1 và Mục 6.3.

## Tuỳ chọn: thử trượt lại cảm biến 2 sau khi thay đèn LED
`calib_gel2.json` đã thay bằng calibration sau khi thay đèn LED (ngưỡng 0,92, 155 marker, 0,072 mm; dữ liệu ở `kiem_tra_cam1_led_moi/`). Số liệu thử trượt cảm biến 2 trong báo cáo (8/9, 2 lần báo trong 119 s) đo với đèn và calibration cũ (ngưỡng 0,88). Hình học gel, tỷ lệ ảnh nắn (13,33 px/mm) và mọi tham số trượt không đổi; gel đứng yên 13 s với calibration mới: 158/158 marker, 0 báo, điểm lớn nhất 0,33 (ngưỡng 0,6). Nếu còn thời gian: `./thu_truot.sh --camera jetson --calib calib_gel2.json` một lần đủ quy trình để xác nhận.

---

# Phần còn lại theo nhận xét của thầy (phiên sửa ngày 2026-12-01)

Báo cáo đã được sửa phần làm được bằng dữ liệu, mã nguồn và log có sẵn. Các mục dưới đây cần đo thêm, cần số liệu từ CAD/hoá đơn, hoặc cần người thao tác; báo cáo hiện ghi chúng là "chưa kiểm chứng" hoặc nêu trong Hạn chế/Hướng phát triển (Chương 7). Số mục, số bảng dưới đây theo bố cục 7 chương mới.

## A. Cần số liệu từ CAD / tài liệu (không cần thí nghiệm)
1. **Bộ truyền — ĐÃ LÀM:** Bảng 2.2 (Michaud Chailly A1-673-20, bánh vít in rộng 12 mm, khoảng cách trục thực 25,5 mm), kiểm tra tự hãm gián tiếp, F_t2/F_a/F_r, ứng suất Lewis 13–15 MPa. **Còn thiếu:** độ bền uốn PET-CF theo hướng in (datasheet hãng nhựa) để ra hệ số an toàn; hệ số ma sát PET-CF có nguồn (không bắt buộc). B: FEM.
3. **Bản vẽ có kích thước:** bản vẽ lắp, hình phân rã, bản vẽ chi tiết trục vít, bánh vít, khâu dẫn, má kẹp, gá động cơ, ổ đỡ; dung sai. Xuất từ SolidWorks, đưa vào Mục 3.2 và phụ lục.
4. **Thông số in FDM** (vật liệu, hướng in, chiều cao lớp, infill, số lớp thành) cho từng chi tiết — không được ghi lại, cần nhớ lại/xem file slicer.
5. **BOM có mã, số lượng** (người dùng: KHÔNG ghi giá vì không nhớ chi phí silicone/thử nghiệm). Đã có: ổ bi 3×6×2,5 mm (MR63ZZ); cần số ổ bi dùng trên một tay gắp và danh sách vít/chốt. (động cơ, OpenRB-150, Jetson, camera, ổ bi, nhựa, silicone, LED...). Chỉ tiêu "chi phí" trong Bảng 6.x đang là "chưa đánh giá".
6. **Ngân sách công suất — ĐÃ LÀM theo quyết định người dùng:** Jetson lấy theo NVIDIA (10–25 W), LED COB 5 V nhà bán không ghi công suất → ghi "chưa đo". (Cũ:) dòng LED COB, công suất Jetson ở chế độ đang dùng, loại bộ nguồn 12 V (dòng định mức). Mục 3.1 hiện chỉ có số của động cơ.
7. **Kiểm tra DOI, phiên bản datasheet, ngày truy cập** của tài liệu tham khảo, nhất là 9 tài liệu mới thêm (chorley2009, dong2019, johnson1985, johnson2009, kamiyama2005, mao2007, monkman2007, yuan2015, zhang2020gear). Chưa đối chiếu với nguồn xuất bản; dong2019 và zhang2020gear chưa ghi trang.
8. **Đường dẫn chia sẻ mã nguồn/dữ liệu** (GitHub hoặc Drive có quyền truy cập) cho Phụ lục C.

## B. Thí nghiệm cơ khí và lực
1. **[Người dùng không làm lại — báo cáo giữ cảnh báo ngoại suy ở Mục 4.5]** Hiệu chuẩn lại cảm biến lực 0–25 N (5–7 mức, tăng/giảm, 3 chu kỳ; lưu số liệu thô; tính hồi quy, phần dư, tuyến tính, trễ, lặp, nhiễu điểm 0). Hiện K chỉ hiệu chuẩn tới 350 g (3,43 N), lực lớn hơn là ngoại suy (đã ghi ở Mục 4.5).
2. **Kiểm chứng độc lập lực đặt — ĐÃ ĐO (khe 23,2 mm, ngón cứng D0=3 mm, 6 mức × 5 lượt), đã vào báo cáo `sec:kiemchungluc`.** Kết quả: độ lặp ≤0,24 N, sai số −3% (2 N), −17/−25/−32/−19% (5/8/10/12 N), −2% (15 N); RMSE 1,85 N. CẦN: hiệu chuẩn lại bảng (lần 5) với bộ ngón/gá hiện tại rồi chạy lại V; thử V ở độ mở khác khi in xong ngón. Phát hiện phụ: biến dạng khi ép windup(p)=0,0006+0,002094p vòng (đo với ngón 3 mm, D=23,2 mm cơ cấu), đã bù trong firmware (chưa nạp, chưa kiểm W lại); CẦN kiểm tra lại với bộ ngón 5 mm bằng vật biết bề rộng (G ở 2/5/10 N). Bộ ngón 3 mm: độ mở cơ cấu đo 89,2 vs firmware 89,8 -> bù home 0,285 vòng dùng được. Người dùng có thể thay ngón cho D = 23,2/33,2/43,2/53,2/63,2 mm (cơ cấu) -> hiệu chuẩn lại các bảng (23,2 / 43,2 / 53,2 / 63,2 dùng cho báo cáo; 33,2 để riêng ở Mục 3a). Dữ liệu: python/kiem_chung_results/2026-12-01_114511. (Cũ:) 2, 5, 8, 10, 12, 15 N tại vài độ mở, 3–5 lần/điểm, đo lực khi ép và sau tắt PWM; báo e, MAE, RMSE, bias, SD, max; đồ thị F_đo theo F_đặt với y = x. Không dùng dữ liệu lập bảng.
3. **Thêm độ mở** D = 10, 30, 50, 70, 80 mm nếu gá cho phép.
4. **Lực với ngón xúc giác — làm được: cảm biến lực bên ngón cứng, ngón xúc giác bên kia (M2 14.5), dùng lệnh V.** Hiệu chuẩn/kiểm chứng lực với hai ngón xúc giác (≥ 3 mức lực × 3 độ mở). Hiện mọi lực ở chế độ C là lực đặt theo bảng ngón cứng.
5. **Lực giữ theo thời gian — firmware ĐÃ VIẾT (lệnh Y); chưa chạy.** F(t) tại 5, 10, 15 N: 10 s, 30 s, 60 s, 5 phút, 10 phút; 3 lần; ngón cứng và ngón xúc giác.
6. **Đo vị trí má kẹp — ĐÃ ĐO (bộ ngón cứng, không tải), đã vào Mục 6.x `sec:vitri`.** Phát hiện vị trí gốc lệch: khi home động cơ ép quá điểm chạm 0,285 vòng (5,1° ở khâu dẫn), khe hở báo lớn hơn thực 5–10 mm. Đã bù trong gripper_grip + gripper_kiem_chung (`HOME_WINDUP_TURNS_RIGID = 0.285`). Sau bù: RMSE 0,27 mm, max 0,50 mm, độ rơ < 0,3 mm, mép trên = mép dưới. Dữ liệu: python/test_results/vi_tri_2026-12-01_100403 (trước bù) và vi_tri_2026-12-01_102134_da_bu_home (sau bù).
   **Còn lại:** (a) đo phần quay quá khi home với BỘ NGÓN XÚC GIÁC (`HOME_WINDUP_TURNS_TACTILE` đang = 0, chưa bù; offset 24 mm cũng cần kiểm lại); (b) ĐÃ TRẢ LỜI: độ mở hiệu chuẩn đo bằng THƯỚC → bảng đúng, đã ghi vào báo cáo. Nếu bằng thước → bảng đúng, trước đây firmware tra bảng ở độ mở lớn hơn thực, nay đã khớp. Nếu từ encoder → nhãn bảng phải đổi sang độ mở thực (≈13,4 / 33,8 / 54,7 mm theo mô hình bù) và kiểm lại phần 1/cos α; (c) ĐÃ ĐO LẠI vận tốc + giới hạn cơ khí + độ lặp home sau bù (test_results/2026-12-01_105525; báo cáo + firmware N_PER_PCT 0.647/N_OFFSET 2.4 đã cập nhật); (d) bề rộng do lệnh W báo ở các thử nghiệm cũ với ngón cứng lớn hơn thực; (e) song song dưới tải chưa đo; [ĐÃ ĐO thêm: độ lặp má kẹp sau 5 lần home tại lệnh 30 mm: TB 30,00, SD 0,07, max-min 0,2 mm — test_results/lap_home_*; đã vào báo cáo] (f) cập nhật hỏi đáp khi chốt báo cáo (người dùng: không cập nhật hỏi đáp theo từng thay đổi).
7. Ghi lại khi đo: nhiệt độ môi trường, tần số lấy mẫu HX711 (chân RATE của module).
8. **Cân và đo kích thước cấu hình hai ngón xúc giác.**
9. B: phân tích độ trôi 4–10 % giữa lần 3 và 4; thử độ bền theo chu kỳ.

## C. Thí nghiệm cảm biến xúc giác và chống trượt
1. **[Chỉ làm thủ công được]** Kiểm chứng dịch chuyển marker bằng bàn dịch chuyển/mẫu chuẩn: 0,1; 0,2; 0,5; 1 mm, tăng/giảm, ≥ 3 chu kỳ (độ nhạy, sai số, lặp, trễ); độ trôi khi giữ tải lâu.
2. **Thí nghiệm có thời điểm trượt chuẩn:** cơ cấu tạo tải/bàn trượt + camera ngoài đồng bộ timestamp với log; 5–10 lần mỗi điều kiện (ấn pháp tuyến, tải tiếp tuyến dưới ngưỡng trượt, trượt tịnh tiến, trượt xoay, dao động, mất tiếp xúc). Đo độ trễ đầu–cuối (trung vị, P95, max).
3. **Đối chứng A/B/C** (lực thấp cố định / lực cao cố định / lực thấp + phản hồi trượt), cùng vật và thao tác, ≥ 5 lần mỗi phương án; tỷ lệ giữ, số lần rơi, số lần siết, biến dạng vật.
4. **Thêm vật:** cứng nhẵn, nhám, xốp mềm, cốc giấy, trụ, lệch tâm (3–4 nhóm); đo biến dạng vật mềm.
5. **Thử giới hạn mới của chế độ C trên vật** (đã thêm vào firmware, mới biên dịch): nạp `gripper_grip.ino` mới, thử `C <N> <mm> <Fmax>` với vật mềm, gắp lệch cho lắc lư; xác nhận dừng tăng sau 10 lần hoặc tại Fmax và in `WARN,KHONG_GIU_AN_TOAN`. Sửa câu "chưa thử trên vật" ở Mục 4.4, 5.6, 6.x khi xong.
6. B: so sánh bước 0,2 / 0,5 / 1 N; ablation từng thành phần thuật toán; số khung hình bị bỏ khi chạy hai camera; độ bền gel; thử mất camera, mất Serial, kẹt động cơ trên giá cố định.
