# PHẦN HIỆU CHỈNH (chưa làm xong, không đưa vào báo cáo chính)

Mỗi mục gồm: việc cần làm và đoạn LaTeX gốc đã gỡ khỏi bao_cao\main.tex (chép lại khi hoàn thành).

## 1. Hình cụm truyền động trong CAD

**Cần làm:** Chụp/xuất ảnh cad_truyen_dong.png vào bao_cao\hinh rồi chèn lại.

```latex
\begin{figure}[H]
  \centering
  \hinhanh{cad_truyen_dong.png}{0.75\textwidth}
  \caption{Bố trí cụm truyền động bên trong tay gắp}
  \label{fig:cadtd}
\end{figure}
```

## 2. Hình trục vít, bánh vít in 3D

**Cần làm:** Chụp ảnh worm_gear.jpg.

```latex
\begin{figure}[H]
  \centering
  \hinhanh{worm_gear.jpg}{0.6\textwidth}
  \caption{Trục vít và bánh vít in 3D (PETG) trước khi lắp ráp}
  \label{fig:worm}
\end{figure}
```

## 3. Hình tay gắp thực tế

**Cần làm:** Chụp ảnh gripper_thuc_te.jpg.

```latex
\begin{figure}[H]
  \centering
  \hinhanh{gripper_thuc_te.jpg}{0.6\textwidth}
  \caption{Tay gắp thực tế sau khi lắp ráp hoàn chỉnh}
  \label{fig:thucte}
\end{figure}
```

## 4. Hình bố trí loadcell

**Cần làm:** Chụp ảnh bo_tri_loadcell.jpg.

```latex
\begin{figure}[H]
  \centering
  \hinhanh{bo_tri_loadcell.jpg}{0.55\textwidth}
  \caption{Bố trí loadcell khi hiệu chuẩn lực kẹp}
  \label{fig:loadcell}
\end{figure}
```

## 5. Ảnh cảm biến silicone (Hình tactile, ô a)

**Cần làm:** Chụp ảnh tactile_sensor.jpg rồi trả lại hình 2 ô.

```latex
  \begin{minipage}{0.48\textwidth}\centering
    \hinhanh{tactile_sensor.jpg}{\linewidth}\\ \small (a) Cảm biến silicone có marker
  \end{minipage}\hfill
  \begin{minipage}{0.48\textwidth}\centering
    \hinhanh{slip_idle.png}{\linewidth}\\ \small (b) Giao diện: ảnh gel đã nắn phẳng (trái) và ảnh xám dùng tìm marker (phải)
  \end{minipage}
```

## 10. Chế độ F - ước tính thời gian kẹp (chưa đo)

**Cần làm:** Đo thời gian kẹp thực tế của lệnh F (ví dụ vật 40 mm từ vị trí mở hết) rồi ghi số đo thay cho ước tính.

```latex
 Ước tính từ các vận tốc đo được, với vật 40~mm từ vị trí mở hết thời gian kẹp giảm từ khoảng 7~s (toàn bộ ở 6~mm/s) xuống khoảng 2~s; thời gian này chưa được đo trực tiếp.
```

## 13. Chế độ 4: kẹp theo cảm biến xúc giác (lệnh C)

**Cần làm:** Chưa có má silicone. Khi có: cài chế độ C trong firmware, thử nghiệm, rồi đưa mục này lại.

```latex
  \item \textbf{Kẹp theo cảm biến xúc giác} (lệnh \texttt{C}): \emph{để trống}, dành cho má kẹp silicone (Chương~\ref{sec:slip}). Dự kiến: kẹp ở lực nhỏ nhất của bảng, chương trình xử lý ảnh chốt tham chiếu marker, khi báo trượt firmware tăng lực từng nấc 0,5~N; cơ chế tăng lực đã có trong vòng giữ vật, phần còn lại cài đặt khi có cảm biến.
```

## 14. Mục 7.2: Lắp cảm biến lên gripper và phối hợp với điều khiển lực

**Cần làm:** Chế tạo má kẹp silicone, kết nối chương trình xử lý ảnh với firmware, thử với vật thật.

```latex
\subsection{Lắp cảm biến lên gripper và phối hợp với điều khiển lực}
\label{sec:slipgripper}
\emph{Phần này chưa được thực hiện tại thời điểm viết báo cáo} (chưa có lớp silicone mềm để chế tạo má kẹp cảm biến). Phía firmware đã có sẵn cơ chế nhận tín hiệu trượt và tăng lực thêm 0,5~N mỗi lần (Mục~\ref{sec:dieukhien}); phần chế tạo má kẹp cảm biến, kết nối tự động giữa chương trình xử lý ảnh và bộ điều khiển, và thử nghiệm với vật thật sẽ được bổ sung khi hoàn thành.
```

## 15. Đánh giá định lượng cảm biến xúc giác

**Cần làm:** Đo độ trễ phát hiện, tỷ lệ phát hiện đúng/sai; hiệu chỉnh ngưỡng khi lắp lên gripper với vật thật.

```latex
Các thử nghiệm trên mới mang tính định tính và dùng ngón tay thay cho vật kẹp; độ trễ phát hiện và tỷ lệ phát hiện đúng/sai chưa được đo định lượng. Khi lắp lên gripper, lực ép do bộ truyền tạo ra và vật thật có độ cứng, hình dạng khác ngón tay, nên các ngưỡng có thể cần hiệu chỉnh lại.
```

## 16. Đo lại vận tốc với hành trình 85 mm

**Cần làm:** Chạy lại gripper_test (lệnh T) với giới hạn khe hở 85 mm, thay số trong Bảng vận tốc.

```latex
Tại thời điểm đo, giới hạn mở trong firmware còn đặt ở độ mở cơ cấu 85~mm (khe hở 80~mm); sau đó giới hạn được chỉnh thành khe hở 85~mm (cơ cấu 90~mm) và chưa đo lại, nên các thời gian ``hết hành trình'' dưới đây là cho đoạn khe hở 80 $\to$ 3~mm.
```

## 17. Nguyên nhân lệch luật cos - phép thử quyết định

**Cần làm:** Calib nhiều độ mở bằng cùng một ngón, dùng miếng đệm giữ cố định điểm tì; tách ảnh hưởng ngón / độ mở / vị trí răng.

```latex
Các nguyên nhân này chưa được tách riêng; phép thử quyết định là hiệu chuẩn nhiều độ mở bằng cùng một ngón, dùng miếng đệm để giữ cố định vị trí tì.
```

## 18. Kiểm chứng tải trọng bằng tải thật

**Cần làm:** Treo tải / gắp vật có khối lượng biết trước, ghi khối lượng lớn nhất giữ được với má nhựa (và má cao su nếu có).

```latex
0,3--0,8~kg (ước tính theo $\mu$, chưa đo tải thật) & Chưa kiểm chứng \\
```

## 19. Thử lại chương trình phát hiện trượt V1.7 trên cảm biến và qua Serial

**Cần làm:** Chạy `tactile/tactile_slip_detection.py` (V1.7: ghép blob theo ID, điểm xoay theo biến thiên thời gian, dịch chuyển tích luỹ so với frame lúc kẹp xong, phối hợp firmware qua --port) trên cảm biến thật, lặp lại ba thử nghiệm ấn / giữ yên / vặn xoay, chụp lại 3 ảnh `slip_ep.png`, `slip_stable.png`, `slip_slipping.png`; đo tốc độ frame thực tế (FPS); chạy với --port COM3 + firmware gripper_grip mới: G <N>, kéo vật từ từ, xem có gửi T, có SQZ,START/END, có chốt lại mốc và firmware có tăng lực không; thử kéo vật từng chút (trượt kiểu stick-slip) xem thành phần tích luỹ có báo không.

Khi xong: thay câu "Chương trình hiện tại chưa được thử lại trên cảm biến." và các số trong 3 gạch đầu dòng (s, tịnh tiến, góc xoay) ở mục "Kết quả thử nghiệm trên prototype"; bỏ ghi chú "(tốc độ frame thực tế của hệ chưa được đo)".
## 20. Kiểm chứng siết thêm khi báo trượt (lệnh T) bằng loadcell

**Cần làm:** Với firmware gripper_grip (bản có TACTILE_PWM_MIN / SLIP_MOVE_TICKS), gắn loadcell, kẹp bằng G ở lực ứng với PWM 160, 200, 240 tại D = 23,2 mm; mỗi mức gửi T 4-5 lần (cách nhau > 1 s), ghi lực loadcell sau mỗi lần và số tick motor nhích (dòng WARN "ngon khong nhich"). Cần thêm đọc HX711 vào gripper_grip hoặc chế độ thử trong openrb150_grip_calib.

Khi xong: đưa bảng "lực trước / sau mỗi lần T" vào Chương 9; sửa câu "mức lực thật sau khi siết lại từ trạng thái đứng yên chưa được đo bằng loadcell" (mục Lý do chọn open-loop); chỉnh SLIP_STEP_N / SLIP_MOVE_TICKS nếu cần; bỏ ý tương ứng trong Hướng phát triển > Điều khiển.
## 21. Phát hiện trượt V1.7 + quy tắc tăng lực khi trượt (CHƯA đưa vào báo cáo / folder đồ án)

Toàn bộ nằm trong `phat_hien_truot_V1.7_chua_kiem_chung\`:
- `tactile\tactile_slip_detection.py` (V1.7: ID marker + ghép blob mỗi frame, forward-backward, xoay theo biến thiên, dịch chuyển tích luỹ so với frame lúc kẹp xong, SlipSession, `--port`).
- `firmware\gripper_grip\gripper_grip.ino` (thêm: chỉ tăng lực khi PWM >= 160, nấc 0,5 N x2 tới 2 N nếu motor nhích < 4 tick, cooldown 1 s, không siết khi đã lực max, in SQZ,START/END và STATE,*). Biên dịch 64 276 byte.
- `bao_cao\main_co_phan_V1.7.tex`: bản báo cáo có đủ các đoạn đã viết (Chương 6 mục Giữ vật; đầu Chương 7 với thời gian mỗi nấc và điều kiện >= 10,5 N; Chương 7 phần theo dõi, thành phần tích luỹ, phối hợp firmware, Bảng tab:slipsynth và tab:stickslip, thử luồng Serial, đoạn Giới hạn; Kết luận; Hướng phát triển).
- `test_anh_tong_hop\`: synth_slip_test.py, synth_stickslip.py, synth_serial_flow.py (chạy từ chính folder này, tự import ../tactile).

Folder đồ án hiện giữ tactile V1.5 (bản đã thử bằng ngón tay) và firmware không có các quy tắc trên (63 612 byte); báo cáo mô tả đúng hai bản này.

**Khi thử xong trên phần cứng (mục 19, 20):** chép 2 file code về folder đồ án, lấy các đoạn tương ứng trong `main_co_phan_V1.7.tex` đưa vào main.tex, thay số liệu ảnh tổng hợp bằng số đo thật.
## Khác

- Calib D = 62,3 mm: xem README.txt trong thư mục này.
- Calib PWM 60-300 đã xong ở D = 23,2 và 42,3 mm (lần 3); các mục cú đá khởi động / lực dưới 10 N đã đưa về báo cáo.

## 22. Thông tin còn thiếu cho khung đồ án tốt nghiệp

**Cần làm:** main.tex đã chuyển sang class `report` (chương, tóm tắt, danh sách hình/bảng, tài liệu tham khảo, phụ lục), bìa ghi "ĐỒ ÁN TỐT NGHIỆP ĐẠI HỌC HỆ CHÍNH QUY". Chưa thêm vì cần thông tin của bạn: ngành học, cán bộ hướng dẫn (và đồng hướng dẫn nếu có), Lời cam đoan, trang phê duyệt, Lời cảm ơn, ngày ký.

**Khi có:** thêm dòng "Ngành: ..." và "Cán bộ hướng dẫn: ..." vào bìa; thêm các trang cam đoan / phê duyệt / cảm ơn trước \chapter*{Tóm tắt}.

## 23. Xác minh thông số Robotiq 2F-85 trích trong báo cáo

**Cần làm:** Mục "Thông số mục tiêu" trích 2F-85 theo [robotiq2f85] (trang sản phẩm 2F-85/2F-140): hành trình 85 mm, lực kẹp 20--235 N, tải 5 kg, vận tốc 20--150 mm/s. Khi kiểm tra trang web chỉ thấy ở dạng tóm tắt các số 85 mm, 20--235 N, 5 kg; bảng thông số 2F-85 trên trang không đọc được; **vận tốc 20--150 mm/s không thấy trên trang**. Cần đối chiếu với 2F-85 Instruction Manual (robotiq.com/support).

**Khi xong:** nếu số khác thì sửa trong main.tex; nếu dùng manual thì đổi mục [robotiq2f85] trong thebibliography thành manual (tên, phiên bản, URL).

## 24. Các việc chi tiết đã rút khỏi "Hướng phát triển" trong báo cáo

Báo cáo giờ chỉ giữ 5 hướng ngắn. Danh sách việc chi tiết trước đây:
- Động cơ: dùng dòng có cảm biến dòng điện, ví dụ XM430.
- Calibration: đo thêm D > 63,2 mm và D < 23,2 mm bằng khối đệm; đo lại sau khi bôi trơn chốt và với điểm tì giữa má kẹp; theo dõi mức giảm lực do răng mòn, calibrate lại định kỳ; kiểm chứng loadcell với tải > 350 g; đo vận tốc đóng/mở khi có tải.
- Tactile sensor: hoàn thiện kết nối tự động chương trình ảnh với firmware; tính thành phần xoay theo biến thiên thời gian (hiện tích luỹ so với tham chiếu); tự phát hiện lại marker bị mất; phát hiện trượt từng chút một và incipient slip; chuẩn hoá ngưỡng theo khoảng cách marker và thời gian thực; đánh giá độ trễ và tỷ lệ phát hiện đúng.
- Điều khiển: kiểm chứng lực của lệnh G tại nhiều độ mở bằng loadcell; đo lực sau mỗi lần siết thêm khi báo trượt (mục 20); hiệu chỉnh ngưỡng nhảy răng và chu kỳ siết lại khi dùng ngón silicone; thêm bù ma sát cho vùng lực nhỏ.

## 25. Tốc độ không tải XL430 ở 12 V: báo cáo ghi 57 vòng/phút, e-Manual có thể là 61

**Cần làm:** Mục "Bài toán phân tích vận tốc" ghi "tốc độ không tải của XL430-W250 là 57 vòng/phút ở 12 V" và tính ra Ḋmax ≈ 34 mm/s; Hình fig:vantoc vẽ đường lý thuyết với 57 vòng/phút. Theo bản tóm tắt trang e-Manual [xl430] (chưa đọc nguyên văn bảng): 57 vòng/phút là ở 11,1 V, còn ở 12 V là 61 vòng/phút; stall torque 1,4 N·m ở 11,1 V, 1,5 N·m ở 12 V. Cần mở bảng Specifications của e-Manual để xác nhận.

**Khi xong (nếu đúng là 61 ở 12 V):** sửa câu trên (ω ≈ 0,32 rad/s, Ḋmax ≈ 36,5 mm/s); vẽ lại đường lý thuyết trong hinh_v2_v_D.pdf / hinh_v3_v_pwm.pdf bằng log_test.py; sửa câu "thực tế động cơ quay 62 vòng/phút ... cao hơn giá trị danh định 57" ở mục kết quả vận tốc (khi đó số đo 62 gần khớp danh định 61).

**Cập nhật mục 23, 25 (đã xử lý):** báo cáo không còn trích thông số 2F-85 (theo quyết định của bạn, chỉ trích 2F-85 cho cơ cấu linkage), nên mục 23 không còn cần. Mục 25 đã làm: tốc độ danh định 61 vòng/phút ở 12 V, log_test.py RPM_NOLOAD = 61, hình vận tốc vẽ lại từ raw_data của test 2026-11-11_170714.

## 26. Thử V1.7 trên cảm biến thật (tiến độ mục 19)

- Lần 1 (thu_phan_cung_lan1): 35/35 marker, ~30 fps; không có đánh dấu pha nên không tách được báo đúng / báo nhầm.
- Lần 2 (thu_phan_cung_lan2, có phím pha 1-4): phát hiện lỗi báo nhầm khi giữ yên sau khi vặn (63% frame SLIPPING ở 312-319 s). Nguyên nhân: góc xoay ước lượng bằng RANSAC so với mốc lúc kẹp nhảy ~1 độ giữa các frame khi gel bị xoắn không đều, lớn hơn ngưỡng 0,87 độ của cửa sổ k = 1.
- Sửa: góc xoay trong từng cửa sổ k tính trực tiếp giữa hai frame bằng bình phương tối thiểu (Procrustes 2D) trên mọi marker hợp lệ (HybridSlipDetector._incremental_rotation). Test ảnh tổng hợp không đổi.
- Lần 3 (thu_phan_cung_lan3): 35/35 marker, 30 fps, 2 vòng ấn-giữ-vặn-giữ-kéo-giữ-thả. 6 lần báo trượt, cả 6 bắt đầu trong pha có chuyển động (vặn 2/2, kéo 2/2, nhấc tay 2/2); 0 lần báo mới trong 6 đoạn giữ yên (~75 s), góc xoay p95 khi giữ yên 0,03-0,38 độ. Thời gian từ lúc bấm phím pha tới lúc báo: vặn 0,80 / 1,11 s, kéo 0,39 / 1,06 s (gồm cả thời gian người bấm phím rồi mới thao tác, nên là cận trên).
- Hành vi tự về STABLE sau khi dừng xoay: giữ nguyên theo quyết định của bạn (hợp với vòng kín).
- Còn lại chưa thử: liên kết Serial với firmware (--port) và firmware V1.7 (mục 20); FPS đã đo được nên bỏ ghi chú "chưa đo".

## 27. Đã chuyển V1.7 (phần Python) vào thư mục đồ án

- `đồ án\tactile\tactile_slip_detection.py` giờ là V1.7 đã sửa góc xoay (bản thử lần 3); V1.5 chuyển sang `đồ án - không dùng\tactile_V1.5_da_thay_bang_V1.7\`; 4 ảnh slip_*.png của V1.5 chuyển sang `đồ án - không dùng\hinh_truot_V1.5\`.
- Báo cáo: chương phát hiện trượt viết lại theo V1.7 + Bảng tab:slipthu + Hình truot_v17_thu_nghiem.pdf (từ log lần 3) + ảnh GUI slip_gui.png (snap_01 lần 1).
- VẪN CHƯA KIỂM CHỨNG (chưa đưa vào báo cáo): phần Serial trong V1.7 (--port, SlipSession: STATE,HOLD / SQZ,START/END / gửi T) và firmware V1.7 trong folder này (mục 20). `main_co_phan_V1.7.tex` đã cũ (mô tả góc xoay RANSAC, số liệu ảnh tổng hợp) - chỉ dùng tham khảo phần Serial.
- Có thể chụp thêm ảnh ba trạng thái (ấn / giữ yên / vặn) bằng phím p với `--log` nếu muốn thay ảnh GUI.

## 28. Chuyển sang Jetson + camera IMX219, calibration nắn ảnh gel (V1.8, CHƯA thử trượt thật)

**Cần làm:**
- Thử trượt thật: giữ yên / vặn / kéo, dùng `--log` và phím 1–4, giống lần 3 của V1.7.
- Thử Serial với gripper_grip: `/dev/ttyACM0`. Chỉ nạp khi đã tháo loadcell.
- Kiểm tra service camera tự chạy sau reboot.
- Lấy thông số module IMX219 (ống kính, góc nhìn, nơi mua).

Code, README và số liệu nằm ở `tactile_jetson_chua_kiem_chung/`. Khi đã kiểm chứng:
- chép `tactile_slip_detection.py`, `jetson_stream.py`, `calib_gel_grid.py`, `calib_gel.json`, `run_tactile.sh` vào `~/do_an/tactile/`;
- sửa bảng `tab:phanmem`, bảng phần cứng (camera nội soi USB → IMX219 + Jetson), mục bố trí cảm biến (camera nội soi, LED, 6 cm → IMX219, LED vòng, 27 mm) và mục thuật toán (bước nắn ảnh);
- chèn đoạn dưới đây.

Đã đo, gel đứng yên:
- calibration 3 lần: 154–156/169 marker; sau nắn, lệch so với lưới đều 0,10–0,11 mm (chỉ nắn phối cảnh: 0,14–0,15 mm);
- theo dõi 156–157 marker ở 30 frame/s, xử lý 25 ms/khung;
- 60 s đứng yên: 0 lần báo trượt, điểm trượt cao nhất 0,04.

```latex
% --- Thay cho câu "Tự động xác định vùng gel" trong mục thuật toán (chờ kiểm chứng) ---
  \item \textbf{Nắn ảnh theo calibration:} lưới marker $13\times 13$ (bước 3~mm) của gel lúc không chịu tải được dùng làm mẫu calibration. Từ tâm các marker, chương trình ước lượng méo ống kính (hai hệ số méo xuyên tâm $k_1, k_2$) và tư thế camera so với mặt gel, rồi chiếu mỗi frame về mặt gel với tỷ lệ cố định 13,33~pixel/mm, tức khoảng cách giữa hai marker kề nhau là 40~pixel. Sau khi nắn, tâm marker lệch so với lưới đều trung bình 0,10~mm; nếu chỉ nắn phối cảnh mà không sửa méo ống kính, độ lệch là 0,15~mm.
  \item \textbf{Phát hiện marker:} ảnh được chia cho nền ước lượng bằng morphological closing để loại ảnh hưởng của chiếu sáng không đều; vùng có độ sáng tương đối dưới 0,82 được giữ lại nếu diện tích, tỷ lệ khung bao và độ lấp đầy phù hợp với một chấm tròn; tâm marker tính theo trọng số độ tối.
```

### 28b. Thử trượt bằng ngón tay trên V1.8 (lần 2) và hai sửa đổi sau đó (chưa thử lại trực tiếp)
Lần 1 (bỏ, không bấm phím pha) cho thấy lỗi nhận nhầm marker kề bên; đã sửa trong tracker (LK maxLevel 1, giới hạn bước 0,45 khoảng cách marker, xử lý hai ID trùng một chấm).
Lần 2, `thu_truot/lan_2/`, 235 s, 26,6 frame/s, 151–152 marker:
- vặn/kéo: phát hiện 4/4, báo sau 2,68 / 1,11 s (vặn), 1,32 / 1,80 s (kéo), tính từ lúc bấm phím pha;
- giữ yên 100 s: 1 lần báo; video cho thấy toàn bộ lưới dịch trung vị khoảng 2 px (0,15 mm) hai lần trong pha đó (giây 111 và 117), so với 0,2 px trong 10 s giữ yên ở vòng 2, tức ngón tay nhích thật (`vi_truot_117.jpg`);
- 1 lần báo khi đã nhấc tay (gel bật về, lệch 3,7 px so với tham chiếu, ảnh đứng yên).
Phát lại cùng video bằng `phat_lai_thu_truot.py`: cách cũ cho lại đúng 7 lần báo như lúc chạy thật. Hai sửa đổi:
1. bấm [4] (nhấc tay) bỏ tham chiếu, tương đương `STATE,IDLE` của firmware khi nhả vật;
2. sau khi báo trượt mà không siết, mốc tích luỹ chỉ đặt lại khi chuyển động đã dừng 1 s (tịnh tiến < 0,5 px, xoay < 0,1°), tối đa 6 s.
Kết quả phát lại sau sửa: 5 lần báo; hết lần báo khi nhấc tay; lần vặn ở vòng 2 còn 1 lần báo thay vì 2; vẫn 4/4; lần báo ở giây 117 vẫn còn (là chuyển động thật nên không chỉnh ngưỡng để bỏ nó). Cần một lần thử trực tiếp với code mới.

### 28c. ĐÃ ĐƯA V1.8 VÀO ĐỒ ÁN (mục 28, 28b xong)
Code ở `~/do_an/tactile/`, hai lần thử ở `~/do_an/tactile/thu_truot/lan_1`, `lan_2` (= "lần 1", "lần 2" trong báo cáo). main.tex đã sửa: bảng phần cứng, `tab:phanmem`, mục xử lý ảnh (nắn ảnh, dò marker, LK 1 tầng), mục "Phiên bản trước của cảm biến" (ngắn, như đồ án NMC làm với phiên bản trước của họ), kết quả, tóm tắt, kết luận, hạn chế, hướng phát triển. Đã bỏ trích dẫn đồ án NMC theo ý thầy.
Bỏ thay đổi "chờ chuyển động dừng mới đặt lại mốc" (mục 28b, ý 2): lõi giữ đúng như bản cũ.
Còn thiếu:
- ảnh chụp cảm biến mới (vỏ + camera + LED vòng) để đặt cạnh Hình `fig:cambien` (phiên bản trước);
- thông số module IMX219 (ống kính, góc nhìn) nếu muốn ghi vào bảng phần cứng;
- chưa biên dịch thử main.tex (Jetson chưa cài LaTeX), cần kiểm tra trên Overleaf.

### 28d. Calibration lại sau khi gắn cảm biến lên gripper (chưa đưa vào báo cáo)
`calib_gel.json` mới (calib cũ, dùng cho lần 1, lần 2, cất ở `~/đồ án - không dùng/calib_truoc_khi_gan/`):
- 159/169 marker gán được lưới, loại 10 điểm ngoại lai; ảnh nắn 773x664 px;
- sau nắn: 160 marker, lệch trung bình 0,126 mm, 95% dưới 0,48 mm, lớn nhất 0,69 mm; chỉ nắn phối cảnh: 0,177 / 0,51 / 0,86 mm;
- lưới đã vào giữa khung hơn (trước: hàng dưới cách mép 6 px).
Bốn lần chạy liên tiếp: lệch trung bình 0,120–0,128 mm (ổn định), nhưng f = 717–1018 px, k1 0,10–0,21 (1 góc nhìn nên f không xác định chắc; ảnh nắn vẫn như nhau).
Báo cáo (tóm tắt, mục nắn ảnh, kết luận) vẫn ghi số của calib cũ (0,10 mm; 95% dưới 0,28 mm; 784x661) vì lần 1, lần 2 chạy với calib đó. Khi thử trượt lại trên gripper với calib mới thì cập nhật cả số calib, Hình `fig:calibgel` và kết quả cùng lúc.

### 28e. Chế độ C (kẹp + sửa sai bằng tactile sensor) — đã viết, đã nạp, chưa thử với vật thật
Firmware `gripper_grip`: `C <N> <mm>` = kẹp như F rồi gửi `STATE,HOLD`; rời vật gửi `STATE,IDLE`/`STATE,NOT_HOMED`; siết lại gửi `SQZ,START`/`SQZ,END`; `T` từ Jetson -> +0,5 N. F/G/W không đổi, không gửi các dòng này. Bản trước khi sửa: `~/đồ án - không dùng/gripper_grip_truoc_mode_C.ino`.
Báo cáo đã có mục chế độ 4 + Bảng `tab:serialtactile`. Còn thiếu: kết quả thử chế độ C với vật thật (nhấc/kéo vật, số lần tăng lực, thời gian phản ứng); siết định kỳ 5 s ở chế độ C cũng đặt lại mốc tích luỹ mỗi 5 s (theo lõi gốc) -> trượt rất chậm có thể bị bỏ sót, xem khi thử (có thể tắt bằng K 0).
Thử chế độ C lần 1 (`~/do_an/tactile/thu_mode_c/lan_1/`, 236 s, video 6,6 GB): `C 6.54 29` -> firmware đo bề rộng 24,6 mm (nhập 29; gel nén + FINGER_OFFSET chưa đo lại), PWM 131, lực ~6,40 N; chốt tham chiếu 155 marker, ngưỡng tích luỹ 5,8 px. Kéo vật: WARNING 159,71 s -> SLIPPING 159,75 s (tịnh tiến 12–16 px, điểm 0,98) -> firmware siết (SQUEEZING) 159,90 s, tăng lên 7,04 N, ước tính giữ 6,92 N; sau đó không trượt nữa (1 lần WARNING 163,1–163,9 s, điểm max 0,49). Siết định kỳ 5 s: mỗi lần mù ~1,1 s (0,6 s siết + 0,5 s chờ) và đặt lại mốc tích luỹ.
Sau lần 1: tắt siết định kỳ ở chế độ C (firmware đã nạp; main.tex đã ghi). FINGER_OFFSET_MM vẫn 5,0 (chưa đo lại với ngón mềm). Cần thử lại chế độ C.
Thử chế độ C lần 2 (`thu_mode_c/lan_2/`, 259 s, 25,7 frame/s, video 8,7 GB; đã tắt siết định kỳ): `C 6 29` -> bề rộng đo 25,6 mm, PWM 126, ~5,94 N, chốt 159 marker (ngưỡng 5,9 px). Kéo vật tăng dần: 6 lần báo trượt (121,8 / 137,1 / 139,8 / 143,3 / 145,4 / 147,2 s), mỗi lần firmware siết sau 0,09–0,17 s, lực đặt 6,5 -> 9,0 N (ước tính giữ 6,52 / 6,71 / 7,28 / 7,81 / 8,49 / 8,95 N). Không còn SQZ định kỳ. Cuối cùng kéo mạnh làm vật văng ra; sau đó trạng thái STABLE tới khi gõ O (162,7 s): chương trình/firmware không nhận ra mất vật.
Thêm fail safe chế độ C (vật tuột khi siết lại / lực tối đa mà vẫn trượt -> thoát C, mở hết, idle): đã nạp, đã ghi main.tex, CHƯA thử.

### 28f. ĐÃ ĐƯA vào báo cáo: calibration sau khi gắn (28d) + hai lần thử chế độ C (28e)
Mục mới `sec:modecthu` "Thử chế độ C trên gripper" (Bảng `tab:modecthu`, Hình `fig:modecthu` = `hinh/mode_c_thu.pdf`, vẽ bằng `tactile/ve_hinh_mode_c.py`, ~7 phút vì chạy lại video). Tóm tắt, kết luận, hạn chế (2 ý), hướng phát triển đã sửa.
Phân tích lại video lần 2: vật rời ngón ở giây 148,0–148,4 (lưới bật từ −25 về −7 px), nằm trong 0,5 s chờ gel ổn định sau lần siết thứ 6 -> fail safe hiện tại cũng KHÔNG kích hoạt (không còn báo trượt; 9 N < ~15 N). Đã ghi đúng như vậy vào báo cáo.
Còn: lần 1 nhả bằng R hay O không rõ (ảnh terminal dừng trước) -> báo cáo ghi "nhả bằng lệnh".
Mục 7.1 vẫn ghi calib cũ (0,10 mm) cho hai lần thử bằng ngón tay: đúng, vì hai lần đó chạy với calib cũ.

### 28g. Viết chi tiết chương tactile sensor (đã đưa vào báo cáo)
Chương 7 viết lại: cấu tạo (sơ đồ nguyên lý tikz, không theo tỷ lệ), thu ảnh trên Jetson (pipeline, service, lỗi Argus), calibration camera (mô hình, quy trình 6 bước, Bảng tab:calibcam 2 lần, nhận xét f/t_z), xử lý ảnh + Bảng thời gian xử lý (đo lại 400 frame lan_2), phối hợp firmware (luồng, Bảng trạng thái, giao diện, log), Bảng tham số, quy trình vận hành. Bản trước: `không dùng/main_truoc_viet_chi_tiet_tactile.tex`.
CHƯA CÓ, cần người dùng cung cấp (không tự bịa): vật liệu và độ dày gel, cách làm marker, loại LED vòng/tấm khuếch tán, kích thước vỏ, ống kính/góc nhìn module IMX219, ảnh chụp cảm biến đã lắp trên gripper. Sơ đồ Hình fig:cautaotactile chỉ vẽ các phần đã biết (gel, LED + khuếch tán, camera, 27 mm).
Câu "tắt ee-mode để không tạo quầng quanh marker" là lý do thiết kế, chưa đo so sánh bật/tắt.

### 28h. Rút gọn chi tiết hệ thống trong chương tactile (người dùng duyệt)
Bỏ khỏi main.tex: địa chỉ cổng 127.0.0.1:5000, chi tiết systemd, đoạn lỗi Argus (còn một câu), mã FFD8/FFD9, phím tắt, cột log.csv, mục "Quy trình vận hành" (chỉ còn trong tactile/README.md). Thêm câu lý do không calibration bằng bàn cờ (vùng nhìn ~58x50 mm tại mặt gel, đặt bàn cờ vào mặt gel phải tháo gel). Bản trước: `không dùng/main_truoc_cat_chi_tiet_he_thong.tex`.

### 28i. Bổ sung trích dẫn (người dùng yêu cầu "viết vào cite")
Thêm 10 tài liệu: Shigley (công thức hiệu suất/tự hãm trục vít), HX711 datasheet, NVIDIA Accelerated GStreamer R35.6, OpenCV (Bradski 2000), Zhang 2000, Lucas–Kanade 1981, Bouguet 2000, Kalal 2010 (forward–backward), Mardia & Jupp 2000 (MRVL), Umeyama 1991 (Procrustes). Thêm \cite{xl430} cho Present Load. URL HX711 và NVIDIA đã kiểm tra mở được, nội dung khớp.
Không tìm được nguồn -> đã sửa câu thay vì bịa trích dẫn: thông số IMX219 (8 MP, 3280x2464, gộp 2x2) bỏ, chỉ còn quan sát thực tế; μ = 0,25–0,5 ghi "giả định, chưa đo"; η 40–50 % của bộ truyền thép/đồng ghi "giả định" (bỏ "giá trị thường gặp").
Lõi MRVL/đa thang thời gian xuất phát từ code cũ, KHÔNG cite đồ án NMC theo yêu cầu GVHD. Bản trước: `không dùng/main_truoc_them_cite.tex`.
Thêm gonzalez2018 (closing), burden2011 (bisection), umeyama cho similarity transform.

### 28j. Sửa chiếu sáng: LED COB gắn quanh thành trong hộp đế (người dùng xác nhận), bỏ 'LED vòng có tấm khuếch tán' (không đúng) ở main.tex (bảng phần cứng, mục cấu tạo, sơ đồ, mục phiên bản trước) và README. Nhóm firmware đổi tên 'calibration và đo kiểm'.

### 28k. Thêm Hình fig:camcad (hinh/cam_bien_cad.png, CAD người dùng gửi + chú thích): gel marker -> cửa sổ acrylic -> nắp -> hộp; LED COB trong hốc ở phần phình miệng hộp. Sơ đồ nguyên lý thêm lớp acrylic. Thứ tự lớp hiểu theo người dùng liệt kê từ trên xuống — cần người dùng xác nhận chi tiết trong suốt (wireframe) trên cùng là gel.
Thêm (4b) gá đỡ camera vào hình CAD + câu 'module camera được bắt lên gá đỡ bên trong hộp'.

### 28l. Thêm mục sec:chetaogel 'Chế tạo gel' (quy trình người dùng kể): Solaris trong (khuôn có trụ tạo lỗ) -> Dragon Skin 10 + pigment đen vào lỗ -> lớp DS10 trắng -> lớp DS10 đen ngoài cùng. Thông số vật liệu lấy từ Smooth-On (Solaris TB: 1:1, Shore 15A; DS10: 1:1, Shore 10A) và cite. Cần xác nhận: 'd10' có phải Dragon Skin 10 (bản Fast/Medium/Slow?), số 4,00 mm trên bản vẽ khuôn là gì, khuôn làm bằng gì, ảnh gel là trước hay sau khi đổ marker, loại pigment. Giải thích lọt sáng của pigment trắng (tán xạ, không hấp thụ) là vật lý chung, chưa có trích dẫn.
Xác nhận 28l: Dragon Skin 10 Medium; gel (Solaris) dày 4 mm; ảnh là sau khi đổ marker đen; pigment Smooth-On; lớp trắng và đen rất mỏng, tạo bằng nhúng nhẹ. Đã sửa trong main.tex. So danh mục tài liệu của đồ án NMC: không có tài liệu nào báo cáo dùng mà chưa cite (Li 2025, Li 2023, Zhang 2000 đã có; GelSight, PointNet, ResNet, Huber, Imada, Chen 2026 không dùng).
Thêm đoạn so với GelSight (cite Yuan 2017) trong 'Nguyên lý cảm biến': chọn marker vì chỉ cần phát hiện trượt, lực tính từ PWM theo bảng calibration.

### 28m. Giảm giọng văn khẳng định quá (người dùng: 'nghe cocky'): bỏ/sửa ~18 câu (GelSight 'không cần thiết', 'module thay thế dễ dàng', 'đảm bảo lực bám theo bảng', 'kiểm chứng' -> 'đối chiếu', 'khớp' -> 'gần với', 'rất tốt', 'tốt hơn nhiều so với yêu cầu', 'chạy đúng', 'chắc chắn đã trượt', 'Giới hạn thực sự'...). Bản trước: không dùng/main_truoc_giam_giong_van.tex.
28m (sửa lại): người dùng giữ 6 câu: module thay thế dễ dàng; closed-loop không cải thiện được độ chính xác; đẩy thẳng vào vùng nhảy răng; đảm bảo lực bám theo bảng; không gặp ba vấn đề trên; cần đổi vật liệu bánh vít. Văn phong: vừa đủ, không cocky, không tự hạ thấp kết quả.

### 28n. Hình fig:cambien thành 2 ảnh cạnh nhau: (a) phiên bản trước, (b) cảm biến hiện tại lắp trên gripper (hinh/cam_bien_tren_gripper.jpg, ảnh người dùng gửi). Mục Cấu tạo dẫn tới Hình cambien b. CẦN XÁC NHẬN: ảnh cho thấy mặt ngoài gel màu trắng, trong khi mục Chế tạo gel ghi lớp đen ngoài cùng.

## Bố cục mới theo quyển mẫu (thêm phần đầu, Mở đầu, Tổng quan, Kết luận chương, font Times)
- [x] (đã điền: Kỹ thuật Robot) Ngành: bìa chính, bìa phụ và trang Phê duyệt đang để chấm chấm. Điền tên ngành vào `\nganh` ở phần khai báo của main.tex (sửa một chỗ là đổi được cả ba trang).
- [x] Trang Phê duyệt: đã bỏ (Quy định trình bày ĐATN của trường không có trang này).
- [x] Lời cảm ơn: viết theo mẫu quyển của Đắc (người dùng đồng ý); bỏ đoạn cảm ơn bạn bè có tên riêng, có thể thêm tên người đã giúp.
- [x] Phạm vi (Mở đầu): "chưa lắp lên cánh tay robot" đúng (người dùng xác nhận).
- [x] Sơ đồ kết nối (Hình fig:ketnoi): người dùng xác nhận 12 V lấy từ nguồn riêng. Phần calibration đã tách sang Hình fig:ketnoicalib ở chương Calibration. (LED COB lấy 5 V từ Jetson: người dùng xác nhận, đã thêm vào sơ đồ.)
- [x] Chương Thiết kế CAD và chế tạo: đã thêm cách in (FDM cho chi tiết cơ khí, resin cho khuôn gel; theo yêu cầu không ghi tên máy), khối lượng 222 g, ảnh gripper thật và ảnh trục vít -- bánh vít (người dùng cung cấp).
- [x] Thông số in: bỏ, không ghi (người dùng: nhiều chi tiết, mỗi chi tiết một setting, không nhớ).
- [ ] Kích thước tổng thể gripper (dài × rộng × cao khi mở hết / đóng): chờ người dùng đo hoặc lấy từ CAD.
- [x] 222 g bao gồm bo OpenRB-150 (người dùng xác nhận); đã ghi rõ trong báo cáo.
- [x] Calibration ở độ mở lớn: người dùng xác nhận mọi lần đều dùng ngón in dài thêm, không chèn khối đệm. Đã sửa main.tex (bố trí, Bảng tab:coskiem, mục D3, nguyên nhân sai số) và file hỏi đáp. Các mục cũ nói "dùng miếng đệm" ở trên là kế hoạch cũ, không còn đúng.


## Kết quả thử chế độ C với 1 ngón cứng + 1 ngón tactile (đã gỡ khỏi main.tex)
Người dùng chuyển sang cấu hình 2 ngón tactile và sẽ thử lại chế độ C. Toàn bộ mục cũ (LaTeX nguyên văn) để dùng lại khi viết kết quả mới. Hình hinh/mode_c_thu.pdf và ve_hinh_mode_c.py vẫn giữ.
- [x] (đã thử: thu_mode_c/lan_1-3; kết quả mất vật + fail safe đã vào báo cáo) Thử lại chế độ C với hai ngón tactile (cần camera thứ hai, service imx219-stream-2cam, calib_gel2.json), ghi log + video gốc, viết lại mục này.
- [x] (lan_3: 16,5 frame/s mỗi ngón, p95 69 ms, kèm giao diện + ghi video; đã ghi báo cáo) Đo tốc độ xử lý thật khi chạy hai camera (thử bằng video ghi: chạy được, hai ngón xử lý song song; chưa đo với luồng camera thật).
- [x] Nguồn 5 V cho hai dải LED COB lấy từ Jetson (người dùng xác nhận).

```latex
\section{Thử chế độ C trên gripper}
\label{sec:modecthu}
Sau khi thử độc lập, tactile sensor được lắp thay một ngón của gripper, ngón còn lại vẫn là ngón cứng. Vị trí camera so với gel thay đổi khi lắp nên calibration camera được chạy lại (cột ``Lắp trên gripper'' của Bảng~\ref{tab:calibcam}). Bảng lực và độ mở $D_0$ vẫn là của hai ngón cứng.

Đã thử hai lần. Mỗi lần, vật được đặt giữa hai ngón, người thử gõ lệnh \texttt{C} với bề rộng nhập 29~mm, chờ chương trình chốt tham chiếu rồi cầm vật kéo ra khỏi gripper bằng tay; ở lần 2 lực kéo được tăng dần cho tới khi vật tuột. Lần 1 dùng firmware còn siết lại định kỳ mỗi 5~s; sau lần này siết định kỳ ở chế độ C được tắt (Mục~\ref{sec:chedo}). Cả hai lần đều chạy trước khi firmware có fail safe. Kết quả ở Bảng~\ref{tab:modecthu} và Hình~\ref{fig:modecthu}; các giá trị lực là ước tính của firmware từ bảng calibration của ngón cứng, chưa đo bằng loadcell.
\begin{table}[H]
\centering
\caption{Kết quả hai lần thử chế độ C trên gripper}
\label{tab:modecthu}
\small
\begin{tabular}{>{\raggedright}p{5.4cm}>{\raggedright}p{4.2cm}p{4.2cm}}
\toprule
 & \textbf{Lần 1} & \textbf{Lần 2} \\ \midrule
Lệnh & \texttt{C 6.54 29} & \texttt{C 6 29} \\
Bề rộng vật firmware đo & 24,6~mm & 25,6~mm \\
Lực giữ ước tính sau khi kẹp & 6,40~N (PWM 131) & 5,94~N (PWM 126) \\
Marker lúc chốt tham chiếu & 155 & 159 \\
Siết định kỳ & có, mỗi 5~s & không \\
Số lần báo trượt & 1 & 6 \\
Từ lúc báo trượt tới lúc bắt đầu siết & 0,15~s & 0,09--0,17~s \\
Lực đặt / lực giữ ước tính sau lần siết cuối & 7,04 / 6,92~N & 9,00 / 8,95~N \\
Kết thúc & vật không trượt thêm, nhả bằng lệnh & vật tuột khỏi gripper \\ \bottomrule
\end{tabular}
\end{table}
Ở cả hai lần, vòng phản hồi hoạt động như thiết kế: mỗi khi chương trình chuyển sang trạng thái trượt, firmware nhận \texttt{T}, tăng $F^{*}$ thêm 0,5~N và bắt đầu siết sau 0,09--0,17~s. Ở lần 1, vật trượt khoảng 18~pixel (1,4~mm) ở giây thứ 7 sau khi kẹp; sau một nấc tăng lực, vật không trượt thêm trong 52~s còn lại, điểm trượt chỉ một lần lên 0,49, dưới ngưỡng bật. Các dải xám đều đặn mỗi 5~s ở lần 1 là các lần siết định kỳ, mỗi lần chương trình không xét trượt khoảng 1,1~s; đây là lý do siết định kỳ được tắt ở chế độ C.

Ở lần 2, chương trình báo trượt sáu lần và lực đặt tăng từ 6,0 lên 9,0~N. Hàng giữa của Hình~\ref{fig:modecthu} cho thấy sau mỗi lần siết vật vẫn tiếp tục bị kéo: mỗi nấc chỉ thêm 0,5~N và mỗi lần siết kèm theo khoảng 1,1~s không xét trượt, nên khi lực kéo tăng nhanh hơn, lực kẹp không theo kịp. Vật rời ngón trong khoảng giây 28,8--29,2 sau khi kẹp, lúc lưới marker bật từ khoảng $-25$ về $-7$~pixel. Khoảng này nằm trong 0,5~s chờ gel ổn định sau lần siết thứ sáu, khi chương trình không xét trượt. Hết thời gian chờ, mốc tích luỹ được đặt lại trên trạng thái đã mất vật, nên chương trình báo ổn định cho tới khi nhả bằng lệnh \texttt{O}, và firmware cũng không biết vật đã tuột.

\begin{figure}[H]
  \centering
  \includegraphics[width=\textwidth]{mode_c_thu.pdf}
  \caption{Hai lần thử chế độ C. Trên: điểm trượt, chấm đỏ là các frame ở trạng thái trượt, đường ngang là ngưỡng bật 0,6. Giữa: dịch chuyển trung bình của lưới marker theo trục $x$ so với lúc chốt tham chiếu (chạy lại video gốc qua bộ theo dõi marker). Dưới: lực đặt $F^{*}$ và lực giữ firmware ước tính. Nền xám: chương trình không xét trượt (đang siết hoặc chờ gel ổn định 0,5~s); vạch chấm: nhả vật}
  \label{fig:modecthu}
\end{figure}
Fail safe được thêm vào firmware sau hai lần thử này. Xét lại lần 2 với firmware hiện tại thì fail safe vẫn không kích hoạt: điều kiện (a) chỉ được kiểm tra khi có báo trượt và firmware siết lại, mà sau khi vật rời ngón không còn lần báo trượt nào; điều kiện (b) cũng không xảy ra vì lực đặt 9,0~N còn thấp hơn lực lớn nhất khoảng 15~N ở khe hở này (Bảng~\ref{tab:dailuc}). Mất vật khi không có báo trượt vì vậy vẫn chưa được phát hiện.

Bề rộng firmware đo được (24,6 và 25,6~mm) nhỏ hơn bề rộng nhập 29~mm. Hai nguyên nhân có thể là gel bị nén khi kẹp và độ mở $D_0$ lúc hai ngón chạm nhau vẫn lấy theo hai ngón cứng; chưa tách riêng được phần nào do nguyên nhân nào.

```

## Offset D0 của hai ngón tactile (lệnh Z, firmware gripper_grip)
Người dùng: hai cấu hình dùng chung mọi thông số, chỉ khác offset. Không ghi vào báo cáo việc lực G/F/siết lại chưa kiểm chứng bằng loadcell (người dùng yêu cầu bỏ).
- [x] Firmware: chọn bộ ngón lúc khởi động (1 cứng / 2 tactile) và lệnh `N 1|2 [mm]`; OFFSET_RIGID_MM = 5, OFFSET_TACTILE_MM = NAN (chưa đo, chọn 2 sẽ báo lỗi tới khi nhập `N 2 <mm>` hoặc điền hằng số). Đã biên dịch, CHƯA nạp/chạy thử trên bo. Báo cáo (mục Thuật toán firmware, Home, hành trình), README, hỏi đáp đã cập nhật. Bản trước: `không dùng/gripper_grip_truoc_chon_bo_ngon.ino`.
- [x] (thay bằng giá trị người dùng 24 mm, xem dòng dưới) Nạp firmware. Đo D0 cho hai ngón tactile: home với hai ngón cứng, thay má kẹp không tắt nguồn, gửi Z, đo khe hở g, D0 = D_co_cau - g.
- [x] D0 hai ngón tactile = 24 mm (12 mm mỗi ngón, người dùng cung cấp, không đo bằng Z); đã nạp firmware, ghi vào báo cáo (mục Home, hành trình 66 mm), README, hỏi đáp.

## Gel dán chặt vào cửa sổ, camera mới (NoIR) và thuật toán V2.0

- Gel cũ bị lọt khí giữa gel và cửa sổ acrylic, gel phồng nên marker di chuyển nhiều. Gel hiện tại dán chặt: marker chỉ dịch dưới vùng tiếp xúc, vài pixel. Với V1.9, lần thử `thu_truot/lan_3` không báo nhầm nhưng bỏ sót 6/6 lần vặn/kéo.
- Camera đang dùng là IMX219 bản NoIR (không có kính lọc IR, thử bằng remote TV). Ảnh ngả tím, không ảnh hưởng vì thuật toán dùng ảnh xám. Đã lấy nét lại ống kính (`do_net.py`).
- Calibration lại cho camera mới: 155/169 marker, lệch trung bình 0,074 mm, 95 % dưới 0,181 mm, lớn nhất 0,562 mm; f = 678,9 px, k1 = 0,0393, k2 = -0,0282, tz = 33,8 mm. calib cũ chuyển sang `không dùng/calib_camera_cu_gel_phong/`. **Chưa cập nhật Bảng tab:calibcam và Hình fig:calibgel trong main.tex.**
- V2.0 (đã viết vào mục Thuật toán phát hiện trượt, bảng trạng thái, lưu đồ, bảng tham số): vùng tiếp xúc 25 % marker, chuẩn hoá tịnh tiến sqrt(k) px, xoay 0,6°, tích luỹ 0,05a, bộ chặn ấn 0,004 / 0,6 s. Ngưỡng chọn bằng lưới tham số trên `lan_3` (6/6 phát hiện, 2 lần báo nhầm trong 117 s giữ yên). Bản V1.9: scratchpad `tactile_slip_detection_V1.9_truoc_vungtiepxuc.py`.
- **Đã làm (sau lần thử kiểm chứng `lan_4`):** viết lại Bảng tab:calibcam (camera mới, một cột), Hình fig:calibgel, bảng thời gian xử lý (đo lại trên lan_3, từng bước nối tiếp một luồng: giải nén 16,2 ms đo riêng, khác cách đo cũ 30,1 ms khi chạy song song), mục Thử nghiệm (lần 1 = lan_3 chọn ngưỡng, lần 2 = lan_4 kiểm chứng), Hình fig:tactile và fig:sliptest, kết luận chương 7, Tóm tắt, chương 11 (tóm tắt, hạn chế, hướng phát triển), slide (thuattoan, thutruot, calibcam, danhgia, ketluan), lời thuyết trình, hỏi đáp. Dữ liệu gel cũ (thu_truot/lan_1, lan_2) và thu_mode_c/lan_2 chuyển sang `không dùng/`.
- **Cần người dùng xem:** tên "lần 1/lần 2" trong báo cáo ứng với thư mục lan_3/lan_4 (tránh trùng "lần 4" của calibration lực). Lần báo nhầm lúc bắt đầu ấn: có thể sửa bằng cách trễ gửi T vài frame để chờ bộ chặn ấn, nhưng phải thử kiểm chứng lần mới.
- Camera chỉnh lên 0,5 mm: calibration lại (158 marker, 0,079 mm). Bảng tab:calibcam thành hai cột (dùng cho thử nghiệm / sau khi chỉnh), Hình fig:calibgel là lần mới. calib cũ lưu trong thu_truot/lan_3, lan_4 (calib_gel.json) và `không dùng/calib_truoc_dich_cam_0.5mm/`. Kết quả thử trượt (lần 1, 2) giữ nguyên vì thuật toán không đổi và video được nắn bằng calib lúc ghi.
- Chạy lại lan_3, lan_4 bằng calib hiện tại (người dùng yêu cầu): lần 1: 6/6, 3 lần báo; lần 2: 6/6, 1 lần báo (bản chạy trực tiếp lúc ghi: 2). Báo cáo, slide, hỏi đáp, README dùng số chạy lại; bảng thời gian đo lại (`do_thoi_gian.py`). Các số mô tả và lưới 640 đã tính lại với calib hiện tại (xem dưới).
- Hình fig:cambien (b): đã thay bằng ảnh cảm biến hoàn thiện có lớp phủ đen (`hinh/cam_bien_tactile_hien_tai.jpg`); ảnh lớp trắng cũ ở `không dùng/hinh_cam_bien_lop_trang/`. Ảnh gripper lắp hai ngón tactile: tuỳ chọn.
- Bỏ calib trước khi chỉnh camera khỏi báo cáo/slide/hỏi đáp/README (người dùng yêu cầu): Bảng tab:calibcam một cột. Trích lại vị trí marker lan_3 bằng calib hiện tại: số mô tả không đổi (0,5–1,3 / 4,5–8 px; ε 0,010–0,014, kéo < 0,003), vặn vượt 0,004 ở 0,3 % frame (trước ghi 0,4 %). Lưới 640: tổ hợp đang dùng 6/6, 3 FA; tốt nhất 2 FA (24 tổ hợp); không chặn ấn tốt nhất 7. Báo cáo ghi trung thực, ngưỡng không đổi. Bản chạy trực tiếp lúc ghi (V1.9 lần 1, V2.0 lần 2) dùng calib cũ, báo cáo chỉ ghi "chạy trực tiếp lúc ghi".

## Theo Quy định trình bày ĐATN (UET), người dùng yêu cầu sửa hết
- [x] Chữ 13pt, giãn dòng 1,3 lines (19,4pt), lề 2,5/3/3/2 cm, cách đoạn 6pt, thụt dòng đầu 1 cm (cả đoạn đầu sau tiêu đề).
- [x] Bìa theo Phụ lục 01 (trường, logo, họ tên, tên đề tài 18pt, ĐATN, ngành, Hà Nội 2026; bỏ bảng mã sinh viên), phụ bìa theo Phụ lục 02 (thêm cán bộ hướng dẫn + "(ký tên)").
- [x] Tóm tắt theo Phụ lục 03: tiêu đề TÓM TẮT 13pt, nội dung 12pt, 4 từ khoá. Bỏ trang Phê duyệt. Thứ tự: Tóm tắt, Lời cam đoan, Lời cảm ơn, Mục lục, danh mục hình/bảng, ký hiệu.
- [x] Số chương/mục có dấu chấm (Chương 1., 1.1., 1.1.1.), "Hình 1.1." / "Bảng 1.1." dấu chấm.
- [x] Phụ lục đặt trước Tài liệu tham khảo. TLTK xếp ABC theo họ tác giả / tên cơ quan, theo mẫu Phụ lục 04 (Vol., No., năm, pp.). Chỉ có tài liệu tiếng Anh nên không chia nhóm ngôn ngữ.
- Bản trước khi sửa: `không dùng/main_truoc_quy_dinh_trinh_bay.tex`. Báo cáo 87 -> 101 trang.

## Cảm biến 2 (CAM 2, CSI1) — calibration và thử trượt riêng
- [x] CAM 2 = camera cũ (có kính lọc IR, dùng cho lần thử gel cũ V1.9) + gel 2. Chấm nhạt (tối nhất thấp hơn nền 24 % so với 41 % CAM 1); cùng camera với gel cũ từng đạt 57,7 % nên nhiều khả năng do gel 2, CHƯA kiểm chứng bằng đổi chéo camera. Ống kính cố định.
- [x] Ngưỡng tìm chấm riêng 0,88 (lưu `dot_thr` trong calib_gel2.json; code `make_detector`), calib 153 marker, 0,064 mm. Báo cáo: mục xử lý ảnh, bảng tham số, calibration, Mục 7.7 + Bảng tab:slipthu2, kết luận chương 7. Hỏi đáp, README đã cập nhật.
- [x] Thử trượt: cam2_lan_1 (5/6, 0 báo / 71,8 s), cam2_lan_3 (vặn 3/3, 2 báo / 47,1 s). cam2_lan_2 thao tác lệch phím, không dùng.
- [x] Slide thutruot: chỉ một câu "cảm biến 2 thử theo cùng quy trình" (người dùng yêu cầu), không số liệu.
- [x] Tóm tắt, chương 11: thêm câu cảm biến 2 (8/9; chương 11 thêm ngưỡng 0,88 và 2 báo / 119 s).

## Chế độ C hai ngón tactile (thu_mode_c/lan_1) và V2.1 phát hiện mất vật
- [x] Hai camera bị cắm đổi cổng so với lúc calibration -> `ghep_calib.py` tự ghép calib theo ảnh (chay_mode_c.sh). Lần chạy đầu gán sai calib, không có lần kẹp C: chuyển `không dùng/mode_c_lan_1_sai_calib/`.
- [x] lan_1 (đúng calib, V2.0): C 3.25 46, 9 lần báo trượt -> lực 3,25 -> 7,75 N; vật bị kéo ra 249,0–249,5 s, T lúc 249,58, firmware siết vào khoảng trống, báo lực giữ 7,77 N, chương trình báo STABLE (không phát hiện mất vật).
- [x] V2.1: phát hiện mất vật bằng mốc nghỉ (báo cáo mục thuật toán, chế độ 4, bảng Serial; hỏi đáp khối 11b; README). Kiểm chứng bằng chạy lại lan_1 và thử trực tiếp lan_3 (đúng).
- [x] lan_3 (V2.1 liên tục, thử trực tiếp): quả cân 200 g, C 2 48, rút dần tới khi rơi -> 5 T (2,0 -> 4,5 N), MAT VAT 113,79 s (2,1 s sau SQZ,END 111,65), mở hết. C 4 35 với chai 50 mm -> VAT QUA KICH CO đúng. C 6 30 không vật -> firmware cũ đóng 12 s tới khi chạm nhau, báo "khong co vat" nhưng KHÔNG mở -> đã sửa: dừng ở khe hở 50 % khai báo, báo CHUA GAP DUOC VAT, mở hết (đã nạp, đã thử trực tiếp: đúng). Hai lần C 4 50 (chai xịt): 6 T mỗi lần, 4 -> 7 N.
- [x] lan_2 lần 1 (vặn dần rồi kéo ra): chạy lại bằng bản liên tục -> MAT VAT 148,27 s (gel về 0,3/0,1 px từ ~147,8 s). Bản cũ chỉ kiểm tra 0,5 s sau siết (146,9 s) lúc gel còn 1,0-1,4 px nên bỏ sót.
- [ ] Hạn chế đã ghi vào báo cáo: gắp lệch -> vật lắc lư -> báo trượt liên tục, lực tăng không dừng (có thể vỡ vật giòn). Chưa có số liệu riêng cho trường hợp này.
- [x] Đã thử trực tiếp fail safe CHUA GAP DUOC VAT bản mới: C 2.5 40 không vật -> dừng ở ~20 mm, báo lỗi, mở hết. (Lần thử đầu sai do miniterm gửi cả phím Backspace -> firmware đọc bề rộng 3 mm; firmware giờ xử lý Backspace/ESC.) Viết mục kết quả chế độ C (bảng, hình) sau khi có đủ các lần thử.

## Chốt (29/11): gel, CAD, kết quả chế độ C
- [x] Gel: Dragon Skin 10 Medium; khuôn sâu 4 mm; pigment đen/trắng Silc Pig (Smooth-On, đã cite); thứ tự lớp CAD (gel trên cùng) đúng — người dùng xác nhận. Mục 28k, 28l xong.
- [x] Hình CAD cảm biến thay bằng bản mới (đế bắt vít, bỏ gá đỡ camera); không chú thích lỗ vít. Bản cũ: không dùng/cam_bien_cad_truoc_de_bat_vit.png.
- [x] Mục kết quả "Thử chế độ C trên gripper với hai ngón tactile" (Bảng tab:modecthu) từ lan_3. lan_1, lan_2 giữ log (số liệu chạy lại được trích ở đoạn Phát hiện mất vật), không đưa vào bảng.
