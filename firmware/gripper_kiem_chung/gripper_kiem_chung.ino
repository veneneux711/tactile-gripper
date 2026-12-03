// GRIPPER_KIEM_CHUNG - firmware CHỈ DÙNG KHI ĐO KIỂM CHỨNG trên bàn thử (có gắn loadcell).
// KHÔNG nạp khi vận hành: tay gắp vận hành không có loadcell -> nạp gripper_grip.ino.
// Nạp lại gripper_grip.ino sau khi đo xong.
// = gripper_grip.ino (GIỮ NGUYÊN toàn bộ luật điều khiển lực, bảng calib, mọi lệnh G/F/C/D/W/H/M...)
//   + đọc loadcell HX711 (DT -> D4, SCK -> D3, VCC -> 3V3; K từ HX711_Calib_OpenRB150) + 3 lệnh đo:
//
//   V <bề rộng mm> [n]        : KIỂM CHỨNG ĐỘC LẬP LỰC ĐẶT. Lực đặt 2, 5, 8, 10, 12, 15 N, lặp n lượt (mặc định 5),
//                               thứ tự xen kẽ (lượt ngoài, lực trong). Mỗi điểm: nhả -> mở tới bề rộng + 5 mm -> tare
//                               -> kẹp bằng đúng lệnh F (gripKnown) -> đo lực KHI ÉP (0,4 s cuối của 1 s ép)
//                               -> tắt PWM, chờ 1 s -> đo LỰC GIỮ (0,4 s) -> nghỉ. In dòng VF,...
//   Y <lực N> <bề rộng mm> [giây] : LỰC GIỮ THEO THỜI GIAN. Tare, kẹp bằng lệnh F, tắt siết lại định kỳ,
//                               ghi lực mỗi 1 s trong [giây] (mặc định 600). In dòng YT,t_s,F_N. Gửi x để dừng sớm.
//   N                          : đọc lực loadcell hiện tại (0,4 s).   U : tare (ngón KHÔNG chạm loadcell).
//
// QUY TRÌNH: home (M1, H) KHI CHƯA gắn loadcell -> gắn loadcell vào một ngón (không tắt nguồn, worm tự hãm giữ vị trí)
//   -> đo bề rộng loadcell+gá bằng W hoặc thước -> V <bề rộng>  hoặc  Y <lực> <bề rộng>.
//   Ngón xúc giác một bên: M2 14.5 (offset = 2,5 mm ngón cứng + 12 mm ngón xúc giác) trước khi home.
// Ghi log: python3 python/log_kiem_chung.py (lưu toàn bộ dòng VF/YT vào CSV).
// GẮP VẬT - gripper 2 ngón song song, OpenRB-150 + XL430-W250-T (chế độ PWM) + trục vít 1:20
//
// ĐIỀU KHIỂN LỰC VÒNG HỞ theo các bảng calib loadcell (D = 23.2 / 43.2 / 53.2 / 63.2 mm, calib lần 5, PWM 60-300, Vin 12 V, mỗi bảng 3 lượt):
//   lực yêu cầu F tại độ mở cơ cấu D
//     -> lực giữ dự kiến F(PWM, D) = nội suy từng đoạn theo D giữa 2 bảng kề nhau, mỗi bảng quy về D bằng 1/cos a
//        (luật 1/cos a một mình KHÔNG đủ: ở PWM 200-300 lệch -18..+17 % tuỳ độ mở, ở PWM < 180 tới ±40 %; xem khối CALIB)
//     -> tìm PWM_cal cho F(PWM_cal, D) = F bằng chia đôi (bảng LỰC GIỮ sau khi tắt PWM = lực thật trên vật)
//     -> bù điện áp:               PWM = PWM_cal * 12 / Vin                     (mô-men ~ PWM * Vin khi motor đứng yên)
//   Kẹp ĐÚNG trình tự lúc calib: tiến vào ở PWM constrain(PWM, 60, 250) tới khi motor đứng lại
//   (PWM < 160: đá ở 200 cho trục vít quay rồi hạ về PWM tiến vào -> lực chạm < 10 N; PWM >= 160 không khởi động được
//   thì tự tăng từng 20 tới 300) -> ép ở PWM trong 1 s -> TẮT PWM (worm tự hãm giữ ~100 % lực).
//   Bảng có PWM 60-140 (đo bằng cú đá khởi động) -> lực nhỏ nhất ~0.8-1.6 N (chế độ F).
//
// VÌ SAO VÒNG HỞ (không PI theo Present Load như bản firmware điều khiển cũ):
//   - XL430 không có cảm biến dòng; ở chế độ PWM, khi motor đứng yên Present Load ~ PWM% (đo: hệ số 0.96)
//     -> Present Load chỉ là PWM đặt vào "dội lại", vòng kín theo nó không thêm thông tin về lực.
//   - Khi bộ truyền bắt đầu nhường (sắp nhảy răng) motor quay, Present Load TỤT dưới PWM%
//     -> PI sẽ TĂNG PWM, đẩy thẳng vào vùng nhảy răng. Vòng hở giữ PWM cố định nên không bị.
//   - Bảng calib được đo bằng đúng cách vòng hở này (PWM cố định, ép 1 s, tắt) -> lặp lại y điều kiện calib.
//   Phần "kín" chỉ dùng để GIÁM SÁT: encoder phát hiện nhảy răng / vật trượt / biến dạng,
//   cảm biến xúc giác (nếu có) báo trượt -> siết thêm một nấc.
//
// LƯU Ý: bảng calib đo với hai ngón cứng; hai bộ ngón (cứng, tactile) dùng chung bảng và mọi thông số, chỉ khác offset.
//        Calib lại: chạy openrb150_grip_calib ở các độ mở rồi dán bảng CAL_F_HOLD mới (firmware_table.txt) vào CAL_D / CAL_F.
//
// BỐN CHẾ ĐỘ KẸP:
//   W            : (1) đo bề rộng vật: tiến vào ở PWM nhỏ nhất khởi động được, đọc khe hở, mở lại về vị trí trước khi đo
//   G <N> [mm]   : (2) kẹp vật CHƯA biết kích cỡ với lực N: tiến vào ở PWM calib tới khi chạm -> ép -> tắt PWM
//   F <N> <mm>   : (3) kẹp vật ĐÃ biết kích cỡ: chạy nhanh (~34 mm/s) tới cách vật 5 mm rồi làm như (2)
//   C <N> <mm> [Fmax] : (4) kẹp theo cảm biến xúc giác (hai ngón tactile): kẹp như (3) với lực N người dùng nhập,
//                  rồi chương trình xử lý ảnh trên Jetson sửa sai: báo trượt -> gửi T -> tăng lực SLIP_STEP_N và siết lại.
//                  Cảm biến chỉ thấy trượt khi có ngoại lực (nhấc, kéo, vặn vật) nên lực ban đầu phải do người nhập.
//                  Giao tiếp với tactile_slip_detection.py (chỉ ở chế độ này):
//                    STATE,HOLD  : đã kẹp xong -> chương trình chờ gel ổn định rồi chốt frame tham chiếu
//                    STATE,IDLE / STATE,NOT_HOMED : rời vật -> bỏ tham chiếu
//                    SQZ,START / SQZ,END : đang siết lại sau khi báo trượt -> không xét trượt lúc siết
//                  Chế độ này không siết định kỳ (bù rão nhờ cảm biến báo trượt).
//                  Giới hạn an toàn: tối đa MAX_SLIP_STEPS lần tăng mỗi lần giữ, không vượt Fmax nếu người dùng nhập,
//                  không vượt lực lớn nhất của bảng tại độ mở; tới một trong ba giới hạn mà vẫn báo trượt
//                  -> giữ nguyên lực, không tăng, báo WARN,UNSAFE_HOLD một lần (không chủ động thả vật).
//                  Fail safe: siết lại mà 2 ngón đóng về khe hở 0 (vật đã tuột)
//                  -> thoát chế độ C (STATE,IDLE), mở hết như lệnh O, về idle. Chương trình trên Jetson gửi O khi vật rời ngón.
//                  Chế độ F và C: tiến vào chỉ tới khe hở 50 % bề rộng khai báo (chưa chạm -> CHUA GAP DUOC VAT),
//                  bị chặn khi chạy nhanh -> VAT QUA KICH CO; cả hai mở hết.
// Lệnh khác (Serial 115200, gõ rồi Enter):
//   H            : home (tìm điểm 0)
//   D <mm> [v]   : đi tới khe hở giữa 2 mặt ngón (0 - 85 mm ngón cứng, 0 - 66 mm ngón tactile), tuỳ chọn vận tốc mm/s  vd: D 40
//   R            : nhả vật (mở thêm RELEASE_MM)
//   O            : mở hết: cơ cấu mở tới D_MAX = 90 mm ở cả hai bộ ngón -> khe hở 85 mm (cứng) / 66 mm (tactile)
//   K 0|1        : tắt/bật siết lại (F/G: khi ngón lùi ra, kiểm tra mỗi 5 s; định kỳ mỗi 2 phút, tối đa 3 lần)
//   T            : giả lập cảm biến xúc giác báo trượt (để thử)
//   E            : thử đèn đánh dấu (LED ngoài D6 + LED trên bo sáng 2 s)
//   S            : trạng thái         L : dải lực kẹp được ở bề rộng hiện tại
//   B            : reboot motor       X : dừng khẩn (gửi bất cứ lúc nào)     ? : trợ giúp

#include <Dynamixel2Arduino.h>

// ---------- Phần cứng ----------
#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial
const int      DXL_DIR_PIN = -1;
const uint8_t  DXL_ID   = 1;
const uint32_t DXL_BAUD = 57600;
const int      CLOSE_SIGN = +1;            // đã test: PWM dương = ĐÓNG
// ---------- Loadcell (chỉ dùng trong firmware kiểm chứng) ----------
const int PIN_DT  = 4;                     // HX711 DT  -> D4
const int PIN_CLK = 3;                     // HX711 SCK -> D3

// ---------- Đèn đánh dấu để đo độ trễ đầu-cuối (chỉ có trong firmware đo kiểm) ----------
// LED ngoài (chân D6, qua điện trở ~330 Ω xuống GND) và LED trên bo (LED_BUILTIN) cùng bật ngay khi nhận lệnh T (báo trượt) và tắt 0,5 s sau SQZ,END (hoặc sau 2 s nếu không siết).
// Camera ngoài quay chậm thấy cả vật và LED: độ trễ = khung hình LED sáng - khung hình vật bắt đầu trượt.
// Mỗi lần bật/tắt in "LED,ON,<ms>" / "LED,OFF,<ms>" để đối chiếu với log.
uint32_t ledOffAt = 0;
bool ledOn = false;
const int LED_EXT_PIN = 6;   // D6 (PA20): LED ngoài đặt sát cốc để quay chậm
void ledMark() {
  digitalWrite(LED_EXT_PIN, HIGH); digitalWrite(LED_BUILTIN, HIGH); ledOn = true; ledOffAt = millis() + 2000;
  DEBUG_SERIAL.print("LED,ON,"); DEBUG_SERIAL.println(millis());
}
void ledService() {
  if (ledOn && (int32_t)(millis() - ledOffAt) >= 0) {
    digitalWrite(LED_EXT_PIN, LOW); digitalWrite(LED_BUILTIN, LOW); ledOn = false;
    DEBUG_SERIAL.print("LED,OFF,"); DEBUG_SERIAL.println(millis());
  }
}
const int GAIN_PULSES = 25;                // kênh A gain 128
const int PULSE_US = 5;
const float CALIB_K = 200.8892;            // raw / gram, từ HX711_Calib_OpenRB150 (quả cân tới 350 g)
int  forceSign = +1;                       // tự đổi nếu lực đo ra âm
long hxOffset = 0;
const float VF_SET[] = {2, 5, 8, 10, 12, 15};
const int   VF_N = 6;
const uint32_t VF_SAMPLE_MS = 400, VF_HOLD_WAIT_MS = 1000, VF_REST_MS = 3000;
bool  vfMeasure = false;                   // squeeze() lấy mẫu loadcell ở 0,4 s cuối
double vfSum = 0; int vfCnt = 0;

// ---------- Động học (khớp file MATLAB: D = 2 L sin(alpha), alpha = góc bánh vít) ----------
const float L_MM  = 57.15;                 // chiều dài khâu dẫn OA = BC (mm)
const float GEAR  = 20.0;                  // trục vít 1 mối : bánh vít 20 răng
const float D_MAX = 90.0;                  // độ mở CƠ CẤU lớn nhất cho phép (cữ cơ khí thực tế ~113 mm); khe hở lớn nhất = D_MAX - offset bộ ngón
// Offset bộ ngón = độ mở CƠ CẤU khi 2 mặt ngón chạm nhau. Mọi tính toán lực dùng độ mở cơ cấu D (để lấy đúng cos alpha);
// người dùng nhập/đọc KHE HỞ giữa 2 mặt ngón = D - offset. Hai bộ ngón dùng chung mọi tham số khác, chỉ khác offset.
// Chọn bộ ngón lúc khởi động (gửi M1 / M2, hoặc 1 / 2) hoặc bằng lệnh M khi đang chạy.
const float OFFSET_RIGID_MM   = 5.0;       // bộ 1: 2 ngón cứng
const float OFFSET_TACTILE_MM = 24.0;      // bộ 2: 2 ngón tactile, mỗi ngón 12 mm -> khe hở lớn nhất 90 - 24 = 66 mm.
                                           // Kiểm tra lại bằng lệnh Z nếu cần; nhập tạm khi chạy: "M2 <mm>"
const int   TPT   = 4096;                  // tick / vòng motor
int   fingerSet = 1;                       // 1 = 2 ngón cứng, 2 = 2 ngón tactile
float fingerOffset = OFFSET_RIGID_MM;      // offset của bộ ngón đang chọn (mm)
float tactileOffset = OFFSET_TACTILE_MM;   // có thể nhập lại khi chạy bằng M2 <mm>
float rigidOffset = OFFSET_RIGID_MM;       // M1 <mm>: ngón cứng khác offset (vd bộ ngón gá loadcell 3 mm); bù home vẫn dùng HOME_WINDUP_TURNS_RIGID (đo với bộ 5 mm)

// ---------- CALIB (dán đè khối này sau mỗi lần calib) ----------
// CÁC bảng calib ở nhiều độ mở cơ cấu D (mỗi bảng 3 lượt PWM 60-300, PWM < 160 tiến vào bằng cú đá khởi động).
// Calib lần 5 (2026-12-01): bộ ngón đo D0 = 3 mm + loadcell 20.2 mm; độ mở lớn hơn tạo bằng ngón in dài thêm 20 / 30 / 40 mm.
// D 43.2 đo lặp 2 lần, lệch nhau <= 4 % ở PWM 80-300 -> dùng trung bình. (D 33.2 đã đo nhưng không dùng: xem PHAN_HIEU_CHINH Mục 3a.)
// Luật 1/cos(alpha) KHÔNG đủ: ở PWM 200-300 lực đo lệch luật (tính từ bảng 23.2) -3..+17 % tại 43.2, -15..+9 % tại 53.2, -18..-5 % tại 63.2;
// ở PWM < 180 lệch tới ±40 %. Tại 23.2 lực bão hoà ~14 N từ PWM 260.
// -> lực tại D = nội suy tuyến tính từng đoạn theo D giữa 2 bảng kề nhau (mỗi bảng quy đổi về D bằng 1/cos alpha);
//    ngoài [CAL_D[0], CAL_D[CAL_ND-1]] dùng bảng gần nhất + 1/cos alpha (CHƯA kiểm chứng).
// Thêm độ mở mới: tăng CAL_ND, chèn D (tăng dần) vào CAL_D và bảng lực giữ vào CAL_F.
const float CAL_VIN  = 12.0;               // Vin lúc calib
const int   CAL_N = 13;
const int   CAL_PWM[CAL_N] = {60, 80, 100, 120, 140, 160, 180, 200, 220, 240, 260, 280, 300};
const int   CAL_ND = 4;
const float CAL_D[CAL_ND] = {23.2, 43.2, 53.2, 63.2};
// Lực worm CÒN GIỮ sau khi tắt PWM (N), trung bình 3 lượt, tăng đơn điệu (calib lần 5)
const float CAL_F[CAL_ND][CAL_N] = {
  {1.256, 2.480, 3.319, 4.321, 5.713, 6.732, 9.897, 11.78, 12.62, 13.15, 13.49, 14.38, 14.42},  // D 23.2  log_and_fit/ket_qua/2026-12-01_120816
  {1.051, 1.910, 2.982, 6.379, 7.857, 9.377, 11.71, 12.29, 12.96, 14.63, 16.20, 16.76, 17.89},  // D 43.2  log_and_fit/ket_qua/2026-12-01_125645 + _151154 (TB 2 lần)
  {1.205, 2.299, 2.824, 6.372, 8.141, 9.333, 10.46, 11.30, 11.79, 13.26, 14.93, 15.34, 17.46},  // D 53.2  log_and_fit/ket_qua/2026-12-01_152835
  {1.101, 1.978, 2.960, 5.899, 7.148, 9.665, 10.47, 11.37, 12.34, 13.96, 14.52, 14.72, 16.06},  // D 63.2  log_and_fit/ket_qua/2026-12-01_154753
};
// Bảng riêng cho bộ ngón tactile (M2): đo bằng một ngón cứng gắn loadcell + một ngón tactile (cảm biến 2), 3 lượt mỗi độ mở,
// độ mở cơ cấu thực khi chạm 37.1 / 47.1 / 57.1 mm (loadcell không đệm / đệm 10 mm / đệm 20 mm). Ở PWM 300, D 37.1: 13.44 -> 13.50 cho đơn điệu.
const int   CAL_ND_T = 3;
const float CAL_D_T[CAL_ND_T] = {37.1, 47.1, 57.1};
const float CAL_F_T[CAL_ND_T][CAL_N] = {
  {1.324, 2.210, 2.943, 3.984, 5.491, 6.746, 8.820, 10.68, 11.33, 12.01, 12.95, 13.49, 13.50},  // D 37.1  log_and_fit/ket_qua/2026-12-02_140345
  {1.446, 2.312, 3.215, 4.655, 6.873, 8.925, 10.48, 11.79, 13.73, 14.39, 15.15, 16.07, 17.73},  // D 47.1  log_and_fit/ket_qua/2026-12-02_144918 (đo lại; lần 111149 bị HX711 lỗi chập chờn)
  {1.629, 2.363, 3.440, 4.213, 6.889, 8.914, 10.27, 11.96, 13.01, 13.24, 13.50, 14.83, 15.10},  // D 57.1  log_and_fit/ket_qua/2026-12-02_123416
};
const float CAL_D_MM = CAL_D[0];           // độ mở dùng khi chưa home (in dải lực)

// ---------- Kẹp: PHẢI GIỐNG lúc calib (openrb150_grip_calib) ----------
const int   APPROACH_START = 160;          // = PT_APPROACH_START: PWM nhỏ nhất động cơ TỰ khởi động được (ma sát tĩnh trục vít)
const int   APPROACH_MIN = 60;             // = PT_APPROACH_MIN: PWM tiến vào nhỏ nhất, dùng được nhờ cú đá khởi động (lực chạm < 10 N)
const int   KICK_PWM = 200;                // = PT_KICK_PWM: PWM tiến vào < APPROACH_START -> đá ở mức này cho trục vít quay ...
const float KICK_TURNS = 0.05;             // = PT_KICK_TURNS: ... tới khi đi được bấy nhiêu vòng rồi hạ về PWM tiến vào
const float EARLY_TURNS = 0.10;            // chế độ F: đứng lại sớm hơn vị trí vật dự kiến > 0.1 vòng (~3 mm) = kẹt ma sát -> đá lại
const int   MAX_REKICK = 8;
const int   W_PWM = 160;                   // chế độ W giữ 160: chưa biết vật ở đâu nên không phân biệt được "chạm" với "kẹt ma sát"
const int   APPROACH_MAX = 250;            // = PT_APPROACH_MAX
const int   APPROACH_RAMP_MAX = 300;       // = PT_APPROACH_RAMP_MAX: motor không khởi động được thì tăng PWM tới mức này
const int   RAMP_STEP = 20;                // = PT_RAMP_STEP
const float RAMP_MIN_TURNS = 0.05;         // = PT_RAMP_MIN_TURNS: đứng lại khi chưa đi được bấy nhiêu = chỉ hết rơ, chưa khởi động -> tăng PWM
const uint32_t STALL_MS = 250;             // = PT_STALL_MS: đứng yên bấy lâu = đã chạm
const int   STALL_TICKS = 8;               // = PT_STALL_TICKS
const uint32_t SQUEEZE_MS = 1000;          // = SETTLE_MS + SAMPLE_MS lúc calib
const int   GRIP_PWM_MAX = 280;            // PWM lớn nhất của vùng tin cậy (ở 12 V). Calib lần 2, 3 và 4: ở 300 motor quay khi ép ở mọi lượt, mọi độ mở
// ---------- Giám sát ----------
const float SKIP_TURNS = 0.4;              // đang ép mà motor quay thêm > 0.4 vòng = nhảy răng (1 răng = 1 vòng motor)
const float NO_OBJECT_MM = 2.0;            // chạm ở D < 2 mm = 2 ngón chạm nhau, không có vật
const float SLIP_TURNS = 0.03;             // đang giữ mà ngón đóng thêm > 0.03 vòng (~1 mm) = vật biến dạng / trượt
const float RELEASE_MM = 10.0;
const uint32_t REFRESH_MS = 5000;          // chu kỳ kiểm tra ngón lùi ra (F/G)
const float BACKOFF_TURNS = 0.02;          // F/G: ngón lùi ra > 0.02 vòng (~0,6 mm khe hở) so với lúc giữ thì siết lại
const uint32_t PERIODIC_MS = 120000;       // F/G: siết lại định kỳ mỗi 2 phút để bù rão ...
const int PERIODIC_MAX = 3;                // ... tối đa 3 lần cho một lần giữ (mỗi lần siết đẩy ngón vào thêm, lực tăng dần)
const uint32_t REFRESH_SQUEEZE_MS = 600;
const float SLIP_STEP_N = 0.5;             // cảm biến báo trượt -> tăng lực thêm bấy nhiêu
const int   MAX_SLIP_STEPS = 10;           // chế độ C: tối đa bấy nhiêu lần tăng lực trong một lần giữ vật (+5 N);
                                           // quá số này (ví dụ vật gắp lệch lắc lư, báo trượt liên tục) -> không tăng nữa,
                                           // giữ nguyên lực hiện tại và báo WARN,UNSAFE_HOLD

// ---------- Vận tốc đóng/mở (đo bằng gripper_test 2026-11-11, không tải, 12 V) ----------
//   n_motor [rpm] ~ N_PER_PCT * PWM% - N_OFFSET          (R^2 ~ 0.999, 62 rpm ở 100 %)
//   dD/dt [mm/s] = 2L * (2 pi n / 60) / i * cos(alpha) = V_PER_RPM * n * cos(alpha)
const float N_PER_PCT  = 0.647;   // đo lại 2026-12-01 sau khi bù vị trí gốc (cũ 0.653)
const float N_OFFSET   = 2.4;     // (cũ 3.2)
const float V_PER_RPM  = 2 * 57.15 * (2 * PI / 60) / 20;   // = 0.599 mm/s per rpm
const float V_MAX_MM_S = 34.0;             // ~ PWM 100 %
const float MISS_RATIO_DEFAULT = 0.5;
float MISS_RATIO = MISS_RATIO_DEFAULT;      // chỉ trong firmware đo: đổi bằng lệnh Q <tỉ lệ> (ngón xúc giác: gel lún làm bề rộng đọc lúc ép nhỏ hơn thực)              // chế độ biết kích cỡ (F, C): tiến vào tới khe hở 50 % khai báo mà chưa chạm (hoặc kẹp xong <= 50 %) -> chưa gắp được vật, mở ra
const float APPROACH_MARGIN_MM = 5.0;      // chế độ biết kích cỡ: chạy nhanh tới cách vật bấy nhiêu rồi mới tiến vào chậm
const float DECEL_TURNS = 0.10;            // còn bấy nhiêu vòng tới đích thì hạ về MOVE_PWM_MIN

// ---------- Chuyển động ----------
const int   MOVE_PWM_MAX = 350;
const int   MOVE_PWM_MIN = 110;            // PWM tối thiểu để thắng ma sát
const float KP_PWM_PER_TURN = 900;
const float POS_TOL_TURNS = 0.01;          // ~0.3 mm
const uint32_t MOVE_TIMEOUT_MS = 40000;

// ---------- Home ----------
const int   HOME_FAST_PWM = 250;
const int   HOME_SLOW_PWM = 120;
const float HOME_BACKOFF_TURNS = 0.25;
const float HOME_MAX_TURNS = 4.0;
// Bù biến dạng lúc home: home ép 2 ngón vào nhau ở HOME_SLOW_PWM tới khi kẹt; lúc kẹt bộ truyền + khâu + ngón đã biến dạng,
// motor quay QUÁ điểm 2 ngón vừa chạm nhau, và trục vít tự hãm giữ nguyên phần quay quá đó. Đo bằng thước cặp (6 điểm, khe hở 5-80 mm):
// không bù thì khe hở thực nhỏ hơn encoder 10 mm ở khe hở nhỏ, 5 mm ở 85 mm; mô hình lệch góc cố định cho 0,285 vòng motor
// (5,1 độ ở ngón), sai lệch còn lại RMS 0,8 mm. Đo cho bộ ngón cứng ở HOME_SLOW_PWM = 120; bộ ngón tactile đo riêng (dưới).
const float HOME_WINDUP_TURNS_RIGID   = 0.285;   // bộ 1 (ngón cứng): đã đo
float HOME_WINDUP_TURNS_TACTILE = 0.224;          // bộ 2 (hai ngón tactile, offset 24): khe hở báo 65,8 mm so với thước 60,6 mm khi mở hết -> 0,224 vòng (2026-12, chế độ C)
// Bù biến dạng lúc ÉP vật: khi motor đứng lại ép ở PWM p, nó cũng đã quay quá điểm chạm một lượng tăng theo p.
// Đo trên bàn loadcell (độ mở cơ cấu tại chỗ tì D = 23,2 mm đo bằng thước, tức khe hở 20,2 mm; ngón cứng D0 = 3 mm):
// 0,139 / 0,263 / 0,333 / 0,347 vòng ở PWM 66 / 125 / 160 / 164 -> windup(p) = 0,0006 + 0,002094 p vòng (~ tỷ lệ với PWM, sai lệch <= 0,003 vòng).
// Dùng cho mọi vị trí đọc lúc đang ép (bề rộng vật, độ mở tra bảng lực).
// Ngoài PWM 66-164 là ngoại suy. Áp dụng cho cả hai bộ ngón (gel chỉ lún ~1 mm, phần lớn biến dạng nằm ở bộ truyền + khâu).
const float LOAD_WINDUP_A = 0.0006, LOAD_WINDUP_B = 0.002094;
// Trên PWM 210 biến dạng tăng chậm hơn: V lần 5 (D 23.2 và 63.2) đọc khe 23.3-23.6 mm ở PWM 280 so với 20.2 thực nếu dùng đường thẳng
// (thừa ~0.10 vòng), trong khi PWM 72-212 lệch <= 1.5 mm -> đường gãy, độ dốc 0.00067 vòng/PWM trên điểm gãy.
const int   LOAD_WINDUP_KNEE = 210;
const float LOAD_WINDUP_B2 = 0.00067;

// ---------- Gỡ kẹt (worm tự hãm dưới tải cần PWM lớn mới nhả) ----------
const int   UNJAM_PWMS[] = {300, 450, 550, 650, 750, 885};
const int   UNJAM_STEPS = 6;
const uint32_t UNJAM_MS = 400;
const float UNJAM_OK_TURNS = 0.03;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

enum State { ST_NOT_HOMED, ST_IDLE, ST_HOLDING };
State state = ST_NOT_HOMED;
int32_t pos0 = 0;                          // tick tại D = 0
bool abortFlag = false;
bool keepOn = true;
bool simSlip = false;
bool tactileMode = false;                  // đang giữ vật ở chế độ C (cảm biến xúc giác)
float holdTarget = 0, holdForce = 0, holdD = 0;
int   slipSteps = 0;                       // số lần đã tăng lực theo báo trượt trong lần giữ vật hiện tại (chế độ C)
float objCap = NAN;                        // chế độ C: lực tối đa cho vật do người dùng nhập (C <N> <mm> <Fmax>), NAN = không giới hạn riêng
bool  unsafeWarned = false;
int   holdPwm = 0;
int32_t holdPos = 0;
uint32_t tLastRefresh = 0;
uint32_t tPeriodic = 0;
int nPeriodic = 0;
char line[48];
int  lineLen = 0;

// =============== Cảm biến xúc giác (ngón silicone) ===============
// Cảm biến xúc giác hiện báo trượt qua chương trình trên Jetson (lệnh T qua Serial), nên hàm này để trống.
// Nếu nối cảm biến trực tiếp vào OpenRB-150 (analog / I2C / UART...) thì đọc ở đây, trả true khi vật đang trượt.
bool tactileSlip() {
  return false;
}

// =============== Motor cơ bản ===============
void setPwm(int p) { dxl.setGoalPWM(DXL_ID, constrain(CLOSE_SIGN * p, -885, 885)); }   // p > 0 = đóng
int32_t lastPosOk = 0;
// Đọc vị trí có kiểm tra lỗi truyền thông: gói hỏng -> thư viện trả 0 -> sẽ bị hiểu nhầm là nhảy nhiều vòng. Đọc lại tối đa 3 lần.
int32_t getPos() {
  for (int k = 0; k < 3; k++) {
    int32_t p = dxl.getPresentPosition(DXL_ID);
    if (dxl.getLastLibErrCode() == DXL_LIB_OK) { lastPosOk = p; return p; }
    delay(2);
  }
  return lastPosOk;
}
float readVin()    { return dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, DXL_ID) * 0.1; }
float readLoad()   { return CLOSE_SIGN * (int16_t)dxl.readControlTableItem(PRESENT_LOAD, DXL_ID) * 0.1; }

bool readRaw(long &out) {
  unsigned long t = millis();
  while (true) {                       // chờ DT = 0 ổn định
    if (!digitalRead(PIN_DT)) {
      delayMicroseconds(5);
      if (!digitalRead(PIN_DT)) {
        delayMicroseconds(5);
        if (!digitalRead(PIN_DT)) break;
      }
    }
    if (millis() - t > 1000) return false;
  }
  unsigned long v = 0;
  noInterrupts();
  for (int i = 0; i < GAIN_PULSES; i++) {
    digitalWrite(PIN_CLK, HIGH); delayMicroseconds(PULSE_US);
    if (i < 24) v = (v << 1) | digitalRead(PIN_DT);
    digitalWrite(PIN_CLK, LOW);  delayMicroseconds(PULSE_US);
  }
  interrupts();
  delayMicroseconds(2);
  if (!digitalRead(PIN_DT)) return false;              // đọc hỏng
  if (v & 0x800000) v |= 0xFF000000;
  long r = (long)v;
  if (r >= 8388607 || r <= -8388608) return false;     // kịch thang / lỗi bit
  out = r;
  return true;
}

void sortL(long *a, int n) {
  for (int i = 1; i < n; i++) {
    long x = a[i]; int j = i - 1;
    while (j >= 0 && a[j] > x) { a[j + 1] = a[j]; j--; }
    a[j + 1] = x;
  }
}

// Lấy mẫu trong khoảng ms (ít nhất 1 mẫu), bỏ 25% mỗi đầu để loại đột biến.
const int MAXN = 40;
bool readRawWindow(uint32_t ms, double &mean, double &sd) {
  long buf[MAXN];
  int n = 0, fails = 0;
  uint32_t t0 = millis();
  do {
    long r;
    if (readRaw(r)) buf[n++] = r; else fails++;
  } while ((millis() - t0 < ms || n == 0) && n < MAXN && fails < 5);
  if (n == 0) return false;
  sortL(buf, n);
  int lo = (n >= 4) ? n / 4 : 0, hi = (n >= 4) ? n - n / 4 : n;
  double s = 0, sq = 0;
  for (int i = lo; i < hi; i++) { s += buf[i]; sq += (double)buf[i] * buf[i]; }
  int m = hi - lo;
  mean = s / m;
  sd = sqrt(max(0.0, sq / m - mean * mean));
  return true;
}

double g2n() { return 0.00980665 / CALIB_K * forceSign; }   // raw -> N

bool readForce(uint32_t ms, float &f, float &sd) {
  double r, rs;
  if (!readRawWindow(ms, r, rs)) return false;
  f = (r - hxOffset) * g2n(); sd = fabs(rs * g2n());
  return true;
}
bool tareMs(uint32_t ms) { double r, rs; if (!readRawWindow(ms, r, rs)) return false; hxOffset = (long)r; return true; }

void setupMotor() {
  dxl.torqueOff(DXL_ID);
  dxl.writeControlTableItem(PWM_LIMIT, DXL_ID, 885);
  dxl.setOperatingMode(DXL_ID, OP_PWM);
  dxl.torqueOn(DXL_ID);
  setPwm(0);
}

bool motorOk() {
  if (!dxl.ping(DXL_ID)) { DEBUG_SERIAL.println("ERR,khong ping duoc XL430 (day / nguon VIN?)"); return false; }
  int err = dxl.readControlTableItem(HARDWARE_ERROR_STATUS, DXL_ID);
  if (err == 0 && dxl.readControlTableItem(TORQUE_ENABLE, DXL_ID) == 1) return true;
  DEBUG_SERIAL.print("ERR,loi motor 0x"); DEBUG_SERIAL.print(err, HEX);
  if (err & 0x20) DEBUG_SERIAL.print(" (QUA TAI)");
  if (err & 0x04) DEBUG_SERIAL.print(" (QUA NHIET)");
  DEBUG_SERIAL.println(" -> gui B de reboot, roi H de home lai");
  return false;
}

// Ký tự nhận được trong lúc động cơ đang chạy (vd. R gửi đúng lúc đang siết lại) được giữ lại
// và xử lý ở loop() sau khi chuyển động xong; chỉ 'x' / 'X' có tác dụng ngay (dừng khẩn).
char pendBuf[64];
int pendHead = 0, pendTail = 0;
void checkAbort() {
  while (DEBUG_SERIAL.available()) {
    char c = DEBUG_SERIAL.read();
    if (c == 'x' || c == 'X') { abortFlag = true; continue; }
    int nxt = (pendTail + 1) % (int)sizeof(pendBuf);
    if (nxt != pendHead) { pendBuf[pendTail] = c; pendTail = nxt; }
  }
}
bool cmdAvailable() { return pendHead != pendTail || DEBUG_SERIAL.available(); }
char cmdRead() {
  if (pendHead != pendTail) { char c = pendBuf[pendHead]; pendHead = (pendHead + 1) % (int)sizeof(pendBuf); return c; }
  return DEBUG_SERIAL.read();
}

// =============== Động học ===============
float openTurns() { return (float)(pos0 - getPos()) * CLOSE_SIGN / TPT; }      // > 0 = đang mở
float turnsToD(float t) { return 2 * L_MM * sin(t * 2 * PI / GEAR); }
float dToTurns(float D) { D = constrain(D, 0, D_MAX); return GEAR * asin(D / (2 * L_MM)) / (2 * PI); }
float curD()   { return turnsToD(openTurns()); }                                // độ mở cơ cấu (dùng cho lực)
float curGap() { return curD() - fingerOffset; }                             // khe hở giữa 2 mặt ngón (hiển thị / lệnh D)
// Khe hở thật giữa 2 mặt ngón: đang giữ vật thì encoder "đóng hơn" chỗ chạm một phần biến dạng khi ép (windupTurns), nên lấy bề rộng vật holdD
float realGap();
float windupTurns(int pwm) {
  if (pwm <= 0) return 0;                           // biến dạng bộ truyền + khâu: như nhau cho cả hai bộ ngón (gel chỉ lún ~1 mm)
  if (pwm <= LOAD_WINDUP_KNEE) return LOAD_WINDUP_A + LOAD_WINDUP_B * pwm;
  return LOAD_WINDUP_A + LOAD_WINDUP_B * LOAD_WINDUP_KNEE + LOAD_WINDUP_B2 * (pwm - LOAD_WINDUP_KNEE);
}
float loadedD(int pwm) { return turnsToD(openTurns() + windupTurns(pwm)); }   // độ mở THẬT tại chỗ chạm khi motor đang ép/đứng ở PWM pwm
float gapMax() { return D_MAX - fingerOffset; }
float cosAlpha(float D) { D = constrain(D, 0, 2 * L_MM * 0.999); return sqrt(1 - sq(D / (2 * L_MM))); }

// =============== Lực (vòng hở theo bảng calib) ===============
// Nội suy một bảng lực theo PWM "tương đương 12 V"
float tableForce(const float *F, float p) {
  if (p <= CAL_PWM[0]) return F[0];
  if (p >= CAL_PWM[CAL_N - 1]) return F[CAL_N - 1];
  int k = 1;
  while (p > CAL_PWM[k]) k++;
  float u = (p - CAL_PWM[k - 1]) / (float)(CAL_PWM[k] - CAL_PWM[k - 1]);
  return F[k - 1] + u * (F[k] - F[k - 1]);
}

// Lực giữ (N) ở độ mở cơ cấu D khi đặt PWM p (12 V): nội suy từng đoạn theo D giữa 2 bảng kề nhau
float forceAt(float p, float D) {
  const bool t = (fingerSet == 2);                               // bộ ngón tactile dùng bảng riêng
  const int nd = t ? CAL_ND_T : CAL_ND;
  const float *Dv = t ? CAL_D_T : CAL_D;
  const float (*Fv)[CAL_N] = t ? CAL_F_T : CAL_F;
  int j = 0;                                                     // đoạn [Dv[j], Dv[j+1]] chứa D
  while (j < nd - 2 && D > Dv[j + 1]) j++;
  float f1 = tableForce(Fv[j], p)     * cosAlpha(Dv[j])     / cosAlpha(D);
  float f2 = tableForce(Fv[j + 1], p) * cosAlpha(Dv[j + 1]) / cosAlpha(D);
  float w = constrain((D - Dv[j]) / (Dv[j + 1] - Dv[j]), 0.0f, 1.0f);
  return (1 - w) * f1 + w * f2;
}

// Dải lực kẹp được (N) ở bề rộng D (PWM CAL_PWM[0] = 60 .. GRIP_PWM_MAX)
float forceMinAt(float D) { return forceAt(CAL_PWM[0], D); }
float forceMaxAt(float D) { return forceAt(GRIP_PWM_MAX, D); }

// PWM cần đặt cho lực F tại bề rộng D, đã bù Vin. clamped = lực yêu cầu nằm ngoài dải calib
int pwmForForce(float F, float D, float vin, bool &clamped) {
  float lo = CAL_PWM[0], hi = GRIP_PWM_MAX;
  clamped = (F < forceAt(lo, D) - 0.01) || (F > forceAt(hi, D) + 0.01);
  for (int i = 0; i < 20; i++) {                                 // forceAt tăng theo PWM -> chia đôi
    float m = 0.5f * (lo + hi);
    if (forceAt(m, D) < F) lo = m; else hi = m;
  }
  float p12 = 0.5f * (lo + hi);
  float v = constrain(vin, 6.0f, 16.0f);
  return min((int)lround(p12 * CAL_VIN / v), 885);
}

// Lực ước tính trên vật khi đặt PWM p ở bề rộng D, Vin
float forceForPwm(int p, float D, float vin) {
  return forceAt(p * vin / CAL_VIN, D);
}

// =============== Chuyển động cơ bản ===============
// Chạy ở pwm (> 0 đóng, < 0 mở) tới khi: kẹt (1), đi đủ maxTurns (0), lỗi / dừng / timeout (-1)
int driveUntilStall(int pwm, float maxTurns, uint32_t timeoutMs) {
  int32_t ref = getPos(), last = ref;
  uint32_t t0 = millis(), tMove = millis();
  setPwm(pwm);
  while (true) {
    checkAbort();
    if (abortFlag) { setPwm(0); DEBUG_SERIAL.println("# Dung khan"); return -1; }
    int32_t p = getPos();
    float moved = (float)(p - ref) * CLOSE_SIGN / TPT;           // > 0 = đã đóng
    if ((pwm > 0 ? moved : -moved) >= maxTurns) { setPwm(0); return 0; }
    if (abs(p - last) > STALL_TICKS) { last = p; tMove = millis(); }
    if (millis() - tMove > STALL_MS) { setPwm(0); return 1; }
    if (millis() - t0 > timeoutMs) { setPwm(0); DEBUG_SERIAL.println("ERR,timeout"); return -1; }
  }
}

// Tiến vào vật (GIỐNG approachUntilStall trong openrb150_grip_calib): đóng ở pwm tới khi motor đứng yên STALL_MS.
// - pwm >= APPROACH_START: như cũ; motor không khởi động được thì tăng PWM từng RAMP_STEP tới APPROACH_RAMP_MAX.
// - pwm <  APPROACH_START: ĐÁ ở KICK_PWM tới khi đi được KICK_TURNS (thắng ma sát tĩnh), rồi hạ về pwm và giữ tới khi chạm
//   -> lực khoá lại khi dừng ứng với pwm (dưới ~10 N). Nếu biết trước vị trí vật (expectTurns > 0, chế độ F) mà motor
//   đứng lại sớm hơn EARLY_TURNS -> đó là kẹt ma sát, không phải chạm -> đá lại (tối đa MAX_REKICK lần).
// expectTurns < 0 = chưa biết vật ở đâu (chế độ G, W).
// pwm trả về qua tham chiếu = PWM thực sự đã tiến vào. 1 = đứng lại (chạm), 0 = đi hết maxTurns, -1 = dừng / timeout
int approachUntilStall(int &pwm, float maxTurns, float expectTurns) {
  int32_t ref = getPos(), last = ref;
  uint32_t t0 = millis(), tMove = millis();
  const bool low = pwm < APPROACH_START;
  int kick = low ? KICK_PWM : pwm;
  bool kicking = low;
  float kickFrom = 0;
  int rekicks = 0;
  setPwm(kick);
  while (true) {
    checkAbort();
    if (abortFlag) { setPwm(0); DEBUG_SERIAL.println("# Dung khan"); return -1; }
    int32_t p = getPos();
    float moved = (float)(p - ref) * CLOSE_SIGN / TPT;
    if (moved >= maxTurns) { setPwm(0); return 0; }
    if (kicking && moved - kickFrom >= KICK_TURNS) {                // đã thắng ma sát tĩnh -> hạ về PWM tiến vào
      kicking = false;
      setPwm(pwm);
      last = p; tMove = millis();
    }
    if (abs(p - last) > STALL_TICKS) { last = p; tMove = millis(); }
    if (millis() - tMove > STALL_MS) {
      if (kicking && kick < APPROACH_RAMP_MAX) {                    // cú đá chưa đủ -> đá mạnh hơn
        kick = min(kick + RAMP_STEP, APPROACH_RAMP_MAX);
        DEBUG_SERIAL.print("# Tien vao: da khoi dong o PWM "); DEBUG_SERIAL.println(kick);
        setPwm(kick); tMove = millis();
        continue;
      }
      if (!low && moved < RAMP_MIN_TURNS && pwm < APPROACH_RAMP_MAX) {   // mới hết rơ đã đứng -> chưa khởi động được
        pwm = min(pwm + RAMP_STEP, APPROACH_RAMP_MAX);
        DEBUG_SERIAL.print("# Tien vao: motor khong khoi dong, tang PWM len "); DEBUG_SERIAL.println(pwm);
        setPwm(pwm); tMove = millis();
        continue;
      }
      if (low && !kicking && expectTurns > 0 && moved < expectTurns - EARLY_TURNS && rekicks < MAX_REKICK) {
        rekicks++;                                                  // dừng xa vật dự kiến = kẹt ma sát -> đá lại
        DEBUG_SERIAL.print("# Tien vao: dung som "); DEBUG_SERIAL.print((expectTurns - moved) * 360 / GEAR, 1);
        DEBUG_SERIAL.println(" do goc banh vit truoc vat (ma sat) -> da lai");
        kicking = true; kickFrom = moved;
        setPwm(kick); tMove = millis();
        continue;
      }
      setPwm(0);
      return 1;
    }
    if (millis() - t0 > MOVE_TIMEOUT_MS) { setPwm(0); DEBUG_SERIAL.println("ERR,timeout"); return -1; }
  }
}

// Bứt worm ra khi đang kẹp: xung ngắn, PWM tăng dần. dir = -1 mở, +1 đóng
bool unjam(int dir) {
  for (int k = 0; k < UNJAM_STEPS; k++) {
    int32_t ref = getPos();
    setPwm(dir * UNJAM_PWMS[k]);
    uint32_t t0 = millis();
    while (millis() - t0 < UNJAM_MS && fabs((float)(getPos() - ref) / TPT) < 0.1) {}
    setPwm(0);
    if (fabs((float)(getPos() - ref) / TPT) >= UNJAM_OK_TURNS) return true;
    if (!motorOk()) return false;
    delay(200);
  }
  DEBUG_SERIAL.println("ERR,khong but duoc worm ca o PWM 885 -> kiem tra co khi");
  return false;
}

// PWM (raw) để đóng/mở với vận tốc v (mm/s) tại độ mở cơ cấu D — công thức vận tốc không tải
int pwmForSpeed(float v, float D) {
  float n = v / (V_PER_RPM * cosAlpha(D));                      // rpm cần
  float pct = (n + N_OFFSET) / N_PER_PCT;
  return constrain((int)lround(pct * 8.85), MOVE_PWM_MIN, 885);
}

// Đi tới vị trí (vòng mở tính từ điểm 0). vReq <= 0: điều khiển P trên PWM (110-350) như cũ;
// vReq > 0: PWM tính theo công thức vận tốc, cập nhật theo cos(alpha) dọc đường, hạ về MOVE_PWM_MIN khi còn DECEL_TURNS.
// Tới nơi thì tắt PWM (worm giữ).
bool moveToTurns(float target, float vReq = 0) {
  int32_t last = getPos();
  uint32_t t0 = millis(), tMove = millis();
  bool triedUnjam = false;
  while (true) {
    checkAbort();
    if (abortFlag) { setPwm(0); DEBUG_SERIAL.println("# Dung khan"); return false; }
    float err = target - openTurns();                             // > 0 = cần mở thêm
    if (fabs(err) < POS_TOL_TURNS) { setPwm(0); return true; }
    int pwm;
    if (vReq > 0 && fabs(err) > DECEL_TURNS) pwm = pwmForSpeed(vReq, curD());
    else if (vReq > 0)                        pwm = MOVE_PWM_MIN;
    else pwm = constrain((int)(MOVE_PWM_MIN + KP_PWM_PER_TURN * fabs(err)), MOVE_PWM_MIN, MOVE_PWM_MAX);
    setPwm(err > 0 ? -pwm : pwm);
    int32_t p = getPos();
    if (abs(p - last) > STALL_TICKS) { last = p; tMove = millis(); }
    if (millis() - tMove > STALL_MS * 2) {
      setPwm(0);
      if (err > 0 && !triedUnjam) {                               // mở mà kẹt: worm đang tự hãm dưới tải
        triedUnjam = true;
        if (unjam(-1)) { last = getPos(); tMove = millis(); continue; }
      }
      DEBUG_SERIAL.print("ERR,ket / vuong vat tai khe ho = "); DEBUG_SERIAL.print(curGap(), 1); DEBUG_SERIAL.println(" mm");
      return false;
    }
    if (millis() - t0 > MOVE_TIMEOUT_MS) { setPwm(0); DEBUG_SERIAL.println("ERR,timeout"); return false; }
  }
}

// Đi tới KHE HỞ giữa 2 mặt ngón = gap (mm); v > 0 = vận tốc yêu cầu (mm/s)
bool moveToD(float gap, float v = 0) {
  if (state == ST_NOT_HOMED) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return false; }
  if (!motorOk()) return false;
  gap = constrain(gap, 0, gapMax());
  state = ST_IDLE;                                                // rời vật (nếu đang giữ)
  bool ok = moveToTurns(dToTurns(gap + fingerOffset), v);
  if (ok) { DEBUG_SERIAL.print("OK,khe ho = "); DEBUG_SERIAL.print(curGap(), 1); DEBUG_SERIAL.println(" mm"); }
  return ok;
}

// Nhả không cần home (dùng sau khi nhảy răng làm sai điểm 0)
float realGap() { return state == ST_HOLDING ? holdD - fingerOffset : curGap(); }

void releaseRaw() {
  unjam(-1);
  driveUntilStall(-MOVE_PWM_MAX, dToTurns(RELEASE_MM) + 0.1, 8000);
  setPwm(0);
}

// =============== Home (giống 2F-85) ===============
bool home() {
  abortFlag = false;
  state = ST_NOT_HOMED;
  if (!motorOk()) return false;
  DEBUG_SERIAL.println("# HOME: dong toi khi 2 ngon cham nhau (KHONG de vat giua 2 ngon)...");
  int r = driveUntilStall(+HOME_FAST_PWM, HOME_MAX_TURNS, MOVE_TIMEOUT_MS);
  if (r < 0) return false;
  if (r == 0) { DEBUG_SERIAL.println("ERR,dong het HOME_MAX_TURNS ma khong cham -> kiem tra co khi"); return false; }
  if (!unjam(-1)) return false;                                   // lùi lại rồi chạm lại chậm -> điểm 0 lặp lại tốt
  if (driveUntilStall(-HOME_FAST_PWM, HOME_BACKOFF_TURNS, 5000) < 0) return false;
  delay(200);
  r = driveUntilStall(+HOME_SLOW_PWM, HOME_BACKOFF_TURNS + 0.3, 15000);
  if (r != 1) { DEBUG_SERIAL.println("ERR,cham lan 2 that bai"); return false; }
  // 2 ngón chạm nhau <=> cơ cấu mở fingerOffset -> điểm D = 0 của cơ cấu nằm "đóng hơn" chỗ chạm bấy nhiêu vòng
  pos0 = getPos() + (int32_t)lround(CLOSE_SIGN * (dToTurns(fingerOffset) - (fingerSet == 1 ? HOME_WINDUP_TURNS_RIGID : HOME_WINDUP_TURNS_TACTILE)) * TPT);   // điểm chạm thật = vị trí kẹt lùi HOME_WINDUP_TURNS_*
  state = ST_IDLE;
  DEBUG_SERIAL.print("# HOME: ket tai khe ho = "); DEBUG_SERIAL.print(curGap(), 1); DEBUG_SERIAL.println(" mm (da bu bien dang; diem cham that = khe ho 0)");
  if (!unjam(-1)) return false;
  if (!moveToD(gapMax())) return false;
  DEBUG_SERIAL.println("OK,HOME xong");
  return true;
}

// =============== Ép ở PWM cố định (vòng hở) + giám sát nhảy răng ===============
// 0 = OK, 1 = nhảy răng / bộ truyền nhường, -1 = dừng khẩn. Kết thúc luôn tắt PWM (worm giữ lực).
int squeeze(int pwm, uint32_t ms, int32_t refPos) {
  setPwm(pwm);
  uint32_t t0 = millis();
  while (millis() - t0 < ms) {
    checkAbort();
    if (abortFlag) { setPwm(0); return -1; }
    float moved = (float)(getPos() - refPos) * CLOSE_SIGN / TPT;
    if (moved > SKIP_TURNS) { setPwm(0); return 1; }
    if (vfMeasure && millis() - t0 + VF_SAMPLE_MS >= ms && !digitalRead(PIN_DT)) {   // 0,4 s cuối lúc ép
      long r; if (readRaw(r)) { vfSum += r; vfCnt++; }
    }
  }
  setPwm(0);
  return 0;
}

void onToothSkip() {
  state = ST_NOT_HOMED;                                           // điểm 0 đã lệch ~1 vòng motor / răng
  DEBUG_SERIAL.println("ERR,NHAY RANG (motor quay them khi dang ep) -> diem 0 da lech.");
  DEBUG_SERIAL.println("# Gui R de nha, roi H de home lai. Giam luc kep hoac kiem tra rang banh vit.");
}

// Lực yêu cầu nằm ngoài bảng ở bề rộng D (hoặc Vin thấp làm chạm trần PWM): báo rõ lực thật sự đặt được
void warnOutOfTable(float F, float D, float Fset) {
  DEBUG_SERIAL.print("WARN,FORCE_OUT_OF_TABLE: requested "); DEBUG_SERIAL.print(F, 2);
  DEBUG_SERIAL.print(" N, table range at width "); DEBUG_SERIAL.print(D - fingerOffset, 1);
  DEBUG_SERIAL.print(" mm is "); DEBUG_SERIAL.print(forceMinAt(D), 2);
  DEBUG_SERIAL.print(" - "); DEBUG_SERIAL.print(forceMaxAt(D), 2);
  DEBUG_SERIAL.print(" N -> gripping at ~"); DEBUG_SERIAL.print(Fset, 2); DEBUG_SERIAL.println(" N");
}

// =============== Kẹp vật ===============
// expectWidth > 0: bề rộng vật đã biết (chế độ F) -> dùng để nhận ra kẹt ma sát khi tiến vào ở PWM thấp
bool grip(float F, float Dpre, float expectWidth) {
  abortFlag = false;
  if (state == ST_NOT_HOMED) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return false; }
  if (!motorOk()) return false;
  if (state == ST_HOLDING && !moveToD(realGap() + 3)) return false;  // đang giữ vật -> nhả (tính từ bề rộng vật thật) rồi kẹp lại
  if (Dpre > 0 && !moveToD(Dpre)) return false;

  // 1) Tiến vào ở PWM giống lúc calib, tới khi motor đứng lại
  float vin = readVin();
  bool clamped;
  int p = pwmForForce(F, curD(), vin, clamped);
  int approach = constrain(p, APPROACH_MIN, APPROACH_MAX);
  float expectTurns = (expectWidth > 0) ? dToTurns(curD()) - dToTurns(expectWidth + fingerOffset) : -1;
  DEBUG_SERIAL.print("# KEP: luc "); DEBUG_SERIAL.print(F, 2);
  DEBUG_SERIAL.print(" N, tien vao o PWM "); DEBUG_SERIAL.println(approach);
  if (approach < APPROACH_START && expectTurns < 0)
    DEBUG_SERIAL.println("# Luu y: PWM < 160 khi chua biet be rong vat: dong co co the dung truoc khi cham (ma sat). Biet kich co thi dung F.");
  // Biết bề rộng (F, C): chỉ cho tiến vào tới khe hở MISS_RATIO * bề rộng khai báo; tới đó mà chưa chạm = chưa gắp được vật
  float maxTurns = openTurns() + 0.05;
  if (expectWidth > 0) maxTurns = min(maxTurns, dToTurns(curD()) - dToTurns(MISS_RATIO * expectWidth + fingerOffset) + windupTurns(approach));
  int r = approachUntilStall(approach, maxTurns, expectTurns);
  if (r < 0) return false;
  DEBUG_SERIAL.print("# Da tien vao o PWM "); DEBUG_SERIAL.println(approach);
  float Dc = loadedD(approach);                                   // độ mở cơ cấu tại chỗ chạm (cho cos alpha), đã bù biến dạng khi ép
  if (expectWidth > 0 && r == 0) {
    DEBUG_SERIAL.print("ERR,CHUA GAP DUOC VAT: dong toi khe ho "); DEBUG_SERIAL.print(curGap(), 1);
    DEBUG_SERIAL.print(" mm (50% khai bao "); DEBUG_SERIAL.print(expectWidth, 1); DEBUG_SERIAL.println(" mm) ma chua cham vat -> mo het");
    state = ST_IDLE;
    moveToD(gapMax());
    return false;
  }
  if (r == 0 || Dc - fingerOffset < NO_OBJECT_MM) {
    DEBUG_SERIAL.println("ERR,khong co vat (2 ngon cham nhau) -> mo het");
    state = ST_IDLE;
    unjam(-1);
    moveToD(gapMax());
    return false;
  }

  // 2) Tính lại PWM theo bề rộng vật thật, ép 1 s rồi tắt PWM
  int32_t contact = getPos();
  vin = readVin();
  p = pwmForForce(F, Dc, vin, clamped);
  int pMax = min((int)lround(GRIP_PWM_MAX * CAL_VIN / constrain(vin, 6.0f, 16.0f)), 885);
  if (p > pMax) { p = pMax; clamped = true; }
  int sr = squeeze(p, SQUEEZE_MS, contact);
  if (sr < 0) { DEBUG_SERIAL.println("# Dung khan"); return false; }
  if (sr > 0) { onToothSkip(); return false; }

  state = ST_HOLDING;
  holdTarget = F;
  holdPwm = p;
  holdD = loadedD(p);
  holdPos = getPos();
  holdForce = forceForPwm(p, holdD, vin);
  if (clamped && holdForce > holdTarget) holdTarget = holdForce;   // lực yêu cầu dưới đáy bảng -> lực đặt = lực thực, để nấc tăng khi trượt (C) tăng thật
  tLastRefresh = millis();
  tPeriodic = millis(); nPeriodic = 0;
  simSlip = false;
  DEBUG_SERIAL.print("OK,GRIP: be rong vat = "); DEBUG_SERIAL.print(holdD - fingerOffset, 1);
  DEBUG_SERIAL.print(" mm, PWM = "); DEBUG_SERIAL.print(p);
  DEBUG_SERIAL.print(", Vin = "); DEBUG_SERIAL.print(vin, 1);
  DEBUG_SERIAL.print(" V, luc giu ~ "); DEBUG_SERIAL.print(holdForce, 2); DEBUG_SERIAL.println(" N");
  if (clamped) warnOutOfTable(F, holdD, holdForce);
  return true;
}

// =============== Chế độ 1: ĐO BỀ RỘNG VẬT ===============
// Tiến vào ở W_PWM (160, PWM nhỏ nhất tự khởi động được, ~10 N) tới khi chạm, đọc khe hở, rồi mở về vị trí trước khi đo.
// Không dùng PWM thấp + đá như F: chưa biết vật ở đâu nên không phân biệt được "chạm" với "kẹt ma sát".
float measureWidth() {
  abortFlag = false;
  if (state == ST_NOT_HOMED) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return -1; }
  if (!motorOk()) return -1;
  if (state == ST_HOLDING && !moveToD(realGap() + 3)) return -1;
  float gap0 = curGap();                                          // vị trí trước khi đo -> đo xong quay về đây
  int ap = W_PWM;
  DEBUG_SERIAL.println("# DO BE RONG: tien vao nhe toi khi cham...");
  int r = approachUntilStall(ap, openTurns() + 0.05, -1);
  if (r < 0) return -1;
  float w = loadedD(ap) - fingerOffset;                           // đã bù biến dạng khi ép ở PWM ap
  if (r == 0 || w < NO_OBJECT_MM) {
    DEBUG_SERIAL.println("ERR,khong co vat (2 ngon cham nhau)");
    state = ST_IDLE; unjam(-1); moveToD(gapMax()); return -1;
  }
  DEBUG_SERIAL.print("WIDTH,"); DEBUG_SERIAL.print(w, 1);
  DEBUG_SERIAL.print(",pwm_tien_vao="); DEBUG_SERIAL.print(ap);
  DEBUG_SERIAL.print(",luc_cham~"); DEBUG_SERIAL.print(forceForPwm(ap, loadedD(ap), readVin()), 1); DEBUG_SERIAL.println("N");
  state = ST_IDLE;
  unjam(-1);
  moveToD(gap0, V_MAX_MM_S);                                      // nhả vật, mở nhanh về vị trí trước khi đo
  return w;
}

// =============== Chế độ 3: KẸP VẬT ĐÃ BIẾT KÍCH CỠ ===============
// Chạy nhanh (V_MAX) tới cách vật APPROACH_MARGIN_MM rồi tiến vào + ép như chế độ 2 (grip)
bool gripKnown(float F, float width) {
  abortFlag = false;
  if (state == ST_NOT_HOMED) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return false; }
  if (width <= 0 || width > gapMax()) { DEBUG_SERIAL.print("ERR,be rong vat ngoai 0-"); DEBUG_SERIAL.print(gapMax(), 0); DEBUG_SERIAL.println(" mm"); return false; }
  float pre = width + APPROACH_MARGIN_MM;
  if (curGap() > pre + 0.5) {
    DEBUG_SERIAL.print("# Chay nhanh toi khe ho "); DEBUG_SERIAL.print(pre, 1); DEBUG_SERIAL.println(" mm...");
    if (!moveToD(pre, V_MAX_MM_S)) {
      // Bị chặn khi còn rộng hơn bề rộng khai báo + APPROACH_MARGIN_MM -> vật lớn hơn khai báo (hoặc đặt lệch): nhả ra
      if (!abortFlag && state != ST_NOT_HOMED && curGap() > pre - 0.5) {
        DEBUG_SERIAL.print("ERR,VAT QUA KICH CO: khai bao "); DEBUG_SERIAL.print(width, 1);
        DEBUG_SERIAL.print(" mm, bi chan o khe ho "); DEBUG_SERIAL.print(curGap(), 1); DEBUG_SERIAL.println(" mm -> mo het");
        moveToD(gapMax());
      }
      return false;
    }
  }
  if (!grip(F, -1, width)) return false;
  // Dự phòng: grip() đã dừng ở khe hở 50 % khai báo; nếu lúc ép vật bị bóp/tuột làm bề rộng <= 50 % thì cũng nhả ra
  float w = holdD - fingerOffset;
  if (w <= MISS_RATIO * width) {
    DEBUG_SERIAL.print("ERR,CHUA GAP DUOC VAT: be rong do "); DEBUG_SERIAL.print(w, 1);
    DEBUG_SERIAL.print(" mm <= 50% khai bao "); DEBUG_SERIAL.print(width, 1); DEBUG_SERIAL.println(" mm -> mo het");
    state = ST_IDLE;
    moveToD(gapMax());
    return false;
  }
  return true;
}

// =============== Chế độ 4: KẸP THEO CẢM BIẾN XÚC GIÁC ===============
// Kẹp như chế độ 3 với lực người dùng nhập, rồi báo STATE,HOLD cho chương trình xử lý ảnh.
// Khi chương trình báo trượt (lệnh T), serviceHold() tăng lực SLIP_STEP_N và siết lại.
void leaveTactile() {
  if (!tactileMode) return;
  tactileMode = false;
  DEBUG_SERIAL.println(state == ST_NOT_HOMED ? "STATE,NOT_HOMED" : "STATE,IDLE");
}


// =============== Chọn bộ ngón (lúc khởi động hoặc lệnh M) ===============
// Bộ 1 = 2 ngón cứng, bộ 2 = 2 ngón tactile; chỉ khác offset. pos0 là điểm 0 của CƠ CẤU nên không phụ thuộc bộ ngón:
// đổi bộ ngón khi chưa tắt nguồn (worm tự hãm giữ vị trí) thì không cần home lại; đã tắt nguồn thì home với bộ ngón mới.
bool selectFingerSet(int set, float offset) {
  if (state == ST_HOLDING) { DEBUG_SERIAL.println("ERR,dang giu vat: nha (R/O) truoc khi doi bo ngon"); return false; }
  if (!isnan(offset) && (set == 1 || set == 2)) {
    if (offset < 0 || offset > 70) { DEBUG_SERIAL.println("ERR,offset phai trong 0-70 mm"); return false; }
    if (set == 2) tactileOffset = offset; else rigidOffset = offset;
  }
  float off;
  if (set == 1) off = rigidOffset;
  else if (set == 2) off = tactileOffset;
  else { DEBUG_SERIAL.println("ERR,vd: M1 (2 ngon cung) | M2 (2 ngon tactile) | M2 24 (nhap offset tactile, mm)"); return false; }
  if (isnan(off)) {
    DEBUG_SERIAL.println("ERR,chua co offset bo ngon tactile: do bang Z (xem ?) roi gui M2 <mm>");
    return false;
  }
  fingerSet = set;
  fingerOffset = off;
  DEBUG_SERIAL.print("OK,BO_NGON="); DEBUG_SERIAL.print(set);
  DEBUG_SERIAL.print(set == 1 ? " (2 ngon cung)" : " (2 ngon tactile)");
  DEBUG_SERIAL.print(",offset="); DEBUG_SERIAL.print(off, 2); DEBUG_SERIAL.print("mm,khe_ho_max="); DEBUG_SERIAL.print(gapMax(), 1);
  DEBUG_SERIAL.println("mm");
  return true;
}

// Lúc khởi động: chờ người dùng chọn bộ ngón ("1", "2" hoặc "2 <mm>"); không có mặc định để tránh home sai offset.
void askFingerSet() {
  char buf[24]; uint8_t n = 0;
  DEBUG_SERIAL.println("# CHON BO NGON: gui M1 = 2 ngon cung | M2 = 2 ngon tactile (? = danh sach lenh)");
  while (true) {
    if (!DEBUG_SERIAL.available()) continue;
    char c = DEBUG_SERIAL.read();
    if (c != '\n' && c != '\r') { if (n < sizeof(buf) - 1) buf[n++] = c; continue; }
    if (!n) continue;
    buf[n] = 0; n = 0;
    char *p = buf, *e;
    while (*p == ' ') p++;
    if (*p == '?') { printHelp(); DEBUG_SERIAL.println("# CHON BO NGON: gui M1 = 2 ngon cung | M2 = 2 ngon tactile"); continue; }
    while (*p == ' ' || toupper(*p) == 'M') p++;
    float a = strtod(p, &e);
    if (e == p) { DEBUG_SERIAL.println("ERR,gui M1 hoac M2"); continue; }
    char *e2; float b = strtod(e, &e2); if (e2 == e) b = NAN;
    if (selectFingerSet((int)a, b)) return;
  }
}

// =============== Kiểm tra offset ngón (lệnh Z) ===============
// Đóng ở PWM khởi động nhỏ nhất về điểm 0 của encoder (độ mở cơ cấu D = 0, alpha = 0) rồi tắt PWM, worm giữ vị trí.
// Nếu 2 mặt ngón chạm nhau trước khi tới điểm 0 thì dừng tại chỗ chạm. In độ mở cơ cấu tại chỗ dừng; người dùng đo
// khe hở thật g giữa 2 mặt ngón bằng thước kẹp -> offset của bộ ngón đang lắp = D_dung - g (OFFSET_TACTILE_MM).
// Điểm 0 lấy từ lần home gần nhất, home lại tính theo offset bộ ngón đang chọn; vì vậy khi đo offset bộ ngón mới:
// chọn bộ 1 (2 ngón cứng, 5 mm), home, KHÔNG tắt nguồn, thay sang má tactile (worm tự hãm giữ vị trí), gửi Z, đo g,
// rồi gửi "M2 <D_co_cau - g>" (và điền giá trị đó vào OFFSET_TACTILE_MM để lần sau khỏi nhập).
bool gotoZero() {
  if (state == ST_NOT_HOMED) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return false; }
  if (!motorOk()) return false;
  state = ST_IDLE;
  float t = openTurns();
  int r = 0;
  if (t > POS_TOL_TURNS) {
    DEBUG_SERIAL.println("# ZERO: dong cham ve diem 0 cua encoder (D co cau = 0)...");
    r = driveUntilStall(+APPROACH_START, t, MOVE_TIMEOUT_MS);
    if (r < 0) return false;
  }
  delay(300);
  float D = curD();
  DEBUG_SERIAL.print(r == 1 ? "ZERO,cham truoc diem 0" : "ZERO,toi diem 0");
  DEBUG_SERIAL.print(",D_co_cau="); DEBUG_SERIAL.print(D, 2);
  DEBUG_SERIAL.print(",vong_mo="); DEBUG_SERIAL.print(openTurns(), 3);
  DEBUG_SERIAL.print(",khe_ho_firmware="); DEBUG_SERIAL.print(D - fingerOffset, 2);
  DEBUG_SERIAL.print(",bo_ngon="); DEBUG_SERIAL.print(fingerSet); DEBUG_SERIAL.print(",offset="); DEBUG_SERIAL.println(fingerOffset, 2);
  DEBUG_SERIAL.println("# Do khe ho that g giua 2 mat ngon: offset moi = D_co_cau - g. Gui O de mo ra.");
  return true;
}

// Fail safe của chế độ C: thoát chế độ C (báo STATE,IDLE), mở hết như lệnh O, về trạng thái idle.
void tactileFailSafe(const char *why) {
  setPwm(0);
  DEBUG_SERIAL.print("ERR,FAILSAFE che do C: "); DEBUG_SERIAL.print(why); DEBUG_SERIAL.println(" -> mo het");
  leaveTactile();
  moveToD(gapMax());                                              // như lệnh O; moveToD đặt state = ST_IDLE
}

// Đang siết lại ở chế độ C mà motor quay quá SKIP_TURNS: hoặc vật đã tuột (ngón đóng tự do), hoặc nhảy răng.
// Đóng tiếp ở PWM khởi động nhỏ nhất: đi tới khe hở ~0 (2 ngón chạm nhau) = mất vật; đứng lại sớm = còn vật -> nhảy răng.
bool objectLost() {
  float toZero = dToTurns(curD()) - dToTurns(fingerOffset);
  if (toZero <= 0.05) return true;
  int r = driveUntilStall(+APPROACH_START, toZero + 0.1, 5000);
  if (r < 0) return false;
  return r == 0 || loadedD(APPROACH_START) - fingerOffset < NO_OBJECT_MM;
}

bool gripTactile(float F, float width, float cap) {
  leaveTactile();
  slipSteps = 0; unsafeWarned = false;
  objCap = (!isnan(cap) && cap >= F) ? cap : NAN;
  if (!isnan(cap) && cap < F) DEBUG_SERIAL.println("WARN,FMAX_BELOW_START: object max force < initial force -> object limit ignored");
  if (!gripKnown(F, width)) return false;
  tactileMode = true;
  DEBUG_SERIAL.println("STATE,HOLD");
  return true;
}

// Siết lại ở lực holdTarget (dùng khi ngón lùi ra ở F/G hoặc cảm biến báo trượt)
void resqueeze(const char *why) {
  float vin = readVin();
  bool clamped;
  float D = loadedD(holdPwm);
  int p = pwmForForce(holdTarget, D, vin, clamped);
  int pMax = min((int)lround(GRIP_PWM_MAX * CAL_VIN / constrain(vin, 6.0f, 16.0f)), 885);
  if (p > pMax) { p = pMax; clamped = true; }
  if (tactileMode) DEBUG_SERIAL.println("SQZ,START");
  int sr = squeeze(p, REFRESH_SQUEEZE_MS, getPos());
  if (sr > 0 && tactileMode && objectLost()) {
    DEBUG_SERIAL.println("SQZ,END");
    tactileFailSafe("2 ngon dong ve khe ho 0 khi siet lai (vat da tuot)");
    return;
  }
  if (tactileMode) DEBUG_SERIAL.println("SQZ,END");
  if (ledOn) ledOffAt = millis() + 500;
  if (sr > 0) { onToothSkip(); return; }
  if (sr < 0) { DEBUG_SERIAL.println("# Dung khan"); return; }
  holdPwm = p;
  holdD = loadedD(p);
  holdPos = getPos();
  holdForce = forceForPwm(p, holdD, vin);
  if (clamped && why) warnOutOfTable(holdTarget, holdD, holdForce);   // why = nullptr: không in cảnh báo lặp lại
  if (why) {
    DEBUG_SERIAL.print("# Siet lai ("); DEBUG_SERIAL.print(why); DEBUG_SERIAL.print("): luc giu ~ ");
    DEBUG_SERIAL.print(holdForce, 2); DEBUG_SERIAL.println(" N");
  }
}

// Đang giữ vật: cảm biến xúc giác / encoder phát hiện trượt + siết lại khi ngón lùi ra
void serviceHold() {
  if (state != ST_HOLDING) return;

  if (tactileSlip() || simSlip) {                                 // vật trượt -> tăng lực một nấc
    simSlip = false;
    float fmax = forceMaxAt(loadedD(holdPwm));
    if (tactileMode && (slipSteps >= MAX_SLIP_STEPS || holdTarget >= fmax - 0.01 || (!isnan(objCap) && holdTarget >= objCap - 0.01))) {
      // giới hạn số lần tăng / lực tối đa theo vật / lực lớn nhất tại độ mở: không siết thêm, giữ nguyên lực,
      // cảnh báo (không chủ động thả vật; người vận hành quyết định)
      if (!unsafeWarned) {
        DEBUG_SERIAL.print("WARN,UNSAFE_HOLD: still slipping after "); DEBUG_SERIAL.print(slipSteps);
        DEBUG_SERIAL.print(" force steps, set force "); DEBUG_SERIAL.print(holdTarget, 2);
        DEBUG_SERIAL.println(" N -> holding force, no further increase (check off-center grasp / object too heavy)");
        unsafeWarned = true;
      }
      return;
    }
    if (holdTarget >= fmax - 0.01) {
      DEBUG_SERIAL.println("WARN,SLIP_AT_MAX_FORCE: object slipping at max force -> too heavy / too slippery");
    } else {
      if (tactileMode) slipSteps++;
      holdTarget = min(holdTarget + SLIP_STEP_N, isnan(objCap) ? fmax : min(fmax, objCap));
      DEBUG_SERIAL.print("WARN,SLIP_FORCE_UP: tactile slip -> force raised to "); DEBUG_SERIAL.print(holdTarget, 2); DEBUG_SERIAL.println(" N");
    }
    resqueeze("truot");
    tLastRefresh = millis();
    return;
  }

  float slip = (float)(getPos() - holdPos) * CLOSE_SIGN / TPT;    // > 0 = ngón đã đóng thêm
  if (slip > SLIP_TURNS) {
    DEBUG_SERIAL.print("WARN,FINGER_CREEP: object deformed / slipped, fingers closed by ");
    DEBUG_SERIAL.print(holdD - loadedD(holdPwm), 1); DEBUG_SERIAL.println(" mm");
    holdPos = getPos();
    holdD = loadedD(holdPwm);
  }

  // Chế độ C không siết định kỳ: mỗi lần siết chương trình xử lý ảnh bỏ qua ~1,1 s và đặt lại mốc tích luỹ;
  // lực tụt do rão tới mức vật trượt thì cảm biến báo và firmware siết lại.
  // Chế độ F/G: chỉ siết lại khi encoder thấy ngón đã lùi ra (mở ra > BACKOFF_TURNS so với lúc giữ); kiểm tra tối đa
  // mỗi REFRESH_MS. Ngoài ra siết định kỳ mỗi PERIODIC_MS, tối đa PERIODIC_MAX lần, để bù rão;
  // giới hạn số lần vì mỗi lần siết ở cùng PWM đẩy ngón vào thêm một chút và lực tăng dần.
  if (keepOn && !tactileMode && millis() - tLastRefresh >= REFRESH_MS) {
    tLastRefresh = millis();
    float back = (float)(holdPos - getPos()) * CLOSE_SIGN / TPT;  // > 0 = ngón đã mở ra
    if (back > BACKOFF_TURNS) {
      DEBUG_SERIAL.print("WARN,FINGER_BACKOFF: fingers opened by "); DEBUG_SERIAL.print(back, 3);
      DEBUG_SERIAL.println(" turn -> re-squeeze at set force");
      resqueeze("ngon lui ra");
    }
  }
  if (keepOn && !tactileMode && state == ST_HOLDING && nPeriodic < PERIODIC_MAX && millis() - tPeriodic >= PERIODIC_MS) {
    tPeriodic = millis(); nPeriodic++;
    DEBUG_SERIAL.print("# Siet dinh ky lan "); DEBUG_SERIAL.print(nPeriodic); DEBUG_SERIAL.print("/"); DEBUG_SERIAL.println(PERIODIC_MAX);
    resqueeze("dinh ky");
    tLastRefresh = millis();
  }
}


// =============== KIỂM CHỨNG ĐỘC LẬP LỰC ĐẶT ===============
bool vfPoint(int rep, float F, float width) {
  // nhả + mở tới bề rộng + 5 mm, tare khi ngón không chạm
  if (state == ST_HOLDING) { unjam(-1); state = ST_IDLE; }
  if (!moveToD(width + APPROACH_MARGIN_MM)) return false;
  delay(300);
  if (!tareMs(800)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return false; }
  vfSum = 0; vfCnt = 0; vfMeasure = true;
  bool ok = gripKnown(F, width);
  vfMeasure = false;
  if (!ok) {                                   // kẹp hỏng: ghi lại điểm rồi chạy tiếp (không dừng cả phép thử)
    DEBUG_SERIAL.print("VFFAIL,"); DEBUG_SERIAL.print(rep); DEBUG_SERIAL.print(','); DEBUG_SERIAL.println(F, 2);
    return !abortFlag;
  }
  float fEp = vfCnt ? (vfSum / vfCnt - hxOffset) * g2n() : NAN;
  delay(VF_HOLD_WAIT_MS);
  float fGiu, sd;
  if (!readForce(VF_SAMPLE_MS, fGiu, sd)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return false; }
  if (fGiu < -0.3 && fEp < -0.3) { forceSign = -forceSign; fGiu = -fGiu; fEp = -fEp; DEBUG_SERIAL.println("# Doi dau luc loadcell"); }
  int temp = dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID);
  DEBUG_SERIAL.print("VF,"); DEBUG_SERIAL.print(rep); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(F, 2);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(holdD - fingerOffset, 2); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(holdD, 2);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(holdPwm); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(readVin(), 2);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(holdForce, 3); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(fEp, 3);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(fGiu, 3); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(vfCnt);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.println(temp);
  uint32_t t = millis();
  while (millis() - t < VF_REST_MS) { checkAbort(); if (abortFlag) return false; }
  return true;
}

void verifyForces(float width, int n) {
  abortFlag = false;
  if (state == ST_NOT_HOMED) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return; }
  if (n < 1) n = 5;
  DEBUG_SERIAL.print("# KIEM CHUNG LUC: be rong "); DEBUG_SERIAL.print(width, 1); DEBUG_SERIAL.print(" mm, ");
  DEBUG_SERIAL.print(n); DEBUG_SERIAL.println(" luot x 6 muc luc (gui x de dung)");
  DEBUG_SERIAL.println("VFHDR,luot,F_dat_N,be_rong_mm,D_mm,pwm,vin_V,F_bang_N,F_ep_N,F_giu_N,so_mau_ep,nhiet_do_C");
  bool keep0 = keepOn; keepOn = false;
  for (int r = 1; r <= n && !abortFlag; r++)
    for (int k = 0; k < VF_N && !abortFlag; k++)
      if (!vfPoint(r, VF_SET[k], width)) { r = n + 1; break; }
  keepOn = keep0;
  if (state == ST_HOLDING) { unjam(-1); state = ST_IDLE; }
  moveToD(width + APPROACH_MARGIN_MM);
  DEBUG_SERIAL.println("VFEND");
}

// =============== LỰC GIỮ THEO THỜI GIAN ===============
void holdOverTime(float F, float width, float secs) {
  abortFlag = false;
  if (state == ST_NOT_HOMED) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return; }
  if (isnan(secs) || secs <= 0) secs = 600;
  if (state == ST_HOLDING) { unjam(-1); state = ST_IDLE; }
  if (!moveToD(width + APPROACH_MARGIN_MM)) return;
  delay(300);
  if (!tareMs(800)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return; }
  bool keep0 = keepOn; keepOn = false;
  if (!gripKnown(F, width)) { keepOn = keep0; return; }
  DEBUG_SERIAL.print("YTHDR,F_dat="); DEBUG_SERIAL.print(F, 2); DEBUG_SERIAL.print(",be_rong="); DEBUG_SERIAL.print(holdD - fingerOffset, 2);
  DEBUG_SERIAL.print(",pwm="); DEBUG_SERIAL.print(holdPwm); DEBUG_SERIAL.print(",F_bang="); DEBUG_SERIAL.println(holdForce, 3);
  uint32_t t0 = millis(), next = 0;
  while (millis() - t0 < (uint32_t)(secs * 1000)) {
    checkAbort(); if (abortFlag) break;
    if (millis() - t0 >= next) {
      float f, sd;
      if (readForce(VF_SAMPLE_MS, f, sd)) {
        if (next == 0 && f < -0.3) { forceSign = -forceSign; f = -f; }
        DEBUG_SERIAL.print("YT,"); DEBUG_SERIAL.print((millis() - t0) / 1000.0, 2); DEBUG_SERIAL.print(','); DEBUG_SERIAL.println(f, 3);
      }
      next += 1000;
    }
  }
  keepOn = keep0;
  DEBUG_SERIAL.println("YTEND");
}

// =============== Giao tiếp ===============
void printStatus() {
  DEBUG_SERIAL.print("STATUS,");
  DEBUG_SERIAL.print(state == ST_NOT_HOMED ? "CHUA_HOME" : state == ST_IDLE ? "RANH" : "DANG_GIU");
  if (state != ST_NOT_HOMED) { DEBUG_SERIAL.print(",khe_ho="); DEBUG_SERIAL.print(realGap(), 1); DEBUG_SERIAL.print("mm"); }
  if (state == ST_HOLDING) {
    DEBUG_SERIAL.print(",F_dat="); DEBUG_SERIAL.print(holdTarget, 2);
    DEBUG_SERIAL.print("N,F_uoc_tinh="); DEBUG_SERIAL.print(holdForce, 2);
    DEBUG_SERIAL.print("N,PWM="); DEBUG_SERIAL.print(holdPwm);
    DEBUG_SERIAL.print(",keep="); DEBUG_SERIAL.print(keepOn);
  }
  DEBUG_SERIAL.print(",load="); DEBUG_SERIAL.print(readLoad(), 1);
  DEBUG_SERIAL.print("%,Vin="); DEBUG_SERIAL.print(readVin(), 1);
  DEBUG_SERIAL.print("V,temp="); DEBUG_SERIAL.print(dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID));
  DEBUG_SERIAL.println("C");
}

void printRange() {
  float D = (state == ST_NOT_HOMED) ? CAL_D_MM : curD();
  DEBUG_SERIAL.print("RANGE,khe_ho="); DEBUG_SERIAL.print(D - fingerOffset, 1);
  DEBUG_SERIAL.print("mm: luc kep duoc "); DEBUG_SERIAL.print(forceMinAt(D), 2);
  DEBUG_SERIAL.print(" - "); DEBUG_SERIAL.print(forceMaxAt(D), 2); DEBUG_SERIAL.println(" N (moi ngon)");
}

void printHelp() {
  DEBUG_SERIAL.println("# Che do: W=do be rong vat | G <N>=kep vat chua biet kich co | F <N> <mm>=kep vat biet kich co | C <N> <mm>=kep + sua sai bang cam bien xuc giac");
  DEBUG_SERIAL.println("# Lenh:   H=home | D <mm> [mm/s]=toi khe ho (tuy chon van toc) | R=nha | O=mo het");
  DEBUG_SERIAL.println("#         K 0|1=tat/bat siet lai | T=gia lap truot | S=trang thai | L=dai luc");
  DEBUG_SERIAL.println("#         M1 | M2 [mm]=chon bo ngon (M1 = 2 ngon cung, M2 = 2 ngon tactile) | Z=dong ve diem 0 encoder de do offset ngon");
  DEBUG_SERIAL.println("#         B=reboot motor | X=dung khan | ?=tro giup");
  DEBUG_SERIAL.println("# [FIRMWARE DO KIEM CHUNG - chi dung tren ban thu co loadcell] V <be rong> [n]=kiem chung luc | Y <N> <be rong> [s]=luc theo thoi gian | N=doc loadcell | U=tare");
  DEBUG_SERIAL.print("# Bo ngon "); DEBUG_SERIAL.print(fingerSet); DEBUG_SERIAL.print(", offset "); DEBUG_SERIAL.print(fingerOffset, 2); DEBUG_SERIAL.println(" mm");
  printRange();
}

void handleLine(char *s) {
  while (*s == ' ') s++;
  if (!*s) return;
  char cmd = toupper(*s);
  float a = NAN, b = NAN, c3 = NAN;
  char *p = s + 1;
  char *e;
  float v = strtod(p, &e); if (e != p) { a = v; p = e; }
  v = strtod(p, &e);       if (e != p) { b = v; p = e; }
  v = strtod(p, &e);       if (e != p) { c3 = v; }
  abortFlag = false;
  if (tactileMode && !strchr("TSLKNU?", cmd)) leaveTactile();      // lệnh làm rời vật -> báo chương trình xử lý ảnh trước

  switch (cmd) {
    case 'H': home(); break;
    case 'D': if (isnan(a)) DEBUG_SERIAL.println("ERR,vd: D 40  hoac  D 40 15 (15 mm/s)"); else moveToD(a, isnan(b) ? 0 : b); break;
    case 'W': measureWidth(); break;                                                   // chế độ 1
    case 'G': if (isnan(a) || a <= 0) DEBUG_SERIAL.println("ERR,vd: G 12  hoac  G 12 60");
              else grip(a, isnan(b) ? -1 : b, -1); break;                             // chế độ 2
    case 'F': if (isnan(a) || a <= 0 || isnan(b)) DEBUG_SERIAL.println("ERR,vd: F 12 40  (12 N, vat rong 40 mm)");
              else gripKnown(a, b); break;                                            // chế độ 3
    case 'C': if (isnan(a) || a <= 0 || isnan(b)) DEBUG_SERIAL.println("ERR,vd: C 2 30  (2 N, vat rong 30 mm)  |  C 2 30 6  (toi da 6 N cho vat)");
              else gripTactile(a, b, c3); break;                                          // chế độ 4
    case 'R':
      if (state == ST_NOT_HOMED) { releaseRaw(); DEBUG_SERIAL.println("OK,da nha (chua home -> gui H)"); }
      // Đang giữ vật: encoder đọc khe hở nhỏ hơn bề rộng vật một phần biến dạng khi ép (windupTurns, tới ~0,5 vòng ở PWM 280,
      // ~15 mm khe hở) -> nhả tính từ bề rộng vật thật holdD, không từ vị trí encoder, nếu không ngón vẫn còn ép vật.
      else moveToD(realGap() + RELEASE_MM);
      break;
    case 'O': moveToD(gapMax()); break;
    case 'M': if (!isnan(c3) && (int)a == 2) HOME_WINDUP_TURNS_TACTILE = c3;    // M2 <offset> <phần quay quá khi home, vòng> (cấu hình đo: cứng + tactile = 0.152)
              selectFingerSet(isnan(a) ? 0 : (int)a, b); break;                      // chọn bộ ngón (M1 / M2)
    case 'Z': gotoZero(); break;                                                     // kiểm tra offset ngón
    case 'K': keepOn = !(a == 0); DEBUG_SERIAL.print("OK,keep="); DEBUG_SERIAL.println(keepOn); break;
    case 'E': ledMark(); break;                                                     // thử LED (bật 2 s), kiểm tra dây trước khi quay
    case 'T': if (state == ST_HOLDING) { ledMark(); simSlip = true; } else DEBUG_SERIAL.println("ERR,chua giu vat"); break;
    case 'V': if (isnan(a)) DEBUG_SERIAL.println("ERR,vd: V 30 5  (be rong loadcell 30 mm, 5 luot)"); else verifyForces(a, isnan(b) ? 5 : (int)b); break;
    case 'Q': if (isnan(a) || a <= 0 || a >= 1) { DEBUG_SERIAL.print("ERR,vd: Q 0.3 (nguong kep hut, hien tai "); DEBUG_SERIAL.print(MISS_RATIO, 2); DEBUG_SERIAL.println(")"); } else { MISS_RATIO = a; DEBUG_SERIAL.print("OK,MISS_RATIO="); DEBUG_SERIAL.println(MISS_RATIO, 2); } break;
    case 'Y': if (isnan(a) || isnan(b)) DEBUG_SERIAL.println("ERR,vd: Y 10 30 600  (10 N, be rong 30 mm, 600 s)"); else holdOverTime(a, b, c3); break;
    case 'U': if (tareMs(2000)) DEBUG_SERIAL.println("OK,tare"); else DEBUG_SERIAL.println("ERR,HX711"); break;
    case 'N': { float f, sd; if (readForce(400, f, sd)) { DEBUG_SERIAL.print("LUC,"); DEBUG_SERIAL.println(f, 3); } else DEBUG_SERIAL.println("ERR,HX711"); } break;
    case 'S': printStatus(); break;
    case 'L': printRange(); break;
    case 'B':
      DEBUG_SERIAL.println("# Reboot motor...");
      dxl.reboot(DXL_ID); delay(1000); setupMotor();
      state = ST_NOT_HOMED;                                       // reboot làm mất vị trí -> phải home lại
      if (motorOk()) DEBUG_SERIAL.println("OK,motor san sang -> gui H de home");
      break;
    case 'X': setPwm(0); DEBUG_SERIAL.println("# Dung"); break;
    case '?': printHelp(); break;
    default: DEBUG_SERIAL.println("ERR,lenh khong hop le (? de xem)"); break;
  }
}

void setup() {
  pinMode(PIN_DT, INPUT); pinMode(PIN_CLK, OUTPUT); digitalWrite(PIN_CLK, LOW);
  pinMode(LED_BUILTIN, OUTPUT); digitalWrite(LED_BUILTIN, LOW);
  pinMode(LED_EXT_PIN, OUTPUT); digitalWrite(LED_EXT_PIN, LOW);
  DEBUG_SERIAL.begin(115200);
  while (!DEBUG_SERIAL);
  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(2.0);
  setupMotor();
  DEBUG_SERIAL.println("# GRIPPER GRIP (luc vong ho theo bang calib) - OpenRB-150 + XL430");
  printHelp();
  if (!motorOk()) return;

  askFingerSet();
  DEBUG_SERIAL.println("# Tu dong HOME sau 3 s (gui x de bo qua)...");
  uint32_t t0 = millis();
  abortFlag = false;
  while (millis() - t0 < 3000 && !abortFlag) checkAbort();
  if (abortFlag) DEBUG_SERIAL.println("# Bo qua home. Gui H khi san sang.");
  else home();
}

void loop() {
  ledService();
  serviceHold();
  if (tactileMode && state != ST_HOLDING) leaveTactile();        // vd. nhảy răng khi siết lại
  static bool esc = false;                                        // đang bỏ qua mã phím đặc biệt (ESC [ ... ~, mũi tên)
  while (cmdAvailable()) {
    char c = cmdRead();
    if (esc) { if (isalpha(c) || c == '~') esc = false; continue; }
    if (c == 27) { esc = true; continue; }
    if (c == 8 || c == 127) { if (lineLen > 0) lineLen--; continue; }   // Backspace từ terminal gõ tay: xoá ký tự trước
    if (c == '\n' || c == '\r') {
      line[lineLen] = 0;
      handleLine(line);
      lineLen = 0;
    } else if (c >= 32 && lineLen < (int)sizeof(line) - 1) {
      line[lineLen++] = c;
    }
  }
}
