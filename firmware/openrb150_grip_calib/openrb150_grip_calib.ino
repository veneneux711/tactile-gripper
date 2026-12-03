// Calib lực kẹp gripper 2 ngón - OpenRB-150 + XL430-W250-T (worm gear) + loadcell HX711 10 kg
//
// ĐO TỪNG ĐIỂM ĐỘC LẬP, GIỐNG HỆT MỘT LẦN KẸP THẬT (lệnh G trong gripper_grip):
//   với mỗi mức PWM p:  mở khỏi loadcell -> tare -> tiến vào ở PWM approach = constrain(p, 60, 250)
//   (p < 160: đá ở 200 cho trục vít quay rồi hạ về p, giống gripper_grip)
//   tới khi motor đứng lại -> ép ở PWM p -> đo lực + Present Load khi đang ép
//   -> tắt PWM -> đo lực worm CÒN GIỮ -> (nghỉ) -> điểm tiếp theo lại mở ra từ đầu.
// => mỗi điểm không bị ảnh hưởng bởi lực đã khoá từ điểm trước (worm tự hãm), có cả lực va chạm
//    lúc tiến vào và lực còn lại sau khi tắt PWM - đúng như khi gripper kẹp vật thật.
//
// Quy trình tay:  c (đóng tới khi chạm loadcell) -> s (chạy 1 lượt, tự mở/tare/kẹp từng điểm)
// Tự động:        a (tìm loadcell rồi chạy AUTO_CYCLES lượt)
// Xong bấm q trên PC (log_and_fit.py) để fit PWM <-> lực.
//
// Phím (gửi 1 ký tự, không cần Enter):
//   c : đóng (JOG_PWM) - tự dừng khi chạm loadcell / kẹt
//   o : mở  (JOG_PWM)  - tự dừng khi chạm cữ / mở quá MAX_OPEN_TURNS từ vị trí chạm
//   space : dừng motor
//   . : nhích đóng NUDGE_TURNS vòng     , : nhích mở NUDGE_TURNS vòng
//   t : tare loadcell (ngón phải KHÔNG chạm loadcell)
//   f : in lực      p : in vị trí motor      h : trợ giúp
//   s : chạy 1 lượt đo từng điểm (ngón đang chạm loadcell, hoặc đã chạm từ trước)
//   x : dừng khẩn (cả khi đang đo)
//
// Chạm MAX_FORCE_N thì chủ động quay MỞ để nhả loadcell.
// HX711 đọc trực tiếp (không cần thư viện), cùng cách đọc với HX711_Calib_OpenRB150.
// snprintf trên OpenRB-150 không in được %f -> số thực in bằng Serial.print.

#include <Dynamixel2Arduino.h>

// ---------- Phần cứng ----------
#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial
const int      DXL_DIR_PIN = -1;      // OpenRB-150 tự xử lý hướng
const uint8_t  DXL_ID   = 1;
const uint32_t DXL_BAUD = 57600;

const int PIN_DT  = 4;                // HX711 DT  -> D4
const int PIN_CLK = 3;                // HX711 SCK -> D3
const int GAIN_PULSES = 25;           // 25 = kênh A gain 128 (giống sketch calib loadcell)
const int PULSE_US = 5;
float CALIB_K = 200.8892;             // raw / gram, từ HX711_Calib_OpenRB150

// ---------- Chiều ----------
const int CLOSE_SIGN = +1;            // đã test (dxl_direction_test): PWM dương = ĐÓNG
const int FORCE_SIGN = +1;            // tự đổi khi chạy nếu lực ra âm (firmware sẽ báo)

// ---------- Điều khiển tay ----------
// Đơn vị "vòng" = vòng trục motor (4096 tick), không phải vòng ngón kẹp
const int   JOG_PWM        = 300;     // PWM khi đóng/mở bằng tay (đã test chạy tốt ở 300)
const float NUDGE_TURNS    = 0.05;    // mỗi lần nhích . hoặc ,
const int   NUDGE_PWM      = 100;
const float MAX_OPEN_TURNS = 3.0;     // không cho mở quá bấy nhiêu vòng từ vị trí chạm (tránh đâm khung)
const uint32_t OPEN_STALL_MS  = 300;  // mở mà đứng yên quá lâu = chạm cữ -> dừng
const uint32_t CLOSE_STALL_MS = 1500; // đóng mà đứng yên, không thấy lực -> dừng

// ---------- Đo PWM -> lực (từng điểm) ----------
// Mỗi điểm ép ngắn (~1 s) rồi tắt PWM + nghỉ -> tới PWM 100% không bị Overload
// PWM_START = PT_APPROACH_MIN: PWM ép thấp hơn PWM tiến vào thì lực chỉ là lực va chạm lúc tiến vào
const int   PWM_START = 60, PWM_END = 300;      // 60-140: tiến vào bằng cú đá rồi hạ PWM (lực chạm < 10 N); 160-300: như cũ     // raw, 885 = 100%. 300: lượt quét hết dải cho thấy từ 340 motor quay khi ép (bộ truyền nhường); calib lần 2-4 thì ở 300 motor đã quay -> gripper_grip dùng tới 280.
                                                // Quét hết dải chỉ làm khi cần tìm giới hạn: mỗi lần nhảy răng làm mòn răng PET-CF, ngưỡng lùi dần
                                                // (2026-11-11: nhảy răng ở 620 -> ~460 -> 420; lực bão hoà 23 -> 19.5 -> 16.7 N)
const int   PT_APPROACH_START = 160;  // = APPROACH_START trong gripper_grip: PWM nhỏ nhất motor TỰ khởi động được
const int   PT_APPROACH_MIN = 60;     // = APPROACH_MIN trong gripper_grip (PHẢI GIỐNG): dưới 160 phải đá khởi động
const int   PT_KICK_PWM = 200;        // = KICK_PWM: đá ở mức này ...
const float PT_KICK_TURNS = 0.05;     // = KICK_TURNS: ... tới khi đi được bấy nhiêu vòng rồi hạ về PWM tiến vào
const float PT_EARLY_TURNS = 0.08;    // đứng lại chưa chạm, còn cách điểm chạm > 0.08 vòng -> kẹt ma sát -> đá lại
const int   PT_MAX_REKICK = 8;
const int   PT_APPROACH_MAX = 250;    // = APPROACH_MAX trong gripper_grip (PHẢI GIỐNG)
const int   PT_APPROACH_RAMP_MAX = 300;  // = APPROACH_RAMP_MAX: nếu motor không khởi động được ở PWM tiến vào thì tăng dần tới mức này
const int   PT_RAMP_STEP = 20;        // = RAMP_STEP: bước tăng mỗi lần đứng lại
const float PT_RAMP_MIN_TURNS = 0.05; // = RAMP_MIN_TURNS: đứng lại khi chưa đi được bấy nhiêu vòng = chưa khởi động được (chỉ hết rơ) -> tăng PWM
const uint32_t PT_STALL_MS = 250;     // = STALL_MS  trong gripper_grip: đứng yên bấy lâu = đã chạm
const int   PT_STALL_TICKS = 8;       // = STALL_TICKS trong gripper_grip
const float PT_GAP_TURNS = 0.3;       // mở cách điểm chạm bấy nhiêu vòng rồi mới tiến vào (đà như nhau mọi điểm)
const uint32_t PT_TARE_MS = 800;     // tare trước mỗi điểm (ngón không chạm) -> loại trôi loadcell
const uint32_t HOLD_WAIT_MS = 1000;   // tắt PWM xong chờ bấy lâu rồi đo lực worm còn giữ
const float BACKOFF_TURNS = 0.3;      // nhả lại sau mỗi lượt / khi chạm giới hạn
const int   BACKOFF_PWM   = 450;
const uint32_t SETTLE_MS = 600, SAMPLE_MS = 400;   // mỗi bước giữ PWM ~1 s
const uint32_t REST_BASE_MS = 600;    // nghỉ ở PWM 0 sau mỗi bước ...
const uint32_t REST_EXTRA_MS = 3000;  // ... + thêm theo (PWM/885)^2 -> PWM 100% nghỉ 3.6 s
const float CONTACT_N   = 0.3;

// ---------- Giới hạn bảo vệ GRIPPER (linkage PLA, worm PET-CF) ----------
const float MAX_FORCE_N       = 30.0; // lực tối đa cho phép (loadcell 10 kg chịu 98 N, gripper thì không)
const float MAX_SQUEEZE_TURNS = 1.0;  // ngón đóng thêm > 1 vòng servo kể từ lúc chạm = cơ cấu biến dạng quá
const float FORCE_DROP_FRAC   = 0.25; // lực tụt > 25 % so với max đã đạt khi PWM tăng = trượt / nứt / gãy

// ---------- Bảo vệ MOTOR ----------
const int   TEMP_PAUSE_C  = 55;       // nóng tới đây -> tạm dừng (PWM 0) chờ nguội
const int   TEMP_RESUME_C = 48;
const int   MAX_TEMP_C    = 65;       // tới đây -> dừng hẳn
const float PWM_UNIT_PCT = 100.0 / 885.0;
const int   TICKS_PER_TURN = 4096;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

struct DxlState {
  int presentPwm; float loadPct, velRpm, vin; int temp; int32_t pos;
};

enum Motion { M_STOP, M_CLOSING, M_OPENING };
Motion motion = M_STOP;
uint32_t tMove = 0, tPrint = 0;
int32_t lastPos = 0;

bool abortFlag = false;
long hxOffset = 0;
int  forceSign = FORCE_SIGN;
bool contactKnown = false;
int32_t contactPos = 0;
int  cycleNo = 0;

int nextPwm(int p) { return p < 300 ? p + 20 : p + 40; }   // bước mịn ở vùng lực tăng nhanh

// =============== In số ===============
void pf(float v, int dec) { DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(v, dec); }
void pl(long v)           { DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(v); }

// =============== HX711 ===============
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
  f  = (r - hxOffset) * g2n();
  sd = fabs(rs * g2n());
  return true;
}

bool tareMs(uint32_t ms) {
  double r, rs;
  if (!readRawWindow(ms, r, rs)) return false;
  hxOffset = (long)r;
  return true;
}
bool tare() { return tareMs(2000); }

// =============== Dynamixel ===============
void setPwm(int p) { dxl.setGoalPWM(DXL_ID, constrain(CLOSE_SIGN * p, -885, 885)); }
int32_t getPos()   { return dxl.getPresentPosition(DXL_ID); }
float turnsFrom(int32_t ref) { return (float)(getPos() - ref) * CLOSE_SIGN / TICKS_PER_TURN; }
DxlState readState() {
  DxlState s;
  s.presentPwm = CLOSE_SIGN * (int16_t)dxl.readControlTableItem(PRESENT_PWM, DXL_ID);
  s.loadPct    = CLOSE_SIGN * (int16_t)dxl.readControlTableItem(PRESENT_LOAD, DXL_ID) * 0.1;
  s.velRpm     = dxl.getPresentVelocity(DXL_ID, UNIT_RPM);
  s.vin        = dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, DXL_ID) * 0.1;
  s.temp       = dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID);
  s.pos        = getPos();
  return s;
}

void checkAbort() {
  while (DEBUG_SERIAL.available())
    if (DEBUG_SERIAL.read() == 'x') abortFlag = true;
}

void printStatus() {
  float f, sd;
  DEBUG_SERIAL.print("  F = ");
  if (readForce(1, f, sd)) DEBUG_SERIAL.print(f, 2); else DEBUG_SERIAL.print("?");
  DEBUG_SERIAL.print(" N   pos = "); DEBUG_SERIAL.print((float)getPos() / TICKS_PER_TURN, 2);
  DEBUG_SERIAL.print(" vong");
  if (contactKnown) { DEBUG_SERIAL.print("   (tu cho cham: "); DEBUG_SERIAL.print(turnsFrom(contactPos), 2); DEBUG_SERIAL.print(")"); }
  DEBUG_SERIAL.println();
}

// Quay `turns` vòng (dương = đóng) ở |pwm|, dừng khi đủ / kẹt / x. Trả số vòng đã quay.
float moveTurns(float turns, int pwm) {
  int32_t ref = getPos();
  setPwm(turns > 0 ? pwm : -pwm);
  uint32_t t0 = millis(), tm = millis();
  int32_t last = ref;
  while (millis() - t0 < 10000) {
    checkAbort();
    if (abortFlag) break;
    int32_t p = getPos();
    float done = (float)(p - ref) * CLOSE_SIGN / TICKS_PER_TURN;
    if (turns > 0 ? done >= turns : done <= turns) break;
    if (abs(p - last) > 10) { last = p; tm = millis(); }
    if (millis() - tm > 500) { DEBUG_SERIAL.println("# Ket / cham cu -> dung"); break; }
    delay(5);
  }
  setPwm(0);
  return turnsFrom(ref);
}

// =============== Lỗi phần cứng motor ===============
void setupMotor() {
  dxl.torqueOff(DXL_ID);
  dxl.writeControlTableItem(PWM_LIMIT, DXL_ID, 885);
  dxl.setOperatingMode(DXL_ID, OP_PWM);
  dxl.torqueOn(DXL_ID);
  setPwm(0);
}

// In lỗi nếu motor đang báo lỗi / tắt torque. Trả true nếu motor sẵn sàng chạy.
bool motorOk() {
  if (!dxl.ping(DXL_ID)) { DEBUG_SERIAL.println("# LOI: khong ping duoc XL430 (day / nguon VIN?)"); return false; }
  int err = dxl.readControlTableItem(HARDWARE_ERROR_STATUS, DXL_ID);
  int tq  = dxl.readControlTableItem(TORQUE_ENABLE, DXL_ID);
  if (err == 0 && tq == 1) return true;
  DEBUG_SERIAL.print("# LOI MOTOR: torque = "); DEBUG_SERIAL.print(tq);
  DEBUG_SERIAL.print(", hardware error = 0x"); DEBUG_SERIAL.print(err, HEX);
  if (err & 0x01) DEBUG_SERIAL.print(" [dien ap VIN]");
  if (err & 0x04) DEBUG_SERIAL.print(" [qua nhiet]");
  if (err & 0x08) DEBUG_SERIAL.print(" [encoder]");
  if (err & 0x10) DEBUG_SERIAL.print(" [soc dien]");
  if (err & 0x20) DEBUG_SERIAL.print(" [QUA TAI - bi ghi/ket]");
  DEBUG_SERIAL.println();
  DEBUG_SERIAL.println("# -> Kiem tra co khi (ket o cu?), roi bam r de reboot motor");
  return false;
}

// In các thanh ghi motor để chẩn đoán
void printDiag() {
  DEBUG_SERIAL.print("# DIAG: Vin = "); DEBUG_SERIAL.print(dxl.readControlTableItem(PRESENT_INPUT_VOLTAGE, DXL_ID) * 0.1, 1);
  DEBUG_SERIAL.print(" V, mode = ");     DEBUG_SERIAL.print(dxl.readControlTableItem(OPERATING_MODE, DXL_ID));
  DEBUG_SERIAL.print(" (16=PWM), torque = "); DEBUG_SERIAL.print(dxl.readControlTableItem(TORQUE_ENABLE, DXL_ID));
  DEBUG_SERIAL.print(", PWM_LIMIT = ");  DEBUG_SERIAL.print(dxl.readControlTableItem(PWM_LIMIT, DXL_ID));
  DEBUG_SERIAL.print(", goal PWM = ");   DEBUG_SERIAL.print((int16_t)dxl.readControlTableItem(GOAL_PWM, DXL_ID));
  DEBUG_SERIAL.print(", present PWM = "); DEBUG_SERIAL.print((int16_t)dxl.readControlTableItem(PRESENT_PWM, DXL_ID));
  DEBUG_SERIAL.print(", load = ");       DEBUG_SERIAL.print((int16_t)dxl.readControlTableItem(PRESENT_LOAD, DXL_ID) * 0.1, 1);
  DEBUG_SERIAL.print("%, temp = ");      DEBUG_SERIAL.print(dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID));
  DEBUG_SERIAL.print(" C, hw err = 0x"); DEBUG_SERIAL.println(dxl.readControlTableItem(HARDWARE_ERROR_STATUS, DXL_ID), HEX);
}

// Gỡ kẹt: xung PWM mạnh theo chiều ĐÓNG (đi khỏi cữ mở), tối đa UNJAM_MS
// Gỡ kẹt: xung ngắn, PWM tăng dần 450 -> 885 cho tới khi motor quay được (worm tự hãm dưới tải)
const int UNJAM_PWMS[] = {450, 550, 650, 750, 885};
const uint32_t UNJAM_MS = 400;        // mỗi mức 0.4 s (ngắn -> không kịp báo Overload)
const float UNJAM_OK_TURNS = 0.03;    // quay được bấy nhiêu = đã bứt ra
void unjam(int dir) {                 // dir = +1 xung chiều ĐÓNG, -1 xung chiều MỞ
  if (!motorOk()) return;
  DEBUG_SERIAL.println(dir > 0 ? "# Go ket: xung DONG manh..." : "# Go ket: xung MO manh...");
  for (int k = 0; k < 5; k++) {
    int32_t ref = getPos();
    setPwm(dir * UNJAM_PWMS[k]);
    uint32_t t0 = millis();
    while (millis() - t0 < UNJAM_MS && fabs(turnsFrom(ref)) < 0.1) {}
    setPwm(0);
    float t = turnsFrom(ref);
    DEBUG_SERIAL.print("#   PWM "); DEBUG_SERIAL.print(UNJAM_PWMS[k]);
    DEBUG_SERIAL.print(": quay "); DEBUG_SERIAL.print(t, 3); DEBUG_SERIAL.println(" vong");
    if (!motorOk()) return;
    if (fabs(t) >= UNJAM_OK_TURNS) { DEBUG_SERIAL.println("# Go ket: OK, da but ra"); return; }
    delay(300);
  }
  DEBUG_SERIAL.println("# Go ket: KHONG duoc ca o PWM 885 -> kiem tra co khi bang tay");
}

// Nhả loadcell khi đang kẹp: bứt ra bằng xung tăng dần, rồi lùi thêm BACKOFF_TURNS
void releaseGrip() {
  unjam(-1);
  moveTurns(-BACKOFF_TURNS, JOG_PWM);
}

void rebootMotor() {
  DEBUG_SERIAL.println("# Reboot motor...");
  dxl.reboot(DXL_ID);
  delay(1000);
  setupMotor();
  contactKnown = false;                // reboot -> vị trí multi-turn bị reset
  if (motorOk()) DEBUG_SERIAL.println("# Motor OK");
  printStatus();
}

// =============== Đóng/mở bằng tay (không chặn) ===============
void startMotion(Motion m) {
  if (!motorOk()) return;
  if (m == M_OPENING) {                // đang kẹp có lực -> bứt ra bằng xung mạnh trước khi mở thường
    float f, sd;
    if (readForce(100, f, sd) && f > 2 * CONTACT_N) {
      DEBUG_SERIAL.println("# Dang kep co luc -> xung MO manh de nha...");
      unjam(-1);
    }
  }
  motion = m;
  lastPos = getPos();
  tMove = tPrint = millis();
  setPwm(m == M_CLOSING ? JOG_PWM : -JOG_PWM);
  DEBUG_SERIAL.println(m == M_CLOSING ? "# Dang DONG... (space = dung)" : "# Dang MO... (space = dung)");
}

void stopMotion(const char *why) {
  setPwm(0);
  motion = M_STOP;
  DEBUG_SERIAL.print("# Dung: "); DEBUG_SERIAL.println(why);
  printStatus();
}

void serviceMotion() {
  if (motion == M_STOP) return;
  int32_t p = getPos();
  if (abs(p - lastPos) > 20) { lastPos = p; tMove = millis(); }

  if (motion == M_OPENING) {
    if (millis() - tMove > OPEN_STALL_MS) { stopMotion("cham cu / ket khi mo"); motorOk(); return; }
    if (contactKnown && turnsFrom(contactPos) <= -MAX_OPEN_TURNS) { stopMotion("da mo toi MAX_OPEN_TURNS"); return; }
    if (millis() - tPrint > 400) { tPrint = millis(); printStatus(); }
    return;
  }

  // Đang đóng: dừng ngay khi chạm loadcell
  float f, sd;
  if (readForce(1, f, sd) && fabs(f) > CONTACT_N) {
    setPwm(0);
    if (f < 0) {
      forceSign = -forceSign;
      DEBUG_SERIAL.print("# Luc ra AM khi kep -> tu doi dau luc. Nen sua trong code: FORCE_SIGN = ");
      DEBUG_SERIAL.println(forceSign);
    }
    contactPos = getPos();
    contactKnown = true;
    stopMotion("CHAM loadcell -> bam s de bat dau calib (hoac . de nhich them)");
    return;
  }
  if (millis() - tMove > CLOSE_STALL_MS) {
    stopMotion("ket khi dong ma KHONG thay luc (kiem tra loadcell / tare)");
    motorOk();                         // in lỗi phần cứng nếu có
    return;
  }
  if (millis() - tPrint > 400) { tPrint = millis(); printStatus(); }
}

// =============== Đo PWM -> lực ===============
// force_N = lực khi ĐANG ÉP ở goal_pwm, force_approach_N = lực sau khi tiến vào (trước khi ép),
// force_hold_N = lực worm còn giữ sau khi tắt PWM (= lực thật trên vật khi gripper đang giữ)
const char *HEADER_LINE =
  "HEADER,cycle,dir,goal_pwm,pwm_pct,v_eff,force_N,force_std,present_pwm,load_pct,"
  "velocity_rpm,vin,temp,position,approach_pwm,force_approach_N,force_hold_N";

void printData(int cyc, const char *dir, int pwm, float pct, float veff,
               float f, float sd, const DxlState &s, int ap, float fAp, float fHold) {
  DEBUG_SERIAL.print("DATA,"); DEBUG_SERIAL.print(cyc);
  DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(dir);
  pl(pwm); pf(pct, 2); pf(veff, 3); pf(f, 4); pf(sd, 4);
  pl(s.presentPwm); pf(s.loadPct, 1); pf(s.velRpm, 2); pf(s.vin, 1);
  pl(s.temp); pl((long)s.pos);
  pl(ap); pf(fAp, 4); pf(fHold, 4);
  DEBUG_SERIAL.println();
}

float readLoadPct() { return CLOSE_SIGN * (int16_t)dxl.readControlTableItem(PRESENT_LOAD, DXL_ID) * 0.1; }

// Cửa sổ đo trong lúc ĐANG ÉP: đọc xen kẽ HX711 (lực) và Present Load + vận tốc motor.
// Lực: trung bình cắt 25 % mỗi đầu. Load: trung bình + độ lệch chuẩn. vmax: |vận tốc| lớn nhất.
bool sampleWindow(uint32_t ms, float &f, float &fsd, float &ld, float &lsd, float &vmax) {
  long buf[MAXN];
  int n = 0, nl = 0;
  double ls = 0, lsq = 0;
  vmax = 0;
  uint32_t t0 = millis();
  while ((millis() - t0 < ms || n == 0) && millis() - t0 < ms + 1500) {
    if (!digitalRead(PIN_DT) && n < MAXN) { long r; if (readRaw(r)) buf[n++] = r; }
    float L = readLoadPct();
    ls += L; lsq += (double)L * L; nl++;
    float v = fabs(dxl.getPresentVelocity(DXL_ID, UNIT_RPM));
    if (v > vmax) vmax = v;
  }
  if (n == 0 || nl == 0) return false;
  sortL(buf, n);
  int lo = (n >= 4) ? n / 4 : 0, hi = (n >= 4) ? n - n / 4 : n;
  double s = 0, sq = 0;
  for (int i = lo; i < hi; i++) { s += buf[i]; sq += (double)buf[i] * buf[i]; }
  int m = hi - lo;
  double mean = s / m, rsd = sqrt(max(0.0, sq / m - mean * mean));
  f   = (mean - hxOffset) * g2n();
  fsd = fabs(rsd * g2n());
  ld  = ls / nl;
  lsd = sqrt(max(0.0, lsq / nl - (double)ld * ld));
  return true;
}

// Nghỉ có kiểm tra dừng khẩn; nếu motor nóng thì chờ nguội
bool restAndCool(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { checkAbort(); if (abortFlag) return false; delay(20); }
  int t = dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID);
  if (t >= TEMP_PAUSE_C) {
    DEBUG_SERIAL.print("# Motor "); DEBUG_SERIAL.print(t); DEBUG_SERIAL.print(" C -> tam dung cho nguoi xuong ");
    DEBUG_SERIAL.print(TEMP_RESUME_C); DEBUG_SERIAL.println(" C (worm van giu luc)...");
    while (t > TEMP_RESUME_C) {
      for (int k = 0; k < 50; k++) { checkAbort(); if (abortFlag) return false; delay(20); }
      t = dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID);
    }
    DEBUG_SERIAL.println("# Da nguoi, tiep tuc");
  }
  return true;
}

// Lý do dừng quét
enum StopReason { SR_NONE = 0, SR_FORCE, SR_SQUEEZE, SR_DROP, SR_OVERLOAD, SR_TEMP };
const char *reasonText(int r) {
  switch (r) {
    case SR_FORCE:    return "cham MAX_FORCE_N (bao ve gripper)";
    case SR_SQUEEZE:  return "ngon dong qua MAX_SQUEEZE_TURNS sau khi cham (co cau bien dang)";
    case SR_DROP:     return "luc tut dot ngot (truot / nut / gay?) -> KIEM TRA CO KHI";
    case SR_OVERLOAD: return "motor bao Overload (da tu reboot + nha)";
    case SR_TEMP:     return "motor qua nong";
    default:          return "het dai PWM (100%)";
  }
}

bool openUntilFree();                  // định nghĩa ở phần CALIB TỰ ĐỘNG

// Chờ ms, vẫn nhận dừng khẩn. false = người dùng bấm x
bool waitMs(uint32_t ms) {
  uint32_t t0 = millis();
  while (millis() - t0 < ms) { checkAbort(); if (abortFlag) return false; delay(5); }
  return true;
}

// Mở tới vị trí cách điểm chạm PT_GAP_TURNS -> mọi điểm tiến vào với đà như nhau
void moveToGap() {
  if (!contactKnown) return;
  float extra = -PT_GAP_TURNS - turnsFrom(contactPos);   // < 0 = cần mở thêm
  if (extra < -0.01) moveTurns(extra, JOG_PWM);
}

// Tiến vào ở pwm GIỐNG approachUntilStall() trong gripper_grip: chạy tới khi motor đứng yên PT_STALL_MS.
// - pwm >= PT_APPROACH_START: như cũ; motor không khởi động được thì tăng PWM từng PT_RAMP_STEP tới PT_APPROACH_RAMP_MAX.
// - pwm <  PT_APPROACH_START: đá ở PT_KICK_PWM tới khi đi được PT_KICK_TURNS rồi hạ về pwm. Vị trí loadcell đã biết
//   (contactPos) nên nếu đứng lại mà chưa chạm và còn xa > PT_EARLY_TURNS -> kẹt ma sát -> đá lại (giống chế độ F).
// pwm trả về qua tham chiếu = PWM thực sự đã tiến vào (ghi vào cột approach_pwm).
//  1 = đứng lại và có lực (fAp = lực ngay sau khi chạm, PWM đã tắt)
//  0 = không chạm được (lỗi cơ khí), -1 = dừng khẩn
//  2 = ở PWM này motor không tới được loadcell (kẹt ngay sát điểm chạm / hết số lần đá) -> bỏ qua điểm
//  3 = chạm loadcell ngay trong lúc đá -> lực là của cú đá, điểm không hợp lệ -> đo lại
int approachUntilStall(int &pwm, float maxTurns, float &fAp) {
  int32_t ref = getPos(), last = ref;
  uint32_t tm = millis();
  float sd;
  const bool low = pwm < PT_APPROACH_START;
  int kick = low ? PT_KICK_PWM : pwm;
  bool kicking = low, kickHit = false;
  float kickFrom = 0;
  int rekicks = 0;
  setPwm(kick);
  while (true) {
    checkAbort();
    if (abortFlag) { setPwm(0); return -1; }
    int32_t p = getPos();
    if (kicking && turnsFrom(ref) - kickFrom >= PT_KICK_TURNS) {   // đã thắng ma sát tĩnh -> hạ về PWM tiến vào
      kicking = false;
      setPwm(pwm);
      last = p; tm = millis();
    }
    if (abs(p - last) > PT_STALL_TICKS) { last = p; tm = millis(); }
    if (millis() - tm > PT_STALL_MS) {
      if (kicking && kick < PT_APPROACH_RAMP_MAX) {               // cú đá chưa đủ -> đá mạnh hơn
        kick = min(kick + PT_RAMP_STEP, PT_APPROACH_RAMP_MAX);
        DEBUG_SERIAL.print("# Tien vao: da khoi dong o PWM "); DEBUG_SERIAL.println(kick);
        setPwm(kick); tm = millis();
        continue;
      }
      if (!low && turnsFrom(ref) < PT_RAMP_MIN_TURNS && pwm < PT_APPROACH_RAMP_MAX) {   // mới hết rơ đã đứng -> tăng PWM
        pwm = min(pwm + PT_RAMP_STEP, PT_APPROACH_RAMP_MAX);
        DEBUG_SERIAL.print("# Tien vao: motor khong khoi dong, tang PWM len "); DEBUG_SERIAL.println(pwm);
        setPwm(pwm); tm = millis();
        continue;
      }
      if (low && !kicking) {                                      // đứng lại ở PWM thấp: chạm thật hay kẹt ma sát?
        setPwm(0);
        float f0;
        if (readForce(60, f0, sd) && f0 < CONTACT_N) {            // chưa chạm
          float left = contactKnown ? -turnsFrom(contactPos) : 1.0;   // còn bao nhiêu vòng tới điểm chạm
          if (left > PT_EARLY_TURNS && rekicks < PT_MAX_REKICK) {
            rekicks++;
            DEBUG_SERIAL.print("# Tien vao PWM "); DEBUG_SERIAL.print(pwm);
            DEBUG_SERIAL.print(": dung som, con "); DEBUG_SERIAL.print(left, 2); DEBUG_SERIAL.println(" vong -> da lai");
            kicking = true; kickFrom = turnsFrom(ref);
            setPwm(kick); tm = millis();
            continue;
          }
          DEBUG_SERIAL.print("# PWM "); DEBUG_SERIAL.print(pwm);
          DEBUG_SERIAL.println(": motor khong toi duoc loadcell (ket ma sat sat diem cham) -> bo qua diem nay");
          return 2;
        }
      }
      break;                                                        // motor đứng lại = đã chạm
    }
    if (turnsFrom(ref) > maxTurns) {
      setPwm(0);
      DEBUG_SERIAL.println("ERR,tien vao het hanh trinh ma khong cham loadcell");
      return 0;
    }
    if (!digitalRead(PIN_DT)) {                                   // an toàn: chỉ đọc khi HX711 sẵn sàng (không chặn)
      long r;
      if (readRaw(r)) {
        float fNow = (r - hxOffset) * g2n();
        if (kicking && fNow > CONTACT_N) kickHit = true;            // chạm trong lúc đá
        if (fNow > MAX_FORCE_N) break;
      }
    }
  }
  setPwm(0);
  delay(50);
  if (!readForce(200, fAp, sd)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return 0; }
  if (fAp < CONTACT_N) {
    DEBUG_SERIAL.print("ERR,motor dung lai o PWM "); DEBUG_SERIAL.print(pwm);
    DEBUG_SERIAL.print(" ma chua cham loadcell (F = "); DEBUG_SERIAL.print(fAp, 2);
    DEBUG_SERIAL.println(" N) -> ma sat qua lon ca o PT_APPROACH_RAMP_MAX? kiem tra co khi");
    return 0;
  }
  if (kickHit) {
    DEBUG_SERIAL.print("# PWM "); DEBUG_SERIAL.print(pwm);
    DEBUG_SERIAL.println(": cham loadcell trong luc da khoi dong -> diem khong hop le, do lai");
    return 3;
  }
  return 1;
}

// MỘT ĐIỂM CALIB = một lần kẹp thật:
// mở khỏi loadcell -> tare -> tiến vào ở PWM approach tới khi đứng lại -> ép ở PWM p
// -> đo lực + Load khi đang ép -> tắt PWM -> đo lực worm còn giữ -> nghỉ (vẫn đang kẹp, PWM 0)
// -1 = lỗi (dừng khẩn / HX711 / không chạm), 0 = OK, > 0 = lý do dừng an toàn (StopReason)
// -2 = bỏ qua điểm này (PWM quá thấp, motor không tới được loadcell) -> lượt đo đi tiếp sang PWM kế
int measurePoint(int p, float &fMax) {
  int ap = constrain(p, PT_APPROACH_MIN, PT_APPROACH_MAX);
  float fAp = 0;
  int r = 3;
  for (int attempt = 0; attempt < 3 && r == 3; attempt++) {   // r = 3: chạm trong lúc đá -> mở ra đo lại
    // 1) Mở + tare (ngón không chạm)
    if (!openUntilFree()) return -1;
    moveToGap();
    if (!waitMs(200)) return -1;
    if (!tareMs(PT_TARE_MS)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return -1; }
    // 2) Tiến vào như gripper_grip
    ap = constrain(p, PT_APPROACH_MIN, PT_APPROACH_MAX);
    r = approachUntilStall(ap, PT_GAP_TURNS + 1.0, fAp);
  }
  if (r < 0) { DEBUG_SERIAL.println("ERR,dung boi nguoi dung"); return -1; }
  if (r == 0) return -1;
  if (r == 2 || r == 3) return -2;
  contactPos = getPos();               // vị trí chạm -> đo độ biến dạng khi ép
  contactKnown = true;

  // 3) Ép ở PWM p, đo lực + Present Load khi đang ép
  setPwm(p);
  if (!waitMs(SETTLE_MS)) { setPwm(0); DEBUG_SERIAL.println("ERR,dung boi nguoi dung"); return -1; }
  float f, sd, ld, lsd, vmax;
  bool okRead = sampleWindow(SAMPLE_MS, f, sd, ld, lsd, vmax);
  DxlState s = readState();
  setPwm(0);                           // tắt PWM, worm tự giữ
  if (!okRead) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return -1; }

  if (s.presentPwm == 0 || !motorOk()) {   // motor đã tự ngắt -> điểm này không hợp lệ, không ghi
    rebootMotor();
    releaseGrip();
    return SR_OVERLOAD;
  }

  // 4) Lực worm còn giữ sau khi tắt PWM
  float fHold, sdh;
  if (!waitMs(HOLD_WAIT_MS)) { DEBUG_SERIAL.println("ERR,dung boi nguoi dung"); return -1; }
  if (!readForce(SAMPLE_MS, fHold, sdh)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return -1; }

  float pct = p * PWM_UNIT_PCT;
  s.loadPct = ld;                      // Load TRUNG BÌNH trong cửa sổ đo
  s.velRpm  = vmax;                    // ~0 = motor đứng yên (đang ép thật)
  printData(cycleNo, "up", p, pct, pct / 100.0 * s.vin, f, sd, s, ap, fAp, fHold);

  // ---- Giới hạn bảo vệ gripper ----
  int reason = SR_NONE;
  float squeeze = turnsFrom(contactPos);
  if (f > MAX_FORCE_N)                                   reason = SR_FORCE;
  else if (squeeze > MAX_SQUEEZE_TURNS)                  reason = SR_SQUEEZE;
  else if (fMax > 2.0 && f < fMax * (1 - FORCE_DROP_FRAC)) reason = SR_DROP;
  else if (s.temp >= MAX_TEMP_C)                         reason = SR_TEMP;
  if (f > fMax) fMax = f;
  if (reason) { releaseGrip(); return reason; }

  // Nghỉ: PWM càng cao nghỉ càng lâu
  float rr = p / 885.0;
  if (!restAndCool(REST_BASE_MS + (uint32_t)(REST_EXTRA_MS * rr * rr))) {
    DEBUG_SERIAL.println("ERR,dung boi nguoi dung");
    return -1;
  }
  return 0;
}

// Một lượt: đo từng điểm PWM_START -> PWM_END, mỗi điểm mở ra rồi kẹp lại từ đầu.
// Cần biết loadcell ở đâu: ngón đang chạm loadcell, hoặc đã chạm từ trước (c / lượt trước).
bool runCycle() {
  abortFlag = false;
  if (!motorOk()) return false;
  float f, sd;
  if (!readForce(300, f, sd)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return false; }
  if (f > CONTACT_N) { contactPos = getPos(); contactKnown = true; }
  if (!contactKnown) {
    DEBUG_SERIAL.print("# Chua biet vi tri loadcell (F = "); DEBUG_SERIAL.print(f, 2);
    DEBUG_SERIAL.println(" N). Dong kep bang c toi khi cham roi bam s (hoac bam a).");
    return false;
  }

  DEBUG_SERIAL.println(HEADER_LINE);
  DEBUG_SERIAL.print("# Bat dau luot "); DEBUG_SERIAL.print(cycleNo);
  DEBUG_SERIAL.print(": PWM "); DEBUG_SERIAL.print(PWM_START); DEBUG_SERIAL.print(" -> ");
  DEBUG_SERIAL.print(PWM_END); DEBUG_SERIAL.print(", moi diem: mo -> tare -> tien vao -> ep -> tat PWM -> do luc giu");
  DEBUG_SERIAL.print(", gioi han F <= "); DEBUG_SERIAL.print(MAX_FORCE_N, 0);
  DEBUG_SERIAL.println(" N  (x = dung khan)");

  bool ok = true;
  int reason = SR_NONE, p = PWM_START, pLast = PWM_START;
  float fMax = 0;
  while (true) {
    int r = measurePoint(p, fMax);
    if (r == -2) {                                   // PWM quá thấp ở lần này -> sang PWM kế
      if (p >= PWM_END) break;
      p = min(nextPwm(p), PWM_END);
      continue;
    }
    if (r < 0) { ok = false; break; }
    if (r > 0) { reason = r; break; }
    pLast = p;
    if (p >= PWM_END) break;
    p = min(nextPwm(p), PWM_END);
  }
  setPwm(0);
  if (ok && reason == SR_NONE) releaseGrip();   // các lý do khác đã nhả trong measurePoint()

  DEBUG_SERIAL.print("# Ket qua luot: luc max ~ "); DEBUG_SERIAL.print(fMax, 2);
  DEBUG_SERIAL.print(" N, PWM cuoi hop le "); DEBUG_SERIAL.print(pLast);
  DEBUG_SERIAL.print(" ("); DEBUG_SERIAL.print(pLast * PWM_UNIT_PCT, 0);
  DEBUG_SERIAL.print("%). Dung vi: "); DEBUG_SERIAL.println(reasonText(reason));

  if (ok) {
    DEBUG_SERIAL.print("CYCLE_DONE,"); DEBUG_SERIAL.println(cycleNo);
    DEBUG_SERIAL.println("# Xong luot. Luot tiep: s.  Xong het: bam q tren PC de fit.");
    cycleNo++;
  }
  printStatus();
  return ok;
}

// =============== CALIB TỰ ĐỘNG ===============
// Tìm loadcell 1 lần, rồi chạy AUTO_CYCLES lượt runCycle() (mỗi điểm tự mở / tare / kẹp lại),
// nghỉ cho motor nguội giữa các lượt
const int   AUTO_CYCLES       = 3;
const int   AUTO_FIND_PWM     = 300;   // lần đầu: đóng tìm loadcell
const float AUTO_FREE_N      = 0.15;  // |lực| < bấy nhiêu = ngón đã rời loadcell
const float AUTO_OPEN_STEP    = 0.1;   // mở từng bước 0.1 vòng, kiểm tra lực sau mỗi bước
const float AUTO_OPEN_MAX     = 2.0;   // mở tối đa 2 vòng từ chỗ bắt đầu nhả (vẫn chưa tới khung)
const float AUTO_EXTRA_GAP    = 0.2;   // rời rồi thì mở thêm 0.2 vòng cho chắc
const uint32_t AUTO_COOL_MS   = 10000; // nghỉ giữa các lượt
const int   AUTO_COOL_TEMP_C  = 45;    // ... và chờ motor <= 45 C

// Đóng ở pwm tới khi lực > CONTACT_N (so với tare hiện tại). Dừng nếu kẹt mà không có lực.
bool closeUntilContact(int pwm, float maxTurns) {
  int32_t ref = getPos(), last = ref;
  uint32_t tm = millis(), t0 = millis();
  bool triedUnjam = false;
  float f = 0, sd;
  setPwm(pwm);
  while (millis() - t0 < 60000) {
    checkAbort();
    if (abortFlag) { setPwm(0); return false; }
    if (readForce(1, f, sd) && f > CONTACT_N) {
      setPwm(0);
      DEBUG_SERIAL.print("# Cham loadcell, F = "); DEBUG_SERIAL.print(f, 2); DEBUG_SERIAL.println(" N");
      return true;
    }
    int32_t p = getPos();
    if (abs(p - last) > 20) { last = p; tm = millis(); }
    if (turnsFrom(ref) > maxTurns) break;
    if (millis() - tm > CLOSE_STALL_MS) {
      setPwm(0);
      if (!triedUnjam && turnsFrom(ref) < 0.05) {   // kẹt ngay từ đầu (vd ở cữ mở) -> bứt ra
        triedUnjam = true;
        unjam(+1);
        last = getPos(); tm = millis();
        setPwm(pwm);
        continue;
      }
      break;
    }
  }
  setPwm(0);
  DEBUG_SERIAL.print("ERR,dong "); DEBUG_SERIAL.print(turnsFrom(ref), 2);
  DEBUG_SERIAL.print(" vong ma khong thay luc (F = "); DEBUG_SERIAL.print(f, 2);
  DEBUG_SERIAL.println(" N) -> kiem tra loadcell / co khi");
  return false;
}

// Mở dần tới khi ngón rời loadcell (lực ổn định ~0 so với tare cũ, hoặc ngừng thay đổi), rồi mở thêm chút
bool openUntilFree() {
  unjam(-1);                           // worm đang tự hãm dưới tải -> bứt ra trước
  int32_t ref = getPos();
  float fPrev = 1e9, f, sd;
  int stuck = 0;
  while (-turnsFrom(ref) < AUTO_OPEN_MAX) {
    checkAbort();
    if (abortFlag) return false;
    float moved = moveTurns(-AUTO_OPEN_STEP, JOG_PWM);
    if (abortFlag) return false;
    if (fabs(moved) < AUTO_OPEN_STEP * 0.5) {          // không quay được -> worm đang kẹt, bứt ra rồi thử lại
      if (++stuck > 5 || !motorOk()) { DEBUG_SERIAL.println("ERR,khong mo duoc (ket) -> kiem tra co khi"); return false; }
      unjam(-1);
      continue;
    }
    delay(150);
    if (!readForce(300, f, sd)) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return false; }
    // rời loadcell: lực ~0, hoặc lực không còn thay đổi khi mở thêm (tare cũ bị lệch)
    if (fabs(f) < AUTO_FREE_N || fabs(f - fPrev) < 0.05) {
      moveTurns(-AUTO_EXTRA_GAP, JOG_PWM);
      return true;
    }
    fPrev = f;
  }
  DEBUG_SERIAL.println("ERR,mo 2 vong ma luc van thay doi -> kiem tra co khi");
  return false;
}

// Mở thêm để thay sang ngón in dài hơn (độ mở calib tiếp theo): độ mở cơ cấu D tăng SPACER_OPEN_MM so với lúc chạm.
// Quy đổi D <-> vòng motor giống gripper_grip: D = 2 L sin(2 pi t / GEAR).
const float CAL_CONTACT_D_MM = 43.2;  // D cơ cấu lúc chạm loadcell ở lần calib này (người dùng đo)
const float SPACER_OPEN_MM   = 0.0;   // lần D 23.2: 25 (đủ để thay ngón dài thêm 20 mm); 0 = dừng ngay sau khi nhả
const float LINK_L_MM = 57.15, GEAR_RATIO = 20.0;
float dToTurnsCal(float D) { return GEAR_RATIO * asin(D / (2 * LINK_L_MM)) / (2 * PI); }

void openForSpacer() {
  if (SPACER_OPEN_MM <= 0) { DEBUG_SERIAL.println("# Xong: dung tai vi tri vua nha loadcell (khong mo them)"); return; }
  if (!contactKnown) { DEBUG_SERIAL.println("# Chua biet vi tri cham -> khong mo de thay ngon"); return; }
  float target = -(dToTurnsCal(CAL_CONTACT_D_MM + SPACER_OPEN_MM) - dToTurnsCal(CAL_CONTACT_D_MM));
  float extra = target - turnsFrom(contactPos);            // < 0 = cần mở thêm
  DEBUG_SERIAL.print("# Mo them de thay ngon dai hon: D tang ~"); DEBUG_SERIAL.print(SPACER_OPEN_MM, 0);
  DEBUG_SERIAL.print(" mm ("); DEBUG_SERIAL.print(-target, 2); DEBUG_SERIAL.println(" vong tu diem cham)");
  if (extra < -0.01) moveTurns(extra, JOG_PWM);
  DEBUG_SERIAL.print("# Da mo: "); DEBUG_SERIAL.print(-turnsFrom(contactPos), 2);
  DEBUG_SERIAL.println(" vong tu diem cham. Giu loadcell, thay ngon dai hon, roi c -> a/s de calib lan tiep.");
}

bool coolDown() {
  DEBUG_SERIAL.print("# Nghi cho motor nguoi...");
  uint32_t t0 = millis();
  while (millis() - t0 < AUTO_COOL_MS ||
         dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID) > AUTO_COOL_TEMP_C) {
    for (int k = 0; k < 25; k++) { checkAbort(); if (abortFlag) return false; delay(20); }
  }
  DEBUG_SERIAL.print(" xong ("); DEBUG_SERIAL.print(dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID));
  DEBUG_SERIAL.println(" C)");
  return true;
}

void autoCalib() {
  abortFlag = false;
  if (!motorOk()) return;
  float f, sd;
  DEBUG_SERIAL.print("# CALIB TU DONG: "); DEBUG_SERIAL.print(AUTO_CYCLES);
  DEBUG_SERIAL.println(" luot (x = dung khan bat cu luc nao)");

  // 1) Tìm loadcell: tare tạm, đóng tới khi lực tăng
  if (!tare()) { DEBUG_SERIAL.println("ERR,khong doc duoc HX711"); return; }
  DEBUG_SERIAL.println("# Buoc 1: tim loadcell...");
  if (!closeUntilContact(AUTO_FIND_PWM, 4.0)) goto fail;

  for (int c = 0; c < AUTO_CYCLES; c++) {
    DEBUG_SERIAL.print("# ===== Luot tu dong "); DEBUG_SERIAL.print(c + 1);
    DEBUG_SERIAL.print("/"); DEBUG_SERIAL.print(AUTO_CYCLES); DEBUG_SERIAL.println(" =====");
    // 2) Đo từng điểm (mỗi điểm tự mở -> tare -> tiến vào -> ép -> đo lực giữ), xong tự nhả
    if (!runCycle()) goto fail;
    // 3) Nghỉ
    if (c < AUTO_CYCLES - 1 && !coolDown()) goto fail;
  }
  // Bước cuối: KHÔNG mở hết (openUntilFree có thể mở tới 2 vòng -> loadcell tì vào linkage).
  // Chỉ mở thêm đủ để thay ngón (SPACER_OPEN_MM) rồi dừng. Phải làm TRƯỚC khi in AUTO_DONE:
  // log_and_fit.py nhận AUTO_DONE là gửi 'x' (dừng khẩn).
  openForSpacer();
  DEBUG_SERIAL.println("AUTO_DONE");
  DEBUG_SERIAL.println("# Calib tu dong xong. log_and_fit.py se tu fit.");
  return;

fail:
  setPwm(0);
  if (abortFlag) DEBUG_SERIAL.println("# Da dung khan");
  DEBUG_SERIAL.println("AUTO_FAIL");
  if (readForce(300, f, sd) && f > CONTACT_N) DEBUG_SERIAL.println("# Ngon con dang ep loadcell -> bam u roi o de nha");
}

void printHelp() {
  DEBUG_SERIAL.println("# Phim: c=dong  o=mo  space=dung  .=nhich dong  ,=nhich mo");
  DEBUG_SERIAL.println("#       t=tare  f=luc  p=vi tri  s=bat dau calib  x=dung khan  r=reboot motor  h=tro giup");
  DEBUG_SERIAL.println("#       u=xung MO manh (nha khi ket)  U=xung DONG manh (khi ket o cu mo)  d=chan doan");
  DEBUG_SERIAL.println("#       w=mo them de thay ngon dai hon (tu dong lam o cuoi calib a)");
  DEBUG_SERIAL.println("# Lan dau: c (dong toi khi cham loadcell) -> s. Cac luot sau: s");
  DEBUG_SERIAL.println("# Moi diem: mo -> tare -> tien vao nhu G -> ep o PWM -> tat PWM -> do luc worm giu");
  DEBUG_SERIAL.println("# >>> a = CALIB TU DONG (tim loadcell + 3 luot, nghi giua cac luot) <<<");
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  while (!DEBUG_SERIAL);

  pinMode(PIN_DT, INPUT);
  pinMode(PIN_CLK, OUTPUT);
  digitalWrite(PIN_CLK, LOW);

  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(2.0);
  if (!dxl.ping(DXL_ID))
    DEBUG_SERIAL.println("# CANH BAO: khong ping duoc XL430 (kiem tra ID/baud/nguon VIN)");
  setupMotor();
  motorOk();

  delay(500);
  if (!tare()) DEBUG_SERIAL.println("# CANH BAO: khong doc duoc HX711 (kiem tra day DT/SCK)");
  DEBUG_SERIAL.println("# San sang.");
  printHelp();
}

void loop() {
  serviceMotion();
  if (!DEBUG_SERIAL.available()) return;
  char c = DEBUG_SERIAL.read();
  float f, sd;

  if (c == ' ' || c == 'x') { if (motion != M_STOP) stopMotion("nguoi dung"); else setPwm(0); return; }
  if (motion != M_STOP && c != 'f' && c != 'p') stopMotion("doi lenh");   // lệnh khác -> dừng trước

  abortFlag = false;
  switch (c) {
    case 'c': startMotion(M_CLOSING); break;
    case 'o': startMotion(M_OPENING); break;
    case '.': moveTurns(+NUDGE_TURNS, NUDGE_PWM); printStatus(); break;
    case ',': moveTurns(-NUDGE_TURNS, NUDGE_PWM); printStatus(); break;
    case 't':
      if (tare()) DEBUG_SERIAL.println("# Tare xong");
      else DEBUG_SERIAL.println("ERR,khong doc duoc HX711");
      break;
    case 'f':
      if (readForce(500, f, sd)) {
        DEBUG_SERIAL.print("F,"); DEBUG_SERIAL.print(f, 3);
        DEBUG_SERIAL.print(" N  sd="); DEBUG_SERIAL.println(sd, 3);
      } else DEBUG_SERIAL.println("ERR,khong doc duoc HX711");
      break;
    case 'p': printStatus(); motorOk(); break;
    case 'r': rebootMotor(); break;
    case 'd': printDiag(); break;
    case 'u': unjam(-1); printStatus(); break;   // u = xung MỞ mạnh (nhả kẹt) - hay dùng
    case 'U': unjam(+1); printStatus(); break;   // U = xung ĐÓNG mạnh (khi kẹt ở cữ mở)
    case 's': runCycle(); break;
    case 'a': autoCalib(); break;
    case 'g': {                        // g = tiến vào ở PWM 300 tới khi kẹt rồi tắt PWM (worm giữ lực) - phép thử tìm chỗ chạm ngoài loadcell
      int ap = 300; float fAp;
      int32_t p0 = getPos();
      int r = approachUntilStall(ap, PT_GAP_TURNS + 1.0, fAp);
      setPwm(0); delay(500);
      DEBUG_SERIAL.print("# g: ket qua="); DEBUG_SERIAL.print(r);
      DEBUG_SERIAL.print("  di them "); DEBUG_SERIAL.print((getPos() - p0) / 4096.0, 3); DEBUG_SERIAL.println(" vong");
      if (readForce(300, f, sd)) { DEBUG_SERIAL.print("F_GIU,"); DEBUG_SERIAL.print(f, 3); DEBUG_SERIAL.println(" N (PWM da tat)"); }
      printStatus();
    } break;
    case 'w': openForSpacer(); printStatus(); break;   // w = mở để thay ngón dài hơn (như cuối calib tự động)
    case 'h': case '?': printHelp(); break;
  }
}
