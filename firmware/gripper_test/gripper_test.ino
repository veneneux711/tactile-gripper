// TEST THÔNG SỐ CƠ KHÍ - gripper 2 ngón song song, OpenRB-150 + XL430-W250-T (chế độ PWM) + trục vít 1:20
//
// File TEST LẤY THÔNG SỐ, tách riêng khỏi firmware điều khiển (gripper_grip). Không kẹp vật, không cần loadcell.
// Đo được bằng encoder XL430 (qua i = 20 và D = 2 L sin(theta)):
//   1. VẬN TỐC đóng/mở theo PWM       (lệnh V / A)   -> DATA..., SUM...
//   2. HÀNH TRÌNH thực tế             (lệnh M)       -> STROKE,D_max_mm,turns_open   (mở tới cữ cơ khí)
//   3. ĐỘ LẶP LẠI ĐIỂM 0 khi home     (lệnh P [n])   -> HOMEREP,n,range_ticks,sd_ticks,range_mm,sd_mm
//   T            : chạy cả 3 mục liên tiếp (M -> P -> A)
// LỰC KẸP / lực giữ / sai số lặp lực: đo bằng openrb150_grip_calib + loadcell (file riêng, cần loadcell).
// Má kẹp song song, tải trọng gắp thật: đo bằng thước / vật thật, không đo bằng firmware.
//
// Vận tốc: một lần đo = mở hết (D_MAX) -> ĐÓNG ở PWM cố định tới VEL_STOP_MM -> nghỉ -> MỞ ở cùng PWM tới D_MAX - 1.
// Mỗi VEL_LOG_MS in:   DATA,run,pwm,dir,t_ms,D_mm,v_mm_s,rpm,vin,load_pct
// Cuối mỗi chiều in:   SUM,run,pwm,dir,t_total_ms,v_avg_mm_s,v_max_mm_s,rpm_avg,vin
//   (v_avg tính trên đoạn VEL_D2_MM..VEL_D1_MM để bỏ đoạn tăng/giảm tốc; t_total = cả hành trình)
//
// Lệnh (Serial 115200, gõ rồi Enter):
//   H            : home (tìm điểm 0, 2 ngón chạm nhau)
//   V [pwm]      : đo vận tốc 1 lần ở PWM (mặc định 885 = 100 %)              vd: V 350
//   A            : đo vận tốc tự động: mỗi PWM trong AUTO_PWM[] lặp AUTO_REPEAT lần
//   M            : đo hành trình (mở tới cữ cơ khí)
//   P [n]        : home n lần (mặc định 5), in độ lặp lại điểm 0
//   T            : test tất cả (M, P, A)
//   O            : mở hết      D <mm> : tới độ mở D       S : trạng thái
//   B            : reboot motor        X : dừng khẩn (gửi bất cứ lúc nào)     ? : trợ giúp
//
// Ghi log bằng python/log_test.py để ra CSV + hình D(t), v(t) + tóm tắt cho báo cáo.

#include <Dynamixel2Arduino.h>

// ---------- Phần cứng (giống gripper_grip) ----------
#define DXL_SERIAL   Serial1
#define DEBUG_SERIAL Serial
const int      DXL_DIR_PIN = -1;
const uint8_t  DXL_ID   = 1;
const uint32_t DXL_BAUD = 57600;
const int      CLOSE_SIGN = +1;            // PWM dương = ĐÓNG

// ---------- Động học ----------
const float L_MM  = 57.15;
const float GEAR  = 20.0;
const float D_MAX = 90.0;                  // độ mở CƠ CẤU = khe hở làm việc 85 mm + FINGER_OFFSET_MM (giống gripper_grip)
const int   TPT   = 4096;
const float FINGER_OFFSET_MM = 5.0;        // = gripper_grip: khi 2 mặt ngón chạm nhau cơ cấu còn mở 5 mm. D trong file này = độ mở CƠ CẤU

// ---------- Thông số đo ----------
const uint32_t VEL_LOG_MS  = 20;           // chu kỳ ghi dữ liệu
const float    VEL_STOP_MM = 3.0 + FINGER_OFFSET_MM;   // dừng đóng khi khe hở còn 3 mm để 2 ngón không đập vào nhau
const float    VEL_D1_MM   = 70.0;         // đoạn tính vận tốc trung bình: D1 -> D2 (đóng) / D2 -> D1 (mở)
const float    VEL_D2_MM   = 15.0;
const uint32_t LEG_REST_MS = 800;          // nghỉ giữa đóng và mở
const int      AUTO_PWM[]  = {200, 350, 500, 650, 885};
const int      AUTO_N      = 5;
const int      AUTO_REPEAT = 3;
const uint32_t AUTO_REST_MS = 3000;        // nghỉ giữa các lần đo (motor nguội)
const int      STROKE_PWM   = 250;         // PWM mở tới cữ cơ khí khi đo hành trình (vừa đủ, tránh ép gãy cữ)
const float    STROKE_MAX_TURNS = 6.0;     // giới hạn an toàn khi tìm cữ mở
const int      HOMEREP_DEFAULT = 5;
const float    MM_PER_TICK_AT_0 = 2 * L_MM * (2 * PI / GEAR) / TPT;   // dD/dtick tại D = 0 (~0,0088 mm/tick)

// ---------- Chuyển động / home (giống gripper_grip) ----------
const int   STALL_TICKS = 8;
const uint32_t STALL_MS = 250;
const int   MOVE_PWM_MAX = 350, MOVE_PWM_MIN = 110;
const float KP_PWM_PER_TURN = 900;
const float POS_TOL_TURNS = 0.01;
const uint32_t MOVE_TIMEOUT_MS = 40000;
const int   HOME_FAST_PWM = 250, HOME_SLOW_PWM = 120;
const float HOME_BACKOFF_TURNS = 0.25, HOME_MAX_TURNS = 4.0;
const float HOME_WINDUP_TURNS = 0.285;   // = gripper_grip (bộ ngón cứng): lúc kẹt ở HOME_SLOW_PWM motor đã quay quá điểm chạm 0,285 vòng (đo bằng thước cặp)
const int   UNJAM_PWMS[] = {300, 450, 550, 650, 750, 885};
const int   UNJAM_STEPS = 6;
const uint32_t UNJAM_MS = 400;
const float UNJAM_OK_TURNS = 0.03;

Dynamixel2Arduino dxl(DXL_SERIAL, DXL_DIR_PIN);
using namespace ControlTableItem;

bool homed = false;
int32_t pos0 = 0;
bool abortFlag = false;
int runNo = 0;
char line[48];
int  lineLen = 0;

// =============== Motor cơ bản ===============
void setPwm(int p) { dxl.setGoalPWM(DXL_ID, constrain(CLOSE_SIGN * p, -885, 885)); }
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
float readRpm()    { return (int32_t)dxl.readControlTableItem(PRESENT_VELOCITY, DXL_ID) * 0.229; }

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

void checkAbort() {
  while (DEBUG_SERIAL.available()) {
    char c = DEBUG_SERIAL.read();
    if (c == 'x' || c == 'X') abortFlag = true;
  }
}

// =============== Động học ===============
float openTurns() { return (float)(pos0 - getPos()) * CLOSE_SIGN / TPT; }
float turnsToD(float t) { return 2 * L_MM * sin(t * 2 * PI / GEAR); }
float dToTurns(float D) { D = constrain(D, 0, D_MAX); return GEAR * asin(D / (2 * L_MM)) / (2 * PI); }
float curD() { return turnsToD(openTurns()); }

// =============== Chuyển động cơ bản (copy từ gripper_grip) ===============
int driveUntilStall(int pwm, float maxTurns, uint32_t timeoutMs) {
  int32_t ref = getPos(), last = ref;
  uint32_t t0 = millis(), tMove = millis();
  setPwm(pwm);
  while (true) {
    checkAbort();
    if (abortFlag) { setPwm(0); DEBUG_SERIAL.println("# Dung khan"); return -1; }
    int32_t p = getPos();
    float moved = (float)(p - ref) * CLOSE_SIGN / TPT;
    if ((pwm > 0 ? moved : -moved) >= maxTurns) { setPwm(0); return 0; }
    if (abs(p - last) > STALL_TICKS) { last = p; tMove = millis(); }
    if (millis() - tMove > STALL_MS) { setPwm(0); return 1; }
    if (millis() - t0 > timeoutMs) { setPwm(0); DEBUG_SERIAL.println("ERR,timeout"); return -1; }
  }
}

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

bool moveToTurns(float target) {
  int32_t last = getPos();
  uint32_t t0 = millis(), tMove = millis();
  bool triedUnjam = false;
  while (true) {
    checkAbort();
    if (abortFlag) { setPwm(0); DEBUG_SERIAL.println("# Dung khan"); return false; }
    float err = target - openTurns();
    if (fabs(err) < POS_TOL_TURNS) { setPwm(0); return true; }
    int pwm = constrain((int)(MOVE_PWM_MIN + KP_PWM_PER_TURN * fabs(err)), MOVE_PWM_MIN, MOVE_PWM_MAX);
    setPwm(err > 0 ? -pwm : pwm);
    int32_t p = getPos();
    if (abs(p - last) > STALL_TICKS) { last = p; tMove = millis(); }
    if (millis() - tMove > STALL_MS * 2) {
      setPwm(0);
      if (err > 0 && !triedUnjam) { triedUnjam = true; if (unjam(-1)) { last = getPos(); tMove = millis(); continue; } }
      DEBUG_SERIAL.print("ERR,ket tai D = "); DEBUG_SERIAL.print(curD(), 1); DEBUG_SERIAL.println(" mm");
      return false;
    }
    if (millis() - t0 > MOVE_TIMEOUT_MS) { setPwm(0); DEBUG_SERIAL.println("ERR,timeout"); return false; }
  }
}

bool moveToD(float D) {
  if (!homed) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return false; }
  if (!motorOk()) return false;
  bool ok = moveToTurns(dToTurns(constrain(D, 0, D_MAX)));
  if (ok) { DEBUG_SERIAL.print("OK,D = "); DEBUG_SERIAL.print(curD(), 1); DEBUG_SERIAL.println(" mm"); }
  return ok;
}

bool home() {
  abortFlag = false;
  homed = false;
  if (!motorOk()) return false;
  DEBUG_SERIAL.println("# HOME: dong toi khi 2 ngon cham nhau (KHONG de vat giua 2 ngon)...");
  int r = driveUntilStall(+HOME_FAST_PWM, HOME_MAX_TURNS, MOVE_TIMEOUT_MS);
  if (r < 0) return false;
  if (r == 0) { DEBUG_SERIAL.println("ERR,dong het HOME_MAX_TURNS ma khong cham"); return false; }
  if (!unjam(-1)) return false;
  if (driveUntilStall(-HOME_FAST_PWM, HOME_BACKOFF_TURNS, 5000) < 0) return false;
  delay(200);
  r = driveUntilStall(+HOME_SLOW_PWM, HOME_BACKOFF_TURNS + 0.3, 15000);
  if (r != 1) { DEBUG_SERIAL.println("ERR,cham lan 2 that bai"); return false; }
  pos0 = getPos() + (int32_t)lround(CLOSE_SIGN * (dToTurns(FINGER_OFFSET_MM) - HOME_WINDUP_TURNS) * TPT);   // giống gripper_grip (có bù phần quay quá)
  homed = true;
  if (!unjam(-1)) return false;
  if (!moveToD(D_MAX)) return false;
  DEBUG_SERIAL.println("OK,HOME xong");
  return true;
}

// =============== Đo vận tốc ===============
void printHeader() {
  DEBUG_SERIAL.println("HEADER,run,pwm,dir,t_ms,D_mm,v_mm_s,rpm,vin,load_pct");
}

// Một chiều: chạy ở pwm cố định (> 0 đóng, < 0 mở) tới Dstop, ghi dữ liệu. true = xong.
bool speedLeg(int pwm, const char *dir, float Dstop) {
  bool closing = pwm > 0;
  int32_t last = getPos();
  uint32_t t0 = millis(), tMove = t0, tLog = 0, tPrev = t0;
  float Dprev = curD();
  float t1 = -1, t2 = -1, vPeak = 0, rpmSum = 0; int rpmN = 0;
  setPwm(pwm);
  while (true) {
    checkAbort();
    if (abortFlag) { setPwm(0); DEBUG_SERIAL.println("# Dung khan"); return false; }
    uint32_t now = millis();
    int32_t p = getPos();
    float D = curD();
    if (closing ? (D <= Dstop) : (D >= Dstop)) break;
    if (abs(p - last) > STALL_TICKS) { last = p; tMove = now; }
    if (now - tMove > STALL_MS) { setPwm(0); DEBUG_SERIAL.println("ERR,ket khi do (co vat giua 2 ngon?)"); return false; }
    if (now - t0 > MOVE_TIMEOUT_MS) { setPwm(0); DEBUG_SERIAL.println("ERR,timeout"); return false; }
    if (now - tLog >= VEL_LOG_MS) {
      float dt = (now - tPrev) * 1e-3;
      float v = dt > 0 ? (D - Dprev) / dt : 0;                       // mm/s, âm = đóng
      if (fabs(v) > vPeak) vPeak = fabs(v);
      float rpm = readRpm();
      DEBUG_SERIAL.print("DATA,"); DEBUG_SERIAL.print(runNo); DEBUG_SERIAL.print(',');
      DEBUG_SERIAL.print(abs(pwm)); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(dir); DEBUG_SERIAL.print(',');
      DEBUG_SERIAL.print(now - t0); DEBUG_SERIAL.print(',');
      DEBUG_SERIAL.print(D, 2); DEBUG_SERIAL.print(',');
      DEBUG_SERIAL.print(v, 1); DEBUG_SERIAL.print(',');
      DEBUG_SERIAL.print(rpm, 1); DEBUG_SERIAL.print(',');
      DEBUG_SERIAL.print(readVin(), 1); DEBUG_SERIAL.print(',');
      DEBUG_SERIAL.println(readLoad(), 1);
      // mốc thời gian qua D1, D2 (và rpm trung bình trong đoạn đó)
      float Da = closing ? VEL_D1_MM : VEL_D2_MM, Db = closing ? VEL_D2_MM : VEL_D1_MM;
      if (t1 < 0 && ((closing && D <= Da) || (!closing && D >= Da))) t1 = now - t0;
      if (t2 < 0 && ((closing && D <= Db) || (!closing && D >= Db))) t2 = now - t0;
      if (t1 >= 0 && t2 < 0) { rpmSum += fabs(rpm); rpmN++; }
      Dprev = D; tPrev = now; tLog = now;
    }
  }
  setPwm(0);
  uint32_t tTotal = millis() - t0;
  float vAvg = (t1 >= 0 && t2 > t1) ? fabs(VEL_D1_MM - VEL_D2_MM) / ((t2 - t1) * 1e-3) : 0;
  DEBUG_SERIAL.print("SUM,"); DEBUG_SERIAL.print(runNo); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(abs(pwm)); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(dir); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(tTotal); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(vAvg, 1); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(vPeak, 1); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(rpmN ? rpmSum / rpmN : 0, 1); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.println(readVin(), 1);
  return true;
}

bool speedTest(int pwm) {
  if (!homed) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return false; }
  if (!motorOk()) return false;
  pwm = constrain(abs(pwm), MOVE_PWM_MIN, 885);
  runNo++;
  DEBUG_SERIAL.print("# RUN "); DEBUG_SERIAL.print(runNo); DEBUG_SERIAL.print(": do van toc o PWM "); DEBUG_SERIAL.print(pwm);
  DEBUG_SERIAL.println(" (KHONG de vat giua 2 ngon). Mo het truoc...");
  if (!moveToTurns(dToTurns(D_MAX))) return false;
  delay(LEG_REST_MS);
  if (!speedLeg(+pwm, "DONG", VEL_STOP_MM)) return false;
  delay(LEG_REST_MS);
  if (!speedLeg(-pwm, "MO", D_MAX - 1.0)) return false;
  DEBUG_SERIAL.println("OK,run xong");
  return true;
}

void autoTest() {
  if (!homed) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return; }
  DEBUG_SERIAL.println("# AUTO: bat dau");
  printHeader();
  for (int i = 0; i < AUTO_N; i++)
    for (int r = 0; r < AUTO_REPEAT; r++) {
      if (!speedTest(AUTO_PWM[i])) { DEBUG_SERIAL.println("# AUTO: dung do loi / dung khan"); return; }
      uint32_t t0 = millis();
      while (millis() - t0 < AUTO_REST_MS) { checkAbort(); if (abortFlag) return; }
    }
  DEBUG_SERIAL.println("END");
}

// =============== Đo hành trình (mở tới cữ cơ khí) ===============
bool strokeTest() {
  if (!homed) { DEBUG_SERIAL.println("ERR,chua home (gui H)"); return false; }
  if (!motorOk()) return false;
  DEBUG_SERIAL.println("# HANH TRINH: mo toi cu co khi...");
  if (!moveToTurns(dToTurns(D_MAX * 0.8))) return false;           // đi nhanh tới gần, rồi mở chậm tới cữ
  int r = driveUntilStall(-STROKE_PWM, STROKE_MAX_TURNS, 20000);
  if (r < 0) return false;
  if (r == 0) { DEBUG_SERIAL.println("ERR,mo het STROKE_MAX_TURNS ma khong cham cu"); return false; }
  delay(300);
  float turns = openTurns();
  float Dmax = 2 * L_MM * sin(turns * 2 * PI / GEAR);
  DEBUG_SERIAL.print("STROKE,"); DEBUG_SERIAL.print(Dmax, 2); DEBUG_SERIAL.print(','); DEBUG_SERIAL.println(turns, 3);
  DEBUG_SERIAL.print("# Cu co khi: co cau mo toi D = "); DEBUG_SERIAL.print(Dmax, 1);
  DEBUG_SERIAL.print(" mm (khe ho 2 ngon "); DEBUG_SERIAL.print(Dmax - FINGER_OFFSET_MM, 1);
  DEBUG_SERIAL.print(" mm). Hanh trinh LAM VIEC quy dinh trong firmware: D_MAX = "); DEBUG_SERIAL.print(D_MAX, 0); DEBUG_SERIAL.println(" mm");
  if (!unjam(+1)) return false;                                     // bứt worm khỏi cữ
  return moveToD(D_MAX);
}

// =============== Độ lặp lại điểm 0 (home nhiều lần) ===============
bool homeRepeat(int n) {
  if (!motorOk()) return false;
  n = constrain(n, 2, 30);
  int32_t p[30];
  DEBUG_SERIAL.print("# DO LAP LAI HOME: "); DEBUG_SERIAL.print(n); DEBUG_SERIAL.println(" lan...");
  for (int i = 0; i < n; i++) {
    if (!home()) return false;
    p[i] = pos0;
    DEBUG_SERIAL.print("HOMEPT,"); DEBUG_SERIAL.print(i + 1); DEBUG_SERIAL.print(','); DEBUG_SERIAL.println(pos0);
    delay(500);
  }
  int32_t mn = p[0], mx = p[0]; double mean = 0;
  for (int i = 0; i < n; i++) { mn = min(mn, p[i]); mx = max(mx, p[i]); mean += p[i]; }
  mean /= n;
  double var = 0;
  for (int i = 0; i < n; i++) var += (p[i] - mean) * (p[i] - mean);
  float sd = sqrt(var / (n - 1));
  DEBUG_SERIAL.print("HOMEREP,"); DEBUG_SERIAL.print(n); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print(mx - mn); DEBUG_SERIAL.print(','); DEBUG_SERIAL.print(sd, 1); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.print((mx - mn) * MM_PER_TICK_AT_0, 3); DEBUG_SERIAL.print(',');
  DEBUG_SERIAL.println(sd * MM_PER_TICK_AT_0, 3);
  DEBUG_SERIAL.print("# Diem 0 lech toi da "); DEBUG_SERIAL.print(mx - mn); DEBUG_SERIAL.print(" tick = ");
  DEBUG_SERIAL.print((mx - mn) * MM_PER_TICK_AT_0, 2); DEBUG_SERIAL.println(" mm do mo (1 tick ~ 0.0088 mm)");
  return true;
}

void allTests() {
  DEBUG_SERIAL.println("# TEST TAT CA: hanh trinh -> lap lai home -> van toc");
  if (!homed && !home()) return;
  if (!strokeTest()) return;
  if (!homeRepeat(HOMEREP_DEFAULT)) return;
  autoTest();
}

void printStatus() {
  DEBUG_SERIAL.print("STATUS,"); DEBUG_SERIAL.print(homed ? "SAN_SANG" : "CHUA_HOME");
  if (homed) { DEBUG_SERIAL.print(",D="); DEBUG_SERIAL.print(curD(), 1); DEBUG_SERIAL.print("mm"); }
  DEBUG_SERIAL.print(",Vin="); DEBUG_SERIAL.print(readVin(), 1);
  DEBUG_SERIAL.print("V,temp="); DEBUG_SERIAL.print(dxl.readControlTableItem(PRESENT_TEMPERATURE, DXL_ID));
  DEBUG_SERIAL.println("C");
}

void printHelp() {
  DEBUG_SERIAL.println("# Lenh: H=home | V [pwm]=van toc 1 lan | A=van toc tu dong | M=hanh trinh | P [n]=lap lai home");
  DEBUG_SERIAL.println("#       T=test tat ca (M,P,A) | O=mo het | D <mm>=toi do mo | S=trang thai | B=reboot | X=dung khan | ?");
}

void handleLine(char *s) {
  while (*s == ' ') s++;
  if (!*s) return;
  char cmd = toupper(*s);
  float a = NAN;
  char *e; float v = strtod(s + 1, &e); if (e != s + 1) a = v;
  abortFlag = false;
  switch (cmd) {
    case 'H': home(); break;
    case 'V': printHeader(); speedTest(isnan(a) ? 885 : (int)a); break;
    case 'A': autoTest(); break;
    case 'M': strokeTest(); break;
    case 'P': homeRepeat(isnan(a) ? HOMEREP_DEFAULT : (int)a); break;
    case 'T': allTests(); break;
    case 'O': moveToD(D_MAX); break;
    case 'D': if (isnan(a)) DEBUG_SERIAL.println("ERR,vd: D 40"); else moveToD(a); break;
    case 'S': printStatus(); break;
    case 'B': DEBUG_SERIAL.println("# Reboot motor..."); dxl.reboot(DXL_ID); delay(1000); setupMotor(); homed = false;
              if (motorOk()) DEBUG_SERIAL.println("OK,motor san sang -> gui H"); break;
    case 'X': setPwm(0); DEBUG_SERIAL.println("# Dung"); break;
    case '?': printHelp(); break;
    default: DEBUG_SERIAL.println("ERR,lenh khong hop le (? de xem)"); break;
  }
}

void setup() {
  DEBUG_SERIAL.begin(115200);
  while (!DEBUG_SERIAL);
  dxl.begin(DXL_BAUD);
  dxl.setPortProtocolVersion(2.0);
  setupMotor();
  DEBUG_SERIAL.println("# GRIPPER TEST (van toc, hanh trinh, lap lai home) - OpenRB-150 + XL430");
  printHelp();
  if (!motorOk()) return;
  DEBUG_SERIAL.println("# Tu dong HOME sau 3 s (gui x de bo qua)...");
  uint32_t t0 = millis();
  abortFlag = false;
  while (millis() - t0 < 3000 && !abortFlag) checkAbort();
  if (abortFlag) DEBUG_SERIAL.println("# Bo qua home. Gui H khi san sang.");
  else home();
}

void loop() {
  while (DEBUG_SERIAL.available()) {
    char c = DEBUG_SERIAL.read();
    if (c == '\n' || c == '\r') { line[lineLen] = 0; handleLine(line); lineLen = 0; }
    else if (lineLen < (int)sizeof(line) - 1) line[lineLen++] = c;
  }
}
