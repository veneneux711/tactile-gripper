/*
  Can + Calib loadcell HX711 tren ROBOTIS OpenRB-150
  Khong can thu vien - tu doc HX711.

  Noi day:
    HX711 VCC -> +3V3, GND -> GND, DT -> D4, SCK -> D3
    Loadcell: Do=E+, Den=E-, Trang=A-, Xanh=A+

  Serial Monitor: 115200 baud, chon "Newline".
  Lenh (go roi nhan Enter):
    Enter  : can 1 lan, in 1 dong roi dung
    t      : tare (ve 0)
    c      : calib voi qua can 50/100/200 g
    r      : in raw de kiem tra nhieu
*/

const int PIN_DT  = 4;          // HX711 DT  -> D4
const int PIN_CLK = 3;          // HX711 SCK -> D3
// 25 = kenh A gain 128 (mac dinh), 26 = kenh B gain 32, 27 = kenh A gain 64
const int GAIN_PULSES = 25;
const int PULSE_US = 5;         // do rong xung clock (us)
const int SAMPLES  = 20;        // so mau moi lan can

// Da calib roi thi dien k vao day (vd 2145.3) de khoi calib lai. 0 = chua calib.
float CALIB_K = 200.8892;

// 3 qua can 50/100/200 g ghep thanh 7 muc
const float masses[] = {50, 100, 150, 200, 250, 300, 350};
const char* combos[] = {"50", "100", "50+100", "200", "50+200", "100+200", "50+100+200"};
const int N = sizeof(masses) / sizeof(masses[0]);

long  offset = 0;
float k = 0;                    // so dem tren 1 gram
int   badReads = 0;             // so lan doc loi

// ================= HX711 =================
bool readRaw(long &out) {
  unsigned long t = millis();
  // Cho DT = 0 on dinh (3 lan doc lien tiep) moi bat dau doc
  while (true) {
    if (!digitalRead(PIN_DT)) {
      delayMicroseconds(5);
      if (!digitalRead(PIN_DT)) {
        delayMicroseconds(5);
        if (!digitalRead(PIN_DT)) break;
      }
    }
    if (millis() - t > 1000) return false;   // timeout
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
  if (!digitalRead(PIN_DT)) { badReads++; return false; }   // doc hong
  if (v & 0x800000) v |= 0xFF000000;
  long r = (long)v;
  if (r >= 8388607 || r <= -8388608) { badReads++; return false; }  // kich thang/loi bit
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

// Lay n mau tot, sap xep, lay trung binh 50% o giua (bo dot bien)
const int MAXN = 40;
bool readFiltered(int n, double &out, long *spread = nullptr) {
  long buf[MAXN];
  if (n > MAXN) n = MAXN;
  int ok = 0, tries = 0;
  while (ok < n && tries < n * 3) {
    long r;
    if (readRaw(r)) buf[ok++] = r;
    tries++;
  }
  if (ok < 5) return false;
  sortL(buf, ok);
  int lo = ok / 4, hi = ok - ok / 4;
  double sum = 0;
  for (int i = lo; i < hi; i++) sum += buf[i];
  out = sum / (hi - lo);
  if (spread) *spread = buf[hi - 1] - buf[lo];
  return true;
}

double readAvg(int n) {
  double v;
  if (!readFiltered(n, v)) {
    Serial.println("!! Khong doc duoc HX711. Kiem tra day DT/SCK/VCC/GND.");
    return NAN;
  }
  return v;
}

// ================= Serial =================
// Cho nguoi dung nhan Enter, tra ve ky tu dau tien da go (hoac '\n')
char waitCmd() {
  while (Serial.available()) Serial.read();
  while (!Serial.available()) {}
  delay(50);
  char c = Serial.read();
  while (Serial.available()) Serial.read();
  if (c == '\r') c = '\n';
  return c;
}

// ================= Chuc nang =================
void doTare() {
  double v = readAvg(30);
  if (isnan(v)) return;
  offset = (long)v;
  Serial.print("-- Da tare. Offset = "); Serial.println(offset);
}

void doWeigh() {
  badReads = 0;
  double v; long spread;
  if (!readFiltered(SAMPLES, v, &spread)) {
    Serial.println("!! Doc loi. Kiem tra day.");
    return;
  }
  if (k == 0) {
    Serial.print("Chua calib. Raw (da tru offset) = "); Serial.println(v - offset, 0);
    return;
  }
  Serial.print("Khoi luong: "); Serial.print((v - offset) / k, 1); Serial.print(" g");
  if (badReads) { Serial.print("   (bo "); Serial.print(badReads); Serial.print(" lan doc loi)"); }
  Serial.println();
}

void doRawCheck() {
  badReads = 0;
  double v; long spread;
  if (!readFiltered(20, v, &spread)) {
    Serial.println("!! Doc loi lien tuc. Kiem tra day DT/SCK/GND.");
    return;
  }
  Serial.print("Raw = "); Serial.print(v, 0);
  Serial.print("   do dao dong = "); Serial.print(spread);
  Serial.print("   doc loi = "); Serial.println(badReads);
}

void doCalib() {
  Serial.println("\n=== CALIB ===");
  Serial.println("Bo het vat tren ban can, cho 2-3s roi nhan Enter de TARE...");
  waitCmd();
  doTare();

  double raw[N], sxm = 0, smm = 0;
  for (int i = 0; i < N; i++) {
    Serial.print("\nDat "); Serial.print(combos[i]);
    Serial.print(" = "); Serial.print(masses[i], 0);
    Serial.println(" g vao giua ban can, cho 3-5s, nhan Enter...");
    waitCmd();
    double v = readAvg(SAMPLES);
    if (isnan(v)) { Serial.println("Huy calib."); return; }
    raw[i] = v - offset;
    Serial.print("  raw = "); Serial.println(raw[i], 0);
    sxm += raw[i] * masses[i];
    smm += masses[i] * masses[i];
  }

  float kk = sxm / smm;
  if (fabs(kk) < 1.0) {
    Serial.println("\n!! Loadcell gan nhu khong phan ung (k ~ 0). Kiem tra day va lap dat.");
    return;
  }
  k = kk;

  Serial.println("\n===== KET QUA =====");
  Serial.print("He so k = "); Serial.println(k, 4);
  Serial.println("Chuan(g)\tDo(g)\tSai so(g)");
  double maxErr = 0;
  for (int i = 0; i < N; i++) {
    float g = raw[i] / k, e = g - masses[i];
    if (fabs(e) > maxErr) maxErr = fabs(e);
    Serial.print(masses[i], 0); Serial.print("\t\t");
    Serial.print(g, 2);         Serial.print("\t");
    Serial.println(e, 2);
  }
  Serial.print("Sai so lon nhat: "); Serial.print(maxErr, 2); Serial.println(" g");
  Serial.print(">> Dien vao dau code de khoi calib lai:  float CALIB_K = ");
  Serial.print(k, 4); Serial.println(";");
  Serial.println("\nNhac het qua can ra roi nhan Enter de can thu.");
}

void printHelp() {
  Serial.println("\nLenh: [Enter]=can 1 lan   t=tare   c=calib   r=kiem tra raw");
}

// ================= Main =================
void setup() {
  Serial.begin(115200);
  while (!Serial) {}
  pinMode(PIN_DT, INPUT);
  pinMode(PIN_CLK, OUTPUT);
  digitalWrite(PIN_CLK, LOW);
  delay(1000);

  Serial.println("=== CAN LOADCELL HX711 - OpenRB-150 ===");
  doRawCheck();
  k = CALIB_K;
  Serial.println("Bo trong ban can de tare...");
  delay(1000);
  doTare();
  if (k == 0) Serial.println("Chua co he so calib -> go 'c' + Enter de calib.");
  else { Serial.print("Dung he so k = "); Serial.println(k, 4); }
  printHelp();
}

void loop() {
  char c = waitCmd();               // dung yen cho toi khi nhan Enter
  switch (c) {
    case 't': case 'T': doTare();     break;
    case 'c': case 'C': doCalib();    break;
    case 'r': case 'R': doRawCheck(); break;
    case 'h': case 'H': case '?': printHelp(); break;
    default:            doWeigh();    break;   // Enter -> can 1 lan
  }
}
