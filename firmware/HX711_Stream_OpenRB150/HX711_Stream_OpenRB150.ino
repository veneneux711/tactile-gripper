/*
  HIEU CHUAN LOADCELL DAI 0-25 N (chi dung khi hieu chuan, KHONG nap khi van hanh).
  Doc lien tuc so dem tho HX711 (kenh A, gain 128) va in moi mau:  R,<millis>,<raw>
  Python (python/hieu_chuan_loadcell.py) ghi lai, tach cac doan on dinh, khop K, tinh tuyen tinh / tre / lap / nhieu 0.
  Noi day giong HX711_Calib_OpenRB150: VCC->3V3, GND, DT->D4, SCK->D3.
*/
const int PIN_DT = 4, PIN_CLK = 3, GAIN_PULSES = 25, PULSE_US = 5;
unsigned long bad = 0;

bool readRaw(long &out) {
  unsigned long t = millis();
  while (true) {
    if (!digitalRead(PIN_DT)) { delayMicroseconds(5); if (!digitalRead(PIN_DT)) { delayMicroseconds(5); if (!digitalRead(PIN_DT)) break; } }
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
  if (!digitalRead(PIN_DT)) { bad++; return false; }
  if (v & 0x800000) v |= 0xFF000000;
  long r = (long)v;
  if (r >= 8388607 || r <= -8388608) { bad++; return false; }
  out = r; return true;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_DT, INPUT); pinMode(PIN_CLK, OUTPUT); digitalWrite(PIN_CLK, LOW);
  delay(500);
  Serial.println("# HX711 stream: R,<ms>,<raw>");
}

void loop() {
  long r;
  if (readRaw(r)) { Serial.print("R,"); Serial.print(millis()); Serial.print(','); Serial.println(r); }
  else { Serial.print("# loi doc, bad="); Serial.println(bad); delay(200); }
}
