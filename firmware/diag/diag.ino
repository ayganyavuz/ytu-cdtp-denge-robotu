// Robot donanim teshis + motor konsolu - ESP32 DevKit 30 pin
// Acilista otomatik test raporu basar, sonra konsol olur (115200, satir sonu LF):
//   t          testi tekrar calistir (motorlari durdurur)
//   ?          anlik durum (enkoder, IMU acisi, batarya, switch, IR)
//   w          enkoder/switch izleme modunu ac/kapat (degisince yazar)
//   k          motor kontrolu: her motor 0.7 sn ileri + 0.7 sn geri (TEKERLEK HAVADA!)
//   l/r/b <pwm>  motor sur (-1023..1023, sinir max)   s veya bos Enter: DUR
//   z          enkoder sifirla      max <n>  PWM siniri (varsayilan 400)
// Acilista motorlar KAPALI.

#include <Arduino.h>
#include <Wire.h>

const int L_RPWM = 25, L_LPWM = 26, R_RPWM = 32, R_LPWM = 33, MOTOR_EN = 27;
const int L_ENC_A = 34, L_ENC_B = 35, R_ENC_A = 18, R_ENC_B = 19;
const int SDA_P = 21, SCL_P = 22, MPU_INT = 23, IR_P = 4, SW_P = 16;
const int VBAT_P = 36, CHG_P = 39, LED_P = 2;
const uint8_t MPU = 0x68;
const float VDIV = (100.0f + 22.0f) / 22.0f;  // 100k / 22k bolucu

const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 10;

struct PinInfo { int pin; const char* name; };
PinInfo drivable[] = {{L_RPWM, "Sol RPWM"}, {L_LPWM, "Sol LPWM"}, {R_RPWM, "Sag RPWM"},
                      {R_LPWM, "Sag LPWM"}, {MOTOR_EN, "EN (4 uc)"}, {SDA_P, "MPU SDA"}, {SCL_P, "MPU SCL"}};
PinInfo others[] = {{R_ENC_A, "Sag enk A"}, {R_ENC_B, "Sag enk B"}, {IR_P, "IR alici"},
                    {SW_P, "Yanasma sw"}, {MPU_INT, "MPU INT"}, {L_ENC_A, "Sol enk A"},
                    {L_ENC_B, "Sol enk B"}, {VBAT_P, "VP batarya"}, {CHG_P, "VN sarj"}};
const int ND = sizeof(drivable) / sizeof(drivable[0]);
const int NO = sizeof(others) / sizeof(others[0]);

int maxDuty = 400, dutyL = 0, dutyR = 0;
bool pwmAttached = false, watchOn = false, mpuOk = false;

volatile long encL = 0, encR = 0, irEdges = 0;
void IRAM_ATTR isrL() { encL += (digitalRead(L_ENC_A) == digitalRead(L_ENC_B)) ? -1 : 1; }
void IRAM_ATTR isrR() { encR += (digitalRead(R_ENC_A) == digitalRead(R_ENC_B)) ? -1 : 1; }
void IRAM_ATTR isrIR() { irEdges++; }

// ---------- PWM ----------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmAttach(int pin, int ch) { (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS); ledcWrite(pin, 0); }
void pwmDetach(int pin) { ledcDetach(pin); }
void pwmWrite(int pin, int ch, int d) { (void)ch; ledcWrite(pin, d); }
#else
void pwmAttach(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwmDetach(int pin) { ledcDetachPin(pin); }
void pwmWrite(int pin, int ch, int d) { (void)pin; ledcWrite(ch, d); }
#endif

void attachAllPwm() {
  pwmAttach(L_RPWM, 0); pwmAttach(L_LPWM, 1); pwmAttach(R_RPWM, 2); pwmAttach(R_LPWM, 3);
  pwmAttached = true;
}

void drive(int rpwm, int chR, int lpwm, int chL, int d) {
  if (d >= 0) { pwmWrite(lpwm, chL, 0); pwmWrite(rpwm, chR, d); }
  else        { pwmWrite(rpwm, chR, 0); pwmWrite(lpwm, chL, -d); }
}

void apply(bool verbose = true) {
  dutyL = constrain(dutyL, -maxDuty, maxDuty);
  dutyR = constrain(dutyR, -maxDuty, maxDuty);
  drive(L_RPWM, 0, L_LPWM, 1, dutyL);
  drive(R_RPWM, 2, R_LPWM, 3, dutyR);
  digitalWrite(MOTOR_EN, (dutyL != 0 || dutyR != 0) ? HIGH : LOW);
  if (verbose) Serial.printf("-> PWM sol=%d sag=%d (sinir %d)\n", dutyL, dutyR, maxDuty);
}
void stopAll(bool verbose = true) { dutyL = dutyR = 0; apply(verbose); }

// ---------- Pin varsayilan durumlari ----------
bool pullable(int p) { return p < 34; }
bool isMotorPin(int p) { return p == L_RPWM || p == L_LPWM || p == R_RPWM || p == R_LPWM || p == MOTOR_EN; }

void restorePin(int p) {
  if (isMotorPin(p)) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  else if (p == R_ENC_A || p == R_ENC_B || p == SW_P) pinMode(p, INPUT_PULLUP);
  else pinMode(p, INPUT);
}

void safeAllPins() {
  for (int i = 0; i < ND; i++) restorePin(drivable[i].pin);
  for (int i = 0; i < NO; i++) restorePin(others[i].pin);
}

// ---------- Testler ----------
void pullRead(int p, int& u, int& d) {
  pinMode(p, INPUT_PULLUP);   delayMicroseconds(300); u = digitalRead(p);
  pinMode(p, INPUT_PULLDOWN); delayMicroseconds(300); d = digitalRead(p);
  restorePin(p);
}

const char* pullMeaning(int u, int d) {
  if (u == 1 && d == 0) return "serbest (bos ya da yuksek empedansli girise bagli)";
  if (u == 1 && d == 1) return "HIGH tutuluyor";
  if (u == 0 && d == 0) return "LOW tutuluyor";
  return "tutarsiz";
}

void pinReport() {
  Serial.println("\n--- 1) PIN SEVIYE TESTI (pullup/pulldown) ---");
  Serial.println("PIN  ISIM          PU/PD  SONUC");
  for (int i = 0; i < ND; i++) {
    int u, d; pullRead(drivable[i].pin, u, d);
    Serial.printf("G%-3d %-13s %d/%d    %s\n", drivable[i].pin, drivable[i].name, u, d, pullMeaning(u, d));
  }
  for (int i = 0; i < NO; i++) {
    int p = others[i].pin;
    if (pullable(p)) {
      int u, d; pullRead(p, u, d);
      Serial.printf("G%-3d %-13s %d/%d    %s\n", p, others[i].name, u, d, pullMeaning(u, d));
    } else {
      int v = 0; for (int k = 0; k < 8; k++) v += digitalRead(p);
      Serial.printf("G%-3d %-13s  %d/8   (dahili pull yok, 8 okumada HIGH sayisi)\n", p, others[i].name, v);
    }
  }
}

bool follows(int a, int b) {
  for (int rep = 0; rep < 2; rep++) {
    pinMode(a, OUTPUT);
    digitalWrite(a, HIGH);
    pinMode(b, pullable(b) ? INPUT_PULLDOWN : INPUT);
    delayMicroseconds(80);
    int h = digitalRead(b);
    digitalWrite(a, LOW);
    if (pullable(b)) pinMode(b, INPUT_PULLUP);
    delayMicroseconds(80);
    int l = digitalRead(b);
    restorePin(b);
    if (!(h == 1 && l == 0)) { restorePin(a); return false; }
  }
  restorePin(a);
  return true;
}

void crossReport() {
  Serial.println("\n--- 2) PINLER ARASI KISA DEVRE TESTI ---");
  int found = 0;
  for (int i = 0; i < ND; i++) {
    for (int j = i + 1; j < ND; j++)
      if (follows(drivable[i].pin, drivable[j].pin)) {
        Serial.printf("!! KISA DEVRE: G%d (%s) <-> G%d (%s)\n", drivable[i].pin, drivable[i].name, drivable[j].pin, drivable[j].name);
        found++;
      }
    for (int j = 0; j < NO; j++)
      if (follows(drivable[i].pin, others[j].pin)) {
        Serial.printf("!! KISA DEVRE: G%d (%s) <-> G%d (%s)\n", drivable[i].pin, drivable[i].name, others[j].pin, others[j].name);
        found++;
      }
  }
  if (!found) Serial.println("OK: motor ve I2C pinlerinde baska pine kisa devre yok");
}

void i2cRecover() {
  pinMode(SDA_P, INPUT_PULLUP);
  pinMode(SCL_P, OUTPUT_OPEN_DRAIN);
  for (int i = 0; i < 9; i++) { digitalWrite(SCL_P, LOW); delayMicroseconds(10); digitalWrite(SCL_P, HIGH); delayMicroseconds(10); }
  pinMode(SDA_P, OUTPUT_OPEN_DRAIN);
  digitalWrite(SDA_P, LOW); delayMicroseconds(10); digitalWrite(SDA_P, HIGH); delayMicroseconds(10);  // STOP
  pinMode(SDA_P, INPUT); pinMode(SCL_P, INPUT);
}

bool mpuWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
bool mpuRead(uint8_t r, uint8_t* buf, int n) {
  Wire.beginTransmission(MPU); Wire.write(r);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, n) != n) return false;
  for (int i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
bool mpuSample(float& ax, float& ay, float& az, float& gx, float& gy, float& gz, float* tC = nullptr) {
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return false;
  auto s = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  ax = s(0) / 16384.0f; ay = s(2) / 16384.0f; az = s(4) / 16384.0f;
  if (tC) *tC = s(6) / 340.0f + 36.53f;
  gx = s(8) / 65.5f; gy = s(10) / 65.5f; gz = s(12) / 65.5f;
  return true;
}

void mpuReport() {
  Serial.println("\n--- 3) I2C / MPU6050 ---");
  i2cRecover();
  Wire.begin(SDA_P, SCL_P, 100000);
  Wire.setTimeOut(20);
  Serial.print("I2C tarama:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); n++; } }
  Serial.println(n ? "" : " HICBIR CIHAZ YOK");
  uint8_t who = 0;
  mpuOk = mpuRead(0x75, &who, 1);
  if (!mpuOk) {
    Serial.println("!! MPU 0x68 cevap vermiyor (VCC/GND/SDA/SCL kontrol et)");
    Wire.end();
    // SDA-SCL baglasim testi: biri LOW surulurken digeri (dahili pull yok) ne okuyor
    for (int k = 0; k < 2; k++) {
      int drv = k ? SDA_P : SCL_P, rd = k ? SCL_P : SDA_P;
      pinMode(rd, INPUT);
      pinMode(drv, OUTPUT); digitalWrite(drv, LOW); delayMicroseconds(200);
      int v = digitalRead(rd);
      pinMode(drv, INPUT); delayMicroseconds(200);
      int idle = digitalRead(rd);
      Serial.printf("   %s LOW iken %s = %d (bosta %d) %s\n", k ? "SDA" : "SCL", k ? "SCL" : "SDA", v, idle,
                    (v == 0 && idle == 1) ? "!! HATLAR BIRBIRINE BAGLI/SIZINTI" : "(OK, bagimsiz)");
    }
    Wire.begin(SCL_P, SDA_P, 100000);  // pinler ters denenir
    int m = 0;
    for (uint8_t a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.printf("   ters pinlerde cihaz bulundu: 0x%02X\n", a); m++; } }
    Serial.println(m ? "!! SDA ile SCL TERS TAKILMIS: D21 <-> D22 kablolarini degistir" : "   ters pinlerde de cihaz yok (SDA/SCL ters degil)");
    Wire.end();
    Wire.begin(SDA_P, SCL_P, 100000);
    return;
  }
  Serial.printf("WHO_AM_I = 0x%02X %s\n", who, (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x72 || who == 0x98) ? "(OK)" : "(beklenmeyen)");
  mpuWrite(0x6B, 0x01); delay(50);
  mpuWrite(0x19, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x08); mpuWrite(0x1C, 0x00);
  delay(50);

  // 400 kHz guvenilirlik testi
  Wire.setClock(400000);
  int fail400 = 0; uint8_t b[14];
  for (int i = 0; i < 500; i++) if (!mpuRead(0x3B, b, 14)) fail400++;
  Wire.setClock(100000);
  int fail100 = 0;
  for (int i = 0; i < 500; i++) if (!mpuRead(0x3B, b, 14)) fail100++;
  Serial.printf("I2C hata: 400kHz %d/500, 100kHz %d/500 %s\n", fail400, fail100, (fail400 == 0) ? "(OK)" : "(kablo uzun/gurultulu, 100kHz kullan)");

  // 300 ornek ortalama + gurultu
  double sax = 0, say = 0, saz = 0, sgx = 0, sgy = 0, sgz = 0, qgx = 0, qgy = 0, qgz = 0; float tC = 0;
  int ok = 0;
  for (int i = 0; i < 300; i++) {
    float ax, ay, az, gx, gy, gz;
    if (mpuSample(ax, ay, az, gx, gy, gz, &tC)) {
      sax += ax; say += ay; saz += az; sgx += gx; sgy += gy; sgz += gz;
      qgx += gx * gx; qgy += gy * gy; qgz += gz * gz; ok++;
    }
    delay(3);
  }
  if (!ok) { Serial.println("!! veri okunamadi"); return; }
  float ax = sax / ok, ay = say / ok, az = saz / ok;
  float gx = sgx / ok, gy = sgy / ok, gz = sgz / ok;
  float nx = sqrt(max(0.0, qgx / ok - gx * gx)), ny = sqrt(max(0.0, qgy / ok - gy * gy)), nz = sqrt(max(0.0, qgz / ok - gz * gz));
  float mag = sqrt(ax * ax + ay * ay + az * az);
  Serial.printf("Ivme (g): x=%.3f y=%.3f z=%.3f |a|=%.3f %s\n", ax, ay, az, mag, (mag > 0.9 && mag < 1.1) ? "(OK)" : "(!! 1g olmali)");
  Serial.printf("Gyro ofset (dps): x=%.2f y=%.2f z=%.2f  gurultu: %.3f %.3f %.3f %s\n", gx, gy, gz, nx, ny, nz,
                (nx < 0.5 && ny < 0.5 && nz < 0.5) ? "(OK)" : "(!! titresim/gurultu yuksek)");
  Serial.printf("Roll=%.1f  Pitch=%.1f  Sicaklik=%.1f C\n", atan2(ay, az) * 57.2958, atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958, tC);
  const char* axis = fabs(az) > 0.8 ? (az > 0 ? "+Z (cip yukari bakiyor)" : "-Z (cip ters)") :
                     fabs(ay) > 0.8 ? (ay > 0 ? "+Y" : "-Y") : fabs(ax) > 0.8 ? (ax > 0 ? "+X" : "-X") : "egik";
  Serial.printf("Yercekimi ekseni: %s\n", axis);
}

float adcVolts(int p) {
  uint32_t s = 0;
  for (int i = 0; i < 32; i++) s += analogReadMilliVolts(p);
  return s / 32.0f / 1000.0f;
}

void analogReport() {
  Serial.println("\n--- 4) ANALOG / DIGITAL GIRISLER ---");
  float vp = adcVolts(VBAT_P), vn = adcVolts(CHG_P);
  Serial.printf("VP (G36): %.3f V pinde -> batarya tahmini %.2f V\n", vp, vp * VDIV);
  Serial.printf("VN (G39): %.3f V pinde -> sarj pedi tahmini %.2f V\n", vn, vn * VDIV);
  Serial.printf("Yanasma switch (G16): %s\n", digitalRead(SW_P) ? "acik (basili degil)" : "BASILI / GND'ye kisa");
  Serial.printf("IR alici (G4): %d (bostayken 1 olmali)\n", digitalRead(IR_P));
  Serial.printf("Enkoder seviyeleri: Sol A/B=%d%d  Sag A/B=%d%d\n",
                digitalRead(L_ENC_A), digitalRead(L_ENC_B), digitalRead(R_ENC_A), digitalRead(R_ENC_B));
}

void runAllTests() {
  if (pwmAttached) {
    stopAll(false);
    detachInterrupt(digitalPinToInterrupt(L_ENC_A)); detachInterrupt(digitalPinToInterrupt(R_ENC_A));
    detachInterrupt(digitalPinToInterrupt(IR_P));
    pwmDetach(L_RPWM); pwmDetach(L_LPWM); pwmDetach(R_RPWM); pwmDetach(R_LPWM);
    pwmAttached = false;
    Wire.end();
  }
  safeAllPins();
  Serial.println("\n================ DONANIM TESHIS ================");
  Serial.printf("Cip: %s rev%d, %d MHz, flash %u MB\n", ESP.getChipModel(), ESP.getChipRevision(), ESP.getCpuFreqMHz(), ESP.getFlashChipSize() / 1048576);
  pinReport();
  crossReport();
  mpuReport();
  analogReport();
  Serial.println("================ TEST BITTI ================");

  safeAllPins();  // SDA/SCL'yi de INPUT yapar -> I2C'yi yeniden baglamak gerekiyor
  attachAllPwm();
  stopAll(false);
  Wire.end(); i2cRecover(); Wire.begin(SDA_P, SCL_P, 400000); Wire.setTimeOut(20);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(IR_P), isrIR, CHANGE);
  Serial.println("Konsol hazir: t ? w k | l/r/b <pwm> | s/Enter dur | z | max <n>");
}

// ---------- Konsol ----------
void printStatus() {
  float ax = 0, ay = 0, az = 0, gx, gy, gz;
  bool ok = mpuSample(ax, ay, az, gx, gy, gz);
  Serial.printf("pwm L:%d R:%d | enc L:%ld R:%ld | pin L=%d%d R=%d%d | ", dutyL, dutyR, (long)encL, (long)encR,
                digitalRead(L_ENC_A), digitalRead(L_ENC_B), digitalRead(R_ENC_A), digitalRead(R_ENC_B));
  if (ok) Serial.printf("roll %.1f pitch %.1f | ", atan2(ay, az) * 57.2958, atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958);
  else Serial.print("IMU yok | ");
  Serial.printf("bat %.2fV | sw %s | IR kenar %ld\n", adcVolts(VBAT_P) * VDIV, digitalRead(SW_P) ? "acik" : "BASILI", (long)irEdges);
}

void motorCheck() {
  const int D = 250, T = 700;
  Serial.println("--- MOTOR KONTROLU (pwm 250, 0.7 sn) ---");
  struct { const char* n; int* duty; volatile long* enc; } m[2] = {{"Sol", &dutyL, &encL}, {"Sag", &dutyR, &encR}};
  for (int i = 0; i < 2; i++) {
    for (int dir = 1; dir >= -1; dir -= 2) {
      long e0 = *m[i].enc;
      *m[i].duty = D * dir; apply(false);
      uint32_t t0 = millis();
      while (millis() - t0 < T) { if (Serial.available()) { stopAll(); Serial.println("!! iptal"); return; } delay(5); }
      stopAll(false);
      delay(400);
      long de = *m[i].enc - e0;
      Serial.printf("%s %s: enkoder degisimi %+ld %s\n", m[i].n, dir > 0 ? "ileri" : "geri ", de,
                    de == 0 ? "(!! sayim yok: motor donmedi ya da enkoder bagli degil)" :
                    ((de > 0) == (dir > 0)) ? "(yon OK)" : "(yon TERS)");
    }
  }
  Serial.println("--- bitti ---");
}

void handleLine(String line) {
  line.trim();
  if (line.length() == 0 || line == "s") { stopAll(); return; }
  if (line == "t") { runAllTests(); return; }
  if (line == "?") { printStatus(); return; }
  if (line == "w") { watchOn = !watchOn; Serial.printf("-> izleme %s\n", watchOn ? "acik" : "kapali"); return; }
  if (line == "k") { motorCheck(); return; }
  if (line == "z") { encL = encR = 0; irEdges = 0; Serial.println("-> sayaclar sifirlandi"); return; }
  int sp = line.indexOf(' ');
  if (sp < 0) { Serial.println("? komutlar: t ? w k | l/r/b <pwm> | s | z | max <n>"); return; }
  String c = line.substring(0, sp);
  int v = line.substring(sp + 1).toInt();
  if (c == "l") { dutyL = v; apply(); }
  else if (c == "r") { dutyR = v; apply(); }
  else if (c == "b") { dutyL = dutyR = v; apply(); }
  else if (c == "max") { maxDuty = constrain(abs(v), 0, 1023); Serial.printf("-> sinir %d\n", maxDuty); apply(); }
  else Serial.println("? bilinmeyen komut");
}

void setup() {
  pinMode(MOTOR_EN, OUTPUT); digitalWrite(MOTOR_EN, LOW);
  safeAllPins();
  pinMode(LED_P, OUTPUT);
  Serial.begin(115200);
  delay(500);
  analogReadResolution(12);
  analogSetPinAttenuation(VBAT_P, ADC_11db);
  analogSetPinAttenuation(CHG_P, ADC_11db);
  runAllTests();
}

void loop() {
  static String buf;
  static uint32_t lastW = 0, lastBlink = 0;
  static long pL = 0, pR = 0; static int pSw = -1;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { handleLine(buf); buf = ""; }
    else if (buf.length() < 32) buf += ch;
  }
  if (watchOn && millis() - lastW >= 100) {
    long l = encL, r = encR; int sw = digitalRead(SW_P);
    if (l != pL || r != pR || sw != pSw) {
      Serial.printf("enc L:%ld R:%ld | pin L=%d%d R=%d%d | sw %s\n", l, r, digitalRead(L_ENC_A), digitalRead(L_ENC_B),
                    digitalRead(R_ENC_A), digitalRead(R_ENC_B), sw ? "acik" : "BASILI");
      pL = l; pR = r; pSw = sw;
    }
    lastW = millis();
  }
  if (millis() - lastBlink >= 1000) { digitalWrite(LED_P, !digitalRead(LED_P)); lastBlink = millis(); }
}
