// Iki tekerlekli denge robotu - ESP32 DevKit 30 pin
// Olculen yonler (2026-12-23):
//   MPU cip ASAGI bakiyor; denge acisi = pitch, d(pitch)/dt = -gyroY.
//   Robot ONE egilince pitch AZALIR. tilt = pitch0 - pitch (+ = one dogru).
//   ILERI surus: sol PWM negatif, sag PWM pozitif.
//   Ileri giderken enkoder: sol azalir, sag artar.
//
// Kontrol yollari (ayni komutlar):
//   - USB seri 115200, satir sonu LF
//   - WiFi: ag "DengeRobot" / sifre "denge1234", tarayicida http://192.168.4.1
// Otomatik mod (auto 1, varsayilan KAPALI): acilista ve her devrilmeden sonra robot
// dik kaldirilinca denge kendiliginden baslar.
//
// Komutlar:
//   a            denge modunu kur (|tilt|<st olunca baslar)      s / Enter  DUR
//   auto <0/1>   otomatik baslama                                ?   durum
//   t            telemetri ac/kapa (seri, 50 Hz: ms,tilt,hiz_aci,u,v,tiltSp,konum)
//   kp ki kd vp vi p0 dz kl kr max tmax st tdb alpha <x>        z0  su anki pitch = denge noktasi
//   dzt          olu bolge testi (TEKERLEK HAVADA)              m <L> <R> <ms>  elle PWM
//   ra <x>       itme esigi: robot bundan hizli itilirse durdugu yeri yeni konum kabul eder (0 = hep eski yere doner)
//   ky <x> kyi <x>  donus kontrolu (gyro Z): komut yokken kendi etrafinda donmeyi engeller; ys <+1|-1> gyro Z isareti
//   drv <v> <t>  surus: hiz hedefi (x100 darbe/s, + ileri) ve donus hizi (derece/s, + saga); 0.5 sn yenilenmezse durur
//   gc           gyro kalibrasyonu (robot hareketsiz)            save / def

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoOTA.h>

const int L_RPWM = 25, L_LPWM = 26, R_RPWM = 32, R_LPWM = 33, MOTOR_EN = 27;
const int L_ENC_A = 34, L_ENC_B = 35, R_ENC_A = 18, R_ENC_B = 19;
const int SDA_P = 21, SCL_P = 22, LED_P = 2;
const uint8_t MPU = 0x68;
const float R2D = 57.29578f;

struct Params {
  uint32_t magic = 0xBA1A0008;
  float kp = 70, ki = 20, kd = 2.0f;      // 2026-12-23 ayarlanan degerler
  float vp = 1.6f, vi = 1.0f;
  float pitch0 = 24.75f;   // 2026-12-23 statik dengede olculdu
  float dz = 60, kl = 1.15f, kr = 1.0f;
  float alpha = 0.98f, tiltMax = 30.0f;
  int maxDuty = 1023;
  float startTilt = 6.0f;
  float tdb = 0.5f;
  int autoArm = 0;   // varsayilan KAPALI (kucakta calismasin)
  float ff = 1.0f;        // surus ileri beslemesi: hedef hiz basina ek egilme (derece)
  float ky = 2.0f, kyi = 4.0f;  // donus (yaw hizi) kontrolu: PWM / (derece/s), kapatmak icin ky 0 kyi 0
  float ys = 1.0f;              // gyro Z isareti (+1: saga donus = +)
  float reAnchor = 3.5f;  // bu hizin (x100 darbe/s) ustunde itiliyorsa konum hedefi yeni yere tasinir; 0 = kapali
} P;
Preferences prefs;

enum State { IDLE, WAIT_UPRIGHT, RUN, FALLEN };
volatile State state = IDLE;
const char* stateName[] = {"BEKLEMEDE", "DIK TUTULMASI BEKLENIYOR", "DENGEDE", "DEVRILDI"};

volatile long encL = 0, encR = 0;
void IRAM_ATTR isrL() { encL += (digitalRead(L_ENC_A) == digitalRead(L_ENC_B)) ? -1 : 1; }
void IRAM_ATTR isrR() { encR += (digitalRead(R_ENC_A) == digitalRead(R_ENC_B)) ? -1 : 1; }

volatile float gzLast = 0, gzBias = 0, yawF = 0, turnOutG = 0;
volatile float gyBias = 0, pitch = 0, pitchAcc = 0, tilt = 0, tiltRate = 0, u = 0, tiltSp = 0, vUnitG = 0;
float vf = 0, vInt = 0, iTerm = 0, yInt = 0;
long prevFwd = 0, posZero = 0;
volatile int dutyL = 0, dutyR = 0;
volatile bool tele = false, imuOk = false, manual = false, gcRequest = false, rearm = false;
uint32_t uprightSince = 0, fallenSince = 0, loopCount = 0, liftSince = 0;
// surus komutlari (web /drive): hiz hedefi [x100 darbe/s], donus [PWM, + = saga]
volatile float driveV = 0, driveT = 0; volatile uint32_t driveStamp = 0;
float vRef = 0, turnRef = 0;
// son 30 sn kaydi (50 Hz)
struct Sample { uint32_t ms; int16_t tilt, rate, u, v, sp, vref, turn, yaw, tout; int32_t pos; uint8_t st; };
const int LOGN = 1500;
Sample logBuf[LOGN];
volatile int logHead = 0, logCount = 0;
const float DRIVE_ACC = 3.0f, TURN_ACC = 240.0f;  // rampa: hiz birimi/s, (derece/s)/s
int imuErr = 0;

// Komut ciktisi: seri ya da web cevabina gider
class BufPrint : public Print {
 public:
  String s;
  size_t write(uint8_t c) override { s += (char)c; return 1; }
};
Print* out = &Serial;

WebServer server(80);

// ---------- PWM / motor ----------
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmAttach(int pin, int ch) { (void)ch; ledcAttach(pin, 20000, 10); ledcWrite(pin, 0); }
void pwmWrite(int pin, int ch, int d) { (void)ch; ledcWrite(pin, d); }
#else
void pwmAttach(int pin, int ch) { ledcSetup(ch, 20000, 10); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwmWrite(int pin, int ch, int d) { (void)pin; ledcWrite(ch, d); }
#endif

void driveOne(int rp, int chR, int lp, int chL, int d) {
  if (d >= 0) { pwmWrite(lp, chL, 0); pwmWrite(rp, chR, d); }
  else        { pwmWrite(rp, chR, 0); pwmWrite(lp, chL, -d); }
}
void setMotors(int l, int r) {
  dutyL = constrain(l, -P.maxDuty, P.maxDuty);
  dutyR = constrain(r, -P.maxDuty, P.maxDuty);
  driveOne(L_RPWM, 0, L_LPWM, 1, dutyL);
  driveOne(R_RPWM, 2, R_LPWM, 3, dutyR);
  digitalWrite(MOTOR_EN, (dutyL || dutyR) ? HIGH : LOW);
}
void motorsOff() { setMotors(0, 0); }

// ---------- IMU ----------
bool mpuWrite(uint8_t r, uint8_t v) { Wire.beginTransmission(MPU); Wire.write(r); Wire.write(v); return Wire.endTransmission() == 0; }
bool mpuRead(float& ax, float& ay, float& az, float& gy) {
  Wire.beginTransmission(MPU); Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU, 14) != 14) return false;
  uint8_t b[14]; for (int i = 0; i < 14; i++) b[i] = Wire.read();
  auto s = [&](int i) { return (int16_t)((b[i] << 8) | b[i + 1]); };
  ax = s(0) / 16384.0f; ay = s(2) / 16384.0f; az = s(4) / 16384.0f;
  gy = s(10) / 65.5f;
  gzLast = s(12) / 65.5f;
  return true;
}
bool mpuInit() {
  Wire.begin(SDA_P, SCL_P, 400000);
  Wire.setTimeOut(5);
  if (!mpuWrite(0x6B, 0x01)) return false;
  delay(50);
  mpuWrite(0x19, 0x00); mpuWrite(0x1A, 0x03); mpuWrite(0x1B, 0x08); mpuWrite(0x1C, 0x00);
  delay(50);
  return true;
}
float accPitch(float ax, float ay, float az) { return atan2f(-ax, sqrtf(ay * ay + az * az)) * R2D; }

// Sadece kontrol gorevinden (ya da gorev baslamadan once) cagrilir: I2C tek gorevde kalir
void gyroCal() {
  Serial.println("Gyro kalibrasyonu: robotu 2 sn HAREKETSIZ birak...");
  double s = 0, q = 0, sz = 0; int n = 0;
  float ax, ay, az, gy;
  for (int i = 0; i < 400; i++) {
    if (mpuRead(ax, ay, az, gy)) { s += gy; q += gy * gy; sz += gzLast; n++; }
    delay(4);
  }
  if (n < 300) { Serial.println("!! IMU okunamadi"); return; }
  float m = s / n, sd = sqrt(max(0.0, q / n - (double)m * m));
  if (sd > 1.0f) Serial.printf("!! robot hareket etti (gurultu %.2f dps). 'gc' ile tekrar et\n", sd);
  gyBias = m; gzBias = sz / n;
  if (mpuRead(ax, ay, az, gy)) pitch = accPitch(ax, ay, az);
  Serial.printf("Gyro Y ofset %.2f dps, gurultu %.2f, Z ofset %.2f. Pitch %.1f\n", m, sd, (float)gzBias, (float)pitch);
}

// ---------- Parametreler ----------
void loadParams() {
  Params t;
  prefs.begin("bal", true);
  if (prefs.getBytesLength("p") == sizeof(Params)) prefs.getBytes("p", &t, sizeof(Params));
  prefs.end();
  if (t.magic == Params().magic) P = t;
}
void saveParams() { prefs.begin("bal", false); prefs.putBytes("p", &P, sizeof(Params)); prefs.end(); out->println("-> kaydedildi"); }
void printParams() {
  out->printf("kp %.2f ki %.2f kd %.3f | vp %.3f vi %.3f | p0 %.2f | dz %.0f kl %.2f kr %.2f | max %d tmax %.0f alpha %.3f st %.0f tdb %.2f auto %d ra %.1f ff %.2f | ky %.2f kyi %.2f ys %+.0f\n",
              P.kp, P.ki, P.kd, P.vp, P.vi, P.pitch0, P.dz, P.kl, P.kr, P.maxDuty, P.tiltMax, P.alpha, P.startTilt, P.tdb, P.autoArm, P.reAnchor, P.ff, P.ky, P.kyi, P.ys);
  out->printf("durum: %s | pitch %.2f (ivme %.2f) tilt %+.2f | yaw %+.1f dps | konum %ld | IMU %s\n",
              stateName[state], (float)pitch, (float)pitchAcc, (float)tilt, (float)yawF, (-encL + encR) / 2 - posZero, imuOk ? "OK" : "YOK");
}

void stopNow(const char* why) {
  rearm = false;
  state = IDLE;
  motorsOff();
  out->printf("-> DUR (%s)\n", why);
}

void armNow() {
  if (!imuOk) { out->println("!! IMU yok"); return; }
  uprightSince = 0;
  state = WAIT_UPRIGHT;
  out->printf("-> robotu DIK tut; |tilt|<%.0f olunca denge baslar\n", P.startTilt);
}

// ---------- Olu bolge testi ----------
void deadzoneTest() {
  if (state == RUN || state == WAIT_UPRIGHT) { out->println("? once 's'"); return; }
  manual = true;
  out->println("--- olu bolge testi (TEKERLEK HAVADA) ---");
  for (int side = 0; side < 2; side++) {
    int found = -1;
    for (int d = 20; d <= 400; d += 10) {
      long e0 = side ? encR : encL;
      if (side) setMotors(0, d); else setMotors(-d, 0);
      delay(150);
      if (labs((side ? encR : encL) - e0) > 4) { found = d; break; }
    }
    motorsOff();
    delay(400);
    out->printf("%s motor: donmeye basladigi PWM = %d\n", side ? "Sag" : "Sol", found);
  }
  manual = false;
}

// ---------- Komutlar ----------
void handleLine(String line) {
  line.trim();
  if (line.length() == 0 || line == "s") { stopNow("komut"); return; }
  if (line == "?") { printParams(); return; }
  if (line == "t") { tele = !tele; Serial.printf("-> telemetri %s (ms,tilt,hiz_aci,u,v,tiltSp,konum)\n", tele ? "acik" : "kapali"); return; }
  if (line == "a") { armNow(); return; }
  if (line == "z0") {
    float s = 0; for (int i = 0; i < 50; i++) { s += pitch; delay(10); }
    P.pitch0 = s / 50; out->printf("-> denge noktasi p0 = %.2f\n", P.pitch0); return;
  }
  if (line == "gc") {
    if (state == RUN) { out->println("? once 's'"); return; }
    state = IDLE; gcRequest = true; out->println("-> gyro kalibrasyonu (robot hareketsiz)"); return;
  }
  if (line == "save") { saveParams(); return; }
  if (line == "def") { P = Params(); out->println("-> varsayilanlar"); printParams(); return; }
  if (line == "dzt") { deadzoneTest(); return; }

  int sp = line.indexOf(' ');
  if (sp < 0) { out->println("? bilinmeyen komut"); return; }
  String c = line.substring(0, sp), rest = line.substring(sp + 1);
  float v = rest.toFloat();
  if (c == "drv") {
    driveV = constrain(v, -6.0f, 6.0f); int sp2 = rest.indexOf(' ');
    driveT = sp2 > 0 ? constrain(rest.substring(sp2 + 1).toFloat(), -200.0f, 200.0f) : 0;
    driveStamp = millis(); return;
  }
  if (c == "m") {
    if (state == RUN || state == WAIT_UPRIGHT) { out->println("? once 's'"); return; }
    int a = rest.toInt(); int sp2 = rest.indexOf(' '); int b = sp2 > 0 ? rest.substring(sp2 + 1).toInt() : 0;
    int sp3 = sp2 > 0 ? rest.indexOf(' ', sp2 + 1) : -1; int ms = sp3 > 0 ? rest.substring(sp3 + 1).toInt() : 1000;
    long l0 = encL, r0 = encR;
    manual = true; setMotors(a, b); delay(constrain(ms, 0, 5000)); motorsOff(); manual = false;
    out->printf("-> m %d %d %dms: enc L %+ld R %+ld\n", a, b, ms, encL - l0, encR - r0);
    return;
  }
  if      (c == "kp") P.kp = v;
  else if (c == "ki") P.ki = v;
  else if (c == "kd") P.kd = v;
  else if (c == "vp") P.vp = v;
  else if (c == "vi") P.vi = v;
  else if (c == "p0") P.pitch0 = v;
  else if (c == "dz") P.dz = v;
  else if (c == "kl") P.kl = v;
  else if (c == "kr") P.kr = v;
  else if (c == "max") P.maxDuty = constrain((int)v, 0, 1023);
  else if (c == "tmax") P.tiltMax = constrain(v, 5.0f, 60.0f);
  else if (c == "alpha") P.alpha = constrain(v, 0.5f, 0.999f);
  else if (c == "st") P.startTilt = constrain(v, 1.0f, 15.0f);
  else if (c == "tdb") P.tdb = constrain(v, 0.0f, 3.0f);
  else if (c == "ky") P.ky = constrain(v, 0.0f, 20.0f);
  else if (c == "kyi") P.kyi = constrain(v, 0.0f, 50.0f);
  else if (c == "ys") P.ys = v < 0 ? -1.0f : 1.0f;
  else if (c == "ff") P.ff = constrain(v, 0.0f, 5.0f);
  else if (c == "ra") P.reAnchor = constrain(v, 0.0f, 20.0f);
  else if (c == "auto") P.autoArm = v != 0;
  else { out->println("? bilinmeyen komut"); return; }
  printParams();
}

// ---------- Denge dongusu (cekirdek 1, 200 Hz) ----------
void controlStep(float dt) {
  float ax, ay, az, gy;
  if (!mpuRead(ax, ay, az, gy)) {
    if (++imuErr > 10 && imuOk) { imuOk = false; state = IDLE; motorsOff(); Serial.println("!! IMU okunamiyor, DUR"); }
    return;
  }
  imuErr = 0; imuOk = true;
  pitchAcc = accPitch(ax, ay, az);
  float rate = -(gy - gyBias);
  pitch = P.alpha * (pitch + rate * dt) + (1 - P.alpha) * pitchAcc;
  tilt = P.pitch0 - pitch;
  tiltRate = -rate;
  yawF = 0.7f * yawF + 0.3f * (P.ys * (gzLast - gzBias));   // + = saga donuyor (derece/s)

  long fwd = (-encL + encR) / 2;
  float vcps = (fwd - prevFwd) / dt;
  prevFwd = fwd;
  vf = 0.9f * vf + 0.1f * vcps;
  float vUnit = vf / 100.0f;
  vUnitG = vUnit;

  State st = state;
  if (st == WAIT_UPRIGHT) {
    if (fabsf(tilt) < P.startTilt) {
      if (!uprightSince) uprightSince = millis();
      if (millis() - uprightSince > 150) {
        iTerm = 0; vInt = 0; yInt = 0; tiltSp = 0; posZero = fwd;
        state = RUN; st = RUN;
        Serial.println("-> DENGE BASLADI");
      }
    } else uprightSince = 0;
  } else if (st == FALLEN) {
    // otomatik modda: robot yatik bekledikten sonra tekrar kurulur
    if (fabsf(tilt) > P.tiltMax) { if (!fallenSince) fallenSince = millis(); }
    if (fallenSince && millis() - fallenSince > 1000) { fallenSince = 0; uprightSince = 0; state = WAIT_UPRIGHT; st = WAIT_UPRIGHT; Serial.println("-> tekrar kuruldu, dik kaldir"); }
  }

  if (st == RUN) {
    // kaldirma algilama: tekerlekler bosta cok hizli donuyorsa robot yerde degildir
    if (fabsf(vUnit) > 12.0f) { if (!liftSince) liftSince = millis(); } else liftSince = 0;
    if (liftSince && millis() - liftSince > 500) {
      liftSince = 0; motorsOff(); state = IDLE;
      Serial.println("-> DUR (tekerlekler bosta: robot kaldirildi)");
    } else if (fabsf(tilt) > P.tiltMax) {
      motorsOff();
      state = P.autoArm ? FALLEN : IDLE; fallenSince = 0;
      Serial.println("-> DUR (devrildi)");
    } else {
      // surus hedefleri: 0.5 sn komut gelmezse dur (olu adam), yumusak rampa
      bool live = millis() - driveStamp < 500;
      float vT = live ? driveV : 0, tT = live ? driveT : 0;
      vRef += constrain(vT - vRef, -DRIVE_ACC * dt, DRIVE_ACC * dt);
      turnRef += constrain(tT - turnRef, -TURN_ACC * dt, TURN_ACC * dt);
      bool driving = fabsf(vRef) > 0.05f;
      float vErr = vUnit - vRef;
      vInt = constrain(vInt + vErr * dt, -50.0f, 50.0f);
      if (driving) vInt = constrain(vInt, -10.0f, 10.0f);
      if (P.reAnchor > 0 && !driving && fabsf(vUnit) > P.reAnchor) vInt = 0;   // itildi: durdugu yer yeni hedef
      float sp = constrain(-(P.vp * vErr + P.vi * vInt) + P.ff * vRef, -8.0f, 8.0f);
      tiltSp = sp;
      float err = tilt - sp;
      iTerm = constrain(iTerm + P.ki * err * dt, -300.0f, 300.0f);
      float uu = P.kp * err + iTerm + P.kd * tiltRate;
      bool calm = fabsf(err) < P.tdb && fabsf(tiltRate) < 3.0f && fabsf(vUnit) < 0.2f && fabsf(sp) < 0.3f && !driving && fabsf(turnRef) < 1.0f;
      if (calm) uu = 0;
      // donus: hedef yaw hizina kapali dongu (komut yokken robotun kendi etrafinda donmesini engeller)
      float yErr = turnRef - yawF, turnOut = 0;
      if (!calm) {
        yInt = constrain(yInt + P.kyi * yErr * dt, -250.0f, 250.0f);
        turnOut = constrain(P.ky * yErr + yInt, -400.0f, 400.0f);
      }
      turnOutG = turnOut;
      if (!calm && fabsf(uu) > 1.0f) uu += (uu > 0 ? P.dz : -P.dz);
      u = uu;
      // ileri: sol -, sag + ; donus + = saga (sol tekerlek ileri, sag geri)
      setMotors((int)(-(uu + turnOut) * P.kl), (int)((uu - turnOut) * P.kr));
    }
  }
  if (state != RUN) { vRef = 0; turnRef = 0; yInt = 0; turnOutG = 0; }
  if (state != RUN) { u = 0; if (!manual && (dutyL || dutyR)) motorsOff(); }

  if (loopCount % 4 == 0) {
    Sample& sm = logBuf[logHead];
    sm.ms = millis(); sm.tilt = tilt * 100; sm.rate = constrain(tiltRate * 10, -32000.0f, 32000.0f); sm.u = u;
    sm.v = constrain(vUnit * 100, -32000.0f, 32000.0f); sm.sp = tiltSp * 100; sm.vref = vRef * 100; sm.turn = turnRef; sm.yaw = constrain(yawF * 10, -32000.0f, 32000.0f); sm.tout = turnOutG;
    sm.pos = fwd - posZero; sm.st = state;
    logHead = (logHead + 1) % LOGN; if (logCount < LOGN) logCount++;
  }
  if (tele && (loopCount % 4 == 0))
    Serial.printf("T,%lu,%.2f,%.1f,%.0f,%.2f,%.2f,%ld\n", millis(), (float)tilt, (float)tiltRate, (float)u, vUnit, (float)tiltSp, fwd - posZero);
  digitalWrite(LED_P, state == RUN ? HIGH : ((millis() / 500) & 1));
}

void controlTask(void*) {
  TickType_t last = xTaskGetTickCount();
  uint32_t lastUs = micros();
  for (;;) {
    if (gcRequest) { motorsOff(); gyroCal(); gcRequest = false; last = xTaskGetTickCount(); lastUs = micros(); }
    uint32_t now = micros();
    float dt = (now - lastUs) * 1e-6f; lastUs = now;
    if (dt > 0.05f) dt = 0.05f;
    loopCount++;
    if (imuOk || loopCount % 200 == 0) controlStep(dt);
    vTaskDelayUntil(&last, pdMS_TO_TICKS(5));
  }
}

// ---------- Web paneli ----------
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Denge Robotu</title>
<style>body{font-family:sans-serif;margin:12px;background:#111;color:#eee}
button{font-size:22px;padding:14px;margin:4px;border:0;border-radius:10px;width:46%}
#stop{background:#d22;color:#fff;width:94%;font-size:30px;padding:22px}
#go{background:#2a2;color:#fff}.g{background:#444;color:#eee}
#st{font-size:20px;margin:10px 0}.big{font-size:42px;font-weight:bold}
input{width:70px;font-size:18px}td{padding:3px}pre{white-space:pre-wrap;font-size:12px;color:#aaa}</style></head><body>
<button id="stop" onclick="c('s')">DUR</button>
<button id="go" onclick="c('a')">BASLAT</button><button class="g" onclick="c('auto '+(A?0:1))" id="ab">OTOMATIK</button>
<div id="pad" style="display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px;margin:8px 0;user-select:none;-webkit-user-select:none;touch-action:none">
<div></div><button class="g d" data-v="1" data-t="0">&#9650;</button><div></div>
<button class="g d" data-v="0" data-t="-1">&#9664;</button><button class="g" onclick="c('s')" style="background:#822">DUR</button><button class="g d" data-v="0" data-t="1">&#9654;</button>
<div></div><button class="g d" data-v="-1" data-t="0">&#9660;</button><div></div></div>
<div>Hiz <input type="range" id="sv" min="0.5" max="5" step="0.5" value="2" style="width:55%"> <span id="svl">2</span></div>
<div>Donus <input type="range" id="tv" min="20" max="180" step="10" value="60" style="width:55%"> <span id="tvl">60</span> &deg;/s</div>
<div id="st">...</div><div>Aci: <span class="big" id="t">-</span>&deg; &nbsp; Motor: <span id="u">-</span> &nbsp; Konum: <span id="p">-</span></div>
<table id="pt"></table>
<button class="g" onclick="c('save')">KAYDET</button><button class="g" onclick="c('gc')">GYRO KALIB.</button>
<pre id="o"></pre>
<script>
var K=['kp','ki','kd','vp','vi','p0','dz','tdb','ra','ff','ky','kyi'],A=1;
var h='';K.forEach(function(k){h+='<tr><td>'+k+'</td><td><input id="i_'+k+'"></td><td><button class="g" style="width:auto;font-size:16px;padding:6px" onclick="c(\''+k+' \'+document.getElementById(\'i_'+k+'\').value)">gonder</button></td></tr>'});
document.getElementById('pt').innerHTML=h;
function c(x){fetch('/cmd?c='+encodeURIComponent(x)).then(r=>r.text()).then(t=>{document.getElementById('o').textContent=t;f(1)})}
var first=1;
function f(force){fetch('/s').then(r=>r.json()).then(d=>{
document.getElementById('st').textContent=d.state;document.getElementById('t').textContent=d.tilt.toFixed(1);
document.getElementById('u').textContent=d.u;document.getElementById('p').textContent=d.pos;A=d.p.auto;
document.getElementById('ab').textContent='OTOMATIK: '+(A?'ACIK':'KAPALI');
if(first||force){K.forEach(function(k){document.getElementById('i_'+k).value=d.p[k]});first=0}
}).catch(e=>{document.getElementById('st').textContent='BAGLANTI YOK'})}
setInterval(f,250);f();
var DV=0,DT=0;
function dsend(){fetch('/drive?v='+DV+'&t='+DT).catch(e=>{})}
setInterval(function(){if(DV||DT)dsend()},150);
document.getElementById('sv').oninput=function(){document.getElementById('svl').textContent=this.value};
document.getElementById('tv').oninput=function(){document.getElementById('tvl').textContent=this.value};
document.querySelectorAll('.d').forEach(function(b){
 b.style.width='100%';b.style.fontSize='32px';
 var on=function(e){e.preventDefault();DV=b.dataset.v*document.getElementById('sv').value;DT=b.dataset.t*document.getElementById('tv').value;dsend()};
 var off=function(e){e.preventDefault();DV=0;DT=0;dsend()};
 b.addEventListener('pointerdown',on);b.addEventListener('pointerup',off);b.addEventListener('pointercancel',off);b.addEventListener('pointerleave',off);
 b.addEventListener('contextmenu',function(e){e.preventDefault()});
});
</script></body></html>)HTML";

void webCmd() {
  BufPrint b; out = &b;
  handleLine(server.arg("c"));
  out = &Serial;
  server.send(200, "text/plain", b.s);
}
void webLog() {
  int n = logCount, head = logHead;
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/plain", "");
  String chunk; chunk.reserve(2200);
  chunk = "ms,tilt,rate,u,v,sp,vref,turn,yaw,tout,pos,state\n";
  for (int i = 0; i < n; i++) {
    const Sample& sm = logBuf[(head - n + i + LOGN) % LOGN];
    char line[128];
    snprintf(line, sizeof(line), "%lu,%.2f,%.1f,%d,%.2f,%.2f,%.2f,%d,%.1f,%d,%ld,%d\n", (unsigned long)sm.ms, sm.tilt / 100.0f, sm.rate / 10.0f,
             sm.u, sm.v / 100.0f, sm.sp / 100.0f, sm.vref / 100.0f, sm.turn, sm.yaw / 10.0f, sm.tout, (long)sm.pos, sm.st);
    chunk += line;
    if (chunk.length() > 2000) { server.sendContent(chunk); chunk = ""; }
  }
  if (chunk.length()) server.sendContent(chunk);
  server.sendContent("");
}
void webDrive() {
  driveV = constrain(server.arg("v").toFloat(), -6.0f, 6.0f);
  driveT = constrain(server.arg("t").toFloat(), -200.0f, 200.0f);
  driveStamp = millis();
  server.send(200, "text/plain", "ok");
}
void webStatus() {
  char buf[420];
  snprintf(buf, sizeof(buf),
           "{\"state\":\"%s\",\"tilt\":%.2f,\"u\":%d,\"pos\":%ld,\"p\":{\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.3f,\"vp\":%.3f,\"vi\":%.3f,\"p0\":%.2f,\"dz\":%.0f,\"tdb\":%.2f,\"ra\":%.1f,\"ff\":%.2f,\"ky\":%.2f,\"kyi\":%.2f,\"auto\":%d}}",
           stateName[state], (float)tilt, (int)u, (-encL + encR) / 2 - posZero, P.kp, P.ki, P.kd, P.vp, P.vi, P.pitch0, P.dz, P.tdb, P.reAnchor, P.ff, P.ky, P.kyi, P.autoArm);
  server.send(200, "application/json", buf);
}

void setup() {
  pinMode(MOTOR_EN, OUTPUT); digitalWrite(MOTOR_EN, LOW);
  pwmAttach(L_RPWM, 0); pwmAttach(L_LPWM, 1); pwmAttach(R_RPWM, 2); pwmAttach(R_LPWM, 3);
  motorsOff();
  pinMode(LED_P, OUTPUT);
  pinMode(L_ENC_A, INPUT); pinMode(L_ENC_B, INPUT);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrR, CHANGE);
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== DENGE ROBOTU (motorlar kapali) ===");
  loadParams();
  imuOk = mpuInit();
  if (!imuOk) Serial.println("!! MPU bulunamadi");
  else gyroCal();

  WiFi.mode(WIFI_AP);
  WiFi.softAP("DengeRobot", "denge1234");
  server.on("/", []() { server.send_P(200, "text/html", PAGE); });
  server.on("/cmd", webCmd);
  server.on("/s", webStatus);
  server.on("/drive", webDrive);
  server.on("/log", webLog);
  server.begin();
  ArduinoOTA.setHostname("denge-robot");
  // OTA sifresiz: zaten sadece robotun kendi WPA2 sifreli agindan erisilebilir
  ArduinoOTA.onStart([]() { state = IDLE; motorsOff(); });
  ArduinoOTA.begin();
  Serial.printf("WiFi: DengeRobot / denge1234 -> http://%s\n", WiFi.softAPIP().toString().c_str());

  printParams();
  if (P.autoArm && imuOk) armNow();
  xTaskCreatePinnedToCore(controlTask, "ctrl", 6144, nullptr, configMAX_PRIORITIES - 2, nullptr, 1);
}

void loop() {
  static String buf;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { handleLine(buf); buf = ""; }
    else if (buf.length() < 40) buf += ch;
  }
  server.handleClient();
  ArduinoOTA.handle();
  delay(2);
}
