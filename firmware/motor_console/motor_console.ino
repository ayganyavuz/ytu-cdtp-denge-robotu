// BTS7960 motor konsolu - ESP32 DevKit 30 pin
// Seri monitörden komut yaz + Enter (115200 baud):
//   l 300      sol motor PWM=300   (-1023..1023, eksi = geri)
//   r -200     sağ motor PWM=-200
//   b 250      iki motor birden
//   s  / Enter iki motoru durdur (boş satır da durdurur)
//   z          enkoder sayaçlarını sıfırla
//   p          sürekli durum yazdırmayı aç/kapat (varsayılan kapalı)
//   ?          tek seferlik durum yazdır
//   max 600    PWM üst sınırını değiştir (varsayılan 400)
// Açılışta motorlar KAPALI.

#include <Arduino.h>

const int L_RPWM = 25, L_LPWM = 26;
const int R_RPWM = 32, R_LPWM = 33;
const int MOTOR_EN = 27;
const int L_ENC_A = 34, L_ENC_B = 35;
const int R_ENC_A = 18, R_ENC_B = 19;

const uint32_t PWM_FREQ = 20000;
const uint8_t PWM_BITS = 10;  // 0..1023

int maxDuty = 400;
int dutyL = 0, dutyR = 0;
bool printOn = false;  // sürekli log varsayılan KAPALI

volatile long encL = 0, encR = 0;
void IRAM_ATTR isrL() { encL += (digitalRead(L_ENC_A) == digitalRead(L_ENC_B)) ? -1 : 1; }
void IRAM_ATTR isrR() { encR += (digitalRead(R_ENC_A) == digitalRead(R_ENC_B)) ? -1 : 1; }

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup(int pin, int ch) { (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS); ledcWrite(pin, 0); }
void pwmWrite(int pin, int ch, int d) { (void)ch; ledcWrite(pin, d); }
#else
void pwmSetup(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwmWrite(int pin, int ch, int d) { (void)pin; ledcWrite(ch, d); }
#endif

void drive(int rpwm, int chR, int lpwm, int chL, int d) {
  if (d >= 0) { pwmWrite(lpwm, chL, 0); pwmWrite(rpwm, chR, d); }
  else        { pwmWrite(rpwm, chR, 0); pwmWrite(lpwm, chL, -d); }
}

void apply() {
  dutyL = constrain(dutyL, -maxDuty, maxDuty);
  dutyR = constrain(dutyR, -maxDuty, maxDuty);
  drive(L_RPWM, 0, L_LPWM, 1, dutyL);
  drive(R_RPWM, 2, R_LPWM, 3, dutyR);
  digitalWrite(MOTOR_EN, (dutyL != 0 || dutyR != 0) ? HIGH : LOW);
  Serial.printf("-> PWM sol=%d sag=%d (sinir %d)\n", dutyL, dutyR, maxDuty);
}

void stopAll() { dutyL = dutyR = 0; apply(); }

void handleLine(String line) {
  line.trim();
  if (line.length() == 0 || line == "s") { stopAll(); return; }
  if (line == "z") { encL = encR = 0; Serial.println("-> sayaclar sifirlandi"); return; }
  if (line == "?") {
    Serial.printf("pwm L:%d R:%d | enc L:%ld R:%ld\n", dutyL, dutyR, (long)encL, (long)encR);
    return;
  }
  if (line == "p") { printOn = !printOn; Serial.printf("-> durum yazdirma %s\n", printOn ? "acik" : "kapali"); return; }

  int sp = line.indexOf(' ');
  String c = sp < 0 ? line : line.substring(0, sp);
  if (sp < 0) { Serial.println("? deger eksik. ornek: l 300"); return; }
  int v = line.substring(sp + 1).toInt();

  if (c == "l")      { dutyL = v; apply(); }
  else if (c == "r") { dutyR = v; apply(); }
  else if (c == "b") { dutyL = dutyR = v; apply(); }
  else if (c == "max") { maxDuty = constrain(abs(v), 0, 1023); Serial.printf("-> sinir %d\n", maxDuty); apply(); }
  else Serial.println("? bilinmeyen komut. l/r/b <pwm>, s, ?, z, p, max <n>");
}

void setup() {
  pinMode(MOTOR_EN, OUTPUT);
  digitalWrite(MOTOR_EN, LOW);
  pwmSetup(L_RPWM, 0); pwmSetup(L_LPWM, 1);
  pwmSetup(R_RPWM, 2); pwmSetup(R_LPWM, 3);

  Serial.begin(115200);
  delay(300);
  pinMode(L_ENC_A, INPUT); pinMode(L_ENC_B, INPUT);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrR, CHANGE);

  Serial.println("\n=== MOTOR KONSOLU (motorlar kapali) ===");
  Serial.println("l/r/b <pwm>  |  s veya Enter: dur  |  ?: durum  |  z: sifirla  |  p: surekli log  |  max <n>");
}

void loop() {
  static String buf;
  static uint32_t lastPrint = 0;
  static long prevL = 0, prevR = 0;

  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') { handleLine(buf); buf = ""; }
    else if (buf.length() < 32) buf += ch;
  }

  if (millis() - lastPrint >= 500) {
    long l = encL, r = encR;
    if (printOn) {
      Serial.printf("pwm L:%d R:%d | enc L:%ld R:%ld | hiz L:%ld R:%ld darbe/s\n",
                    dutyL, dutyR, l, r, (l - prevL) * 2, (r - prevR) * 2);
    }
    prevL = l; prevR = r;
    lastPrint = millis();
  }
}
