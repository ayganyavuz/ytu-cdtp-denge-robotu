// BTS7960 + JGB37-520 enkoder testi - ESP32 DevKit 30 pin
// Açılışta motorlar KAPALI (EN=LOW). Seri porttan komutla çalışır (115200 baud):
//   l / L : sol motor ileri / geri (1.5 s)
//   r / R : sağ motor ileri / geri (1.5 s)
//   s     : dur
//   z     : enkoder sayaçlarını sıfırla
// Komut yokken tekerleği elle çevirip enkoder sayısının değiştiğini görebilirsin.

#include <Arduino.h>

// Motor sürücü pinleri
const int L_RPWM = 25, L_LPWM = 26;
const int R_RPWM = 32, R_LPWM = 33;
const int MOTOR_EN = 27;  // dört EN pini birlikte

// Enkoder pinleri
const int L_ENC_A = 34, L_ENC_B = 35;
const int R_ENC_A = 18, R_ENC_B = 19;

const uint32_t PWM_FREQ = 20000;  // 20 kHz
const uint8_t PWM_BITS = 10;      // 0..1023
const int TEST_DUTY = 250;        // ~%25, güvenli test seviyesi
const uint32_t RUN_MS = 1500;

volatile long encL = 0, encR = 0;

void IRAM_ATTR isrL() { encL += (digitalRead(L_ENC_A) == digitalRead(L_ENC_B)) ? -1 : 1; }
void IRAM_ATTR isrR() { encR += (digitalRead(R_ENC_A) == digitalRead(R_ENC_B)) ? -1 : 1; }

// Arduino-ESP32 core 2.x ve 3.x uyumlu PWM
#if ESP_ARDUINO_VERSION_MAJOR >= 3
void pwmSetup(int pin, int ch) { (void)ch; ledcAttach(pin, PWM_FREQ, PWM_BITS); ledcWrite(pin, 0); }
void pwmWrite(int pin, int ch, int duty) { (void)ch; ledcWrite(pin, duty); }
#else
void pwmSetup(int pin, int ch) { ledcSetup(ch, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
void pwmWrite(int pin, int ch, int duty) { (void)pin; ledcWrite(ch, duty); }
#endif

// duty: -1023..1023 (+ ileri, - geri)
void setMotor(int rpwm, int chR, int lpwm, int chL, int duty) {
  duty = constrain(duty, -1023, 1023);
  if (duty >= 0) { pwmWrite(lpwm, chL, 0); pwmWrite(rpwm, chR, duty); }
  else           { pwmWrite(rpwm, chR, 0); pwmWrite(lpwm, chL, -duty); }
}
void setLeft(int d)  { setMotor(L_RPWM, 0, L_LPWM, 1, d); }
void setRight(int d) { setMotor(R_RPWM, 2, R_LPWM, 3, d); }

void stopAll() {
  setLeft(0); setRight(0);
  digitalWrite(MOTOR_EN, LOW);
}

void runTest(char side, int duty) {
  long startL = encL, startR = encR;
  Serial.printf(">> %s motor, duty=%d, %lu ms\n", side == 'l' ? "SOL" : "SAG", duty, RUN_MS);
  digitalWrite(MOTOR_EN, HIGH);
  if (side == 'l') setLeft(duty); else setRight(duty);
  uint32_t t0 = millis();
  while (millis() - t0 < RUN_MS) {
    if (Serial.available() && Serial.peek() == 's') break;  // acil dur
    delay(10);
  }
  stopAll();
  delay(300);  // durana kadar say
  Serial.printf("<< bitti. Enkoder farki: SOL=%ld  SAG=%ld\n", encL - startL, encR - startR);
}

void setup() {
  // Motorları önce kapalı duruma al
  pinMode(MOTOR_EN, OUTPUT);
  digitalWrite(MOTOR_EN, LOW);
  pwmSetup(L_RPWM, 0); pwmSetup(L_LPWM, 1);
  pwmSetup(R_RPWM, 2); pwmSetup(R_LPWM, 3);

  Serial.begin(115200);
  delay(300);

  pinMode(L_ENC_A, INPUT); pinMode(L_ENC_B, INPUT);  // 34/35: dahili pull-up yok
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrR, CHANGE);

  Serial.println("\n=== MOTOR TEST HAZIR (motorlar kapali) ===");
  Serial.println("Komutlar: l/L sol ileri/geri, r/R sag ileri/geri, s dur, z sifirla");
}

void loop() {
  static uint32_t lastPrint = 0;

  if (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'l': runTest('l',  TEST_DUTY); break;
      case 'L': runTest('l', -TEST_DUTY); break;
      case 'r': runTest('r',  TEST_DUTY); break;
      case 'R': runTest('r', -TEST_DUTY); break;
      case 's': stopAll(); Serial.println("DUR"); break;
      case 'z': encL = encR = 0; Serial.println("sayaclar sifirlandi"); break;
    }
  }

  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.printf("encL:%ld\tencR:%ld\tpinler L(A,B)=%d%d R(A,B)=%d%d\n",
                  encL, encR,
                  digitalRead(L_ENC_A), digitalRead(L_ENC_B),
                  digitalRead(R_ENC_A), digitalRead(R_ENC_B));
  }
}
