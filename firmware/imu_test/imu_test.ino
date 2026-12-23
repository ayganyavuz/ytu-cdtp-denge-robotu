// MPU6050 (GY-521) test - ESP32 DevKit 30 pin
// Bağlantı: VCC->3V3, GND->GND, SDA->GPIO21, SCL->GPIO22, AD0->GND (adres 0x68)
// Kütüphane gerekmez. Serial Monitor / Plotter: 115200 baud.
// Açılışta ~1 sn robotu KIPIRDATMADAN tut (gyro offset kalibrasyonu).

#include <Wire.h>
#include <math.h>

const uint8_t MPU_ADDR = 0x68;
const int SDA_PIN = 21;
const int SCL_PIN = 22;

const float ACC_LSB  = 16384.0f;  // ±2g
const float GYRO_LSB = 65.5f;     // ±500 dps
const float ALPHA    = 0.98f;     // tamamlayıcı filtre katsayısı
const uint32_t LOOP_US = 5000;    // 200 Hz

float gBiasX = 0, gBiasY = 0, gBiasZ = 0;
float pitch = 0, roll = 0, yaw = 0;
// Yaw yalnızca gyro entegrasyonu: ivmeölçer yaw'ı düzeltemez, manyetometre yok -> zamanla kayar.
const float YAW_DEADBAND = 0.3f;  // dps; bunun altındaki dönüş hızları gürültü sayılır
uint32_t lastUs = 0, lastPrint = 0;

void writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}

void i2cScan() {
  Serial.println("I2C taraniyor...");
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf("  cihaz bulundu: 0x%02X\n", a);
  }
}

struct Raw { float ax, ay, az, gx, gy, gz; };

bool readImu(Raw &r) {
  uint8_t b[14];
  if (!readRegs(0x3B, b, 14)) return false;
  int16_t ax = (b[0] << 8) | b[1];
  int16_t ay = (b[2] << 8) | b[3];
  int16_t az = (b[4] << 8) | b[5];
  int16_t gx = (b[8] << 8) | b[9];
  int16_t gy = (b[10] << 8) | b[11];
  int16_t gz = (b[12] << 8) | b[13];
  r.ax = ax / ACC_LSB;  r.ay = ay / ACC_LSB;  r.az = az / ACC_LSB;
  r.gx = gx / GYRO_LSB; r.gy = gy / GYRO_LSB; r.gz = gz / GYRO_LSB;
  return true;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);

  uint8_t who = 0;
  if (!readRegs(0x75, &who, 1)) {
    Serial.println("HATA: MPU6050 cevap vermiyor. Kablolari kontrol et.");
    i2cScan();
    while (true) delay(1000);
  }
  Serial.printf("WHO_AM_I = 0x%02X %s\n", who,
                who == 0x68 ? "(orijinal MPU6050)" : "(klon olabilir, yine de deneniyor)");

  writeReg(0x6B, 0x01);  // uyandır, saat = gyro X PLL
  delay(100);
  writeReg(0x19, 0x00);  // örnekleme bölücü
  writeReg(0x1A, 0x03);  // DLPF ~44 Hz
  writeReg(0x1B, 0x08);  // gyro ±500 dps
  writeReg(0x1C, 0x00);  // ivme ±2g

  // Gyro offset kalibrasyonu
  Serial.println("Kalibrasyon: sensoru sabit tut...");
  const int N = 500;
  Raw r;
  for (int i = 0; i < N; i++) {
    readImu(r);
    gBiasX += r.gx; gBiasY += r.gy; gBiasZ += r.gz;
    delay(2);
  }
  gBiasX /= N; gBiasY /= N; gBiasZ /= N;
  Serial.printf("Gyro offset: %.3f %.3f %.3f dps\n", gBiasX, gBiasY, gBiasZ);

  // Başlangıç açısını ivmeölçerden al
  readImu(r);
  roll  = atan2f(r.ay, r.az) * RAD_TO_DEG;
  pitch = atan2f(-r.ax, sqrtf(r.ay * r.ay + r.az * r.az)) * RAD_TO_DEG;
  lastUs = micros();
}

void loop() {
  uint32_t now = micros();
  if (now - lastUs < LOOP_US) return;
  float dt = (now - lastUs) * 1e-6f;
  lastUs = now;

  Raw r;
  if (!readImu(r)) { Serial.println("okuma hatasi"); return; }

  float gx = r.gx - gBiasX;
  float gy = r.gy - gBiasY;
  float gz = r.gz - gBiasZ;

  float rollAcc  = atan2f(r.ay, r.az) * RAD_TO_DEG;
  float pitchAcc = atan2f(-r.ax, sqrtf(r.ay * r.ay + r.az * r.az)) * RAD_TO_DEG;

  roll  = ALPHA * (roll  + gx * dt) + (1 - ALPHA) * rollAcc;
  pitch = ALPHA * (pitch + gy * dt) + (1 - ALPHA) * pitchAcc;

  if (fabsf(gz) > YAW_DEADBAND) yaw += gz * dt;
  if (yaw > 180) yaw -= 360;
  if (yaw < -180) yaw += 360;

  if (millis() - lastPrint >= 50) {  // 20 Hz yazdır (Serial Plotter uyumlu)
    lastPrint = millis();
    Serial.printf("pitch:%.2f\troll:%.2f\tyaw:%.2f\tpitchAcc:%.2f\tgyroY:%.2f\tgyroZ:%.2f\n",
                  pitch, roll, yaw, pitchAcc, gy, gz);
  }
}
