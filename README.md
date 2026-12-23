# İki Tekerlekli Ev İçi İlaç Taşıma Denge Robotu

YTÜ EEF ÇDTP 2026-27 Güz projesi. Kendi kendini dengeleyen, ilaç kutusu taşıyan iki tekerlekli robot.
Robot bir IMU/EMG eldiveniyle yönlendirilecek, IR şarj istasyonuna kendi yanaşacak ve mobil uygulamadan izlenecek.

## Klasörler
| Yol | İçerik |
|---|---|
| `firmware/balance/` (`src/main.cpp`) | **Ana denge yazılımı**: PID, hız/konum döngüsü, dönme (gyro Z) kontrolü, WiFi panel, OTA |
| `firmware/diag/` | Donanım teşhis: pin seviyeleri, kısa devre, I2C/MPU, enkoder, motor konsolu |
| `firmware/motor_console/`, `motor_test/`, `imu_test/` | İlk test yazılımları |
| `tools/serial_bridge.py` | Kartı resetlemeden seri porta komut yollayıp log tutan köprü |
| `Denge_Robotu_Teknik_Cizim_v3.pdf` | Mekanik teknik çizim |
| `datasheets/` | BTS7960 modül dokümanı |

## Donanım
ESP32 DevKit (30 pin, CP2102) · MPU6050 (GY-521) · 2× BTS7960 · 2× JGB37-520 enkoderli motor · 3S Li-ion + BMS · LM2596 (5 V) · acil stop

### Pin bağlantıları
| ESP32 | Bağlantı |
|---|---|
| D25 / D26 | Sol BTS RPWM / LPWM |
| D32 / D33 | Sağ BTS RPWM / LPWM |
| D27 | İki BTS'nin R_EN + L_EN uçları |
| D34 / D35 | Sol enkoder A (sarı) / B (yeşil) |
| D18 / D19 | Sağ enkoder A (sarı) / B (yeşil) |
| D21 / D22 | MPU SDA / SCL (D23 INT, isteğe bağlı) |
| D4 | IR alıcı (KY-022) |
| D16 (RX2) | Yanaşma mikro switch (diğer ucu GND) |
| VP (G36) / VN (G39) | Batarya ölçümü / şarj algılama (bölücü devreler henüz yok) |
| 5V | LM2596 OUT+ |
| 3V3 | MPU, enkoder, BTS VCC, IR VCC |

**Boş kalmalı:** EN, D2, D5, D12, D13, D14, D15, TX0/RX0, TX2. D2, D12 ve D15 boot pinleridir.

> Kartı header'a takmadan önce: güç açıkken sadece 5V yerinde ~5 V, diğer bütün pinlerde 0 V olmalı. 3V3/5V etiketlerinin yönünü kontrol et. İlk kart ters takıldığı için yandı.

### Yön kuralları (ölçüldü)
- Denge ekseni **pitch**. MPU çip aşağı bakacak şekilde monte; robot öne eğilince pitch azalır.
- İleri sürüş: **sol PWM negatif, sağ PWM pozitif**. İleri giderken sol enkoder azalır, sağ artar.
- Gyro Z işareti `ys -1` (sahada düzeltildi).

## Denge yazılımı
- 200 Hz kontrol görevi (çekirdek 1). Tamamlayıcı filtre α = 0.98.
- Açı PID (`kp ki kd`) + dış hız/konum döngüsü (`vp vi`) + itme sonrası yeni konum kabulü (`ra`).
- Sürüş: hız hedefi + ileri besleme (`ff`). Dönüş: gyro Z ile dönme hızı kontrolü (`ky kyi`).
- Güvenlik: 30° üstü devrilmede motor kesme, tekerlekler boşta hızlanınca (kaldırma) kesme, 0.5 sn komut gelmezse sürüşü durdurma. Otomatik başlama varsayılan olarak kapalı.
- Ayarlar ESP32 flash'ında (NVS) saklanır. `magic` değişince kod varsayılanlarına döner.

### Kullanım
1. Robot yatıkken gücü aç; açılışta 2 sn gyro kalibrasyonu yapılır, robot hareketsiz kalmalı.
2. Telefonu **DengeRobot** ağına bağla (şifre `denge1234`), **http://192.168.4.1** adresini aç.
3. **BAŞLAT**'a bas, robotu dik kaldır, bırak. Yön tuşlarıyla sür, **DUR** ile durdur.

### Seri / panel komutları (özet)
`a` başlat · `s` dur · `?` durum · `t` telemetri · `gc` gyro kalibrasyonu · `z0` şu anki açıyı denge noktası yap · `save` kaydet ·
`kp ki kd vp vi p0 dz tdb ra ff ky kyi ys auto <değer>` · `drv <hız> <dönüş>` · `m <L> <R> <ms>` motor testi

## Durum (2026-12-23)
- [x] ESP32, MPU, iki motor/sürücü/enkoder test edildi
- [x] Denge, itmeden toparlanma, konum tutma
- [x] WiFi panel, OTA, sürüş tuşları, dönme kontrolü
- [ ] Batarya ölçümü (VP bölücü), IR + switch, şarj istasyonu
- [ ] Eldiven (ESP-NOW önerildi), mobil uygulama
