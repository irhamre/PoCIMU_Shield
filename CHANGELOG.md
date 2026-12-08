# Changelog

## 1.1.0 - 2026-12-08

Modul sensor eksternal di bus I2C kedua. Wiring dan konfigurasi register diuji dengan `SelfTest`
pada shield V1.0 + Heltec Wireless Tracker (23/24 PASS; satu FAIL gyro karena board digerakkan saat sampling):
IMU, RTC, SD, DS18B20, MLX90614 dan MAX30102 berjalan bersamaan.

- **Bus sensor terpisah (Wire1, GPIO26 SDA / GPIO37 SCL, 3.3V)** untuk modul MLX90614 dan MAX30102.
  Modul tidak lagi disambung ke bus shield (GPIO6/7, pull-up 1.8V) karena pull-up 3.3V modul
  melebihi VDDIO MPU-6500, dan modul tanpa power menarik bus shield sampai IMU & RTC hilang.
- **Vext (GPIO3)**: `setVext()`, `vextOn()`. `begin()` menyalakan Vext sebelum bus I2C dipakai.
- **MLX90614**: `mlxReadAmbient()`, `mlxReadObject()`, `mlxAmbient()`, `mlxObject()` dengan cek PEC (CRC-8).
- **MAX30102**: `maxBegin()`, `maxReadFifo()`, `maxSetLedCurrent()`, `maxDieTemperature()`,
  `maxShutdown()` / `maxStart()`, default 100 sps rata-rata 4 (25 Hz efektif).
- **Detak jantung**: kelas `PocHeartRate` (buang DC, low-pass, puncak dengan ambang adaptif dan interpolasi
  sub-sampel, median 5 interval) + `ppgUpdate()`, `ppgBpm()`, `ppgBpmValid()`, `ppgFinger()`, `ppgIr()`.
- **DS18B20**: pin `PocPins::DS_DQ` (15) / `DS_VDD` (17) dan `dsPower()`; driver tetap OneWire + DallasTemperature.
- `sensScan()`, `sensPresent()`, `sensWire()`, `i2cRecoverPins()`; `i2cRecover()` sekarang mengembalikan
  false kalau SDA tetap LOW.
- `PocShieldConfig` baru: `sensorBus`, `sensSda`, `sensScl`, `sensFreq`, `vextOnLevel`, `vextSettleMs`,
  `maxAutoStart`, `maxLedCurrent`, `maxRate`, `maxAvg`, `fingerIrThreshold`, `dsPowerPin`.
- Contoh baru `Sensors` (semua sensor + BPM). `SelfTest` diperbarui: DS18B20, MLX90614, MAX30102,
  diagnosa bus sensor (`b`), toggle Vext (`e`), tes pin GPIO (`g`).
- Template PlatformIO: `#v1.1.0` + lib_deps OneWire & DallasTemperature.
- Konstruktor `PocImuShield(TwoWire& wire = Wire, TwoWire& sensWire = Wire1)`; kode v1.0 tetap kompatibel.
  Set `cfg.sensorBus = false` untuk perilaku persis v1.0 (Vext & Wire1 tidak disentuh).

## 1.0.0 - 2026-12-02

Rilis pertama, diuji pada shield POC_IMU V1.0 + Heltec Wireless Tracker (16/16 test PASS).

- `begin()` dengan urutan power-up shield: CS SPI HIGH, AD0/IMU_CS HIGH, SW_1V8 ON, I2C bus recovery, Wire 100 kHz, SPI FSPI.
- IMU MPU-6500: baca g / deg/s / °C, data mentah, ganti range accel & gyro, kalibrasi dan simpan bias gyro, tanda axis.
- RTC DS3231: baca/set waktu, epoch Unix, set dari waktu compile, flag OSF, suhu, square wave 1 Hz–8.192 kHz, alarm harian / tiap detik, interrupt di GPIO16.
- microSD: mount 20 MHz dengan fallback 4 MHz, `sdAppendLine()`.
- Util: I2C scan, `i2cPresent()`, `formatIso()`, konversi epoch.
- Contoh `BasicLogger` (IMU 50 Hz ke CSV, detak RTC 1 Hz) dan `SelfTest` (16 test + diagnosa hardware) dalam format Arduino IDE (`.ino`).
- Template project PlatformIO di `extras/PlatformIO/`.
- Format library Arduino (`library.properties`) dan PlatformIO (`library.json`).
