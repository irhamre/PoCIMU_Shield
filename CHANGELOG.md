# Changelog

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
