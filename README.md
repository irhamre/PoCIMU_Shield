# PocImuShield

Library Arduino/PlatformIO untuk **shield POC_IMU V1.0** di **Heltec Wireless Tracker (ESP32-S3)**.
Satu `begin()` menjalankan seluruh urutan power-up shield, lalu IMU, RTC dan microSD langsung bisa dipakai.

| Fitur | IC | Bus / alamat |
| --- | --- | --- |
| IMU 6-axis | MPU-6500 | I2C `0x69` |
| Real-time clock + alarm | DS3231SN | I2C `0x68`, INT/SQW di GPIO16 |
| microSD | socket TF | SPI (FSPI), CS GPIO4, bus dibagi dengan LoRa onboard |
| Switch power IMU | LP5907-1.8 + SS8050 + AO3401A | SW_PIN GPIO5 |

- Header-only, satu file (`src/PocImuShield.h`)
- Bisa dipakai di **Arduino IDE** maupun **PlatformIO**
- Tanpa dependensi luar: hanya Wire, SPI, SD, FS bawaan core ESP32
- Diuji: 16/16 test PASS pada shield V1.0 (2 Des 2026)

## Instalasi

Library ini bisa dipakai dengan dua cara. Kodenya sama, hanya cara memasangnya yang berbeda.

### Pilihan 1 - Arduino IDE

1. Pasang core ESP32: *File → Preferences → Additional boards manager URLs* isi
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`, lalu *Boards Manager* → install **esp32 by Espressif**.
2. *Sketch → Include Library → Add .ZIP Library* → pilih ZIP repo ini
   (atau salin folder repo ke `Documents/Arduino/libraries/PocImuShield`).
3. Pengaturan board (*Tools*):

   | Opsi | Nilai |
   | --- | --- |
   | Board | ESP32S3 Dev Module (atau Heltec Wireless Tracker dari package Heltec) |
   | USB CDC On Boot | **Enabled** (wajib, supaya `Serial` keluar lewat USB) |
   | USB Mode | Hardware CDC and JTAG |
   | Flash Size | 8MB |
   | PSRAM | Disabled |

4. Buka contoh: *File → Examples → PocImuShield → BasicLogger* atau *SelfTest*.

### Pilihan 2 - PlatformIO (VS Code)

Tambahkan ke `platformio.ini` project:

```ini
[env:heltec_tracker]
platform = espressif32
board = esp32-s3-devkitc-1
framework = arduino
board_build.flash_size = 8MB
monitor_speed = 115200
build_flags =
    -DARDUINO_USB_MODE=1
    -DARDUINO_USB_CDC_ON_BOOT=1
lib_deps =
    https://github.com/USERNAME/PocImuShield.git#v1.0.0
```

Template project siap pakai ada di `extras/PlatformIO/` (`platformio.ini` + `src/main.cpp`).
Isi contoh `.ino` bisa langsung disalin ke `src/main.cpp`.

## Quick start

```cpp
#include <PocImuShield.h>

PocImuShield shield;

void setup() {
  Serial.begin(115200);
  shield.begin();                                   // power-up + I2C + SPI + IMU + RTC + SD
  Serial.printf("IMU %d  RTC %d  SD %d\n", shield.imuOk(), shield.rtcOk(), shield.sdOk());

  if (shield.rtcLostPower()) shield.rtcSetFromCompileTime();
  shield.imuCalibrateGyro();                        // board diam ~1 detik
}

void loop() {
  PocImuData d;
  PocDateTime t;
  shield.imuRead(d);                                // g, deg/s, °C
  shield.rtcRead(t);

  char ts[24];
  PocImuShield::formatIso(t, ts, sizeof(ts));
  Serial.printf("%s  a=%.2f %.2f %.2f  g=%.1f %.1f %.1f\n", ts, d.ax, d.ay, d.az, d.gx, d.gy, d.gz);
  delay(100);
}
```

## Pin map

| GPIO | Net | Fungsi | Level yang diset `begin()` |
| --- | --- | --- | --- |
| 5 | SW_PIN | Switch rail SW_1V8 (VDD IMU + pull-up I2C) | HIGH = ON, drive strength `CAP_0` |
| 6 / 7 | I2C_SDA / I2C_SCL | MPU-6500 + DS3231 | 100 kHz |
| 46 | ADD | AD0 MPU-6500 | **HIGH** → alamat 0x69 |
| 45 | IMU_CS | nCS MPU-6500 | **HIGH** → mode I2C |
| 16 | RTC_INT | INT/SQW DS3231 (open-drain) | `INPUT_PULLUP` |
| 4 | SD_CS | microSD | HIGH saat idle |
| 9 / 10 / 11 | SCK / MOSI / MISO | microSD + LoRa SX1262 | SPI FSPI |
| 8 | LORA_CS | SX1262 onboard | HIGH saat SD dipakai |

Urutan wajib: CS SPI HIGH → **AD0 dan IMU_CS HIGH** → SW_PIN LOW lalu HIGH (tunggu 120 ms) → I2C bus recovery → `Wire.begin` → `SPI.begin` → init device.
AD0 LOW membuat MPU pindah ke 0x68 dan bentrok dengan DS3231.

## Konfigurasi

```cpp
PocShieldConfig cfg;
cfg.rtcInstalled = true;                  // false kalau DS3231 belum dipasang
cfg.ad0Drive     = true;                  // false kalau AD0 di-bodge ke 3V3
cfg.accelRange   = PocAccelRange::G4;     // G2 / G4 / G8 / G16
cfg.gyroRange    = PocGyroRange::DPS2000; // DPS250 / 500 / 1000 / 2000
cfg.sdFreq       = 20000000;              // otomatis turun ke 4 MHz kalau gagal
shield.begin(cfg);
```

Field lain: `imuOnAtBoot`, `mountSd`, `i2cFreq` (default 100 kHz, jangan dinaikkan selama pull-up I2C masih ke 1.8V), `dlpf` (default 3, ~41 Hz), `sampleDiv` (default 4, 200 Hz).

## API ringkas

| Grup | Fungsi |
| --- | --- |
| Status | `imuOk()` `rtcOk()` `sdOk()` |
| Power | `setImuPower(bool)` `imuPowered()` |
| IMU | `imuRead(PocImuData&)` `imuReadRaw(int16_t[7])` `imuWhoAmI()` `imuBegin()` |
| IMU | `imuSetAccelRange()` `imuSetGyroRange()` `imuCalibrateGyro()` `imuSetGyroBias()` `imuGetGyroBias()` `imuSetAxisSign()` |
| RTC | `rtcRead()` `rtcSet()` `rtcGetEpoch()` `rtcSetEpoch()` `rtcSetFromCompileTime()` |
| RTC | `rtcLostPower()` `rtcClearLostPower()` `rtcTemperature()` |
| RTC | `rtcEnableSqw(PocSqw)` `rtcDisableSqw()` `rtcSetAlarmDaily(h,m,s)` `rtcSetAlarmEverySecond()` `rtcAlarmFired()` `rtcDisableAlarm()` |
| RTC | `rtcAttachInterrupt(isr)` `rtcDetachInterrupt()` |
| SD | `sdBegin(freq)` `sdEnd()` `sd()` `sdAppendLine(path, line)` |
| Bus | `wire()` `spi()` `i2cScan(Serial)` `i2cPresent(addr)` `i2cRecover()` |
| Util (static) | `formatIso()` `toEpoch()` `fromEpoch()` |

### Catatan pemakaian

- **SQW 1 Hz dan alarm sama-sama memakai GPIO16** - pilih salah satu. Setelah alarm, panggil `rtcAlarmFired()` supaya INT kembali HIGH.
- **ISR cukup set flag.** Jangan akses I2C/SPI di dalam ISR.
- **LoRa + SD:** pakai SPI yang sama, jangan buat `SPIClass` kedua di pin 9/10/11. Contoh dengan RadioLib:
  ```cpp
  SX1262 radio = new Module(8, 14, 12, 13, shield.spi());   // CS, DIO1, RST, BUSY
  ```
- **`setImuPower(false)` ikut mematikan pull-up I2C** (V1.0), jadi RTC tidak bisa diakses sampai IMU dinyalakan lagi.
- Kalau Z terbaca −1 g saat board datar dan ingin +1 g: `shield.imuSetAxisSign(1, -1, -1)`.

## Contoh

| Contoh | Isi |
| --- | --- |
| `examples/BasicLogger/BasicLogger.ino` | IMU 50 Hz ke `/imu_log.csv`, detak RTC 1 Hz, kalibrasi gyro saat boot |
| `examples/SelfTest/SelfTest.ino` | 16 test (switch, RTC, IMU, SD) + diagnosa hardware lewat Serial (`t r m d x c a s i p l`) |
| `extras/PlatformIO/` | Template project PlatformIO + quick start |

Build contoh langsung dari repo dengan PlatformIO CLI:

```bash
pio ci examples/BasicLogger --lib . --board esp32-s3-devkitc-1 \
  -O "board_build.flash_size=8MB" \
  -O "build_flags=-DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1"
```

(`pio ci` hanya build. Untuk upload, pakai template `extras/PlatformIO/`.)

`SelfTest` berdiri sendiri (tidak memakai library) supaya tetap bisa dipakai untuk mendiagnosa shield yang bermasalah.
Atur `RTC_INSTALLED` dan `AD0_DRIVE` di bagian atas file sesuai kondisi board.

## Known issues hardware V1.0

| # | Masalah | Dampak | Rekomendasi V1.1 |
| --- | --- | --- | --- |
| 1 | Pull-up I2C (R1/R2) ke SW_1V8 | High bus ≈ 1.8V, di bawah VIH DS3231/ESP32-S3; bus mati saat IMU OFF | Pull-up 4.7 kΩ ke 3V3 |
| 2 | MPU VDD 1.8V switched, VDDIO 3.3V | VDDIO > VDD, VDD ter-back-feed saat OFF | VDD & VDDIO dari rail yang sama |
| 3 | SW_PIN langsung ke basis SS8050 | Arus basis hanya dibatasi drive GPIO | Resistor seri ≈ 1 kΩ |
| 4 | AD0 lewat GPIO46 (strapping) | Tergantung firmware & solderan header | AD0 langsung ke 3V3 |
| 5 | FSYNC mengambang | Disarankan GND oleh datasheet | FSYNC ke GND |

Jangan memasang pull-up pada GPIO45/46: keduanya strapping pin ESP32-S3.

## Lisensi

Belum ditentukan.
