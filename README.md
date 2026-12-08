# PocImuShield

Library Arduino/PlatformIO untuk **shield POC_IMU V1.0** di **Heltec Wireless Tracker (ESP32-S3)**.
Satu `begin()` menjalankan seluruh urutan power-up shield, lalu IMU, RTC, microSD, serta modul MLX90614 dan MAX30102 langsung bisa dipakai.

| Fitur | IC | Bus / alamat |
| --- | --- | --- |
| IMU 6-axis | MPU-6500 | I2C `0x69` |
| Real-time clock + alarm | DS3231SN | I2C `0x68`, INT/SQW di GPIO16 |
| microSD | socket TF | SPI (FSPI), CS GPIO4, bus dibagi dengan LoRa onboard |
| Switch power IMU | LP5907-1.8 + SS8050 + AO3401A | SW_PIN GPIO5 |
| Suhu IR (modul) | MLX90614 | **bus sensor** I2C `0x5A` |
| PPG / detak jantung (modul) | MAX30102 | **bus sensor** I2C `0x57` |
| Suhu kontak (modul) | DS18B20 | 1-Wire GPIO15, VDD GPIO17 (driver OneWire + DallasTemperature) |

- Header-only, satu file (`src/PocImuShield.h`)
- Bisa dipakai di **Arduino IDE** maupun **PlatformIO**
- Library tanpa dependensi luar: hanya Wire, SPI, SD, FS bawaan core ESP32
  (contoh `Sensors` dan `SelfTest` memakai OneWire + DallasTemperature untuk DS18B20)
- Diuji: 16/16 test PASS pada shield V1.0 (2 Des 2026); semua sensor termasuk MLX90614 & MAX30102 jalan bersamaan (8 Des 2026)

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

4. Untuk contoh `Sensors` dan `SelfTest`, install juga lewat *Library Manager*: **OneWire** (Paul Stoffregen) dan **DallasTemperature** (Miles Burton).
5. Buka contoh: *File → Examples → PocImuShield → BasicLogger*, *Sensors* atau *SelfTest*.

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
    https://github.com/USERNAME/PocImuShield.git#v1.1.0
    ; hanya kalau pakai DS18B20 (contoh Sensors / SelfTest):
    paulstoffregen/OneWire @ ^2.3.8
    milesburton/DallasTemperature @ ^3.11.0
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
  shield.ppgUpdate();                               // baca FIFO MAX30102 sesering mungkin

  static uint32_t last = 0;
  if (millis() - last < 100) return;
  last = millis();

  PocImuData d;
  PocDateTime t;
  shield.imuRead(d);                                // g, deg/s, °C
  shield.rtcRead(t);

  char ts[24];
  PocImuShield::formatIso(t, ts, sizeof(ts));
  Serial.printf("%s  a=%.2f %.2f %.2f  g=%.1f %.1f %.1f", ts, d.ax, d.ay, d.az, d.gx, d.gy, d.gz);
  if (shield.mlxOk())        Serial.printf("  obj=%.2f C", shield.mlxObject());
  if (shield.ppgBpmValid())  Serial.printf("  BPM=%.0f", shield.ppgBpm());
  Serial.println();
}
```

Jangan pakai `delay()` panjang di `loop()` kalau MAX30102 dipakai: FIFO hanya 32 sampel (~1.3 s @25 Hz).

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
| 3 | Vext Ctrl | Power 3.3V modul sensor (pin header **Ve**), juga TFT & GNSS onboard | **HIGH** = ON |
| 26 / 37 | SENS_SDA / SENS_SCL | **Bus sensor (Wire1)**: MLX90614 + MAX30102 | 100 kHz, pull-up dari modul (3.3V) |
| 15 | DS_DQ | Data DS18B20 | pull-up 4.7k ke GPIO17 |
| 17 | DS_VDD | VDD DS18B20 | HIGH |

### Wiring modul sensor

| Modul | VIN | GND | SDA | SCL |
| --- | --- | --- | --- | --- |
| MLX90614 | Ve | GND | GPIO26 | GPIO37 |
| MAX30102 | Ve | GND | GPIO26 | GPIO37 |

**Jangan sambungkan modul MLX/MAX ke bus shield (GPIO6/7).** Bus shield ditarik ke 1.8V dan MPU-6500 tidak toleran 3.3V,
sedangkan modul punya pull-up sendiri ke 3.3V. Modul yang belum dapat power (Vext OFF) juga menarik SDA/SCL ke bawah lewat
dioda proteksinya sehingga IMU dan RTC ikut hilang. Bus kedua memisahkan keduanya total.

Pin yang **jangan dipakai** untuk bus sensor (hasil tes `g` di SelfTest): GPIO35 dan GPIO48 tertarik HIGH dari board,
GPIO36 terbebani ke GND di unit uji. Kalau perlu pin lain, ganti `cfg.sensSda` / `cfg.sensScl` dan cek dulu dengan `g`.
Urutan wajib: CS SPI HIGH → **AD0 dan IMU_CS HIGH** → **Vext ON** → SW_PIN LOW lalu HIGH (tunggu 120 ms) → I2C bus recovery → `Wire.begin` → `SPI.begin` → init device → bus recovery + `Wire1.begin` → MLX/MAX.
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

Bus sensor dan modul:

```cpp
cfg.sensorBus         = true;                 // false = Vext & Wire1 tidak disentuh (perilaku v1.0)
cfg.sensSda           = 26;                   // default PocPins::SENS_SDA
cfg.sensScl           = 37;                   // default PocPins::SENS_SCL
cfg.maxLedCurrent     = 0x24;                 // ~7 mA; naikkan kalau IR dengan jari < ~50k
cfg.maxRate           = PocPpgRate::SPS100;   // SPS50 / 100 / 200 / 400
cfg.maxAvg            = PocPpgAvg::AVG4;      // laju efektif = rate / avg (default 25 Hz)
cfg.fingerIrThreshold = 50000;                // uji: ~2k tanpa jari, ~120k dengan jari
cfg.dsPowerPin        = true;                 // GPIO17 HIGH untuk VDD DS18B20
```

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
| Vext / bus sensor | `setVext(bool)` `vextOn()` `sensBegin()` `sensWire()` `sensScan(Serial)` `sensPresent(addr)` |
| MLX90614 | `mlxOk()` `mlxBegin()` `mlxReadAmbient(c)` `mlxReadObject(c)` `mlxAmbient()` `mlxObject()` |
| MAX30102 | `maxOk()` `maxBegin()` `maxReadFifo(buf, n)` `maxSetLedCurrent(red, ir)` `maxDieTemperature()` `maxStart()` `maxShutdown()` `maxSampleHz()` |
| PPG / detak | `ppgUpdate()` `ppgFinger()` `ppgBpmValid()` `ppgBpm()` `ppgIr()` `ppgRed()` `heartRate()` |
| DS18B20 | `dsPower(bool)`, pin `PocPins::DS_DQ` / `DS_VDD` (driver: OneWire + DallasTemperature) |
| Bus | `wire()` `spi()` `i2cScan(Serial)` `i2cPresent(addr)` `i2cRecover()` `i2cRecoverPins(sda, scl)` |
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
- **`setVext(false)` mematikan MLX/MAX** (dan TFT/GNSS onboard). Panggil `sensBegin()` lagi setelah `setVext(true)`.
- **BPM** butuh jari diam dengan tekanan ringan; nilai valid keluar setelah ~5-10 detik (minimal 3 interval detak konsisten).
  Algoritmanya ringan dan cocok untuk monitoring, bukan alat medis.
- **Suhu die MAX30102** adalah suhu chip, bukan suhu tubuh. Untuk suhu kulit/objek pakai MLX90614 atau DS18B20.

## Contoh

| Contoh | Isi |
| --- | --- |
| `examples/BasicLogger/BasicLogger.ino` | IMU 50 Hz ke `/imu_log.csv`, detak RTC 1 Hz, kalibrasi gyro saat boot |
| `examples/Sensors/Sensors.ino` | Semua sensor: IMU, RTC, MLX90614, MAX30102 (BPM), DS18B20 - output Serial 2 Hz |
| `examples/SelfTest/SelfTest.ino` | 24 test (switch, RTC, IMU, SD, DS18B20, MLX90614, MAX30102) + diagnosa hardware lewat Serial |
| `extras/PlatformIO/` | Template project PlatformIO + quick start |

Build contoh langsung dari repo dengan PlatformIO CLI:

```bash
pio ci examples/BasicLogger --lib . --board esp32-s3-devkitc-1 \
  -O "board_build.flash_size=8MB" \
  -O "build_flags=-DARDUINO_USB_MODE=1 -DARDUINO_USB_CDC_ON_BOOT=1"
```

(`pio ci` hanya build. Untuk upload, pakai template `extras/PlatformIO/`.)

`SelfTest` berdiri sendiri (tidak memakai library) supaya tetap bisa dipakai untuk mendiagnosa shield yang bermasalah.
Atur `RTC_INSTALLED`, `AD0_DRIVE`, `DS_INSTALLED`, `MLX_INSTALLED`, `MAX_INSTALLED` di bagian atas file sesuai kondisi board.

Perintah Serial SelfTest:

| Key | Fungsi | Key | Fungsi |
| --- | --- | --- | --- |
| `t` | semua test | `x` | diagnosa hardware (rail, level bus, short) |
| `r` `m` `d` | RTC / IMU / SD | `c` | power-cycle 10x |
| `w` `k` `h` | DS18B20 / MLX90614 / MAX30102 | `a` | tes AD0 (alamat MPU) |
| `i` | scan kedua bus I2C | `s` | set RTC dari waktu compile |
| `b` | cek level + scan bus sensor | `p` | toggle power IMU |
| `e` | toggle Vext + scan bus sensor | `l` | live print on/off |
| `g` | tes pin GPIO35/36/37/26/48 (cabut kabel modul dulu) | | |

## Known issues hardware V1.0

| # | Masalah | Dampak | Rekomendasi V1.1 |
| --- | --- | --- | --- |
| 1 | Pull-up I2C (R1/R2) ke SW_1V8 | High bus ≈ 1.8V, di bawah VIH DS3231/ESP32-S3; bus mati saat IMU OFF | Pull-up 4.7 kΩ ke 3V3 |
| 2 | MPU VDD 1.8V switched, VDDIO 3.3V | VDDIO > VDD, VDD ter-back-feed saat OFF | VDD & VDDIO dari rail yang sama |
| 3 | SW_PIN langsung ke basis SS8050 | Arus basis hanya dibatasi drive GPIO | Resistor seri ≈ 1 kΩ |
| 4 | AD0 lewat GPIO46 (strapping) | Tergantung firmware & solderan header | AD0 langsung ke 3V3 |
| 5 | FSYNC mengambang | Disarankan GND oleh datasheet | FSYNC ke GND |
| 6 | Belum ada bus/konektor khusus modul sensor 3.3V | Modul harus disambung kabel ke Ve + GPIO26/37 | Konektor I2C 3.3V terpisah (Vext, GND, SDA, SCL) di shield |

Jangan memasang pull-up pada GPIO45/46: keduanya strapping pin ESP32-S3.

## Lisensi

Belum ditentukan.
