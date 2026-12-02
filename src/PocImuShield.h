/*
  PocImuShield.h  -  library header-only untuk shield POC_IMU V1.0
  Host  : Heltec Wireless Tracker (ESP32-S3FN8), Arduino framework (PlatformIO / Arduino IDE)
  Isi   : MPU-6500 (IMU, I2C 0x69), DS3231 (RTC, I2C 0x68), microSD (SPI), switch 1.8V
  Dep.  : Wire, SPI, SD, FS (bawaan core ESP32)

  Pemakaian singkat:
      #include <PocImuShield.h>
      PocImuShield shield;
      void setup() {
        Serial.begin(115200);
        shield.begin();                       // urutan power-up + I2C + SPI + IMU + RTC + SD
        PocImuData d; shield.imuRead(d);
        PocDateTime t; shield.rtcRead(t);
      }

  Urutan wajib (sudah dilakukan begin()):
      1. SD_CS(4) & LORA_CS(8) HIGH
      2. ADD/AD0(46) HIGH  -> MPU di 0x69 (DS3231 tetap 0x68)
      3. IMU_CS(45) HIGH   -> MPU mode I2C
      4. SW_PIN(5) LOW dgn drive strength terkecil, lalu HIGH -> SW_1V8 ON, tunggu 100 ms
      5. I2C bus recovery, Wire.begin(6, 7, 100 kHz)
*/
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <FS.h>
#include "driver/gpio.h"

// =====================================================================
//  Pin map (Schematic POC_IMU V1.0)
// =====================================================================
namespace PocPins {
  constexpr uint8_t I2C_SDA  = 6;
  constexpr uint8_t I2C_SCL  = 7;
  constexpr uint8_t SW_1V8   = 5;    // HIGH = rail SW_1V8 ON (VDD IMU + pull-up I2C R1/R2)
  constexpr uint8_t IMU_AD0  = 46;   // HIGH = MPU @0x69   (strapping pin, jangan diberi pull-up)
  constexpr uint8_t IMU_CS   = 45;   // HIGH = MPU mode I2C (strapping pin, jangan diberi pull-up)
  constexpr uint8_t RTC_INT  = 16;   // DS3231 INT/SQW open-drain -> INPUT_PULLUP
  constexpr uint8_t SD_CS    = 4;
  constexpr uint8_t SPI_SCK  = 9;
  constexpr uint8_t SPI_MOSI = 10;
  constexpr uint8_t SPI_MISO = 11;
  constexpr uint8_t LORA_CS  = 8;    // SX1262 onboard, share SPI dengan SD
}

namespace PocAddr {
  constexpr uint8_t DS3231 = 0x68;
  constexpr uint8_t MPU    = 0x69;   // AD0 HIGH
  constexpr uint8_t MPU_ALT = 0x68;  // AD0 LOW (bentrok dengan DS3231!)
}

// =====================================================================
//  Tipe data
// =====================================================================
enum class PocAccelRange : uint8_t { G2 = 0, G4 = 1, G8 = 2, G16 = 3 };
enum class PocGyroRange  : uint8_t { DPS250 = 0, DPS500 = 1, DPS1000 = 2, DPS2000 = 3 };
enum class PocSqw        : uint8_t { HZ1 = 0, HZ1024 = 1, HZ4096 = 2, HZ8192 = 3 };

struct PocImuData {
  float ax, ay, az;      // g
  float gx, gy, gz;      // deg/s (sudah dikurangi bias kalau sudah kalibrasi)
  float tempC;           // suhu die IMU
};

struct PocDateTime {
  uint16_t year;         // 2000..2199
  uint8_t  month;        // 1..12
  uint8_t  day;          // 1..31
  uint8_t  hour;         // 0..23
  uint8_t  minute;       // 0..59
  uint8_t  second;       // 0..59
  uint8_t  dow;          // 1..7 (1 = Minggu)
};

struct PocShieldConfig {
  bool          rtcInstalled = true;               // false kalau DS3231 belum dipasang
  bool          ad0Drive     = true;               // false kalau AD0 di-bodge ke 3V3 (GPIO46 dibiarkan INPUT)
  bool          imuOnAtBoot  = true;               // nyalakan SW_1V8 saat begin()
  bool          mountSd      = true;               // coba mount SD saat begin()
  uint32_t      i2cFreq      = 100000;             // 100 kHz (pull-up 1.8V di V1.0 -> jangan dinaikkan)
  uint32_t      sdFreq       = 20000000;           // 20 MHz teruji OK
  PocAccelRange accelRange   = PocAccelRange::G4;
  PocGyroRange  gyroRange    = PocGyroRange::DPS2000;
  uint8_t       dlpf         = 3;                  // DLPF gyro/accel ~41 Hz
  uint8_t       sampleDiv    = 4;                  // ODR = 1 kHz / (1 + div) = 200 Hz
};

// =====================================================================
//  Kelas utama
// =====================================================================
class PocImuShield {
public:
  explicit PocImuShield(TwoWire& wire = Wire) : _wire(wire), _spi(FSPI) {}

  // ---------------- Init ----------------
  // Return true kalau minimal IMU atau RTC terdeteksi. Cek status per bagian dgn imuOk()/rtcOk()/sdOk().
  bool begin(const PocShieldConfig& cfg = PocShieldConfig()) {
    _cfg = cfg;

    pinMode(PocPins::SD_CS, OUTPUT);   digitalWrite(PocPins::SD_CS, HIGH);
    pinMode(PocPins::LORA_CS, OUTPUT); digitalWrite(PocPins::LORA_CS, HIGH);

    if (_cfg.ad0Drive) { pinMode(PocPins::IMU_AD0, OUTPUT); digitalWrite(PocPins::IMU_AD0, HIGH); }
    else               { pinMode(PocPins::IMU_AD0, INPUT); }
    pinMode(PocPins::IMU_CS, OUTPUT);  digitalWrite(PocPins::IMU_CS, HIGH);

    pinMode(PocPins::SW_1V8, OUTPUT);
    gpio_set_drive_capability((gpio_num_t)PocPins::SW_1V8, GPIO_DRIVE_CAP_0);
    digitalWrite(PocPins::SW_1V8, LOW);
    _imuPowered = false;

    pinMode(PocPins::RTC_INT, INPUT_PULLUP);

    if (_cfg.imuOnAtBoot) setImuPower(true);

    i2cRecover();
    _wire.begin(PocPins::I2C_SDA, PocPins::I2C_SCL, _cfg.i2cFreq);
    _wire.setTimeOut(50);

    _spi.begin(PocPins::SPI_SCK, PocPins::SPI_MISO, PocPins::SPI_MOSI, PocPins::SD_CS);

    _rtcOk = _cfg.rtcInstalled && rtcPresent();
    _imuOk = _imuPowered ? imuBegin() : false;
    _sdOk  = _cfg.mountSd ? sdBegin(_cfg.sdFreq) : false;
    return _imuOk || _rtcOk;
  }

  bool imuOk() const { return _imuOk; }
  bool rtcOk() const { return _rtcOk; }
  bool sdOk()  const { return _sdOk; }

  // ---------------- Power 1.8V ----------------
  // Saat OFF: IMU mati DAN pull-up I2C (R1/R2 ke SW_1V8) ikut hilang -> RTC tidak bisa diakses di V1.0.
  void setImuPower(bool on) {
    digitalWrite(PocPins::SW_1V8, on ? HIGH : LOW);
    _imuPowered = on;
    delay(on ? 120 : 20);              // start-up MPU-6500 ~100 ms
    if (!on) _imuOk = false;
  }
  bool imuPowered() const { return _imuPowered; }

  // ---------------- IMU MPU-6500 ----------------
  bool imuBegin() {
    _imuOk = false;
    if (!_imuPowered) setImuPower(true);
    if (!i2cPresent(PocAddr::MPU)) return false;
    uint8_t who = imuWhoAmI();
    if (who == 0x00 || who == 0xFF) return false;

    writeReg(PocAddr::MPU, R_PWR_MGMT_1, 0x80); delay(100);   // reset
    writeReg(PocAddr::MPU, R_PWR_MGMT_1, 0x01); delay(50);    // wake, clock PLL
    writeReg(PocAddr::MPU, R_PWR_MGMT_2, 0x00);               // semua axis ON
    writeReg(PocAddr::MPU, R_CONFIG, _cfg.dlpf & 0x07);
    writeReg(PocAddr::MPU, R_SMPLRT_DIV, _cfg.sampleDiv);
    writeReg(PocAddr::MPU, R_ACCEL_CONFIG2, _cfg.dlpf & 0x07);
    imuSetAccelRange(_cfg.accelRange);
    imuSetGyroRange(_cfg.gyroRange);
    delay(50);

    uint8_t pm1 = 0xFF;
    readRegs(PocAddr::MPU, R_PWR_MGMT_1, &pm1, 1);
    _imuOk = (pm1 == 0x01);
    return _imuOk;
  }

  uint8_t imuWhoAmI() {
    uint8_t w = 0;
    readRegs(PocAddr::MPU, R_WHO_AM_I, &w, 1);
    return w;                           // 0x70 = MPU-6500 asli
  }

  bool imuSetAccelRange(PocAccelRange r) {
    _accelLsb = 16384.0f / (1 << (uint8_t)r);
    return writeReg(PocAddr::MPU, R_ACCEL_CONFIG, (uint8_t)r << 3);
  }

  bool imuSetGyroRange(PocGyroRange r) {
    static const float lsb[4] = {131.0f, 65.5f, 32.8f, 16.4f};
    _gyroLsb = lsb[(uint8_t)r];
    return writeReg(PocAddr::MPU, R_GYRO_CONFIG, (uint8_t)r << 3);
  }

  // raw[0..2] accel, raw[3] temp, raw[4..6] gyro
  bool imuReadRaw(int16_t raw[7]) {
    uint8_t b[14];
    if (!readRegs(PocAddr::MPU, R_ACCEL_XOUT_H, b, 14)) return false;
    for (int i = 0; i < 7; i++) raw[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    return true;
  }

  bool imuRead(PocImuData& d) {
    int16_t r[7];
    if (!imuReadRaw(r)) return false;
    d.ax = r[0] / _accelLsb * _sign[0];
    d.ay = r[1] / _accelLsb * _sign[1];
    d.az = r[2] / _accelLsb * _sign[2];
    d.tempC = r[3] / 333.87f + 21.0f;
    d.gx = (r[4] / _gyroLsb - _gBias[0]) * _sign[0];
    d.gy = (r[5] / _gyroLsb - _gBias[1]) * _sign[1];
    d.gz = (r[6] / _gyroLsb - _gBias[2]) * _sign[2];
    return true;
  }

  // Board harus DIAM. Menghitung bias gyro rata-rata (deg/s).
  bool imuCalibrateGyro(uint16_t samples = 200, uint16_t intervalMs = 5) {
    double s[3] = {0, 0, 0};
    uint16_t ok = 0;
    for (uint16_t i = 0; i < samples; i++) {
      int16_t r[7];
      if (imuReadRaw(r)) {
        for (int k = 0; k < 3; k++) s[k] += r[4 + k] / _gyroLsb;
        ok++;
      }
      delay(intervalMs);
    }
    if (ok < samples / 2) return false;
    for (int k = 0; k < 3; k++) _gBias[k] = s[k] / ok;
    return true;
  }
  void imuSetGyroBias(float bx, float by, float bz) { _gBias[0] = bx; _gBias[1] = by; _gBias[2] = bz; }
  void imuGetGyroBias(float& bx, float& by, float& bz) const { bx = _gBias[0]; by = _gBias[1]; bz = _gBias[2]; }

  // Balik tanda axis sesuai orientasi pemasangan (mis. shield terbalik: Z terbaca -1 g saat datar)
  void imuSetAxisSign(int8_t sx, int8_t sy, int8_t sz) { _sign[0] = sx; _sign[1] = sy; _sign[2] = sz; }

  // ---------------- RTC DS3231 ----------------
  bool rtcPresent() { return _cfg.rtcInstalled && i2cPresent(PocAddr::DS3231); }

  bool rtcRead(PocDateTime& t) {
    uint8_t b[7];
    if (!readRegs(PocAddr::DS3231, 0x00, b, 7)) return false;
    t.second = bcd2dec(b[0] & 0x7F);
    t.minute = bcd2dec(b[1] & 0x7F);
    if (b[2] & 0x40) {                 // mode 12 jam
      uint8_t h = bcd2dec(b[2] & 0x1F);
      t.hour = (h % 12) + ((b[2] & 0x20) ? 12 : 0);
    } else {
      t.hour = bcd2dec(b[2] & 0x3F);
    }
    t.dow   = b[3] & 0x07;
    t.day   = bcd2dec(b[4] & 0x3F);
    t.month = bcd2dec(b[5] & 0x1F);
    t.year  = 2000 + bcd2dec(b[6]) + ((b[5] & 0x80) ? 100 : 0);
    return t.second < 60 && t.minute < 60 && t.hour < 24 &&
           t.day >= 1 && t.day <= 31 && t.month >= 1 && t.month <= 12;
  }

  bool rtcSet(const PocDateTime& t) {
    uint8_t dow = dayOfWeek(t.year, t.month, t.day) + 1;
    bool century = t.year >= 2100;
    _wire.beginTransmission(PocAddr::DS3231);
    _wire.write(0x00);
    _wire.write(dec2bcd(t.second));
    _wire.write(dec2bcd(t.minute));
    _wire.write(dec2bcd(t.hour));      // mode 24 jam
    _wire.write(dow);
    _wire.write(dec2bcd(t.day));
    _wire.write(dec2bcd(t.month) | (century ? 0x80 : 0));
    _wire.write(dec2bcd(t.year % 100));
    if (_wire.endTransmission() != 0) return false;
    rtcClearLostPower();
    return true;
  }

  // Set dari __DATE__/__TIME__ (waktu compile). Untuk presisi, lebih baik dari NTP/GNSS via rtcSetEpoch().
  bool rtcSetFromCompileTime() {
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char mStr[4] = {0};
    int d, y, h, mi, s;
    sscanf(__DATE__, "%3s %d %d", mStr, &d, &y);
    sscanf(__TIME__, "%d:%d:%d", &h, &mi, &s);
    PocDateTime t;
    t.year = y; t.month = (strstr(months, mStr) - months) / 3 + 1; t.day = d;
    t.hour = h; t.minute = mi; t.second = s; t.dow = 0;
    return rtcSet(t);
  }

  // Unix epoch (detik sejak 1970-01-01, zona sama dengan yang disimpan di RTC)
  uint32_t rtcGetEpoch() {
    PocDateTime t;
    if (!rtcRead(t)) return 0;
    return toEpoch(t);
  }
  bool rtcSetEpoch(uint32_t epoch) { return rtcSet(fromEpoch(epoch)); }

  // OSF = osilator pernah berhenti (baterai habis / pertama dipasang) -> waktu tidak bisa dipercaya
  bool rtcLostPower() {
    uint8_t st = 0;
    if (!readRegs(PocAddr::DS3231, 0x0F, &st, 1)) return true;
    return st & 0x80;
  }
  void rtcClearLostPower() { updateReg(PocAddr::DS3231, 0x0F, 0x80, 0x00); }

  float rtcTemperature() {
    uint8_t b[2];
    if (!readRegs(PocAddr::DS3231, 0x11, b, 2)) return NAN;
    return (int8_t)b[0] + (b[1] >> 6) * 0.25f;
  }

  // Square wave di pin RTC_INT (GPIO16). Matikan dengan rtcDisableSqw().
  bool rtcEnableSqw(PocSqw f = PocSqw::HZ1) {
    // EOSC=0, INTCN=0, RS2:RS1 = f
    return updateReg(PocAddr::DS3231, 0x0E, 0x9C, ((uint8_t)f & 0x03) << 3);
  }
  bool rtcDisableSqw() { return updateReg(PocAddr::DS3231, 0x0E, 0x04, 0x04); }   // INTCN=1

  // Alarm 1: cocok jam:menit:detik setiap hari. RTC_INT turun LOW saat alarm (INTCN=1, A1IE=1).
  bool rtcSetAlarmDaily(uint8_t hour, uint8_t minute, uint8_t second) {
    _wire.beginTransmission(PocAddr::DS3231);
    _wire.write(0x07);
    _wire.write(dec2bcd(second));      // A1M1=0
    _wire.write(dec2bcd(minute));      // A1M2=0
    _wire.write(dec2bcd(hour));        // A1M3=0, 24 jam
    _wire.write(0x80);                 // A1M4=1 -> abaikan hari/tanggal
    if (_wire.endTransmission() != 0) return false;
    rtcClearAlarm();
    return updateReg(PocAddr::DS3231, 0x0E, 0x05, 0x05);   // INTCN=1, A1IE=1
  }
  // Alarm 1 tiap detik (berguna untuk tes / wake periodik)
  bool rtcSetAlarmEverySecond() {
    _wire.beginTransmission(PocAddr::DS3231);
    _wire.write(0x07);
    _wire.write(0x80); _wire.write(0x80); _wire.write(0x80); _wire.write(0x80);
    if (_wire.endTransmission() != 0) return false;
    rtcClearAlarm();
    return updateReg(PocAddr::DS3231, 0x0E, 0x05, 0x05);
  }
  bool rtcDisableAlarm() { return updateReg(PocAddr::DS3231, 0x0E, 0x01, 0x00); }
  // Cek & clear flag alarm 1. Harus dipanggil agar RTC_INT kembali HIGH.
  bool rtcAlarmFired() {
    uint8_t st = 0;
    if (!readRegs(PocAddr::DS3231, 0x0F, &st, 1)) return false;
    if (st & 0x01) { rtcClearAlarm(); return true; }
    return false;
  }
  void rtcClearAlarm() { updateReg(PocAddr::DS3231, 0x0F, 0x03, 0x00); }

  // Sambungkan ISR ke RTC_INT (FALLING). ISR harus IRAM_ATTR & singkat (set flag saja).
  void rtcAttachInterrupt(void (*isr)()) {
    pinMode(PocPins::RTC_INT, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(PocPins::RTC_INT), isr, FALLING);
  }
  void rtcDetachInterrupt() { detachInterrupt(digitalPinToInterrupt(PocPins::RTC_INT)); }

  // ---------------- microSD ----------------
  bool sdBegin(uint32_t freq = 20000000) {
    SD.end();
    digitalWrite(PocPins::LORA_CS, HIGH);
    digitalWrite(PocPins::SD_CS, HIGH);
    _sdOk = SD.begin(PocPins::SD_CS, _spi, freq, "/sd", 5, false);
    if (!_sdOk && freq > 4000000)      // fallback ke 4 MHz
      _sdOk = SD.begin(PocPins::SD_CS, _spi, 4000000, "/sd", 5, false);
    return _sdOk;
  }
  void sdEnd() { SD.end(); _sdOk = false; }
  fs::SDFS& sd() { return SD; }

  // Tambah satu baris ke file (dibuat kalau belum ada). Newline ditambahkan otomatis.
  bool sdAppendLine(const char* path, const char* line) {
    if (!_sdOk) return false;
    File f = SD.open(path, FILE_APPEND);
    if (!f) return false;
    size_t n = f.println(line);
    f.close();
    return n > 0;
  }

  // ---------------- Bus & util ----------------
  SPIClass& spi() { return _spi; }
  TwoWire&  wire() { return _wire; }

  bool i2cPresent(uint8_t addr) {
    _wire.beginTransmission(addr);
    return _wire.endTransmission() == 0;
  }

  int i2cScan(Print& out) {
    int n = 0;
    for (uint8_t a = 1; a < 127; a++) {
      if (i2cPresent(a)) {
        out.printf("  0x%02X%s\n", a, a == 0x68 ? " DS3231" : a == 0x69 ? " MPU-6500" : "");
        n++;
      }
    }
    return n;
  }

  // Lepaskan slave yang menahan SDA (mis. DS3231 nyangkut setelah ESP reset). Panggil SEBELUM Wire.begin.
  bool i2cRecover() {
    pinMode(PocPins::I2C_SDA, INPUT_PULLUP);
    pinMode(PocPins::I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PocPins::I2C_SCL, HIGH);
    delayMicroseconds(10);
    for (int i = 0; i < 18 && !digitalRead(PocPins::I2C_SDA); i++) {
      digitalWrite(PocPins::I2C_SCL, LOW);  delayMicroseconds(10);
      digitalWrite(PocPins::I2C_SCL, HIGH); delayMicroseconds(10);
    }
    pinMode(PocPins::I2C_SDA, OUTPUT_OPEN_DRAIN);          // STOP
    digitalWrite(PocPins::I2C_SDA, LOW);  delayMicroseconds(10);
    digitalWrite(PocPins::I2C_SDA, HIGH); delayMicroseconds(10);
    pinMode(PocPins::I2C_SDA, INPUT);
    pinMode(PocPins::I2C_SCL, INPUT);
    return true;
  }

  static void formatIso(const PocDateTime& t, char* buf, size_t len) {
    snprintf(buf, len, "%04u-%02u-%02u %02u:%02u:%02u",
             t.year, t.month, t.day, t.hour, t.minute, t.second);
  }

  static uint32_t toEpoch(const PocDateTime& t) {
    int y = t.year, m = t.month;
    y -= m <= 2;
    int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + t.day - 1;
    unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int32_t days = era * 146097 + (int32_t)doe - 719468;
    return (uint32_t)days * 86400UL + t.hour * 3600UL + t.minute * 60UL + t.second;
  }

  static PocDateTime fromEpoch(uint32_t e) {
    PocDateTime t;
    uint32_t days = e / 86400UL, rem = e % 86400UL;
    t.hour = rem / 3600; t.minute = (rem % 3600) / 60; t.second = rem % 60;
    int32_t z = days + 719468;
    int32_t era = z / 146097;
    unsigned doe = (unsigned)(z - era * 146097);
    unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int y = (int)yoe + era * 400;
    unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    unsigned mp = (5 * doy + 2) / 153;
    t.day = doy - (153 * mp + 2) / 5 + 1;
    t.month = mp < 10 ? mp + 3 : mp - 9;
    t.year = y + (t.month <= 2);
    t.dow = dayOfWeek(t.year, t.month, t.day) + 1;
    return t;
  }

private:
  // MPU-6500 registers
  static constexpr uint8_t R_SMPLRT_DIV    = 0x19;
  static constexpr uint8_t R_CONFIG        = 0x1A;
  static constexpr uint8_t R_GYRO_CONFIG   = 0x1B;
  static constexpr uint8_t R_ACCEL_CONFIG  = 0x1C;
  static constexpr uint8_t R_ACCEL_CONFIG2 = 0x1D;
  static constexpr uint8_t R_ACCEL_XOUT_H  = 0x3B;
  static constexpr uint8_t R_PWR_MGMT_1    = 0x6B;
  static constexpr uint8_t R_PWR_MGMT_2    = 0x6C;
  static constexpr uint8_t R_WHO_AM_I      = 0x75;

  TwoWire&        _wire;
  SPIClass        _spi;
  PocShieldConfig _cfg;
  bool  _imuPowered = false, _imuOk = false, _rtcOk = false, _sdOk = false;
  float _accelLsb = 8192.0f, _gyroLsb = 16.4f;
  float _gBias[3] = {0, 0, 0};
  int8_t _sign[3] = {1, 1, 1};

  bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
    _wire.beginTransmission(addr);
    _wire.write(reg);
    _wire.write(val);
    return _wire.endTransmission() == 0;
  }

  bool readRegs(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
    _wire.beginTransmission(addr);
    _wire.write(reg);
    if (_wire.endTransmission(false) != 0) return false;
    if (_wire.requestFrom(addr, len) != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = _wire.read();
    return true;
  }

  // reg = (reg & ~mask) | (val & mask)
  bool updateReg(uint8_t addr, uint8_t reg, uint8_t mask, uint8_t val) {
    uint8_t v;
    if (!readRegs(addr, reg, &v, 1)) return false;
    v = (v & ~mask) | (val & mask);
    return writeReg(addr, reg, v);
  }

  static uint8_t bcd2dec(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
  static uint8_t dec2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }
  static uint8_t dayOfWeek(int y, int m, int d) {      // 0 = Minggu
    static const int tt[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3) y -= 1;
    return (y + y / 4 - y / 100 + y / 400 + tt[m - 1] + d) % 7;
  }
};
