/*
  POC_IMU Shield SelfTest  -  Heltec Wireless Tracker ESP32-S3 (Arduino IDE / PlatformIO)
  Berdiri sendiri (tidak memakai library PocImuShield) supaya tetap bisa mendiagnosa shield bermasalah.
  Test: 1.8V switch, I2C bus, DS3231 RTC (+ INT/SQW), MPU-6500 IMU, microSD (SPI), DS18B20,
        MLX90614 (suhu IR, I2C 0x5A), MAX30102 (PPG, I2C 0x57)
  MLX90614 & MAX30102: driver register langsung di file ini (tanpa library)
  Library shield: tidak pakai (semua kode shield ada di file ini)
  Library DS18B20: OneWire + DallasTemperature
      Arduino IDE : Library Manager -> install "OneWire" (Paul Stoffregen) dan "DallasTemperature" (Miles Burton)
      PlatformIO  : lib_deps = paulstoffregen/OneWire, milesburton/DallasTemperature

  Pin map (Schematic POC_IMU V1.0):
    I2C_SDA  = GPIO6     I2C_SCL  = GPIO7
    SW_PIN   = GPIO5     (HIGH = SW_1V8 ON -> VDD IMU + pull-up I2C R1/R2)
    ADD/AD0  = GPIO46    (HIGH -> MPU @0x69, karena DS3231 sudah @0x68)
    IMU_CS   = GPIO45    (HIGH -> MPU mode I2C)
    RTC_INT  = GPIO16    (DS3231 INT/SQW, open-drain)
    SD_CS    = GPIO4
    SPI_SCK  = GPIO9     SPI_MOSI = GPIO10    SPI_MISO = GPIO11  (shared dgn LoRa)
    LORA_CS  = GPIO8     (di-HIGH-kan supaya LoRa diam di bus SPI)
    DS18B20  : DQ = GPIO15, VDD = GPIO17 (di-drive HIGH), GND = TP5,
               pull-up 4.7k antara pin header 17 dan 15
    MLX90614 / MAX30102 : BUS TERPISAH (Wire1) SDA GPIO26, SCL GPIO37, VIN = Vext (pin "Ve", GPIO3), GND
                          INT tidak dipakai

  Serial 115200. Perintah:
    t = semua test ulang      r = test RTC       m = test IMU      d = test SD
    s = set RTC dari waktu compile                i = I2C scan
    p = toggle power IMU      l = live print on/off
    x = diagnosa hardware (rail 3V3, level bus I2C, short, bus recovery)
    c = power-cycle test 10x (cek bocor SDA-SCL & ACK tiap siklus)
    a = test AD0: toggle GPIO46, cek alamat MPU ikut pindah 0x68/0x69
    w = test DS18B20         k = test MLX90614         h = test MAX30102
    e = toggle Vext (GPIO3) HIGH/LOW + scan bus sensor
    b = cek level & scan bus sensor (Wire1 GPIO26/37)    i = scan kedua bus
    g = tes pin kandidat bus sensor sebagai GPIO (cabut kabel modul dulu)
*/

#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <SD.h>
#include <FS.h>
#include "driver/gpio.h"
#include <OneWire.h>
#include <DallasTemperature.h>

// ---------------- Pin map ----------------
#define PIN_I2C_SDA   6
#define PIN_I2C_SCL   7
#define PIN_SW_1V8    5
#define PIN_IMU_AD0   46
#define PIN_IMU_CS    45
#define PIN_RTC_INT   16
#define PIN_SD_CS     4
#define PIN_SPI_SCK   9
#define PIN_SPI_MOSI  10
#define PIN_SPI_MISO  11
#define PIN_LORA_CS   8

// Bus I2C KEDUA (Wire1) khusus modul sensor 3.3V (MLX90614, MAX30102).
// Terpisah total dari bus shield 1.8V (GPIO6/7: MPU-6500 + DS3231),
// jadi pull-up 3.3V modul tidak pernah menyentuh MPU (VDDIO 1.8V).
// Hasil tes 'g': GPIO35 & GPIO48 tertarik HIGH dari luar, GPIO36 terbebani ke GND
// (di-drive HIGH cuma 1.8V) -> JANGAN dipakai. GPIO26 & GPIO37 bebas.
#define PIN_S_SDA     26
#define PIN_S_SCL     37
#define S_I2C_FREQ    100000
#define SBUS          Wire1

#define I2C_FREQ      100000
#define SD_FREQ_SLOW  4000000
#define SD_FREQ_FAST  20000000

#define DS3231_ADDR   0x68
// Alamat MPU dideteksi otomatis (0x69 kalau AD0 HIGH, 0x68 kalau AD0 LOW)
#define AD0_DRIVE     1      // 1 = GPIO46 men-drive AD0 HIGH. 0 = GPIO46 dilepas (INPUT), pakai bodge AD0 -> 3V3
#define RTC_INSTALLED 1      // 1 = DS3231 terpasang, 0 = belum dipasang (test RTC dilewati)

// ---------------- DS18B20 ----------------
#define DS_INSTALLED  1      // 0 = test DS18B20 dilewati
#define PIN_DS18B20   15     // DQ
#define PIN_DS_VDD    17     // VDD sensor dari GPIO (HIGH). -1 kalau VDD ke 3V3
#define DS_RESOLUTION 12     // 9..12 bit
#define DS_MAX        8

// ---------------- MLX90614 & MAX30102 ----------------
#define MLX_INSTALLED 0
#define MLX_ADDR      0x5A
#define MAX_INSTALLED 1
#define MAX_ADDR      0x57
#define PIN_MAX_INT   -1     // INT tidak dipakai (isi GPIO kalau nanti disambung)

// ---------------- Vext (power sensor MLX/MAX, juga TFT & GNSS) ----------------
#define PIN_VEXT      3
#define VEXT_ON       HIGH   // Wireless Tracker V1.1: HIGH = Vext nyala. Kalau sensor tidak ACK, coba LOW
#define VEXT_SENSORS  1      // 1 = MLX/MAX disuplai dari Vext (GPIO3)
#define MAX_FINGER_IR 50000  // IR di atas ini = ada jari

// ---------------- MPU-6500 registers ----------------
#define MPU_SMPLRT_DIV    0x19
#define MPU_CONFIG        0x1A
#define MPU_GYRO_CONFIG   0x1B
#define MPU_ACCEL_CONFIG  0x1C
#define MPU_ACCEL_CONFIG2 0x1D
#define MPU_ACCEL_XOUT_H  0x3B
#define MPU_PWR_MGMT_1    0x6B
#define MPU_PWR_MGMT_2    0x6C
#define MPU_WHO_AM_I      0x75

// ---------------- DS3231 registers ----------------
#define RTC_REG_TIME      0x00
#define RTC_REG_CONTROL   0x0E
#define RTC_REG_STATUS    0x0F
#define RTC_REG_TEMP      0x11

// =====================================================================
//  Log ke USB-CDC dan UART0 sekaligus
// =====================================================================
class DualLog : public Print {
public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t* buf, size_t n) override {
    Serial.write(buf, n);
#if ARDUINO_USB_CDC_ON_BOOT
    Serial0.write(buf, n);
#endif
    return n;
  }
  int available() {
#if ARDUINO_USB_CDC_ON_BOOT
    return Serial.available() + Serial0.available();
#else
    return Serial.available();
#endif
  }
  int read() {
    if (Serial.available()) return Serial.read();
#if ARDUINO_USB_CDC_ON_BOOT
    if (Serial0.available()) return Serial0.read();
#endif
    return -1;
  }
};
DualLog Log;

// =====================================================================
//  State & hasil test
// =====================================================================
uint8_t mpuAddr = 0x69;
#define MPU_ADDR mpuAddr

bool imuPowered = false;
bool imuOK = false;
bool rtcOK = false;
bool sdOK = false;
bool dsOK = false;
bool mlxOK = false;
int  vextLevel = VEXT_ON;
bool maxOK = false;
bool livePrint = true;

enum {
  T_SW_OFF, T_SW_ON,
  T_RTC_ACK, T_RTC_TICK, T_RTC_OSF, T_RTC_SQW,
  T_IMU_ACK, T_IMU_WHO, T_IMU_ACC, T_IMU_GYR, T_IMU_TEMP,
  T_SD_MOUNT, T_SD_WRITE, T_SD_READ, T_SD_SPEED, T_SD_FAST,
  T_DS_FOUND, T_DS_POWER, T_DS_TEMP,
  T_MLX_ACK, T_MLX_TEMP,
  T_MAX_ID, T_MAX_DATA, T_MAX_TEMP,
  T_COUNT
};
struct DT { uint16_t y; uint8_t mo, d, h, mi, s, dow; };   // didefinisikan di atas supaya prototype otomatis Arduino IDE valid
struct TestResult { const char* name; int state; };  // -1 none, 0 FAIL, 1 PASS, 2 WARN
TestResult results[T_COUNT] = {
  {"1V8 switch OFF -> MPU hilang", -1},
  {"1V8 switch ON  -> MPU muncul", -1},
  {"RTC ACK @0x68",                -1},
  {"RTC detik berjalan",           -1},
  {"RTC OSF (osc stop flag)",      -1},
  {"RTC_INT 1Hz SQW (GPIO16)",     -1},
  {"IMU ACK (0x69 = AD0 HIGH)",    -1},
  {"IMU WHO_AM_I",                 -1},
  {"IMU accel |a| ~ 1g",           -1},
  {"IMU gyro diam (bias/noise)",   -1},
  {"IMU suhu masuk akal",          -1},
  {"SD mount @4 MHz",              -1},
  {"SD tulis file",                -1},
  {"SD baca & verifikasi data",    -1},
  {"SD speed test 512 KB",         -1},
  {"SD mount @20 MHz",             -1},
  {"DS18B20 terdeteksi (GPIO15)",  -1},
  {"DS18B20 VDD (bukan parasite)", -1},
  {"DS18B20 suhu valid + CRC",     -1},
  {"MLX90614 ACK @0x5A",           -1},
  {"MLX90614 suhu ambien & objek", -1},
  {"MAX30102 ACK + PART ID 0x15",  -1},
  {"MAX30102 data FIFO (IR/RED)",  -1},
  {"MAX30102 suhu die",            -1},
};

void setResult(int idx, int state) { results[idx].state = state; }
const char* tag(bool ok) { return ok ? "PASS" : "FAIL"; }

volatile uint32_t sqwCount = 0;
void IRAM_ATTR onSqw() { sqwCount++; }

SPIClass sdSPI(FSPI);

// =====================================================================
//  I2C helpers
// =====================================================================
bool i2cWriteBus(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t val) {
  w.beginTransmission(addr);
  w.write(reg);
  w.write(val);
  return w.endTransmission() == 0;
}

bool i2cReadBus(TwoWire& w, uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t len) {
  w.beginTransmission(addr);
  w.write(reg);
  if (w.endTransmission(false) != 0) return false;
  if (w.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) buf[i] = w.read();
  return true;
}

bool i2cPresentBus(TwoWire& w, uint8_t addr) {
  w.beginTransmission(addr);
  return w.endTransmission() == 0;
}

// Bus shield (Wire)
bool i2cWrite(uint8_t a, uint8_t r, uint8_t v)              { return i2cWriteBus(Wire, a, r, v); }
bool i2cRead(uint8_t a, uint8_t r, uint8_t* b, uint8_t n)   { return i2cReadBus(Wire, a, r, b, n); }
bool i2cPresent(uint8_t a)                                  { return i2cPresentBus(Wire, a); }
// Bus sensor (Wire1)
bool sWrite(uint8_t a, uint8_t r, uint8_t v)                { return i2cWriteBus(SBUS, a, r, v); }
bool sRead(uint8_t a, uint8_t r, uint8_t* b, uint8_t n)     { return i2cReadBus(SBUS, a, r, b, n); }
bool sPresent(uint8_t a)                                    { return i2cPresentBus(SBUS, a); }

int i2cScan(bool verbose) {
  int n = 0;
  if (verbose) Log.println("  I2C scan:");
  for (uint8_t a = 1; a < 127; a++) {
    if (i2cPresent(a)) {
      n++;
      if (verbose) {
        const char* t = "";
        if (a == 0x68) t = RTC_INSTALLED ? "(DS3231 / MPU AD0=0 !)" : "(MPU, AD0=LOW)";
        else if (a == 0x69) t = "(MPU-6500, AD0=1)";
        Log.printf("    - 0x%02X %s\n", a, t);
      }
    }
  }
  if (verbose) Log.printf("  Total device: %d\n", n);
  return n;
}

int sScan(bool verbose) {
  int n = 0;
  if (verbose) Log.printf("  I2C scan bus SENSOR (Wire1, SDA=GPIO%d SCL=GPIO%d):\n", PIN_S_SDA, PIN_S_SCL);
  for (uint8_t a = 1; a < 127; a++) {
    if (sPresent(a)) {
      n++;
      if (verbose) {
        const char* t = "";
        if (a == 0x5A) t = "(MLX90614)";
        else if (a == 0x57) t = "(MAX30102)";
        Log.printf("    - 0x%02X %s\n", a, t);
      }
    }
  }
  if (verbose) Log.printf("  Total device: %d\n", n);
  return n;
}

// Tes pin kandidat bus sensor sebagai GPIO biasa (Wire1 dimatikan dulu).
// Pin bebas: pull-up -> 1, pull-down -> 0. Kalau tidak ikut, ada yang menarik pin itu dari luar.
void gpioPinTest() {
  Log.println("\n=== TES PIN GPIO (Wire1 dimatikan, cabut kabel modul dulu) ===");
  SBUS.end();
  delay(10);
  const int pins[] = {35, 36, 37, 26, 48};
  for (int p : pins) gpio_reset_pin((gpio_num_t)p);   // lepas total dari matrix I2C
  delay(10);
  for (int p : pins) {
    pinMode(p, INPUT_PULLUP);   delay(20); int up = digitalRead(p);
    pinMode(p, INPUT_PULLDOWN); delay(20); int dn = digitalRead(p);
    pinMode(p, INPUT);
    const char* st;
    if (up == 1 && dn == 0)      st = "BEBAS (OK dipakai)";
    else if (up == 0 && dn == 0) st = "DITARIK LOW dari luar (short ke GND / jalur lain?)";
    else if (up == 1 && dn == 1) st = "DITARIK HIGH dari luar (tersambung ke rail / jalur lain?)";
    else                         st = "aneh (cek solderan)";
    Log.printf("  GPIO%-2d  pull-up=%d  pull-down=%d  -> %s%s\n", p, up, dn, st,
               (p == PIN_S_SDA) ? "   [SDA sekarang]" : (p == PIN_S_SCL) ? "   [SCL sekarang]" : "");
  }
  Log.println("  Tes output (UKUR multimeter di pin header SDA & SCL):");
  pinMode(PIN_S_SDA, OUTPUT); pinMode(PIN_S_SCL, OUTPUT);
  digitalWrite(PIN_S_SDA, HIGH); digitalWrite(PIN_S_SCL, HIGH);
  delay(5);
  Log.printf("    -> HIGH 8 detik (harus ~3.3V). Readback SDA=%d SCL=%d\n",
             digitalRead(PIN_S_SDA), digitalRead(PIN_S_SCL));
  delay(8000);
  digitalWrite(PIN_S_SDA, LOW);  digitalWrite(PIN_S_SCL, LOW);
  Log.println("    -> LOW 4 detik (harus ~0V)");    delay(4000);
  pinMode(PIN_S_SDA, INPUT); pinMode(PIN_S_SCL, INPUT);
  Log.println("  Selesai. Ketik 'b' untuk mengaktifkan bus sensor lagi.");
}

// Bus recovery Wire1: kalau slave menahan SDA LOW, kirim s.d. 18 pulsa SCL + STOP
int sBusRecover() {
  pinMode(PIN_S_SDA, INPUT_PULLUP);
  pinMode(PIN_S_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_S_SCL, HIGH); delayMicroseconds(20);
  int clk = 0;
  while (clk < 18 && digitalRead(PIN_S_SDA) == LOW) {
    digitalWrite(PIN_S_SCL, LOW);  delayMicroseconds(20);
    digitalWrite(PIN_S_SCL, HIGH); delayMicroseconds(20);
    clk++;
  }
  bool freed = digitalRead(PIN_S_SDA) == HIGH;
  pinMode(PIN_S_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_S_SDA, LOW);  delayMicroseconds(20);
  digitalWrite(PIN_S_SCL, HIGH); delayMicroseconds(20);
  digitalWrite(PIN_S_SDA, HIGH); delayMicroseconds(20);
  pinMode(PIN_S_SDA, INPUT); pinMode(PIN_S_SCL, INPUT);
  return freed ? clk : -1;
}

// Cek level idle SDA/SCL bus sensor (pull-up modul -> harus HIGH saat Vext ON)
void sensorBusBegin() {
  SBUS.end();
  gpio_reset_pin((gpio_num_t)PIN_S_SDA);
  gpio_reset_pin((gpio_num_t)PIN_S_SCL);
  pinMode(PIN_S_SDA, INPUT);
  pinMode(PIN_S_SCL, INPUT);
  delay(5);
  int sda = digitalRead(PIN_S_SDA), scl = digitalRead(PIN_S_SCL);
  Log.printf("\n=== BUS SENSOR (Wire1) ===\n  Idle: SDA(GPIO%d)=%s  SCL(GPIO%d)=%s\n",
             PIN_S_SDA, sda ? "HIGH" : "LOW", PIN_S_SCL, scl ? "HIGH" : "LOW");
  if (!sda || !scl)
    Log.println("  [WARN] SDA/SCL LOW: modul belum dapat power (Vext OFF?), kabel tertukar, atau modul tanpa pull-up.\n"
                "         (Driver I2C tetap mengaktifkan pull-up internal ESP ~45k sebagai cadangan.)");
  if (!sda) {
    int r = sBusRecover();
    if (r >= 0) Log.printf("  Bus recovery: SDA lepas setelah %d pulsa clock (slave sempat macet)\n", r);
    else        Log.println("  Bus recovery GAGAL: SDA tetap LOW -> short / kabel / modul menahan SDA");
  }
  SBUS.begin(PIN_S_SDA, PIN_S_SCL, S_I2C_FREQ);
  SBUS.setTimeOut(50);
}

// =====================================================================
//  Power 1.8V
// =====================================================================
int sensorCount() {
  return (sPresent(0x57) ? 1 : 0) + (sPresent(0x5A) ? 1 : 0);
}

void vextSet(int level) {
  vextLevel = level;
  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, level);
  delay(150);
}

// Coba kedua polaritas GPIO3, pilih yang membuat MLX/MAX menjawab
void vextAutoDetect() {
#if VEXT_SENSORS
  Log.println("\n=== DETEKSI POLARITAS VEXT (GPIO3) ===");
  int best = VEXT_ON, bestN = -1, bestAll = -1;
  const int lv[2] = {HIGH, LOW};
  for (int i = 0; i < 2; i++) {
    vextSet(lv[i]);
    int n = sensorCount();
    int all = sScan(false);
    Log.printf("  GPIO3=%s -> MLX/MAX menjawab: %d, total device bus sensor: %d\n", lv[i] ? "HIGH" : "LOW ", n, all);
    if (n > bestN || (n == bestN && all > bestAll)) { best = lv[i]; bestN = n; bestAll = all; }
  }
  vextSet(best);
  Log.printf("  Dipakai: GPIO3=%s%s\n", best ? "HIGH" : "LOW",
             bestN > 0 ? "" : "  <-- TIDAK ADA sensor menjawab di kedua polaritas: ukur pin Ve (harus ~3.3V)");
  if (bestN > 0 && best != VEXT_ON)
    Log.printf("  Tip: set #define VEXT_ON %s supaya tidak perlu deteksi ulang\n", best ? "HIGH" : "LOW");
#endif
}

void imuPower(bool on) {
  digitalWrite(PIN_SW_1V8, on ? HIGH : LOW);
  imuPowered = on;
  delay(on ? 150 : 100);   // MPU start-up ~100 ms
}

// =====================================================================
//  DS3231
// =====================================================================
uint8_t bcd2dec(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
uint8_t dec2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }


bool rtcRead(DT& t) {
  uint8_t b[7];
  if (!i2cRead(DS3231_ADDR, RTC_REG_TIME, b, 7)) return false;
  t.s  = bcd2dec(b[0] & 0x7F);
  t.mi = bcd2dec(b[1] & 0x7F);
  if (b[2] & 0x40) {  // mode 12 jam
    uint8_t h = bcd2dec(b[2] & 0x1F);
    bool pm = b[2] & 0x20;
    t.h = (h % 12) + (pm ? 12 : 0);
  } else {
    t.h = bcd2dec(b[2] & 0x3F);
  }
  t.dow = b[3] & 0x07;
  t.d   = bcd2dec(b[4] & 0x3F);
  t.mo  = bcd2dec(b[5] & 0x1F);
  t.y   = 2000 + bcd2dec(b[6]) + ((b[5] & 0x80) ? 100 : 0);
  return true;
}

bool rtcTimeValid(const DT& t) {
  return t.s < 60 && t.mi < 60 && t.h < 24 && t.d >= 1 && t.d <= 31 &&
         t.mo >= 1 && t.mo <= 12 && t.dow >= 1 && t.dow <= 7;
}

uint8_t dayOfWeek(int y, int m, int d) {  // Sakamoto, 0 = Minggu
  static const int tt[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
  if (m < 3) y -= 1;
  return (y + y / 4 - y / 100 + y / 400 + tt[m - 1] + d) % 7;
}

bool rtcSetFromCompileTime() {
  const char* months = "JanFebMarAprMayJunJulAugSepOctNovDec";
  char mStr[4] = {0};
  int d, y, h, mi, s;
  sscanf(__DATE__, "%3s %d %d", mStr, &d, &y);
  sscanf(__TIME__, "%d:%d:%d", &h, &mi, &s);
  int mo = (strstr(months, mStr) - months) / 3 + 1;
  uint8_t dow = dayOfWeek(y, mo, d) + 1;  // DS3231: 1..7

  Wire.beginTransmission(DS3231_ADDR);
  Wire.write(RTC_REG_TIME);
  Wire.write(dec2bcd(s));
  Wire.write(dec2bcd(mi));
  Wire.write(dec2bcd(h));          // mode 24 jam
  Wire.write(dow);
  Wire.write(dec2bcd(d));
  Wire.write(dec2bcd(mo));         // century bit = 0
  Wire.write(dec2bcd(y - 2000));
  if (Wire.endTransmission() != 0) {
    Log.println("  Gagal set RTC");
    return false;
  }

  uint8_t st;  // clear OSF
  if (!i2cRead(DS3231_ADDR, RTC_REG_STATUS, &st, 1)) return false;
  st &= ~0x80;
  i2cWrite(DS3231_ADDR, RTC_REG_STATUS, st);
  Log.printf("  RTC di-set ke %04d-%02d-%02d %02d:%02d:%02d (waktu compile)\n",
             y, mo, d, h, mi, s);
  return true;
}

bool rtcTemp(float& tc) {
  uint8_t b[2];
  if (!i2cRead(DS3231_ADDR, RTC_REG_TEMP, b, 2)) return false;
  tc = (int8_t)b[0] + (b[1] >> 6) * 0.25f;
  return true;
}

void testRTC() {
  Log.println("\n=== TEST DS3231 RTC ===");
  rtcOK = false;
#if !RTC_INSTALLED
  Log.println("  Dilewati: RTC_INSTALLED = 0 (DS3231 belum dipasang)");
  return;
#endif

  if (!i2cPresent(DS3231_ADDR)) {
    setResult(T_RTC_ACK, 0);
    Log.println("  [FAIL] DS3231 tidak ACK di 0x68");
    return;
  }
  setResult(T_RTC_ACK, 1);
  Log.println("  [PASS] DS3231 ACK di 0x68");

  uint8_t ctrl = 0, stat = 0;
  i2cRead(DS3231_ADDR, RTC_REG_CONTROL, &ctrl, 1);
  i2cRead(DS3231_ADDR, RTC_REG_STATUS, &stat, 1);
  Log.printf("  CONTROL=0x%02X  STATUS=0x%02X\n", ctrl, stat);

  if (ctrl & 0x80) {
    Log.println("  EOSC=1 (osilator mati saat pakai VBAT) -> dinyalakan");
    ctrl &= ~0x80;
    i2cWrite(DS3231_ADDR, RTC_REG_CONTROL, ctrl);
  }

  if (stat & 0x80) {
    setResult(T_RTC_OSF, 2);
    Log.println("  [WARN] OSF=1 -> osilator pernah berhenti (pertama nyala /");
    Log.println("         baterai backup kosong/tidak ada). Waktu di-set dari compile time.");
    rtcSetFromCompileTime();
  } else {
    setResult(T_RTC_OSF, 1);
    Log.println("  [PASS] OSF=0 -> waktu terjaga sejak set terakhir");
  }

  DT t1, t2;
  if (!rtcRead(t1) || !rtcTimeValid(t1)) {
    setResult(T_RTC_TICK, 0);
    Log.println("  [FAIL] Data waktu tidak valid");
    return;
  }
  Log.printf("  Waktu: %04d-%02d-%02d %02d:%02d:%02d (dow %d)\n",
             t1.y, t1.mo, t1.d, t1.h, t1.mi, t1.s, t1.dow);
  delay(2100);
  rtcRead(t2);
  int diff = (int)t2.s - (int)t1.s;
  if (diff < 0) diff += 60;
  bool tickOK = diff >= 2 && diff <= 3;
  setResult(T_RTC_TICK, tickOK);
  Log.printf("  [%s] Detik berjalan (+%d s dalam 2.1 s)\n", tag(tickOK), diff);

  float tc;
  if (rtcTemp(tc)) Log.printf("  Suhu internal DS3231: %.2f C\n", tc);

  // ---- Test pin RTC_INT pakai SQW 1 Hz ----
  pinMode(PIN_RTC_INT, INPUT_PULLUP);   // open-drain, tidak ada pull-up di PCB
  sqwCount = 0;
  attachInterrupt(digitalPinToInterrupt(PIN_RTC_INT), onSqw, FALLING);
  i2cWrite(DS3231_ADDR, RTC_REG_CONTROL, 0x00);   // INTCN=0, RS=00 -> SQW 1 Hz
  delay(3500);
  detachInterrupt(digitalPinToInterrupt(PIN_RTC_INT));
  i2cWrite(DS3231_ADDR, RTC_REG_CONTROL, 0x1C);   // kembali default (INTCN=1)
  uint32_t cnt = sqwCount;
  bool sqwOK = cnt >= 3 && cnt <= 4;
  setResult(T_RTC_SQW, sqwOK);
  Log.printf("  [%s] RTC_INT: %lu pulsa dalam 3.5 s (harusnya 3-4)\n",
             tag(sqwOK), (unsigned long)cnt);

  rtcOK = tickOK;
}

// =====================================================================
//  MPU-6500
// =====================================================================
const char* whoName(uint8_t w) {
  switch (w) {
    case 0x70: return "MPU-6500 (asli)";
    case 0x71: return "MPU-9250";
    case 0x73: return "MPU-9255";
    case 0x68: return "MPU-6050/6000";
    case 0x98: return "ICM-20689 / clone";
    case 0x12: return "ICM-20602";
    case 0xAF: return "ICM-20608";
    default:   return "TIDAK DIKENAL";
  }
}

bool imuReadRaw(int16_t raw[7]) {
  uint8_t b[14];
  if (!i2cRead(MPU_ADDR, MPU_ACCEL_XOUT_H, b, 14)) return false;
  for (int i = 0; i < 7; i++) raw[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  return true;
}

// accel +-2g (16384 LSB/g), gyro +-250 dps (131 LSB/dps)
bool imuRead(float a[3], float g[3], float& tc) {
  int16_t r[7];
  if (!imuReadRaw(r)) return false;
  for (int i = 0; i < 3; i++) a[i] = r[i] / 16384.0f;
  tc = r[3] / 333.87f + 21.0f;
  for (int i = 0; i < 3; i++) g[i] = r[4 + i] / 131.0f;
  return true;
}

bool isMpuWho(uint8_t w) {
  return w == 0x70 || w == 0x71 || w == 0x73 || w == 0x68 ||
         w == 0x98 || w == 0x12 || w == 0xAF;
}

// Cari MPU di 0x69 lalu 0x68, konfirmasi lewat WHO_AM_I. Return 0 kalau tidak ada.
uint8_t detectMPU() {
  const uint8_t cand[2] = {0x69, 0x68};
  for (int i = 0; i < 2; i++) {
    uint8_t a = cand[i];
    if (!i2cPresent(a)) continue;
    uint8_t w = 0;
    bool whoOK = i2cRead(a, MPU_WHO_AM_I, &w, 1) && isMpuWho(w);
    // 0x69 pasti MPU; 0x68 diterima kalau WHO_AM_I cocok atau RTC tidak dipasang
    if (a == 0x69 || whoOK || !RTC_INSTALLED) return a;
  }
  return 0;
}

bool anyMpuPresent() {
  if (i2cPresent(0x69)) return true;
#if !RTC_INSTALLED
  if (i2cPresent(0x68)) return true;
#endif
  return false;
}

void testIMU() {
  Log.println("\n=== TEST MPU-6500 IMU ===");
  imuOK = false;
  if (!imuPowered) imuPower(true);

  uint8_t found = detectMPU();
  if (!found) {
    setResult(T_IMU_ACK, 0);
    Log.println("  [FAIL] MPU tidak ditemukan di 0x69 maupun 0x68");
#if RTC_INSTALLED
    if (i2cPresent(0x68))
      Log.println("         0x68 ACK tapi WHO_AM_I bukan MPU -> kemungkinan MPU & DS3231\n"
                  "         BENTROK di 0x68 karena AD0 MPU tidak HIGH. Jalankan 'a'.");
#endif
    return;
  }
  mpuAddr = found;
  if (found == 0x69) {
    setResult(T_IMU_ACK, 1);
    Log.println("  [PASS] MPU ACK di 0x69 (AD0 HIGH, sesuai desain)");
  } else {
    setResult(T_IMU_ACK, 2);
    Log.println("  [WARN] MPU ada di 0x68 -> AD0 TIDAK HIGH walau GPIO46 = HIGH.");
    Log.println("         Cek jalur ADD: header pin 46 -> pin 9 MPU (solder/putus).");
    Log.println("         Nanti bentrok dengan DS3231 (0x68) kalau RTC dipasang!");
  }

  uint8_t who = 0;
  i2cRead(MPU_ADDR, MPU_WHO_AM_I, &who, 1);
  Log.printf("  WHO_AM_I = 0x%02X -> %s\n", who, whoName(who));
  setResult(T_IMU_WHO, (who == 0x70) ? 1 : (who == 0x00 || who == 0xFF) ? 0 : 2);

  i2cWrite(MPU_ADDR, MPU_PWR_MGMT_1, 0x80);  delay(100);   // reset
  i2cWrite(MPU_ADDR, MPU_PWR_MGMT_1, 0x01);  delay(50);    // wake, PLL
  i2cWrite(MPU_ADDR, MPU_PWR_MGMT_2, 0x00);                // semua axis ON
  i2cWrite(MPU_ADDR, MPU_CONFIG, 0x03);                    // DLPF gyro 41 Hz
  i2cWrite(MPU_ADDR, MPU_SMPLRT_DIV, 0x04);                // 200 Hz
  i2cWrite(MPU_ADDR, MPU_GYRO_CONFIG, 0x00);               // +-250 dps
  i2cWrite(MPU_ADDR, MPU_ACCEL_CONFIG, 0x00);              // +-2 g
  i2cWrite(MPU_ADDR, MPU_ACCEL_CONFIG2, 0x03);             // DLPF accel 41 Hz
  delay(100);

  uint8_t pm1 = 0xFF;
  i2cRead(MPU_ADDR, MPU_PWR_MGMT_1, &pm1, 1);
  Log.printf("  PWR_MGMT_1 readback = 0x%02X (harus 0x01) -> %s\n",
             pm1, pm1 == 0x01 ? "write OK" : "write GAGAL");

  Log.println("  Taruh board DIAM, sampling 200 data...");
  const int N = 200;
  double sumA = 0, sumG[3] = {0}, sumG2[3] = {0}, sumT = 0;
  int16_t first[7];
  bool stuck = true;
  int ok = 0;
  for (int i = 0; i < N; i++) {
    int16_t r[7];
    if (!imuReadRaw(r)) { delay(5); continue; }
    if (ok == 0) memcpy(first, r, sizeof(first));
    else if (memcmp(first, r, sizeof(first)) != 0) stuck = false;
    float ax = r[0] / 16384.0f, ay = r[1] / 16384.0f, az = r[2] / 16384.0f;
    sumA += sqrtf(ax * ax + ay * ay + az * az);
    for (int k = 0; k < 3; k++) {
      float gv = r[4 + k] / 131.0f;
      sumG[k] += gv;
      sumG2[k] += gv * gv;
    }
    sumT += r[3] / 333.87f + 21.0f;
    ok++;
    delay(5);
  }
  if (ok < N * 0.9) {
    Log.printf("  [FAIL] Banyak read gagal (%d/%d OK)\n", ok, N);
    setResult(T_IMU_ACC, 0); setResult(T_IMU_GYR, 0); setResult(T_IMU_TEMP, 0);
    return;
  }
  if (stuck) Log.println("  [WARN] Data tidak berubah sama sekali -> sensor stuck?");

  float aMag = sumA / ok;
  float tAvg = sumT / ok;
  float gMean[3], gStd[3];
  for (int k = 0; k < 3; k++) {
    gMean[k] = sumG[k] / ok;
    gStd[k]  = sqrtf(fmaxf(0, sumG2[k] / ok - gMean[k] * gMean[k]));
  }

  bool accOK = !stuck && aMag > 0.85f && aMag < 1.15f;
  setResult(T_IMU_ACC, accOK);
  Log.printf("  [%s] |a| rata-rata = %.3f g\n", tag(accOK), aMag);

  bool gyrOK = !stuck;
  for (int k = 0; k < 3; k++)
    if (fabsf(gMean[k]) > 10.0f || gStd[k] > 1.5f) gyrOK = false;
  setResult(T_IMU_GYR, gyrOK);
  Log.printf("  [%s] Gyro bias X/Y/Z = %.2f / %.2f / %.2f dps, noise = %.3f / %.3f / %.3f dps\n",
             tag(gyrOK), gMean[0], gMean[1], gMean[2], gStd[0], gStd[1], gStd[2]);

  bool tOK = tAvg > 0 && tAvg < 70 && !stuck && fabsf(tAvg - 21.0f) > 0.01f;
  setResult(T_IMU_TEMP, tOK);
  Log.printf("  [%s] Suhu die IMU = %.2f C\n", tag(tOK), tAvg);

  imuOK = accOK;
  Log.println("  Tip: miringkan board, lihat live data -> axis yang menghadap bawah ~ +1g");
}

// =====================================================================
//  1.8V switch
// =====================================================================
void testSwitch() {
  Log.println("\n=== TEST 1.8V SWITCH (SW_PIN GPIO5) ===");
  Log.println("  Catatan: pull-up I2C (R1/R2) ke SW_1V8 -> saat OFF bus cuma pakai pull-up internal ESP.");

  imuPower(false);
  bool presentOff = anyMpuPresent();
  Log.printf("  SW OFF: device di 0x69 %s, 0x68 %s\n",
             i2cPresent(0x69) ? "ADA" : "tidak ada", i2cPresent(0x68) ? "ADA" : "tidak ada");
  setResult(T_SW_OFF, !presentOff);   // modul sensor di bus terpisah -> tidak ada back-feed

  imuPower(true);
  bool presentOn = anyMpuPresent();
  Log.printf("  SW ON : device di 0x69 %s, 0x68 %s\n",
             i2cPresent(0x69) ? "ADA" : "tidak ada", i2cPresent(0x68) ? "ADA" : "tidak ada");
  setResult(T_SW_ON, presentOn);

  i2cScan(true);
}

void measureBusVoltage() {
  Log.println("\n=== IDLE VOLTAGE BUS I2C (ADC, sebelum Wire aktif) ===");
  pinMode(PIN_I2C_SDA, INPUT);
  pinMode(PIN_I2C_SCL, INPUT);

  digitalWrite(PIN_SW_1V8, LOW);
  delay(100);
  uint32_t sdaOff = analogReadMilliVolts(PIN_I2C_SDA);
  uint32_t sclOff = analogReadMilliVolts(PIN_I2C_SCL);

  digitalWrite(PIN_SW_1V8, HIGH);
  delay(150);
  uint32_t sdaOn = analogReadMilliVolts(PIN_I2C_SDA);
  uint32_t sclOn = analogReadMilliVolts(PIN_I2C_SCL);
  imuPowered = true;

  Log.printf("  SW OFF: SDA=%lu mV  SCL=%lu mV\n", (unsigned long)sdaOff, (unsigned long)sclOff);
  Log.printf("  SW ON : SDA=%lu mV  SCL=%lu mV  (harusnya ~1800 mV)\n",
             (unsigned long)sdaOn, (unsigned long)sclOn);
  if (sdaOn < 1500 || sclOn < 1500)
    Log.println("  [WARN] Tegangan pull-up rendah -> cek Q4/Q2/LP5907 atau R1/R2");
}

// =====================================================================
//  DIAGNOSA HARDWARE (sebelum Wire/SPI aktif, atau via perintah 'x')
// =====================================================================
uint32_t mvAvg(int pin) {
  uint32_t s = 0;
  for (int i = 0; i < 8; i++) s += analogReadMilliVolts(pin);
  return s / 8;
}

// Coba lepaskan slave yang menahan SDA LOW (DS3231 sering "nyangkut"
// karena tetap hidup dari baterai saat ESP reset di tengah transaksi).
// Return: jumlah clock sampai SDA lepas, -1 kalau tetap LOW.
int i2cBusRecover() {
  pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_I2C_SCL, HIGH);
  delayMicroseconds(20);
  int clk = 0;
  while (clk < 18 && mvAvg(PIN_I2C_SDA) < 900) {
    digitalWrite(PIN_I2C_SCL, LOW);  delayMicroseconds(20);
    digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(20);
    clk++;
  }
  bool freed = mvAvg(PIN_I2C_SDA) >= 900;
  // STOP condition: SDA LOW -> HIGH saat SCL HIGH
  pinMode(PIN_I2C_SDA, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_I2C_SDA, LOW);  delayMicroseconds(20);
  digitalWrite(PIN_I2C_SCL, HIGH); delayMicroseconds(20);
  digitalWrite(PIN_I2C_SDA, HIGH); delayMicroseconds(20);
  pinMode(PIN_I2C_SDA, INPUT);
  pinMode(PIN_I2C_SCL, INPUT);
  return freed ? clk : -1;
}

void diagHardware() {
  Log.println("\n=== DIAGNOSA HARDWARE ===");
  Wire.end();
  SD.end();
  sdSPI.end();
  delay(10);

  // ---- 1. Rail VCC_3V3 shield: jalur SD (R18-R22 pull-up 10k ke VCC_3V3) ----
  const int   spiPins[]  = {PIN_SD_CS, PIN_SPI_SCK, PIN_SPI_MOSI, PIN_SPI_MISO};
  const char* spiNames[] = {"SD_CS(4)", "SCK(9)", "MOSI(10)", "MISO(11)"};
  int spiHigh = 0;
  Log.println("  [1] Level idle jalur SD (pull-up 10k ke VCC_3V3 shield), harusnya >2500 mV:");
  for (int i = 0; i < 4; i++) {
    pinMode(spiPins[i], INPUT);
    delay(5);
    uint32_t v = mvAvg(spiPins[i]);
    if (v > 2500) spiHigh++;
    Log.printf("      %-9s = %4lu mV %s\n", spiNames[i], (unsigned long)v, v > 2500 ? "OK" : "<-- RENDAH");
  }
  pinMode(PIN_SD_CS, OUTPUT);
  digitalWrite(PIN_SD_CS, HIGH);

  // ---- 2. Bus I2C: SW OFF vs ON, tanpa pull-up internal ----
  pinMode(PIN_I2C_SDA, INPUT);
  pinMode(PIN_I2C_SCL, INPUT);
  digitalWrite(PIN_SW_1V8, LOW);  delay(150);
  uint32_t sdaOff = mvAvg(PIN_I2C_SDA), sclOff = mvAvg(PIN_I2C_SCL);
  digitalWrite(PIN_SW_1V8, HIGH); delay(200);
  imuPowered = true;
  uint32_t sdaOn = mvAvg(PIN_I2C_SDA), sclOn = mvAvg(PIN_I2C_SCL);
  Log.println("  [2] Level idle I2C (pull-up R1/R2 ke SW_1V8), harusnya OFF ~0 / ON ~1800 mV:");
  Log.printf("      SW OFF: SDA=%4lu mV  SCL=%4lu mV\n", (unsigned long)sdaOff, (unsigned long)sclOff);
  Log.printf("      SW ON : SDA=%4lu mV  SCL=%4lu mV\n", (unsigned long)sdaOn, (unsigned long)sclOn);

  // ---- 3. Cek short SDA<->SCL: tarik SCL LOW, lihat SDA ikut turun? ----
  bool sdaShortScl = false;
  if (sdaOn > 900) {
    pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SCL, LOW); delay(2);
    uint32_t sdaWhenSclLow = mvAvg(PIN_I2C_SDA);
    digitalWrite(PIN_I2C_SCL, HIGH);
    pinMode(PIN_I2C_SCL, INPUT);
    sdaShortScl = sdaWhenSclLow < sdaOn * 0.8f;
    // estimasi resistansi bocor SDA-SCL: SDA = V1V8 * Rx / (Rx + 10k)
    float rx = (sdaOn > sdaWhenSclLow && sdaWhenSclLow > 0)
               ? 10000.0f * sdaWhenSclLow / (sdaOn - sdaWhenSclLow) : 0;
    Log.printf("  [3] SCL ditarik LOW -> SDA %lu -> %lu mV %s\n", (unsigned long)sdaOn,
               (unsigned long)sdaWhenSclLow,
               sdaShortScl ? "<-- SDA IKUT TURUN: ada jalur bocor SDA-SCL" : "(OK, tidak ada coupling)");
    if (sdaShortScl) Log.printf("      Estimasi resistansi SDA-SCL ~ %.1f kOhm (normal: open)\n", rx / 1000.0f);
  }

  // ---- 4. Bus recovery kalau SDA tertahan LOW ----
  int rec = 0;
  if (sdaOn < 300) {
    Log.println("  [4] SDA tertahan LOW -> coba bus recovery (clock SCL s/d 18x)...");
    rec = i2cBusRecover();
    uint32_t sdaAfter = mvAvg(PIN_I2C_SDA), sclAfter = mvAvg(PIN_I2C_SCL);
    if (rec >= 0) Log.printf("      SDA LEPAS setelah %d clock -> tadi ada slave nyangkut (biasanya DS3231)\n", rec);
    else          Log.println("      SDA TETAP LOW setelah 18 clock");
    Log.printf("      Sesudah recovery: SDA=%lu mV  SCL=%lu mV\n", (unsigned long)sdaAfter, (unsigned long)sclAfter);
    sdaOn = sdaAfter;
    sclOn = sclAfter;
  }

  // ---- 5. Kesimpulan otomatis ----
  Log.println("  --- Kesimpulan sementara ---");
  if (spiHigh == 0)
    Log.println("  * Semua jalur SD rendah -> VCC_3V3 kemungkinan TIDAK sampai ke shield\n"
                "    (shield tidak duduk benar / kebalik / pin 3V3 header tidak tersolder).\n"
                "    Tanpa VCC_3V3: SD mati, DS3231 jalan dari baterai (I2C-nya nonaktif), LP5907 tidak ada input.");
  else if (spiHigh < 4)
    Log.println("  * Sebagian jalur SD rendah -> cek solderan header / pull-up R18-R22 / pin yang short");
  else
    Log.println("  * VCC_3V3 shield OK (jalur SD ter-pull-up). Kalau SD masih gagal: cek kartu & socket TF1");

  if (sclOn < 1500)
    Log.println("  * SCL saat ON < 1.5 V -> SW_1V8 tidak penuh / ada beban. Ukur TP3 (VCC_1V8) & TP4 (SW_1V8)");
  if (sdaOn < 300)
    Log.println("  * SDA tetap ~0 V -> SDA short ke GND, atau IC (MPU/DS3231) menahan LOW.\n"
                "    Ukur resistansi SDA-GND dgn board MATI; cek bridge di pin MPU (QFN) & DS3231");
  if (sdaShortScl)
    Log.println("  * SDA-SCL kemungkinan short (pin 23-24 MPU bersebelahan di QFN)");
  if (sdaOn >= 900 && sclOn >= 900 && !sdaShortScl)
    Log.println("  * Level bus I2C sekarang normal -> lanjut test I2C");
  Log.println("  Multimeter: TP2=VCC_3V3, TP3=VCC_1V8, TP4=SW_1V8 (SW_PIN HIGH), TP5=GND");

  // re-init bus
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ);
  Wire.setTimeOut(50);
  sdSPI.begin(PIN_SPI_SCK, PIN_SPI_MISO, PIN_SPI_MOSI, PIN_SD_CS);
}

// =====================================================================
//  AD0 TEST (perintah 'a'): toggle GPIO46 LOW/HIGH, lihat alamat MPU ikut pindah?
// =====================================================================
void testAD0() {
  Log.println("\n=== TEST AD0 (GPIO46 -> pin 9 MPU) ===");
#if !AD0_DRIVE
  Log.printf("  AD0_DRIVE = 0 (bodge ke 3V3). MPU di 0x69: %s\n", i2cPresent(0x69) ? "ADA" : "TIDAK ADA");
  return;
#endif
  const int lv[4] = {LOW, HIGH, LOW, HIGH};
  int follow = 0;
  for (int i = 0; i < 4; i++) {
    digitalWrite(PIN_IMU_AD0, lv[i]);
    delay(20);
    bool at68 = i2cPresent(0x68), at69 = i2cPresent(0x69);
#if RTC_INSTALLED
    // DS3231 selalu di 0x68, jadi yang dinilai cuma 0x69
    bool ok = lv[i] ? at69 : !at69;
#else
    bool ok = lv[i] ? (at69 && !at68) : (at68 && !at69);
#endif
    follow += ok;
    Log.printf("  GPIO46=%s -> 0x68 %s, 0x69 %s %s\n", lv[i] ? "HIGH" : "LOW ",
               at68 ? "ADA" : " - ", at69 ? "ADA" : " - ", ok ? "(sesuai)" : "<-- TIDAK SESUAI");
  }
  digitalWrite(PIN_IMU_AD0, HIGH);
  if (follow == 4)
    Log.println("  [PASS] Alamat MPU ikut GPIO46 -> jalur ADD OK");
  else
    Log.println("  [FAIL] Alamat tidak ikut GPIO46 -> jalur ADD putus / pin 9 MPU tidak tersolder.\n"
                "         Ukur kontinuitas header pin 46 <-> pin 9 MPU (board mati).");
  uint8_t f = detectMPU();
  if (f) mpuAddr = f;
}

// =====================================================================
//  POWER-CYCLE TEST (perintah 'c'): apakah coupling SDA-SCL & ACK
//  berubah-ubah tiap kali SW_1V8 di-cycle? -> bukti masalah power-up IC
// =====================================================================
void powerCycleTest(int cycles) {
  Log.printf("\n=== POWER-CYCLE TEST (%d siklus, SW OFF 2 s -> ON) ===\n", cycles);
  Log.println("  cyc | OFF SDA/SCL mV | ON SDA/SCL mV | SDA saat SCL LOW | R bocor | RTC 68 | MPU    | WHO");
  int okRtc = 0, okMpu = 0;
  for (int c = 1; c <= cycles; c++) {
    Wire.end();
    pinMode(PIN_I2C_SDA, INPUT);
    pinMode(PIN_I2C_SCL, INPUT);

    digitalWrite(PIN_SW_1V8, LOW);
    delay(2000);
    uint32_t sdaOff = mvAvg(PIN_I2C_SDA), sclOff = mvAvg(PIN_I2C_SCL);

    digitalWrite(PIN_SW_1V8, HIGH);
    imuPowered = true;
    delay(200);
    uint32_t sdaOn = mvAvg(PIN_I2C_SDA), sclOn = mvAvg(PIN_I2C_SCL);

    pinMode(PIN_I2C_SCL, OUTPUT_OPEN_DRAIN);
    digitalWrite(PIN_I2C_SCL, LOW);
    delay(2);
    uint32_t sdaLow = mvAvg(PIN_I2C_SDA);
    digitalWrite(PIN_I2C_SCL, HIGH);
    pinMode(PIN_I2C_SCL, INPUT);
    float rx = (sdaOn > sdaLow && sdaLow > 0) ? 10.0f * sdaLow / (sdaOn - sdaLow) : 0;
    bool leak = sdaLow < sdaOn * 0.8f;

    if (sdaOn < 300) i2cBusRecover();
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_FREQ);
    Wire.setTimeOut(50);

    bool rtc = RTC_INSTALLED && i2cPresent(DS3231_ADDR);
    uint8_t mAddr = detectMPU();
    bool mpu = mAddr != 0;
    if (mpu) mpuAddr = mAddr;
    uint8_t who = 0;
    if (mpu) i2cRead(mAddr, MPU_WHO_AM_I, &who, 1);
    okRtc += rtc;
    okMpu += mpu;

    char wbuf[8] = "-";
    if (mpu) snprintf(wbuf, sizeof(wbuf), "0x%02X", who);
    char rbuf[12];
    if (leak) snprintf(rbuf, sizeof(rbuf), "%5.1fk", rx);
    else      snprintf(rbuf, sizeof(rbuf), " open ");
    Log.printf("  %3d | %5lu / %5lu  | %5lu / %5lu | %5lu mV         | %s | %s    | %s    | %s\n",
               c, (unsigned long)sdaOff, (unsigned long)sclOff,
               (unsigned long)sdaOn, (unsigned long)sclOn, (unsigned long)sdaLow, rbuf,
               rtc ? "ACK" : " - ", mpu ? "ACK" : " - ",
               wbuf);
  }
  Log.printf("  Hasil: RTC ACK %d/%d, MPU ACK %d/%d\n", okRtc, cycles, okMpu, cycles);
  Log.println("  Bacaan:");
  Log.println("   - R bocor selalu ~4k & ACK selalu 0      -> short fisik (ukur ohm saat mati)");
  Log.println("   - R bocor kadang open & saat itu ACK     -> IC (MPU) power-up tidak bersih (back-feed VDDIO)");
  Log.println("   - R bocor open tapi tetap tidak ACK      -> masalah level pull-up 1.8V (VIH tidak tercapai)");
}

// =====================================================================
//  microSD
// =====================================================================
const char* cardTypeName(uint8_t t) {
  switch (t) {
    case CARD_MMC:  return "MMC";
    case CARD_SD:   return "SDSC";
    case CARD_SDHC: return "SDHC/SDXC";
    default:        return "UNKNOWN";
  }
}

void listDir(fs::FS& fs, const char* dirname, uint8_t levels) {
  File root = fs.open(dirname);
  if (!root || !root.isDirectory()) return;
  File f = root.openNextFile();
  int count = 0;
  while (f && count < 30) {
    if (f.isDirectory()) {
      Log.printf("    [DIR]  %s\n", f.path());
      if (levels) listDir(fs, f.path(), levels - 1);
    } else {
      Log.printf("    %-30s %10lu B\n", f.path(), (unsigned long)f.size());
    }
    f = root.openNextFile();
    count++;
  }
}

bool sdMount(uint32_t freq) {
  SD.end();
  digitalWrite(PIN_SD_CS, HIGH);
  delay(10);
  return SD.begin(PIN_SD_CS, sdSPI, freq, "/sd", 5, false);
}

void testSD() {
  Log.println("\n=== TEST microSD (SPI, CS=GPIO4) ===");
  sdOK = false;
  for (int i = T_SD_MOUNT; i <= T_SD_FAST; i++) setResult(i, -1);

  if (!sdMount(SD_FREQ_SLOW)) {
    setResult(T_SD_MOUNT, 0);
    Log.println("  [FAIL] Mount gagal @4 MHz. Cek: kartu masuk? format FAT32? solderan TF1?");
    Log.println("         (kartu exFAT / >32GB yang belum di-format FAT32 tidak bisa)");
    return;
  }
  setResult(T_SD_MOUNT, 1);
  uint8_t ct = SD.cardType();
  Log.printf("  [PASS] Mount OK @4 MHz. Tipe: %s\n", cardTypeName(ct));
  Log.printf("  Kapasitas kartu: %llu MB | Total FS: %llu MB | Terpakai: %llu MB\n",
             SD.cardSize() / (1024ULL * 1024ULL),
             SD.totalBytes() / (1024ULL * 1024ULL),
             SD.usedBytes() / (1024ULL * 1024ULL));

  Log.println("  Isi root:");
  listDir(SD, "/", 0);

  // ---- Tulis file teks + baca balik ----
  const char* path = "/shield_test.txt";
  SD.remove(path);
  char line[96];
  bool wOK = true;
  File f = SD.open(path, FILE_WRITE);
  if (!f) {
    wOK = false;
  } else {
    for (int i = 0; i < 100; i++) {
      int n = snprintf(line, sizeof(line), "POC_IMU line %03d millis=%lu\n", i, (unsigned long)millis());
      if (f.write((const uint8_t*)line, n) != (size_t)n) { wOK = false; break; }
    }
    f.close();
  }
  setResult(T_SD_WRITE, wOK);
  Log.printf("  [%s] Tulis %s (100 baris)\n", tag(wOK), path);

  bool rOK = false;
  if (wOK) {
    f = SD.open(path, FILE_READ);
    if (f) {
      int lines = 0, bad = 0;
      while (f.available()) {
        String s = f.readStringUntil('\n');
        int idx = -1;
        if (sscanf(s.c_str(), "POC_IMU line %d", &idx) != 1 || idx != lines) bad++;
        lines++;
      }
      f.close();
      rOK = (lines == 100 && bad == 0);
      Log.printf("  [%s] Baca balik: %d baris, %d tidak cocok\n", tag(rOK), lines, bad);
    } else {
      Log.println("  [FAIL] Tidak bisa buka file untuk dibaca");
    }
  }
  setResult(T_SD_READ, rOK);

  // ---- Speed test + verifikasi pola biner 512 KB ----
  const char* binPath = "/shield_speed.bin";
  const size_t BUF = 4096;
  const int BLOCKS = 128;  // 512 KB
  uint8_t* buf = (uint8_t*)malloc(BUF);
  bool spOK = false;
  if (buf && wOK) {
    SD.remove(binPath);
    f = SD.open(binPath, FILE_WRITE);
    uint32_t t0 = millis();
    bool ok = (bool)f;
    for (int b = 0; ok && b < BLOCKS; b++) {
      for (size_t i = 0; i < BUF; i++) buf[i] = (uint8_t)((b * 31 + i) & 0xFF);
      if (f.write(buf, BUF) != BUF) ok = false;
    }
    if (f) f.close();
    uint32_t tw = millis() - t0;

    int mismatch = 0;
    uint32_t tr = 0;
    if (ok) {
      f = SD.open(binPath, FILE_READ);
      t0 = millis();
      for (int b = 0; f && b < BLOCKS; b++) {
        if (f.read(buf, BUF) != BUF) { ok = false; break; }
        for (size_t i = 0; i < BUF; i++)
          if (buf[i] != (uint8_t)((b * 31 + i) & 0xFF)) { mismatch++; break; }
      }
      tr = millis() - t0;
      if (f) f.close();
    }
    spOK = ok && mismatch == 0;
    float kb = BUF * BLOCKS / 1024.0f;
    Log.printf("  [%s] 512 KB: tulis %.1f KB/s, baca %.1f KB/s, blok error %d\n",
               tag(spOK), tw ? kb * 1000.0f / tw : 0, tr ? kb * 1000.0f / tr : 0, mismatch);
    SD.remove(binPath);
  }
  free(buf);
  setResult(T_SD_SPEED, spOK);

  // ---- Coba mount di 20 MHz (cek kualitas sinyal SPI) ----
  bool fastOK = false;
  if (sdMount(SD_FREQ_FAST)) {
    File ff = SD.open(path, FILE_READ);
    if (ff) {
      String s = ff.readStringUntil('\n');
      fastOK = s.startsWith("POC_IMU line 000");
      ff.close();
    }
  }
  setResult(T_SD_FAST, fastOK ? 1 : 2);
  Log.printf("  [%s] Mount & baca @20 MHz\n", fastOK ? "PASS" : "WARN");

  // ---- Log RTC + IMU ke SD (integrasi) ----
  File lg = SD.open("/shield_log.csv", FILE_APPEND);
  if (lg) {
    DT t;
    float a[3] = {0}, g[3] = {0}, tc = 0;
    bool hasT = RTC_INSTALLED && rtcRead(t);
    if (imuOK) imuRead(a, g, tc);
    lg.printf("%04d-%02d-%02d %02d:%02d:%02d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f\n",
              hasT ? t.y : 0, hasT ? t.mo : 0, hasT ? t.d : 0,
              hasT ? t.h : 0, hasT ? t.mi : 0, hasT ? t.s : 0,
              a[0], a[1], a[2], g[0], g[1], g[2]);
    lg.close();
    Log.println("  Satu baris RTC+IMU ditambahkan ke /shield_log.csv");
  }

  sdOK = wOK && rOK && spOK;
}

// =====================================================================
//  DS18B20 (OneWire + DallasTemperature)
// =====================================================================
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds(&oneWire);
DeviceAddress dsAddr[DS_MAX];
uint8_t  dsCount = 0;
float    dsLastC[DS_MAX];
bool     dsConverting = false;
uint32_t dsConvStart = 0;

void dsPower(bool on) {
#if PIN_DS_VDD >= 0
  pinMode(PIN_DS_VDD, OUTPUT);
  digitalWrite(PIN_DS_VDD, on ? HIGH : LOW);
  if (on) delay(20);
#endif
}

void dsAddrStr(const DeviceAddress a, char* out) {
  for (uint8_t i = 0; i < 8; i++) sprintf(out + i * 2, "%02X", a[i]);
  out[16] = '\0';
}

uint8_t dsScan(bool verbose) {
  ds.begin();
  dsCount = ds.getDeviceCount();
  if (dsCount > DS_MAX) dsCount = DS_MAX;
  for (uint8_t i = 0; i < dsCount; i++) {
    dsLastC[i] = NAN;
    if (!ds.getAddress(dsAddr[i], i)) continue;
    ds.setResolution(dsAddr[i], DS_RESOLUTION);
    if (verbose) {
      char s[17];
      dsAddrStr(dsAddr[i], s);
      bool crcOk = OneWire::crc8(dsAddr[i], 7) == dsAddr[i][7];
      Log.printf("  #%u ROM %s  family 0x%02X%s  CRC %s\n", i, s, dsAddr[i][0],
                 dsAddr[i][0] == 0x28 ? " (DS18B20)" : " (bukan DS18B20?)", crcOk ? "OK" : "SALAH");
    }
  }
  return dsCount;
}

void testDS18B20() {
  Log.println("\n=== TEST DS18B20 (DQ GPIO15, VDD GPIO17) ===");
  dsOK = false;
  setResult(T_DS_FOUND, -1); setResult(T_DS_POWER, -1); setResult(T_DS_TEMP, -1);
#if !DS_INSTALLED
  Log.println("  Dilewati: DS_INSTALLED = 0");
  return;
#endif
  dsPower(true);
  pinMode(PIN_DS18B20, INPUT);
  delay(5);
  int idle = digitalRead(PIN_DS18B20);
  Log.printf("  Level idle DQ: %s %s\n", idle ? "HIGH" : "LOW",
             idle ? "(pull-up OK)" : "<-- LOW: pull-up 4.7k hilang / DQ short GND / VDD-DQ tertukar");

  uint8_t n = dsScan(true);
  setResult(T_DS_FOUND, n > 0);
  Log.printf("  [%s] DS18B20 ditemukan: %u\n", n ? "PASS" : "FAIL", n);
  if (!n) {
    Log.println("         Cek: kabel DQ ke pin 15, pull-up 4.7k ke pin 17, VDD ke pin 17, GND ke TP5,");
    Log.println("         urutan kaki TO-92 (datar menghadap kamu): 1=GND 2=DQ 3=VDD");
    return;
  }

  bool parasite = ds.isParasitePowerMode();
  setResult(T_DS_POWER, parasite ? 2 : 1);
  Log.printf("  [%s] Mode power: %s\n", parasite ? "WARN" : "PASS",
             parasite ? "PARASITE -> VDD sensor tidak tersambung ke GPIO17/3V3" : "VDD eksternal");

  // Tunggu dengan waktu tetap: banyak DS18B20 clone salah menjawab polling "konversi selesai"
  ds.setCheckForConversion(false);
  ds.setWaitForConversion(false);
  uint16_t convMs = ds.millisToWaitForConversion(DS_RESOLUTION) + 50;

  float temps[DS_MAX];
  for (int attempt = 1; attempt <= 2; attempt++) {
    ds.requestTemperatures();
    delay(convMs);
    bool any85 = false;
    for (uint8_t i = 0; i < n; i++) {
      temps[i] = ds.getTempC(dsAddr[i]);
      if (temps[i] == 85.0f) any85 = true;
    }
    if (!any85) break;
    Log.printf("  Percobaan %d masih 85.00 C, ulangi konversi...\n", attempt);
  }

  // Tampilkan isi scratchpad untuk diagnosa
  for (uint8_t i = 0; i < n; i++) {
    uint8_t sp[9];
    if (ds.readScratchPad(dsAddr[i], sp)) {
      bool crcOk = OneWire::crc8(sp, 8) == sp[8];
      int res = 9 + ((sp[4] >> 5) & 0x03);
      Log.printf("  #%u scratchpad: %02X %02X %02X %02X %02X %02X %02X %02X %02X  (res %d-bit, CRC %s)\n",
                 i, sp[0], sp[1], sp[2], sp[3], sp[4], sp[5], sp[6], sp[7], sp[8], res, crcOk ? "OK" : "SALAH");
    } else {
      Log.printf("  #%u scratchpad: gagal dibaca\n", i);
    }
  }

  float rtcC = NAN;
  if (RTC_INSTALLED && rtcOK) rtcTemp(rtcC);
  int good = 0;
  for (uint8_t i = 0; i < n; i++) {
    float c = temps[i];                    // getTempC sudah cek CRC scratchpad
    dsLastC[i] = c;
    bool ok = c != DEVICE_DISCONNECTED_C && c != 85.0f && c > -20.0f && c < 70.0f;
    if (ok) good++;
    if (c == DEVICE_DISCONNECTED_C)
      Log.printf("  #%u: GAGAL baca (CRC salah / terputus)\n", i);
    else if (c == 85.0f)
      Log.printf("  #%u: 85.00 C = nilai reset -> konversi tidak jalan walau sudah ditunggu %u ms\n", i, convMs);
    else if (!isnan(rtcC))
      Log.printf("  #%u: %.2f C  (RTC %.2f C, selisih %+.2f C)\n", i, c, rtcC, c - rtcC);
    else
      Log.printf("  #%u: %.2f C\n", i, c);
  }
  setResult(T_DS_TEMP, good == n);
  Log.printf("  [%s] Suhu valid: %d/%u sensor\n", good == n ? "PASS" : "FAIL", good, n);
  dsOK = n > 0;                            // live tetap jalan selama sensor terdeteksi
}

// Live: konversi async, tidak memblok loop
void dsLiveUpdate() {
  if (!dsOK || dsCount == 0) return;
  uint32_t convMs = ds.millisToWaitForConversion(DS_RESOLUTION);
  if (!dsConverting) {
    ds.requestTemperatures();
    dsConvStart = millis();
    dsConverting = true;
  } else if (millis() - dsConvStart >= convMs) {
    for (uint8_t i = 0; i < dsCount; i++) dsLastC[i] = ds.getTempC(dsAddr[i]);
    dsConverting = false;
  }
}

// =====================================================================
//  MLX90614 (SMBus, register langsung)
// =====================================================================
// Baca RAM/EEPROM 16-bit. Return false kalau gagal atau flag error (bit15) aktif.
bool mlxReadWord(uint8_t cmd, uint16_t& val) {
  SBUS.beginTransmission(MLX_ADDR);
  SBUS.write(cmd);
  if (SBUS.endTransmission(false) != 0) return false;
  if (SBUS.requestFrom((uint8_t)MLX_ADDR, (uint8_t)3) != 3) return false;
  uint8_t lo = SBUS.read(), hi = SBUS.read();
  SBUS.read();                                   // PEC (diabaikan)
  val = ((uint16_t)hi << 8) | lo;
  return true;
}

bool mlxReadTemp(uint8_t cmd, float& c) {        // 0x06 = ambien, 0x07 = objek
  uint16_t raw;
  if (!mlxReadWord(cmd, raw)) return false;
  if (raw & 0x8000) return false;                // flag error
  c = raw * 0.02f - 273.15f;
  return true;
}

float mlxLastTa = NAN, mlxLastTo = NAN;

void testMLX90614() {
  Log.println("\n=== TEST MLX90614 (I2C 0x5A) ===");
  mlxOK = false;
  setResult(T_MLX_ACK, -1); setResult(T_MLX_TEMP, -1);
#if !MLX_INSTALLED
  Log.println("  Dilewati: MLX_INSTALLED = 0");
  return;
#endif
  bool ack = sPresent(MLX_ADDR);
  setResult(T_MLX_ACK, ack);
  Log.printf("  [%s] MLX90614 ACK di 0x5A\n", ack ? "PASS" : "FAIL");
  if (!ack) {
    Log.println("         Cek kabel SDA->GPIO26, SCL->GPIO37, VIN->Ve (3.3V saat Vext ON), GND modul");
    return;
  }

  uint16_t id[4];
  bool idOk = true;
  for (int i = 0; i < 4; i++) idOk &= mlxReadWord(0x3C + i, id[i]);
  if (idOk) Log.printf("  ID: %04X-%04X-%04X-%04X\n", id[0], id[1], id[2], id[3]);

  float ta, to;
  bool okTa = mlxReadTemp(0x06, ta), okTo = mlxReadTemp(0x07, to);
  float rtcC = NAN;
  if (RTC_INSTALLED && rtcOK) rtcTemp(rtcC);
  if (okTa) Log.printf("  Ambien : %.2f C\n", ta);
  if (okTa && !isnan(rtcC)) Log.printf("           (RTC %.2f C, selisih %+.2f C)\n", rtcC, ta - rtcC);
  if (okTo) Log.printf("  Objek  : %.2f C  (arahkan ke tangan -> naik ke ~30-35 C)\n", to);

  bool valid = okTa && okTo && ta > -10 && ta < 70 && to > -40 && to < 125;
  setResult(T_MLX_TEMP, valid);
  Log.printf("  [%s] Pembacaan suhu %s\n", valid ? "PASS" : "FAIL",
             valid ? "valid" : "gagal / flag error / di luar rentang");
  mlxLastTa = okTa ? ta : NAN;
  mlxLastTo = okTo ? to : NAN;
  mlxOK = valid;
}

// =====================================================================
//  MAX30102 (register langsung) + deteksi detak sederhana
// =====================================================================
#define MAX_REG_INT1      0x00
#define MAX_REG_INT2      0x01
#define MAX_REG_FIFO_WR   0x04
#define MAX_REG_FIFO_OVF  0x05
#define MAX_REG_FIFO_RD   0x06
#define MAX_REG_FIFO_DATA 0x07
#define MAX_REG_FIFO_CFG  0x08
#define MAX_REG_MODE      0x09
#define MAX_REG_SPO2      0x0A
#define MAX_REG_LED1      0x0C   // RED
#define MAX_REG_LED2      0x0D   // IR
#define MAX_REG_TINT      0x1F
#define MAX_REG_TFRAC     0x20
#define MAX_REG_TCFG      0x21
#define MAX_REG_REV       0xFE
#define MAX_REG_PART      0xFF
#define MAX_SAMPLE_MS     40      // 100 Hz / rata-rata 4 = 25 Hz

uint32_t maxLastIR = 0, maxLastRed = 0;
bool     maxFinger = false;
float    maxBpm = 0;
float    hrDC = 0, hrLP = 0, hrPrev = 0;
uint32_t hrSampleIdx = 0, hrLastBeatIdx = 0;
float    hrBuf[4];
uint8_t  hrN = 0, hrPos = 0;

bool maxInit() {
  if (!sWrite(MAX_ADDR, MAX_REG_MODE, 0x40)) return false;     // reset
  delay(10);
  uint8_t m = 0x40;
  for (int i = 0; i < 20 && (m & 0x40); i++) { sRead(MAX_ADDR, MAX_REG_MODE, &m, 1); delay(5); }
  sWrite(MAX_ADDR, MAX_REG_FIFO_CFG, 0x50);   // rata-rata 4 sampel, FIFO rollover ON
  sWrite(MAX_ADDR, MAX_REG_SPO2, 0x27);       // ADC 4096 nA, 100 sps (SR=001), pulse 411 us (18-bit)
  sWrite(MAX_ADDR, 0x03, 0x02);                // INT_EN2: DIE_TEMP_RDY
  sWrite(MAX_ADDR, MAX_REG_LED1, 0x24);       // RED ~7 mA
  sWrite(MAX_ADDR, MAX_REG_LED2, 0x24);       // IR  ~7 mA
  sWrite(MAX_ADDR, MAX_REG_FIFO_WR, 0);
  sWrite(MAX_ADDR, MAX_REG_FIFO_OVF, 0);
  sWrite(MAX_ADDR, MAX_REG_FIFO_RD, 0);
  sWrite(MAX_ADDR, MAX_REG_MODE, 0x03);       // mode SpO2 (RED + IR)
  uint8_t st[2];
  sRead(MAX_ADDR, MAX_REG_INT1, st, 2);       // clear status
  return true;
}

bool maxReadDieTemp(float& c) {
  uint8_t st;
  sRead(MAX_ADDR, MAX_REG_INT2, &st, 1);                    // clear flag lama
  if (!sWrite(MAX_ADDR, 0x03, 0x02)) return false;           // INT_EN2: DIE_TEMP_RDY
  if (!sWrite(MAX_ADDR, MAX_REG_TCFG, 0x01)) return false;   // TEMP_EN
  bool rdy = false;
  for (int i = 0; i < 30 && !rdy; i++) {                     // konversi ~29 ms
    delay(5);
    if (sRead(MAX_ADDR, MAX_REG_INT2, &st, 1) && (st & 0x02)) rdy = true;
  }
  if (!rdy) return false;
  uint8_t ti, tf;
  if (!sRead(MAX_ADDR, MAX_REG_TINT, &ti, 1) || !sRead(MAX_ADDR, MAX_REG_TFRAC, &tf, 1)) return false;
  c = (int8_t)ti + (tf & 0x0F) * 0.0625f;
  return true;
}

void hrReset() {
  hrDC = hrLP = hrPrev = 0; hrN = hrPos = 0; maxBpm = 0; hrLastBeatIdx = 0;
}

// Detak sederhana: buang DC, low-pass, deteksi zero-crossing naik, rata-rata 4 interval
void hrProcess(uint32_t ir) {
  hrSampleIdx++;
  maxFinger = ir > MAX_FINGER_IR;
  if (!maxFinger) { hrReset(); return; }
  if (hrDC == 0) hrDC = ir;
  hrDC += ((float)ir - hrDC) * 0.05f;
  float ac = hrDC - (float)ir;                   // darah naik -> IR turun -> ac positif
  hrLP = hrLP * 0.6f + ac * 0.4f;
  if (hrPrev <= 0 && hrLP > 0) {
    uint32_t dtMs = (hrSampleIdx - hrLastBeatIdx) * MAX_SAMPLE_MS;
    if (hrLastBeatIdx && dtMs >= 300 && dtMs <= 2000) {
      hrBuf[hrPos] = 60000.0f / dtMs;
      hrPos = (hrPos + 1) % 4;
      if (hrN < 4) hrN++;
      float sum = 0;
      for (uint8_t i = 0; i < hrN; i++) sum += hrBuf[i];
      maxBpm = sum / hrN;
    }
    if (!hrLastBeatIdx || dtMs >= 300) hrLastBeatIdx = hrSampleIdx;
  }
  hrPrev = hrLP;
}

// Ambil semua sampel di FIFO. Return jumlah sampel.
int maxReadFifo(bool process) {
  uint8_t wr, rd;
  if (!sRead(MAX_ADDR, MAX_REG_FIFO_WR, &wr, 1) || !sRead(MAX_ADDR, MAX_REG_FIFO_RD, &rd, 1)) return -1;
  int n = (wr - rd) & 0x1F;
  for (int i = 0; i < n; i++) {
    uint8_t b[6];
    if (!sRead(MAX_ADDR, MAX_REG_FIFO_DATA, b, 6)) return -1;
    uint32_t red = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) & 0x3FFFF;
    uint32_t ir  = (((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]) & 0x3FFFF;
    maxLastRed = red;
    maxLastIR = ir;
    if (process) hrProcess(ir);
  }
  return n;
}

void testMAX30102() {
  Log.println("\n=== TEST MAX30102 (I2C 0x57) ===");
  maxOK = false;
  setResult(T_MAX_ID, -1); setResult(T_MAX_DATA, -1); setResult(T_MAX_TEMP, -1);
#if !MAX_INSTALLED
  Log.println("  Dilewati: MAX_INSTALLED = 0");
  return;
#endif
  if (!imuPowered) imuPower(true);
  if (!sPresent(MAX_ADDR)) {
    setResult(T_MAX_ID, 0);
    Log.println("  [FAIL] MAX30102 tidak ACK di 0x57");
    Log.println("         Cek kabel SDA->GPIO26, SCL->GPIO37, VIN->Ve, GND modul");
    return;
  }
  uint8_t part = 0, rev = 0;
  sRead(MAX_ADDR, MAX_REG_PART, &part, 1);
  sRead(MAX_ADDR, MAX_REG_REV, &rev, 1);
  bool idOk = part == 0x15;
  setResult(T_MAX_ID, idOk ? 1 : 2);
  Log.printf("  [%s] PART ID 0x%02X (harus 0x15), REV 0x%02X\n", idOk ? "PASS" : "WARN", part, rev);

  if (!maxInit()) {
    setResult(T_MAX_DATA, 0);
    Log.println("  [FAIL] Gagal konfigurasi register");
    return;
  }

  float dt;
  bool tRead = maxReadDieTemp(dt);
  bool tOk = tRead && dt > 5 && dt < 85;      // 0.00 C persis = register kosong, bukan suhu asli
  setResult(T_MAX_TEMP, tOk);
  if (tOk) Log.printf("  [PASS] Suhu die: %.2f C\n", dt);
  else if (tRead) Log.printf("  [FAIL] Suhu die %.2f C tidak masuk akal (register kosong / modul clone?)\n", dt);
  else     Log.println("  [FAIL] Suhu die gagal dibaca (DIE_TEMP_RDY tidak pernah set)");

  // Kumpulkan sampel 1.2 s
  hrReset();
  int total = 0;
  uint32_t irMin = 0x3FFFF, irMax = 0, sumIR = 0, sumRed = 0, cnt = 0;
  uint32_t t0 = millis();
  while (millis() - t0 < 1200) {
    uint8_t wr, rd;
    sRead(MAX_ADDR, MAX_REG_FIFO_WR, &wr, 1);
    sRead(MAX_ADDR, MAX_REG_FIFO_RD, &rd, 1);
    int n = (wr - rd) & 0x1F;
    for (int i = 0; i < n; i++) {
      uint8_t b[6];
      if (!sRead(MAX_ADDR, MAX_REG_FIFO_DATA, b, 6)) break;
      uint32_t red = (((uint32_t)b[0] << 16) | ((uint32_t)b[1] << 8) | b[2]) & 0x3FFFF;
      uint32_t ir  = (((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5]) & 0x3FFFF;
      if (ir < irMin) irMin = ir;
      if (ir > irMax) irMax = ir;
      sumIR += ir; sumRed += red; cnt++;
      maxLastIR = ir; maxLastRed = red;
    }
    total += n;
    delay(20);
  }
  bool dataOk = total >= 15;
  bool saturated = cnt && irMax >= 0x3FFF0;
  setResult(T_MAX_DATA, dataOk && !saturated ? 1 : (dataOk ? 2 : 0));
  if (cnt) {
    Log.printf("  [%s] %d sampel dalam 1.2 s (harusnya ~30) | IR rata-rata %lu (min %lu max %lu) | RED %lu\n",
               dataOk ? (saturated ? "WARN" : "PASS") : "FAIL", total,
               (unsigned long)(sumIR / cnt), (unsigned long)irMin, (unsigned long)irMax, (unsigned long)(sumRed / cnt));
    if (saturated) Log.println("         IR jenuh (262143) -> cahaya sekitar terlalu kuat / LED terlalu terang");
    Log.printf("  Jari: %s. Tempelkan jari (diam, tekanan ringan) lalu lihat BPM di live print\n",
               (sumIR / cnt) > MAX_FINGER_IR ? "TERDETEKSI" : "tidak ada");
  } else {
    Log.println("  [FAIL] Tidak ada sampel di FIFO -> sensor tidak mengukur");
  }
  hrReset();
  maxOK = dataOk;
}

// =====================================================================
//  Ringkasan
// =====================================================================
void printSummary() {
  Log.println("\n================ RINGKASAN ================");
  int pass = 0, fail = 0, warn = 0;
  for (int i = 0; i < T_COUNT; i++) {
    int st = results[i].state;
    const char* s = st == 1 ? "PASS" : st == 0 ? "FAIL" : st == 2 ? "WARN" : " -- ";
    if (st == 1) pass++;
    else if (st == 0) fail++;
    else if (st == 2) warn++;
    Log.printf("  [%s] %s\n", s, results[i].name);
  }
  Log.printf("  PASS %d | WARN %d | FAIL %d\n", pass, warn, fail);
  Log.printf("  IMU : %s\n", imuOK ? "BERFUNGSI" : "BERMASALAH");
  Log.printf("  RTC : %s\n", !RTC_INSTALLED ? "TIDAK DIPASANG (dilewati)" : rtcOK ? "BERFUNGSI" : "BERMASALAH");
  Log.printf("  SD  : %s\n", sdOK ? "BERFUNGSI" : "BERMASALAH");
  Log.printf("  DS  : %s\n", !DS_INSTALLED ? "TIDAK DIPASANG (dilewati)" : results[T_DS_TEMP].state == 1 ? "BERFUNGSI" : "BERMASALAH");
  Log.printf("  MLX : %s\n", !MLX_INSTALLED ? "TIDAK DIPASANG (dilewati)" : mlxOK ? "BERFUNGSI" : "BERMASALAH");
  Log.printf("  MAX : %s\n", !MAX_INSTALLED ? "TIDAK DIPASANG (dilewati)" : maxOK ? "BERFUNGSI" : "BERMASALAH");
  Log.println("  Cek baterai RTC: cabut USB ~1 menit, colok lagi -> OSF harus 0 & jam tetap jalan");
  Log.println("===========================================");
  Log.println("Perintah: t=semua, r=RTC, m=IMU, d=SD, w=DS18B20, k=MLX, h=MAX30102, e=toggle Vext, b=cek bus sensor, g=tes pin GPIO35/36/37/26/48, x=diagnosa HW, c=power-cycle x10, a=test AD0, s=set RTC, i=scan, p=IMU power, l=live\n");
}

void runAllTests() {
  for (int i = 0; i < T_COUNT; i++) results[i].state = -1;
  testSwitch();
  testRTC();
  testIMU();
  testSD();
  testDS18B20();
  testMLX90614();
  testMAX30102();
  printSummary();
}

// =====================================================================
//  Setup / Loop
// =====================================================================
void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial0.begin(115200);
#if ARDUINO_USB_MODE
  Serial.setTxTimeoutMs(0);   // jangan blok kalau USB-CDC tidak terbuka
#endif
#endif
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 3000) delay(10);
  delay(300);
  Log.println("\n\n##### POC_IMU SHIELD FULL TEST - Heltec ESP32-S3 #####");

  // CS semua device SPI HIGH dulu
  pinMode(PIN_SD_CS, OUTPUT);   digitalWrite(PIN_SD_CS, HIGH);
  pinMode(PIN_LORA_CS, OUTPUT); digitalWrite(PIN_LORA_CS, HIGH);

#if MAX_INSTALLED && PIN_MAX_INT >= 0
  pinMode(PIN_MAX_INT, INPUT_PULLUP);   // INT MAX30102 open-drain (opsional)
#endif

  // VDD DS18B20 dari GPIO17
#if DS_INSTALLED
  dsPower(true);
#endif

  // AD0 & CS IMU di-set SEBELUM IMU diberi power
#if AD0_DRIVE
  pinMode(PIN_IMU_AD0, OUTPUT); digitalWrite(PIN_IMU_AD0, HIGH);  // -> 0x69
#else
  pinMode(PIN_IMU_AD0, INPUT);   // AD0 di-bodge ke 3V3, GPIO46 jangan ikut drive
#endif
  pinMode(PIN_IMU_CS, OUTPUT);  digitalWrite(PIN_IMU_CS, HIGH);   // -> mode I2C

  // SW_PIN langsung ke basis SS8050 tanpa resistor seri -> drive strength terkecil
  pinMode(PIN_SW_1V8, OUTPUT);
  gpio_set_drive_capability((gpio_num_t)PIN_SW_1V8, GPIO_DRIVE_CAP_0);
  digitalWrite(PIN_SW_1V8, LOW);

#if VEXT_SENSORS
  // Vext WAJIB nyala sebelum I2C dipakai: modul MLX/MAX yang tidak dapat power
  // akan menahan SDA/SCL lewat dioda proteksinya dan bisa membuat seluruh bus I2C macet.
  pinMode(PIN_VEXT, OUTPUT);
  digitalWrite(PIN_VEXT, VEXT_ON);
  delay(100);
  Log.printf("Vext (GPIO3) ON -> power MLX90614 & MAX30102 (bus sensor GPIO%d/%d)\n", PIN_S_SDA, PIN_S_SCL);
#endif

  diagHardware();   // ukur rail & bus, recovery I2C, lalu init Wire + SPI
  imuPower(true);
#if MLX_INSTALLED || MAX_INSTALLED
  sensorBusBegin();
  vextAutoDetect();
  sScan(true);
#endif

  runAllTests();
}

void loop() {
  if (Log.available()) {
    char c = (char)Log.read();
    switch (c) {
      case 't': runAllTests(); break;
      case 'r': testRTC(); printSummary(); break;
      case 'm': testIMU(); printSummary(); break;
      case 'd': testSD(); printSummary(); break;
      case 's': if (RTC_INSTALLED) rtcSetFromCompileTime(); else Log.println("RTC belum dipasang"); break;
      case 'i':
        Log.println("Bus SHIELD (Wire, GPIO6/7, 1.8V):"); i2cScan(true);
        Log.println("Bus SENSOR (Wire1, 3.3V):");          sScan(true);
        break;
      case 'b': sensorBusBegin(); sScan(true); break;
      case 'g': gpioPinTest(); break;
      case 'p':
        imuPower(!imuPowered);
        Log.printf("IMU power -> %s\n", imuPowered ? "ON" : "OFF");
        if (imuPowered) testIMU();
        else imuOK = false;
        break;
      case 'l': livePrint = !livePrint; break;
      case 'x': diagHardware(); break;
      case 'c': powerCycleTest(10); break;
      case 'a': testAD0(); break;
      case 'w': testDS18B20(); printSummary(); break;
      case 'k': testMLX90614(); printSummary(); break;
      case 'e':
        vextSet(vextLevel == HIGH ? LOW : HIGH);
        Log.printf("Vext GPIO3 -> %s (ukur pin Ve sekarang)\n", vextLevel ? "HIGH" : "LOW");
        sScan(true);
        break;
      case 'h': testMAX30102(); printSummary(); break;
    }
  }

  dsLiveUpdate();

  // MAX30102: ambil FIFO tiap 20 ms untuk deteksi detak
  static uint32_t lastMax = 0;
  if (maxOK && millis() - lastMax >= 20) {
    lastMax = millis();
    maxReadFifo(true);
  }
  // MLX90614: baca tiap 500 ms
  static uint32_t lastMlx = 0;
  if (mlxOK && millis() - lastMlx >= 500) {
    lastMlx = millis();
    float c;
    mlxLastTa = mlxReadTemp(0x06, c) ? c : NAN;
    mlxLastTo = mlxReadTemp(0x07, c) ? c : NAN;
  }

  static uint32_t last = 0;
  if (livePrint && (rtcOK || imuOK || dsOK || mlxOK || maxOK) && millis() - last >= 500) {
    last = millis();
    char line[360];
    int n = 0;

    DT t;
    if (RTC_INSTALLED && i2cPresent(DS3231_ADDR) && rtcRead(t)) {
      float rt = 0;
      rtcTemp(rt);
      n += snprintf(line + n, sizeof(line) - n, "RTC %04d-%02d-%02d %02d:%02d:%02d %.2fC",
                    t.y, t.mo, t.d, t.h, t.mi, t.s, rt);
    } else {
      n += snprintf(line + n, sizeof(line) - n, "RTC --");
    }

    float a[3], g[3], tc;
    if (imuPowered && imuOK && imuRead(a, g, tc)) {
      n += snprintf(line + n, sizeof(line) - n,
                    " | A %+.2f %+.2f %+.2f g | G %+7.2f %+7.2f %+7.2f dps | %.1fC",
                    a[0], a[1], a[2], g[0], g[1], g[2], tc);
    } else {
      n += snprintf(line + n, sizeof(line) - n, " | IMU --");
    }
    if (dsOK && dsCount) {
      for (uint8_t i = 0; i < dsCount && n < (int)sizeof(line) - 24; i++) {
        float c = dsLastC[i];
        if (isnan(c) || c == DEVICE_DISCONNECTED_C)
          n += snprintf(line + n, sizeof(line) - n, " | DS%u --", i);
        else
          n += snprintf(line + n, sizeof(line) - n, " | DS%u %.2fC", i, c);
      }
    } else {
      n += snprintf(line + n, sizeof(line) - n, " | DS --");
    }
    if (mlxOK)
      n += snprintf(line + n, sizeof(line) - n, " | MLX amb %.2f obj %.2fC", mlxLastTa, mlxLastTo);
    if (maxOK) {
      if (maxFinger && maxBpm > 0)
        n += snprintf(line + n, sizeof(line) - n, " | PPG IR %lu BPM %.0f", (unsigned long)maxLastIR, maxBpm);
      else
        n += snprintf(line + n, sizeof(line) - n, " | PPG IR %lu %s", (unsigned long)maxLastIR,
                      maxFinger ? "jari ok, hitung..." : "no finger");
    }
    Log.println(line);
  }
}
