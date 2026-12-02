/*
  BasicLogger - contoh pemakaian library PocImuShield
  Board: Heltec Wireless Tracker / ESP32S3 Dev Module, USB CDC On Boot: Enabled
  - Init shield (urutan power-up otomatis)
  - Set RTC dari waktu compile kalau RTC kehilangan waktu
  - Kalibrasi bias gyro (board diam ~1 detik saat boot)
  - RTC 1 Hz di GPIO16 sebagai detak: tiap detik print status + flush file
  - IMU dibaca 50 Hz, dicatat ke /imu_log.csv di microSD
*/
#include <Arduino.h>
#include <PocImuShield.h>

PocImuShield shield;
File logFile;

volatile bool tick1Hz = false;
void IRAM_ATTR onRtcTick() { tick1Hz = true; }

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("\n=== POC_IMU Shield - contoh ===");

  PocShieldConfig cfg;                         // default: RTC terpasang, AD0 di-drive GPIO46
  cfg.accelRange = PocAccelRange::G4;
  cfg.gyroRange  = PocGyroRange::DPS2000;
  shield.begin(cfg);

  Serial.printf("IMU %s | RTC %s | SD %s\n",
                shield.imuOk() ? "OK" : "GAGAL",
                shield.rtcOk() ? "OK" : "GAGAL",
                shield.sdOk()  ? "OK" : "GAGAL");

  // Saat test, Z terbaca -1 g ketika board diletakkan datar.
  // Kalau mau Z = +1 g saat board menghadap atas, aktifkan baris ini
  // (rotasi 180 derajat di sumbu X: Y dan Z dibalik, sistem koordinat tetap right-handed):
  // shield.imuSetAxisSign(1, -1, -1);

  if (shield.rtcOk()) {
    if (shield.rtcLostPower()) {
      Serial.println("RTC kehilangan waktu -> set dari waktu compile");
      shield.rtcSetFromCompileTime();
    }
    shield.rtcEnableSqw(PocSqw::HZ1);
    shield.rtcAttachInterrupt(onRtcTick);
  }

  if (shield.imuOk()) {
    Serial.println("Kalibrasi gyro, jangan gerakkan board...");
    shield.imuCalibrateGyro(200);
    float bx, by, bz;
    shield.imuGetGyroBias(bx, by, bz);
    Serial.printf("Bias gyro: %.2f %.2f %.2f dps\n", bx, by, bz);
  }

  if (shield.sdOk()) {
    bool isNew = !shield.sd().exists("/imu_log.csv");
    logFile = shield.sd().open("/imu_log.csv", FILE_APPEND);
    if (logFile && isNew) logFile.println("rtc_time,millis,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c");
  }
}

void loop() {
  static uint32_t lastImu = 0;
  static PocDateTime now = {};

  if (tick1Hz) {                               // tiap detik dari RTC
    tick1Hz = false;
    shield.rtcRead(now);
    char ts[24];
    PocImuShield::formatIso(now, ts, sizeof(ts));
    Serial.printf("%s  RTC %.2f C\n", ts, shield.rtcTemperature());
    if (logFile) logFile.flush();
  }

  if (shield.imuOk() && millis() - lastImu >= 20) {   // 50 Hz
    lastImu = millis();
    PocImuData d;
    if (shield.imuRead(d) && logFile) {
      char ts[24];
      PocImuShield::formatIso(now, ts, sizeof(ts));
      logFile.printf("%s,%lu,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f\n",
                     ts, (unsigned long)millis(), d.ax, d.ay, d.az, d.gx, d.gy, d.gz, d.tempC);
    }
  }
}
