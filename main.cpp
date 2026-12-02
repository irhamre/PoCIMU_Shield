// Quick start PocImuShield (PlatformIO).
// Contoh lengkap: examples/BasicLogger/BasicLogger.ino dan examples/SelfTest/SelfTest.ino
// (isi file .ino bisa langsung disalin ke main.cpp ini).
#include <Arduino.h>
#include <PocImuShield.h>

PocImuShield shield;

void setup() {
  Serial.begin(115200);
  delay(1500);

  shield.begin();
  Serial.printf("IMU %s | RTC %s | SD %s\n",
                shield.imuOk() ? "OK" : "GAGAL",
                shield.rtcOk() ? "OK" : "GAGAL",
                shield.sdOk()  ? "OK" : "GAGAL");

  if (shield.rtcOk() && shield.rtcLostPower()) shield.rtcSetFromCompileTime();
  if (shield.imuOk()) shield.imuCalibrateGyro();   // board diam ~1 detik
}

void loop() {
  PocImuData d;
  PocDateTime t;
  char ts[24] = "-";

  if (shield.rtcOk() && shield.rtcRead(t)) PocImuShield::formatIso(t, ts, sizeof(ts));
  if (shield.imuOk() && shield.imuRead(d)) {
    Serial.printf("%s | a %+.2f %+.2f %+.2f g | g %+7.1f %+7.1f %+7.1f dps\n",
                  ts, d.ax, d.ay, d.az, d.gx, d.gy, d.gz);
  }
  delay(200);
}
