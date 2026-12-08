// Quick start PocImuShield (PlatformIO).
// Contoh lengkap: examples/BasicLogger, examples/Sensors dan examples/SelfTest
// (isi file .ino bisa langsung disalin ke main.cpp ini).
#include <Arduino.h>
#include <PocImuShield.h>

PocImuShield shield;

void setup() {
  Serial.begin(115200);
  delay(1500);

  shield.begin();   // shield (IMU, RTC, SD) + Vext + bus sensor Wire1 (MLX90614, MAX30102)
  Serial.printf("IMU %s | RTC %s | SD %s | MLX %s | MAX %s\n",
                shield.imuOk() ? "OK" : "GAGAL",
                shield.rtcOk() ? "OK" : "GAGAL",
                shield.sdOk()  ? "OK" : "GAGAL",
                shield.mlxOk() ? "OK" : "-",
                shield.maxOk() ? "OK" : "-");

  if (shield.rtcOk() && shield.rtcLostPower()) shield.rtcSetFromCompileTime();
  if (shield.imuOk()) shield.imuCalibrateGyro();   // board diam ~1 detik
}

void loop() {
  shield.ppgUpdate();                              // baca FIFO MAX30102 sesering mungkin

  static uint32_t last = 0;
  if (millis() - last < 200) return;
  last = millis();

  PocImuData d;
  PocDateTime t;
  char ts[24] = "-";

  if (shield.rtcOk() && shield.rtcRead(t)) PocImuShield::formatIso(t, ts, sizeof(ts));
  if (shield.imuOk() && shield.imuRead(d)) {
    Serial.printf("%s | a %+.2f %+.2f %+.2f g | g %+7.1f %+7.1f %+7.1f dps",
                  ts, d.ax, d.ay, d.az, d.gx, d.gy, d.gz);
  }
  if (shield.mlxOk()) Serial.printf(" | obj %.2f C", shield.mlxObject());
  if (shield.maxOk() && shield.ppgBpmValid()) Serial.printf(" | BPM %.0f", shield.ppgBpm());
  Serial.println();
}
