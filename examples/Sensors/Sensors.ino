/*
  PocImuShield - contoh Sensors
  Semua sensor sekaligus: IMU + RTC (bus shield) dan MLX90614 + MAX30102 (bus sensor Wire1)
  ditambah DS18B20 (OneWire). Output Serial 2x per detik.

  Wiring modul (bus sensor terpisah dari bus shield 1.8V):
      MLX90614 & MAX30102 : VIN -> Ve (Vext), GND -> GND, SDA -> GPIO26, SCL -> GPIO37, INT MAX tidak dipakai
      DS18B20             : VDD -> GPIO17, DQ -> GPIO15, GND -> GND, pull-up 4.7k antara GPIO17 dan GPIO15

  Library tambahan untuk DS18B20:
      Arduino IDE : Library Manager -> "OneWire" (Paul Stoffregen) + "DallasTemperature" (Miles Burton)
      PlatformIO  : lib_deps = paulstoffregen/OneWire, milesburton/DallasTemperature
  Tidak pakai DS18B20? Set USE_DS18B20 ke 0.

  Tips PPG: tempelkan ujung jari diam dengan tekanan ringan. BPM muncul setelah ~5-10 detik.
*/
#define USE_DS18B20 1

#include <PocImuShield.h>
#if USE_DS18B20
#include <OneWire.h>
#include <DallasTemperature.h>
OneWire oneWire(PocPins::DS_DQ);
DallasTemperature ds(&oneWire);
#endif

PocImuShield shield;

float    dsTemp = NAN;
uint32_t dsReqMs = 0;
bool     dsBusy = false;

void setup() {
  Serial.begin(115200);
  delay(1500);

  PocShieldConfig cfg;              // default: Vext ON, Wire1 di GPIO26/37, MAX 25 Hz
  // cfg.maxLedCurrent = 0x30;      // naikkan kalau IR dengan jari < ~50k
  shield.begin(cfg);

  Serial.printf("IMU %s | RTC %s | SD %s | MLX %s | MAX %s\n",
                shield.imuOk() ? "OK" : "-", shield.rtcOk() ? "OK" : "-", shield.sdOk() ? "OK" : "-",
                shield.mlxOk() ? "OK" : "-", shield.maxOk() ? "OK" : "-");
  Serial.println("Bus sensor (Wire1):");
  shield.sensScan(Serial);

  if (shield.rtcOk() && shield.rtcLostPower()) shield.rtcSetFromCompileTime();
  if (shield.imuOk()) shield.imuCalibrateGyro();      // board diam ~1 detik
  if (shield.maxOk()) Serial.printf("MAX30102 %.0f Hz, suhu die %.1f C\n",
                                    shield.maxSampleHz(), shield.maxDieTemperature());

#if USE_DS18B20
  ds.begin();
  ds.setResolution(12);
  ds.setWaitForConversion(false);   // non-blocking: request lalu baca ~750 ms kemudian
  Serial.printf("DS18B20: %d sensor\n", ds.getDeviceCount());
#endif
}

void loop() {
  // PPG harus dibaca sering supaya FIFO tidak penuh dan detak tidak terlewat
  shield.ppgUpdate();

#if USE_DS18B20
  if (!dsBusy) { ds.requestTemperatures(); dsReqMs = millis(); dsBusy = true; }
  else if (millis() - dsReqMs >= 800) {
    float t = ds.getTempCByIndex(0);
    dsTemp = (t == DEVICE_DISCONNECTED_C || t == 85.0f) ? NAN : t;
    dsBusy = false;
  }
#endif

  static uint32_t last = 0;
  if (millis() - last < 500) return;
  last = millis();

  char ts[24] = "-";
  PocDateTime t;
  if (shield.rtcOk() && shield.rtcRead(t)) PocImuShield::formatIso(t, ts, sizeof(ts));

  PocImuData d = {};
  if (shield.imuOk()) shield.imuRead(d);

  Serial.printf("%s | a %+.2f %+.2f %+.2f g", ts, d.ax, d.ay, d.az);
  if (shield.mlxOk()) Serial.printf(" | MLX amb %.2f obj %.2f C", shield.mlxAmbient(), shield.mlxObject());
#if USE_DS18B20
  Serial.printf(" | DS %.2f C", dsTemp);
#endif
  if (shield.maxOk()) {
    Serial.printf(" | IR %lu", (unsigned long)shield.ppgIr());
    if (!shield.ppgFinger())         Serial.print(" no finger");
    else if (!shield.ppgBpmValid())  Serial.print(" hitung...");
    else                             Serial.printf(" BPM %.0f", shield.ppgBpm());
  }
  Serial.println();
}
