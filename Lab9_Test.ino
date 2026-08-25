#include "src/HeptaSat.h"
#include "src/drv/air_quality_mp503.h"
#include "src/drv/bme280_bosch.h"
#include "PMS.h"
#include "gps_async.h"

HeptaCdh cdh;
HeptaCom com;
HeptaEps eps;
HeptaSensor sensor;

const int myleds[] = { 25, 29, 24 };
const int LED_COUNT = 3;
int i = 0;
void ledCycle();

// Integrar GPS, BME280, Air Quality, PMSA0003
#define GPS_ENABLED 1
#define PMS_ENABLED 1
#define AQ_ENABLED 1
#define BME_ENABLED 1

// Set to 1 to talk to the PMSA003 over SoftwareSerial instead of the
// RP2350's hardware Serial2 (UART1). Serial2 on kPmTxPin/kPmRxPin below
// is the normal choice (GP8/GP9 are a valid UART1 TX/RX pair and free on
// this board); flip this on only if the sensor needs to move to pins that
// aren't a valid hardware UART pair.
#define PMS_USE_SOFTWARE 1

// ===== PM sensor UART settings =====
constexpr uint8_t kPmTxPin = 8;
constexpr uint8_t kPmRxPin = 9;
constexpr uint32_t kPmBaud = 9600;

#if PMS_USE_SOFTWARE
#include <SoftwareSerial.h>
SoftwareSerial pmsSerial(kPmRxPin, kPmTxPin);  // SoftwareSerial(rxPin, txPin)
PMS pms(pmsSerial);
#else
PMS pms(Serial2);  // Uses hardware UART1 via Serial2
#endif
PMS::DATA pmsData;

// ===== Air Quality Sensor =====
AirQualityMp503 air_quality;  // Uses HEPTA-SAT ADC
AirQualityMp503::QualityLevel aq_level;
constexpr uint8_t kUserChannel = 1;  // set to 1, 2, or 3
constexpr uint8_t kMcp3208CsPin = 17;
constexpr uint8_t kWarmupSeconds = 0;  //20; // Not used for now...
constexpr uint8_t mcp_channel_from_user(uint8_t user) {
  return static_cast<uint8_t>(4 + user);
}
const char *air_quality_to_string(AirQualityMp503::QualityLevel level);

// ==== BME280 Temp Pressure Humidity ====
Bme280 bme;  // Uses I2C
constexpr uint8_t i2c_sda_pin = 6;
constexpr uint8_t i2c_scl_pin = 7;
struct BmeReading {
  float temp_c = 0.0f;
  float hum_pct = 0.0f;
  float press_hpa = 0.0f;

  bool update(Bme280 &sensor) {
    return sensor.read(&temp_c, &hum_pct, &press_hpa);
  }
};
BmeReading bme_data;

// ============================================================
// Core 1 -- async, non-blocking work happens here (see setup1()/loop1()
// below). GPS lives in gps_async.{h,cpp}; add more subsystems the same way
// (own file, own *_service() function, called from loop1() below) as
// needed rather than growing this file.
// ============================================================
// setup() and setup1() run *concurrently* with no guaranteed order (per
// arduino-pico's multicore docs), and `sensor` isn't actually ready until
// sensor.begin() has run inside setup() on core 0. So core 1 must not touch
// `sensor` at all until core 0 says it's safe to. `initialized` is a plain
// volatile flag -- fine for this single boolean handoff; any state actually
// shared between the two cores (like gps_async's GpsFix cache) needs a real
// mutex on top of that, which is gps_async's own concern, not this file's.
volatile bool initialized = false;

void setup1() {
  while (!initialized) {
    // Spin until setup() (core 0) finishes sensor.begin().
  }
}

void loop1() {
  gps_service();
  // Add more subsystem *_service() calls here as core 1 takes on more work.
}

// ============================================================
// SETUP
// ============================================================
void halt();
void setup_pm25_sensor();
void setup_air_quality_sensor();
void setup_bme280_sensor();
void setup() {
  gps_async_init();  // Must exist before setup1()/loop1() can touch it.

  cdh.begin();
  com.begin();
  eps.init();
  eps.switch_3V3_on();
  sensor.begin();  // Also brings up the GPS SoftwareSerial port (gps.begin()).

  cdh.println("Sensors initializing...");
  for (int i = 0; i < LED_COUNT; i++) {
    pinMode(myleds[i], OUTPUT);
  }

  delay(2000);
  setup_pm25_sensor();
  setup_air_quality_sensor();
  setup_bme280_sensor();
  cdh.println("Sensors initialized, begginninign in 1 second.");
  delay(1000);

  initialized = true;  // Let setup1()/loop1() (core 1) start touching gps/sensor now.
}

void loop() {
  // PMSA0003
  ledCycle();

  // HK -- same fields as Lab6_satellite_integration_program's downlink_hk_data().
  float temp = sensor.get_temperature();
  float bus_voltage = eps.get_bus_voltage();
  float v5 = eps.get_5v_voltage();
  float v3v3 = eps.get_3v3_voltage();
  float sap = eps.get_sap_voltage();
  float isol = eps.get_current_solar();
  float ichg = eps.get_current_charge();
  cdh.printf(
    "HK: TEMP=%.2f C, BUS=%.3f V, V5=%.3f V, V3V3=%.3f V, SAP=%.3f V, ISOL=%.3f A, ICHG=%.3f A\r\n",
    temp, bus_voltage, v5, v3v3, sap, isol, ichg);
  if (PMS_ENABLED) {
    pms.requestRead();
    if (pms.readUntil(pmsData)) {
      cdh.printf("PM: 1.0, 2.5, 10.0 (ug/m3)= %u, %u, %u\n", pmsData.PM_AE_UG_1_0, pmsData.PM_AE_UG_2_5, pmsData.PM_AE_UG_10_0);
    }
  }

  // Air Quality
  if (AQ_ENABLED) {
    aq_level = air_quality.slope();
    uint16_t raw = air_quality.get_raw();
    cdh.printf("AQ: Air quality: %u (%s)\r\n", raw, air_quality_to_string(aq_level));
  }

  // BME
  if (BME_ENABLED && bme_data.update(bme)) {
    cdh.printf("BME280: Temperature=%.2f C, Humidity=%.2f %%, Pressure=%.2f hPa\r\n",
               bme_data.temp_c, bme_data.hum_pct, bme_data.press_hpa);
  }

  // GPS is polled continuously on core 1 (see gps_service() in
  // gps_async.cpp, called from loop1() above); this just copies out
  // whatever the latest cached state is -- never blocks. fix_quality/
  // sats_in_view/SNR are populated even before a fix, for debugging why
  // one hasn't landed yet (0 sats in view -> antenna/wiring; many sats but
  // low SNR -> weak signal / indoors).
  if (GPS_ENABLED) {
    GpsFix fix;
    bool has_fix = gps_get_latest(&fix);
    cdh.printf(
      "GPS: %s (fix %lus old, gsv %lus old): fix_quality=%u sats_used=%u sats_view=%u hdop=%.2f "
      "lat=%.6f lon=%.6f alt=%.1fm vel=%.2fm/s hdg=%.1f\r\n",
      has_fix ? "FIX" : "no fix",
      (unsigned long)((millis() - fix.fix_millis) / 1000),
      (unsigned long)((millis() - fix.gsv_millis) / 1000),
      fix.fix_quality, fix.sat_num, fix.sats_in_view, fix.hdop,
      fix.lat, fix.lon, fix.alt, fix.velocity, fix.heading);

    for (uint8_t s = 0; s < fix.sat_count; s++) {
      cdh.printf("  sat PRN%-3u elev=%2u deg az=%3u deg snr=%2u dB-Hz\r\n",
                 fix.sats[s].prn, fix.sats[s].elevation,
                 fix.sats[s].azimuth, fix.sats[s].snr);
    }
  }
  delay(1000);
}

// ==== Setup Libs ====

void halt() {
  while (true) {
    delay(1000);
  }
}

void setup_pm25_sensor() {
  if (!PMS_ENABLED) return;
  cdh.println("Starting PM2.5 sensor...");
#if PMS_USE_SOFTWARE
  pmsSerial.begin(kPmBaud);
#else
  Serial2.setTX(kPmTxPin);
  Serial2.setRX(kPmRxPin);
  Serial2.begin(kPmBaud);
#endif

  pms.passiveMode();  // Only when we request data
}

void setup_air_quality_sensor() {
  if (!AQ_ENABLED) return;
  cdh.println("Starting Air Quality Sensor.");
  const uint8_t mcp_channel = mcp_channel_from_user(kUserChannel);
  if (kUserChannel < 1 || kUserChannel > 3) {
    cdh.println("kUserChannel must be 1, 2, or 3");
    halt();
  }
  for (uint8_t sec = 1; sec <= kWarmupSeconds; sec++) {
    cdh.printf("Warming up... %u/%u s\r\n", sec, kWarmupSeconds);
    delay(1000);
  }
  if (!air_quality.begin(kMcp3208CsPin, mcp_channel, 3.3f, true)) {
    cdh.println("Air quality sensor init failed");
    halt();
  }
  cdh.printf("Air quality sensor ready (USER%u / MCP3208 ch%u)\r\n",
             kUserChannel, mcp_channel);
}

void setup_bme280_sensor() {
  if (!BME_ENABLED) return;
  cdh.println("Starting BME280 Sensor.");
  if (!bme.begin()) {
    cdh.println("BME280 init failed");
    halt();
  }
}

// ==== Other libs ====
const char *air_quality_to_string(AirQualityMp503::QualityLevel level) {
  switch (level) {
    case AirQualityMp503::FORCE_SIGNAL:
      return "High pollution (force signal)";
    case AirQualityMp503::HIGH_POLLUTION:
      return "High pollution";
    case AirQualityMp503::LOW_POLLUTION:
      return "Low pollution";
    case AirQualityMp503::FRESH_AIR:
    default:
      return "Fresh air";
  }
}

void ledCycle() {
  if (i % 3 == 0) {
    digitalWrite(myleds[0], HIGH);
    digitalWrite(myleds[1], LOW);
    digitalWrite(myleds[2], LOW);
  } else if (i % 3 == 1) {
    digitalWrite(myleds[0], LOW);
    digitalWrite(myleds[1], HIGH);
    digitalWrite(myleds[2], LOW);
  } else {
    digitalWrite(myleds[0], LOW);
    digitalWrite(myleds[1], LOW);
    digitalWrite(myleds[2], HIGH);
  }
  i++;
}