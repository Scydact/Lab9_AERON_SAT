#include "src/HeptaSat.h"
#include "src/drv/air_quality_mp503.h"
#include "src/drv/bme280_bosch.h"
#include "PMS.h"
#include "gps_async.h"
#include <string.h>  // memcpy

HeptaCdh cdh;
HeptaCom com;
HeptaEps eps;
HeptaSensor sensor;

const int myleds[] = { 25, 29, 24 };
const int LED_COUNT = 3;
int i = 0;
void ledCycle(bool gps_fixed);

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
constexpr uint8_t kWarmupSeconds = 0;  // 20; // Not used for now...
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
// CSV telemetry log on SD
// ============================================================
constexpr const char *kCsvLogFile = "/telemetry.csv";
constexpr const char *kCsvHeader =
  "millis,temp_c,bus_v,v5_v,v3v3_v,sap_v,isol_a,ichg_a,"
  "pm1_0_ugm3,pm2_5_ugm3,pm10_0_ugm3,"
  "aq_raw,aq_level,"
  "bme_temp_c,bme_hum_pct,bme_press_hpa,"
  "gps_has_fix,gps_sats_used,gps_sats_view,gps_hdop,"
  "gps_lat,gps_lon,gps_alt_m,gps_vel_ms,gps_hdg_deg\r\n";

// Rows are buffered in RAM and only actually written to the SD card every
// kCsvBufferRows rows -- one open/write/close instead of one per loop()
// cycle, trading up to (kCsvBufferRows - 1) rows of data-loss risk on a
// sudden power loss for far less SD wear/latency during normal operation.
constexpr uint8_t kCsvBufferRows = 5;
constexpr uint16_t kCsvRowMaxLen = 160;  // generous upper bound for one formatted row
constexpr uint16_t kCsvBufLen = kCsvBufferRows * kCsvRowMaxLen;

char csv_buf[kCsvBufLen];
uint16_t csv_buf_used = 0;
uint8_t csv_rows_buffered = 0;

// Writes the CSV header exactly once -- only when the file doesn't exist
// yet -- so rows logged in earlier power cycles are preserved across
// resets instead of the log restarting (or the header repeating) every boot.
void setup_csv_log() {
  if (cdh.file_exists(kCsvLogFile))
    return;
  File file = cdh.create_file(kCsvLogFile);
  if (!file) {
    cdh.println("CSV: failed to create telemetry.csv");
    return;
  }
  cdh.write_file(file, kCsvHeader);
  file.close();
  cdh.println("CSV: telemetry.csv created.");
}

// Writes whatever's currently buffered to the card in one open/write/close,
// then clears the buffer. No-op if nothing is buffered. On failure the
// buffer is left untouched so the next flush attempt retries the same rows
// instead of silently dropping them.
void csv_flush() {
  if (csv_rows_buffered == 0)
    return;

  File file = cdh.append_file(kCsvLogFile);
  if (!file) {
    cdh.println("CSV: failed to open telemetry.csv for append");
    return;
  }
  cdh.write_file(file, (const uint8_t *)csv_buf, csv_buf_used);
  file.close();

  csv_buf_used = 0;
  csv_rows_buffered = 0;
}

// Formats one row into the in-memory buffer and flushes to SD every
// kCsvBufferRows calls (see csv_flush() above).
void log_csv_row(float temp, float bus_v, float v5, float v3v3, float sap, float isol, float ichg,
                 uint16_t pm1_0, uint16_t pm2_5, uint16_t pm10_0,
                 uint16_t aq_raw, const char *aq_level_str,
                 float bme_temp, float bme_hum, float bme_press,
                 bool gps_has_fix, uint8_t sats_used, uint8_t sats_view, float hdop,
                 float lat, float lon, float alt, float vel, float hdg) {
  char line[kCsvRowMaxLen];
  int n = snprintf(line, sizeof(line),
                   "%lu,%.2f,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,"
                   "%u,%u,%u,"
                   "%u,%s,"
                   "%.2f,%.2f,%.2f,"
                   "%u,%u,%u,%.2f,"
                   "%.6f,%.6f,%.1f,%.2f,%.1f\r\n",
                   (unsigned long)millis(), temp, bus_v, v5, v3v3, sap, isol, ichg,
                   pm1_0, pm2_5, pm10_0,
                   aq_raw, aq_level_str,
                   bme_temp, bme_hum, bme_press,
                   gps_has_fix ? 1 : 0, sats_used, sats_view, hdop,
                   lat, lon, alt, vel, hdg);

  if (n <= 0)
    return;  // formatting error -- nothing to log
  if ((size_t)n >= sizeof(line))
    n = sizeof(line) - 1;  // row got truncated; still log what fit

  if (csv_buf_used + (size_t)n > kCsvBufLen) {
    // Shouldn't happen with kCsvRowMaxLen sized generously, but flush
    // early rather than overflowing the buffer if a row is ever longer
    // than expected.
    csv_flush();
  }

  memcpy(csv_buf + csv_buf_used, line, n);
  csv_buf_used += n;
  csv_rows_buffered++;

  if (csv_rows_buffered >= kCsvBufferRows) {
    csv_flush();
  }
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
  setup_csv_log();
  cdh.println("Sensors initialized, begginninign in 1 second.");
  delay(1000);

  initialized = true;  // Let setup1()/loop1() (core 1) start touching gps/sensor now.
}

void loop() {
  // GPS is polled continuously on core 1 (see gps_service() in
  // gps_async.cpp, called from loop1() above); this just copies out
  // whatever the latest cached state is -- never blocks. Fetched up front
  // so the LED pattern below and the printf/CSV logging further down both
  // use the same snapshot for this cycle instead of racing separate reads.
  GpsFix fix;
  bool has_fix = GPS_ENABLED ? gps_get_latest(&fix) : false;

  ledCycle(has_fix);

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

  // Particle Sensor
  if (PMS_ENABLED) {
    pms.requestRead();
    if (pms.readUntil(pmsData)) {
      cdh.printf("PM: 1.0, 2.5, 10.0 (ug/m3)= %u, %u, %u\n", pmsData.PM_AE_UG_1_0, pmsData.PM_AE_UG_2_5, pmsData.PM_AE_UG_10_0);
    }
  }

  // Air Quality
  uint16_t aq_raw = 0;
  if (AQ_ENABLED) {
    aq_level = air_quality.slope();
    aq_raw = air_quality.get_raw();
    cdh.printf("AQ: Air quality: %u (%s)\r\n", aq_raw, air_quality_to_string(aq_level));
  }

  // BME
  if (BME_ENABLED && bme_data.update(bme)) {
    cdh.printf("BME280: Temperature=%.2f C, Humidity=%.2f %%, Pressure=%.2f hPa\r\n",
               bme_data.temp_c, bme_data.hum_pct, bme_data.press_hpa);
  }

  // fix_quality/sats_in_view/SNR are populated even before a fix, for
  // debugging why one hasn't landed yet (0 sats in view -> antenna/wiring;
  // many sats but low SNR -> weak signal / indoors).
  if (GPS_ENABLED) {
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

  log_csv_row(temp, bus_voltage, v5, v3v3, sap, isol, ichg,
              pmsData.PM_AE_UG_1_0, pmsData.PM_AE_UG_2_5, pmsData.PM_AE_UG_10_0,
              aq_raw, air_quality_to_string(aq_level),
              bme_data.temp_c, bme_data.hum_pct, bme_data.press_hpa,
              has_fix, fix.sat_num, fix.sats_in_view, fix.hdop,
              fix.lat, fix.lon, fix.alt, fix.velocity, fix.heading);

  if (com.is_cmd_received()) {
    char cmd = com.get_command();
    if (cmd != '\0') {
      com.printf("Received command: %c\n", cmd);
      cdh.printf("Received command: %c\n", cmd);
      switch (cmd) {
        // G = GPS Fix Status
        case 'G':
          {
            com.printf(
              "GPS: %s (fix %lus old, gsv %lus old): fix_quality=%u sats_used=%u sats_view=%u hdop=%.2f "
              "lat=%.6f lon=%.6f alt=%.1fm vel=%.2fm/s hdg=%.1f\r\n",
              has_fix ? "FIX" : "no fix",
              (unsigned long)((millis() - fix.fix_millis) / 1000),
              (unsigned long)((millis() - fix.gsv_millis) / 1000),
              fix.fix_quality, fix.sat_num, fix.sats_in_view, fix.hdop,
              fix.lat, fix.lon, fix.alt, fix.velocity, fix.heading);
            break;
          }
        // H = HouseKeeping (HK)
        case 'H':
          {
            com.printf(
              "HK: TEMP=%.2f C, BUS=%.3f V, V5=%.3f V, V3V3=%.3f V, SAP=%.3f V, ISOL=%.3f A, ICHG=%.3f A\r\n",
              temp, bus_voltage, v5, v3v3, sap, isol, ichg);
            break;
          }
        // S = All sensors data
        case 'S':
          {
            // TODO: All sensor data in DRY
            break;
          }
        // C = Download CSV
        case 'C':
          {
            // TODO: Stream CSV
            break;
          }
        // A = AQ Sensor only
        case 'A':
          {
            if (AQ_ENABLED) {
              com.printf("AQ: Air quality: %u (%s)\r\n", aq_raw, air_quality_to_string(aq_level));
            }
            break;
          }
        // P = PM Sensor only
        case 'P':
          {
            com.printf("PM: 1.0, 2.5, 10.0 (ug/m3)= %u, %u, %u\n", pmsData.PM_AE_UG_1_0, pmsData.PM_AE_UG_2_5, pmsData.PM_AE_UG_10_0);
            break;
          }
        // B = BME Sensor only
        case 'B':
          {
            com.printf("BME280: Temperature=%.2f C, Humidity=%.2f %%, Pressure=%.2f hPa\r\n",
                       bme_data.temp_c, bme_data.hum_pct, bme_data.press_hpa);
            break;
          }
        // B = Ping
        case 'p':
          {
            com.printf("Pong\r\n");
            break;
          }
        default:
          com.println("Unknown command");
          break;
      }
    }
  }

  delay(500);
  ledCycle(has_fix);
  delay(500);
}

// ==== Setup Libs ====

// Fatal error indicator: all LEDs off, then all on, forever. Deliberately
// the most visually distinct of the three patterns (whole-board flash vs.
// the single-LED/paired-LED patterns used for normal GPS states) so an
// error is unmistakable at a glance. Never returns, same as before.
void halt() {
  while (true) {
    setLeds(false, false, false);  // 000
    delay(500);
    setLeds(true, true, true);  // 111
    delay(500);
  }
}

void setup_pm25_sensor() {
  if (!PMS_ENABLED)
    return;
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
  if (!AQ_ENABLED)
    return;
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
  if (!BME_ENABLED)
    return;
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

void setLeds(bool led0, bool led1, bool led2) {
  digitalWrite(myleds[0], led0 ? HIGH : LOW);
  digitalWrite(myleds[1], led1 ? HIGH : LOW);
  digitalWrite(myleds[2], led2 ? HIGH : LOW);
}

// GPS waiting-for-fix animation: single LED rotating through all three
// (100 -> 010 -> 001 -> repeat). This is the sketch's original ledCycle()
// pattern, now specifically the "no fix yet" state rather than always-on.
void ledWaiting() {
  switch (i % 3) {
    case 0:
      setLeds(true, false, false);
      break;  // 100
    case 1:
      setLeds(false, true, false);
      break;  // 010
    default:
      setLeds(false, false, true);
      break;  // 001
  }
}

// GPS-fixed animation: alternates between the two requested patterns.
void ledFixed() {
  if (i % 2 == 0) {
    setLeds(false, true, false);  // 010
  } else {
    setLeds(true, false, true);  // 101
  }
}

// Call once per loop() with the current GPS fix status; picks the right
// animation and advances the shared frame counter `i`.
void ledCycle(bool gps_fixed) {
  if (gps_fixed) {
    ledFixed();
  } else {
    ledWaiting();
  }
  i++;
}