#include "src/HeptaSat.h"
#include "src/drv/air_quality_mp503.h"
#include "src/drv/bme280_bosch.h"
#include "PMS.h"
#include "gps_async.h"
#include <string.h>  // memcpy

// Forward declarations for HkData/AqData/BmeReading (real definitions
// further down, once the sensor/eps/air_quality/bme globals their update()
// methods read from exist). Needed here because the Arduino IDE's
// auto-generated function prototypes (for report_hk_com/report_aq_com/
// report_all_com/log_csv_row, all of which take these as parameters) get
// inserted right after this leading #include block -- before the real
// struct definitions -- so without this, those types aren't visible yet at
// the point the auto-generated prototypes land, and the build fails with
// "'HkData' does not name a type" (same for AqData/BmeReading).
struct HkData;
struct AqData;
struct BmeReading;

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

// Set to 1 to skip logging a CSV row entirely on ticks where GPS doesn't
// have a fix yet (has_fix == false), so the log doesn't fill up with
// pre-fix/no-fix rows when GPS is the point of collecting data at all.
// Leave at 0 to log every tick regardless of fix status. If GPS_ENABLED is
// 0, has_fix is always false, so this blocks all logging in that case too.
#define CSV_REQUIRES_GPS 1

// Set to 1 to talk to the PMSA003 over SoftwareSerial instead of the
// RP2350's hardware Serial2 (UART1). Serial2 on kPmTxPin/kPmRxPin below
// is the normal choice (GP8/GP9 are a valid UART1 TX/RX pair and free on
// this board); flip this on only if the sensor needs to move to pins that
// aren't a valid hardware UART pair.
#define PMS_USE_SOFTWARE 0

// In case of uC halt() call, this will reset the uC after N seconds.
#define HALT_AUTORESET_TIME_MS 10000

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
AirQualityMp503 air_quality;         // Uses HEPTA-SAT ADC
constexpr uint8_t kUserChannel = 1;  // set to 1, 2, or 3
constexpr uint8_t kMcp3208CsPin = 17;
constexpr uint8_t kWarmupSeconds = 0;  // 20; // Not used for now...
constexpr uint8_t mcp_channel_from_user(uint8_t user) {
  return static_cast<uint8_t>(4 + user);
}
const char *air_quality_to_string(AirQualityMp503::QualityLevel level);

// Global + update(), same shape as pmsData/hkData above -- raw reading and
// derived quality level travel together instead of as two separate globals
// that could drift out of sync with each other between reads.
struct AqData {
  uint16_t raw = 0;
  AirQualityMp503::QualityLevel level = AirQualityMp503::FRESH_AIR;

  void update() {
    level = air_quality.slope();
    raw = air_quality.get_raw();
  }
};
AqData aqData;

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

// ==== HK (housekeeping): temp, bus/rail voltages, solar/charge current ====
// Same fields as Lab6_satellite_integration_program's downlink_hk_data().
// Global + update(), same shape as pmsData/bme_data above, so callers just
// pass hkData around instead of threading 7 separate floats through every
// function signature.
struct HkData {
  float temp = 0.0f;
  float bus_v = 0.0f;
  float v5 = 0.0f;
  float v3v3 = 0.0f;
  float sap = 0.0f;
  float isol = 0.0f;
  float ichg = 0.0f;

  void update() {
    temp = sensor.get_temperature();
    bus_v = eps.get_bus_voltage();
    v5 = eps.get_5v_voltage();
    v3v3 = eps.get_3v3_voltage();
    sap = eps.get_sap_voltage();
    isol = eps.get_current_solar();
    ichg = eps.get_current_charge();
  }
};
HkData hkData;

// ==== GPS datetime formatting ====
// Two ASCII digits -> integer, e.g. "25" -> 25. Used by format_gps_datetime()
// below to decode GpsFix::date ("ddmmyy") without pulling in atoi()/<stdlib.h>
// for two-character fields.
int two_digit_to_int(const char *s) {
  return (s[0] - '0') * 10 + (s[1] - '0');
}

// Formats fix.utc_time ("hhmmss.sss") + fix.date ("ddmmyy") -- both parsed
// from the GPRMC sentence, see gps_fix.h -- into an ISO-8601 UTC datetime
// string, e.g. "2026-08-25T12:34:56.789Z". NMEA's 2-digit year has no
// century; this assumes 20xx, same as every other GPS receiver still in
// service. gps_async.cpp's handle_gprmc() only updates these fields on a
// valid fix (status 'A'), exactly like lat/lon, so once set they read as
// "last known" (not re-zeroed) if lock is briefly lost -- same staleness
// behavior as position. Writes an empty string if no GPRMC has ever
// validated yet (fix.date[0] == '\0') rather than guessing a bogus
// 1970-01-01-ish date from all-zero fields.
void format_gps_datetime(const GpsFix &fix, char *buf, size_t buf_size) {
  if (fix.date[0] == '\0') {
    buf[0] = '\0';
    return;
  }

  int day   = two_digit_to_int(fix.date);
  int month = two_digit_to_int(fix.date + 2);
  int year  = 2000 + two_digit_to_int(fix.date + 4);

  int whole_time  = (int)fix.utc_time;
  int hour        = whole_time / 10000;
  int minute      = (whole_time / 100) % 100;
  int second      = whole_time % 100;
  int millisecond = (int)((fix.utc_time - (float)whole_time) * 1000.0f + 0.5f);

  snprintf(buf, buf_size, "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ",
           year, month, day, hour, minute, second, millisecond);
}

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
  "gps_datetime_utc,gps_has_fix,gps_sats_used,gps_sats_view,gps_hdop,"
  "gps_lat,gps_lon,gps_alt_m,gps_vel_ms,gps_hdg_deg\r\n";

// Rows are buffered in RAM and only actually written to the SD card every
// kCsvBufferRows rows -- one open/write/close instead of one per loop()
// cycle, trading up to (kCsvBufferRows - 1) rows of data-loss risk on a
// sudden power loss for far less SD wear/latency during normal operation.
constexpr uint8_t kCsvBufferRows = 5;
constexpr uint16_t kCsvRowMaxLen = 200;  // generous upper bound for one formatted row (incl. the ISO-8601 gps_datetime_utc field)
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

// 'X' -- deletes /telemetry.csv (if present) and recreates it with just the
// header, so the log starts over instead of 'C' downloading whatever
// accumulated across every boot since it was last cleared. Also drops
// whatever hadn't been flushed yet, so the row it was buffering doesn't
// reappear in the fresh file.
void csv_clear() {
  csv_buf_used = 0;
  csv_rows_buffered = 0;

  if (cdh.file_exists(kCsvLogFile) && !cdh.remove_file(kCsvLogFile)) {
    com.println("CSV_ERROR:failed to delete telemetry.csv");
    return;
  }
  setup_csv_log();
  com.println("CSV_CLEARED");
}

// Formats one row into the in-memory buffer and flushes to SD every
// kCsvBufferRows calls (see csv_flush() above). Takes the same per-subsystem
// structs as report_all_com() instead of their fields spelled out one by
// one, so adding a field to HkData/AqData/etc. doesn't also mean threading
// a new parameter through here.
void log_csv_row(const HkData &hk, const AqData &aq, const PMS::DATA &pm,
                 const BmeReading &bme, const GpsFix &fix, bool has_fix) {
  char datetime[32];
  format_gps_datetime(fix, datetime, sizeof(datetime));

  char line[kCsvRowMaxLen];
  int n = snprintf(line, sizeof(line),
                   "%lu,%.2f,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,"
                   "%u,%u,%u,"
                   "%u,%s,"
                   "%.2f,%.2f,%.2f,"
                   "%s,%u,%u,%u,%.2f,"
                   "%.6f,%.6f,%.1f,%.2f,%.1f\r\n",
                   (unsigned long)millis(), hk.temp, hk.bus_v, hk.v5, hk.v3v3, hk.sap, hk.isol, hk.ichg,
                   pm.PM_AE_UG_1_0, pm.PM_AE_UG_2_5, pm.PM_AE_UG_10_0,
                   aq.raw, air_quality_to_string(aq.level),
                   bme.temp_c, bme.hum_pct, bme.press_hpa,
                   datetime, has_fix ? 1 : 0, fix.sat_num, fix.sats_in_view, fix.hdop,
                   fix.lat, fix.lon, fix.alt, fix.velocity, fix.heading);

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
// On-demand sensor reports over com (XBee)
// ============================================================
// Compact, machine-parsable format -- distinct from the verbose cdh lines
// in loop() below, which are for a human watching the USB debug console.
// Each subsystem has exactly one of these, called from its command's
// switch-case in loop() (and from report_all_com() for 'S'), so there's a
// single implementation per subsystem instead of each command handler
// carrying its own copy of "how to format an HK line".
void report_hk_com(const HkData &hk) {
  com.printf("HK:TEMP=%.2f,BUS=%.3f,V5=%.3f,V3V3=%.3f,SAP=%.3f,ISOL=%.5f,ICHG=%.5f\r\n",
             hk.temp, hk.bus_v, hk.v5, hk.v3v3, hk.sap, hk.isol, hk.ichg);
}

void report_pm_com() {
  com.printf("PM:PM1_0=%u,PM2_5=%u,PM10_0=%u\r\n",
             pmsData.PM_AE_UG_1_0, pmsData.PM_AE_UG_2_5, pmsData.PM_AE_UG_10_0);
}

void report_aq_com(const AqData &aq) {
  com.printf("AQ:RAW=%u,LEVEL=%s\r\n", aq.raw, air_quality_to_string(aq.level));
}

void report_bme_com() {
  com.printf("BME:TEMP=%.2f,HUM=%.2f,PRESS=%.2f\r\n",
             bme_data.temp_c, bme_data.hum_pct, bme_data.press_hpa);
}

void report_gps_com(const GpsFix &fix, bool has_fix) {
  char datetime[32];
  format_gps_datetime(fix, datetime, sizeof(datetime));

  com.printf("GPS:FIX=%u,DATETIME=%s,QUAL=%u,SATS_USED=%u,SATS_VIEW=%u,HDOP=%.2f,LAT=%.6f,LON=%.6f,ALT=%.1f,VEL=%.2f,HDG=%.1f\r\n",
             has_fix ? 1 : 0, datetime, fix.fix_quality, fix.sat_num, fix.sats_in_view, fix.hdop,
             fix.lat, fix.lon, fix.alt, fix.velocity, fix.heading);
}

// 'S' -- everything in one shot, one line per subsystem. Just calls the
// five functions above rather than re-deriving anything.
void report_all_com(const HkData &hk, const AqData &aq, const GpsFix &fix, bool has_fix) {
  report_hk_com(hk);
  report_pm_com();
  report_aq_com(aq);
  report_bme_com();
  report_gps_com(fix, has_fix);
}

// 's' -- toggles automatically calling report_all_com() once per loop()
// tick, instead of only on the on-demand 'S' request. Off by default so the
// downlink stays quiet until asked; flip on for a continuous telemetry feed.
bool auto_report_all_com = false;

// 'h' -- same idea as 's' above, but HK-only (report_hk_com()). Defaults to
// ON (unlike 's') so HK telemetry -- the housekeeping data most relevant to
// "is the satellite still healthy" -- flows automatically from boot without
// needing a command first. Actually sending it is gated on !auto_report_all_com
// at the call site below: once 's' is on, report_all_com() already includes
// an HK line every tick, so also sending this one would just duplicate it.
bool auto_report_hk_com = true;

// 'R' -- reports how many data rows are currently in /telemetry.csv
// (excluding the header), so the ground can decide whether it's worth
// pulling the whole file over 'C'. Counts newlines straight from the file
// rather than keeping a running counter in RAM: the file can carry rows
// logged in earlier power cycles (see setup_csv_log()'s comment) that a
// boot-local counter wouldn't know about, and csv_clear() would have to
// reset it in lockstep too. Flushes the RAM buffer first so a row that
// hasn't hit the SD card yet still gets counted.
uint32_t csv_row_count() {
  csv_flush();

  File file = cdh.open_file(kCsvLogFile, FILE_READ);
  if (!file) {
    return 0;
  }

  uint32_t lines = 0;
  uint8_t buf[128];
  while (file.available()) {
    int n = cdh.read_file(file, buf, sizeof(buf));
    if (n <= 0) break;
    for (int i = 0; i < n; i++) {
      if (buf[i] == '\n') lines++;
    }
  }
  file.close();

  // Every line (header included) ends in "\r\n", so line count == row count
  // + 1 for the header; 0 if the file is missing/empty rather than going negative.
  return lines > 0 ? lines - 1 : 0;
}

void report_csv_row_count_com() {
  com.printf("CSV_ROWS=%lu\r\n", (unsigned long)csv_row_count());
}

// 'C' -- streams /telemetry.csv over com, bracketed with start/end markers
// (with the byte count) so the receiving end knows when the transfer is
// actually done -- a multi-KB file at 38400 baud isn't instant. Flushes any
// rows still sitting in the RAM buffer first so the file on disk is fully
// current before it's read. Plain byte stream, no CRC/framing: this is
// text, not the binary image data the v1/v2 image-tx protocols exist to
// protect -- a dropped byte here is still a human-readable, recoverable CSV.
void send_csv_com() {
  csv_flush();

  File file = cdh.open_file(kCsvLogFile, FILE_READ);
  if (!file) {
    com.println("CSV_ERROR:file not found");
    return;
  }

  com.printf("CSV_START,%lu\r\n", (unsigned long)file.size());

  uint8_t buf[128];
  while (file.available()) {
    int n = cdh.read_file(file, buf, sizeof(buf));
    if (n <= 0) break;
    com.write(buf, (size_t)n);
  }
  file.close();

  com.printf("\r\nCSV_END\r\n");
}

// 'r' -- warm-reboots the RP2350 in software (arduino-pico's rp2040.reboot(),
// same effect as a power cycle, no physical access needed). Flushes any CSV
// rows still sitting in the RAM buffer first -- a reboot loses unflushed
// rows exactly like a sudden power loss would (see csv_flush()'s comment
// above) -- then gives the flush and this notice a moment to actually make
// it out over SD/serial/XBee before the reset cuts power to them.
void reset_device_com() {
  csv_flush();
  com.println("Resetting...");
  cdh.println("Resetting...");
  delay(100);
  rp2040.reboot();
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
  hkData.update();
  cdh.printf(
    "HK: TEMP=%.2f C, BUS=%.3f V, V5=%.3f V, V3V3=%.3f V, SAP=%.3f V, ISOL=%.3f A, ICHG=%.3f A\r\n",
    hkData.temp, hkData.bus_v, hkData.v5, hkData.v3v3, hkData.sap, hkData.isol, hkData.ichg);

  // Particle Sensor
  if (PMS_ENABLED) {
    pms.requestRead();
    if (pms.readUntil(pmsData)) {
      cdh.printf("PM: 1.0, 2.5, 10.0 (ug/m3)= %u, %u, %u\n", pmsData.PM_AE_UG_1_0, pmsData.PM_AE_UG_2_5, pmsData.PM_AE_UG_10_0);
    }
  }

  // Air Quality
  if (AQ_ENABLED) {
    aqData.update();
    cdh.printf("AQ: Air quality: %u (%s)\r\n", aqData.raw, air_quality_to_string(aqData.level));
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
    char datetime[32];
    format_gps_datetime(fix, datetime, sizeof(datetime));

    cdh.printf(
      "GPS: %s @ %s (fix %lus old, gsv %lus old): fix_quality=%u sats_used=%u sats_view=%u hdop=%.2f "
      "lat=%.6f lon=%.6f alt=%.1fm vel=%.2fm/s hdg=%.1f\r\n",
      has_fix ? "FIX" : "no fix", datetime,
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

  // See CSV_REQUIRES_GPS above -- when set, a tick with no GPS fix yet
  // doesn't get logged at all.
  if (!CSV_REQUIRES_GPS || has_fix) {
    log_csv_row(hkData, aqData, pmsData, bme_data, fix, has_fix);
  }

  if (com.is_cmd_received()) {
    char cmd = com.get_command();
    if (cmd != '\0') {
      com.printf("Received command: %c\n", cmd);
      cdh.printf("Received command: %c\n", cmd);
      switch (cmd) {
        // G = GPS Fix Status
        case 'G':
          report_gps_com(fix, has_fix);
          break;
        // H = HouseKeeping (HK)
        case 'H':
          report_hk_com(hkData);
          break;
        // S = All sensors data
        case 'S':
          report_all_com(hkData, aqData, fix, has_fix);
          break;
        // C = Download CSV
        case 'C':
          send_csv_com();
          break;
        // R = CSV row count
        case 'R':
          report_csv_row_count_com();
          break;
        // X = Clear/erase CSV
        case 'X':
          csv_clear();
          break;
        // A = AQ Sensor only
        case 'A':
          report_aq_com(aqData);
          break;
        // P = PM Sensor only
        case 'P':
          report_pm_com();
          break;
        // B = BME Sensor only
        case 'B':
          report_bme_com();
          break;
        // s = toggle auto-send of all sensor data every tick (like 'S', but automatic)
        case 's':
          auto_report_all_com = !auto_report_all_com;
          com.printf("Auto-send all sensor data: %s\r\n", auto_report_all_com ? "ON" : "OFF");
          break;
        // h = toggle auto-send of HK only every tick (like 's', but HK-only;
        // defaults to ON -- see auto_report_hk_com's comment above)
        case 'h':
          auto_report_hk_com = !auto_report_hk_com;
          com.printf("Auto-send HK data: %s\r\n", auto_report_hk_com ? "ON" : "OFF");
          break;
        // p = Ping
        case 'p':
          com.printf("Pong\r\n");
          break;
        // r = Reset (reboot) the device
        case 'r':
          reset_device_com();
          break;
        // ? = list available commands
        case '?':
          com.println("Commands: G=GPS H=HK S=All C=CSV R=CSVRows X=CSVClear A=AQ P=PM B=BME s=AutoAll h=AutoHK p=Ping r=Reset ?=Help");
          break;
        default:
          com.println("Unknown command");
          break;
      }
    }
  }

  // Continuous telemetry feed while 's' has toggled it on -- same content
  // and format as an on-demand 'S', just repeated every tick.
  if (auto_report_all_com) {
    report_all_com(hkData, aqData, fix, has_fix);
  }

  // Same idea, HK-only, while 'h' is on (default) -- skipped whenever 's' is
  // also on, since report_all_com() above already sent an HK line this tick
  // and sending a second one would just be duplicate downlink traffic.
  if (auto_report_hk_com && !auto_report_all_com) {
    report_hk_com(hkData);
  }

  delay(500);
  ledCycle(has_fix);
  delay(500);
}

// ==== Setup Libs ====

// Fatal error indicator: all LEDs off, then all on, flashing for 5 seconds
// -- deliberately the most visually distinct of the three patterns
// (whole-board flash vs. the single-LED/paired-LED patterns used for normal
// GPS states) so an error is unmistakable at a glance -- then reboots the
// RP2350 (same rp2040.reboot() as the 'r' command) instead of hanging
// forever, so a transient sensor init glitch (e.g. I2C noise right at
// power-up) gets a chance to clear on the retry instead of requiring
// someone to notice and manually power-cycle the board.
void halt() {
  uint32_t start = millis();
  while (millis() - start < HALT_AUTORESET_TIME_MS) {
    setLeds(false, false, false);  // 000
    delay(500);
    setLeds(true, true, true);  // 111
    delay(500);
  }
  rp2040.reboot();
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
    setLeds(true, false, false);  // 010
  } else {
    setLeds(false, false, true);  // 101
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