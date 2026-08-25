#include "gps_async.h"

#include "src/HeptaSat.h"
#include <pico/mutex.h>
#include <stdlib.h>
#include <string.h>

// Declared in the .ino -- the one HeptaSensor instance, which owns the GPS
// driver we pull raw bytes from (sensor.gps_read_byte() / gps_is_data_available()
// are already public on the driver; see src/drv/gps_gp1818mk.h).
extern HeptaSensor sensor;

namespace {

GpsFix  gps_fix;         // owned by core 1; only touched while holding gps_fix_mutex
mutex_t gps_fix_mutex;

// ---- Incremental line buffer -------------------------------------------
// Accumulates raw bytes into one NMEA line at a time. Sized for the
// longest sentence we care about ($GPGSV with 4 satellites is the longest).
constexpr uint16_t kLineBufLen = 96;
char    line_buf[kLineBufLen];
uint8_t line_len = 0;

// ---- Field parsing helpers ----------------------------------------------

// NMEA coordinate format is DDMM.MMMM (lat) / DDDMM.MMMM (lon); this
// mirrors Gps1818mk's private nmea_to_decimal() in src/drv/gps_gp1818mk.cpp.
float nmea_to_decimal(float nmea_value) {
  int   degrees = (int)(nmea_value / 100.0f);
  float minutes = nmea_value - (float)degrees * 100.0f;
  return (float)degrees + minutes / 60.0f;
}

// fields points just past "$GPGGA,". Unlike the driver's parse_gpgga(),
// this updates fix_quality/sat_num/hdop unconditionally -- even with no
// fix -- so gps_get_latest() can report tracking progress before lock.
void handle_gpgga(char* fields) {
  float utc_time = 0, lat_raw = 0, lon_raw = 0, msl_alt = 0, hdop = 0;
  int   fix_quality = 0, sat_num = 0;
  char  lat_dir = 0, lon_dir = 0;

  sscanf(fields, "%f,%f,%c,%f,%c,%d,%d,%f,%f",
         &utc_time, &lat_raw, &lat_dir, &lon_raw, &lon_dir,
         &fix_quality, &sat_num, &hdop, &msl_alt);

  mutex_enter_blocking(&gps_fix_mutex);
  gps_fix.fix_quality = (uint8_t)fix_quality;
  gps_fix.sat_num     = (uint8_t)sat_num;
  gps_fix.hdop         = hdop;
  gps_fix.fix_millis   = millis();
  gps_fix.has_fix       = fix_quality > 0;
  if (fix_quality > 0) {
    // Only touch position while it's actually valid -- keeps the last
    // known fix visible (not zeroed) if lock is briefly lost.
    float lat = nmea_to_decimal(lat_raw);
    float lon = nmea_to_decimal(lon_raw);
    if (lat_dir == 'S') lat = -lat;
    if (lon_dir == 'W') lon = -lon;
    gps_fix.lat = lat;
    gps_fix.lon = lon;
    gps_fix.alt = msl_alt;
  }
  mutex_exit(&gps_fix_mutex);
}

// fields points just past "$GPRMC,".
void handle_gprmc(char* fields) {
  float utc_time = 0, lat_raw = 0, lon_raw = 0, speed_kt = 0, course = 0;
  char  status = 0, lat_dir = 0, lon_dir = 0, date[7] = { 0 };

  sscanf(fields, "%f,%c,%f,%c,%f,%c,%f,%f,%6s",
         &utc_time, &status,
         &lat_raw, &lat_dir,  // consumed to reach speed_kt/course; GGA already gives us lat/lon
         &lon_raw, &lon_dir,
         &speed_kt, &course, date);

  if (status != 'A') return;  // 'V' = void; nothing usable in this sentence

  const float kKnotToMps = 0.514444f;
  mutex_enter_blocking(&gps_fix_mutex);
  gps_fix.velocity = speed_kt * kKnotToMps;
  gps_fix.heading  = course;
  gps_fix.utc_time = utc_time;
  memcpy(gps_fix.date, date, sizeof(gps_fix.date));
  mutex_exit(&gps_fix_mutex);
}

// fields points just past "$GPGSV,". GSV splits the full satellite-in-view
// list across ceil(sats_in_view / 4) sentences, so this is tokenized by
// hand rather than sscanf: trailing SNR fields can be blank (satellite
// visible but not yet tracked), and the satellite count per sentence isn't
// fixed -- both of which sscanf can't handle cleanly.
void handle_gpgsv(char* fields) {
  char* field = strtok(fields, ",");
  if (!field) return;
  int total_msgs = atoi(field);

  field = strtok(nullptr, ",");
  if (!field) return;
  int msg_num = atoi(field);

  field = strtok(nullptr, ",");
  if (!field) return;
  int sats_in_view = atoi(field);

  if (total_msgs <= 0 || msg_num <= 0) return;  // malformed

  int remaining = sats_in_view - (msg_num - 1) * 4;
  if (remaining > 4) remaining = 4;
  if (remaining < 0) remaining = 0;

  const uint8_t kMaxSats = sizeof(gps_fix.sats) / sizeof(gps_fix.sats[0]);

  mutex_enter_blocking(&gps_fix_mutex);
  gps_fix.sats_in_view = (uint8_t)sats_in_view;
  gps_fix.gsv_millis    = millis();
  if (msg_num == 1) gps_fix.sat_count = 0;  // start of a fresh set: overwrite, don't append forever

  for (int i = 0; i < remaining; i++) {
    char* prn_s  = strtok(nullptr, ",");
    char* elev_s = strtok(nullptr, ",");
    char* azim_s = strtok(nullptr, ",");
    char* snr_s  = strtok(nullptr, ",*");  // last field ends at the checksum '*', may be empty
    if (!prn_s) break;                      // truncated sentence

    if (gps_fix.sat_count < kMaxSats) {
      GpsSatellite& sat = gps_fix.sats[gps_fix.sat_count++];
      sat.prn       = (uint8_t)atoi(prn_s);
      sat.elevation = elev_s ? (uint8_t)atoi(elev_s) : 0;
      sat.azimuth   = azim_s ? (uint16_t)atoi(azim_s) : 0;
      sat.snr       = (snr_s && snr_s[0] != '\0') ? (uint8_t)atoi(snr_s) : 0;
    }
  }
  mutex_exit(&gps_fix_mutex);
}

// line is "$GPxxx,field1,field2,...*CC" with no trailing CR/LF. Dispatches
// on the 5-char sentence type; add another else-if here (GSA, VTG, ...) to
// handle more sentence types later -- no driver/header changes needed.
void handle_line(char* line) {
  if (line[0] != '$') return;

  char* comma = strchr(line, ',');
  if (!comma) return;
  *comma = '\0';
  char* fields = comma + 1;
  const char* type = line + 1;  // skip '$'

  if      (strcmp(type, "GPGGA") == 0) handle_gpgga(fields);
  else if (strcmp(type, "GPRMC") == 0) handle_gprmc(fields);
  else if (strcmp(type, "GPGSV") == 0) handle_gpgsv(fields);
  // Unrecognized sentence types are silently ignored.
}

}  // namespace

void gps_async_init() {
  mutex_init(&gps_fix_mutex);
}

void gps_service() {
  while (sensor.gps_is_data_available()) {
    int b = sensor.gps_read_byte();
    if (b < 0) break;

    if (b == '\r') continue;  // ignore; wait for the '\n'
    if (b == '\n') {
      line_buf[line_len] = '\0';
      handle_line(line_buf);
      line_len = 0;
      continue;
    }

    if (line_len < kLineBufLen - 1) {
      line_buf[line_len++] = (char)b;
    } else {
      // Overflowed (corrupt/unexpected sentence) -- drop it and resync on
      // the next '\n' rather than parsing garbage.
      line_len = 0;
    }
  }
}

bool gps_get_latest(GpsFix* out) {
  mutex_enter_blocking(&gps_fix_mutex);
  *out = gps_fix;
  mutex_exit(&gps_fix_mutex);
  return out->has_fix;
}
