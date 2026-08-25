#ifndef GPS_FIX_H
#define GPS_FIX_H

#include <Arduino.h>

// One satellite entry from a $GPGSV sentence.
struct GpsSatellite {
  uint8_t  prn = 0;         // Satellite PRN/ID
  uint8_t  elevation = 0;   // Degrees, 0-90
  uint16_t azimuth = 0;     // Degrees, 0-359 (true north)
  uint8_t  snr = 0;         // Signal strength, dB-Hz, 0-99; 0 = visible but not currently tracked
};

// Snapshot of the latest GPS state, merged from GPGGA + GPRMC + GPGSV.
// Lives in its own header (rather than inline in the .ino) so the Arduino
// build's auto-generated function prototypes -- which get hoisted to the
// top of the .ino, above any types the .ino itself defines -- can still
// see this type.
struct GpsFix {
  bool     has_fix = false;     // true iff fix_quality > 0 as of the last GGA sentence
  uint32_t fix_millis = 0;      // millis() at the last GGA/RMC update
  uint32_t gsv_millis = 0;      // millis() at the last GSV update -- ticks even with no fix

  // From GPGGA. Unlike has_fix/lat/lon/alt, fix_quality/sat_num/hdop update
  // on every GGA sentence regardless of fix status, precisely so you can
  // see "tracking 4 sats, HDOP 2.1, just not enough yet" instead of nothing
  // at all while waiting for a fix.
  float   lat = 0, lon = 0, alt = 0;   // last known position; stale (not zeroed) once fix is lost
  uint8_t fix_quality = 0;             // 0=no fix, 1=GPS, 2=DGPS, 3=PPS
  uint8_t sat_num = 0;                 // satellites USED in the fix
  float   hdop = 0;

  // From GPRMC
  float velocity = 0;           // m/s
  float heading = 0;            // degrees true
  float utc_time = 0;           // hhmmss.sss
  char  date[7] = { 0 };        // ddmmyy, null-terminated

  // From GPGSV -- satellites currently visible, independent of fix status.
  // This is the pre-fix debugging signal: 0 sats in view points at an
  // antenna/wiring problem, many sats but all low SNR points at a weak
  // signal / indoor problem.
  uint8_t sats_in_view = 0;              // total satellites visible (module-reported)
  uint8_t sat_count = 0;                 // how many of sats[] below are populated
  GpsSatellite sats[12];                 // aggregated across the whole GSV set for one cycle
};

#endif  // GPS_FIX_H
