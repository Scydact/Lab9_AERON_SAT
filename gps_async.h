#ifndef GPS_ASYNC_H
#define GPS_ASYNC_H

#include "gps_fix.h"

// Async GPS collection, meant to run on core 1 (see setup1()/loop1() in the
// .ino). Owns its own incremental NMEA line parser -- rather than calling
// the driver's blocking get_gpgga()/get_gprmc() -- reading raw bytes via
// the driver's already-public sensor.gps_read_byte()/gps_is_data_available()
// so it never touches src/drv at all. Everything here is non-blocking: it
// processes whatever bytes are already sitting in the buffer and returns
// immediately, which is what actually makes this async rather than just
// "blocking on a core nobody's watching."
// 
// Must be called once from setup() (core 0), before `initialized` is set
// true -- sets up the mutex guarding the shared GpsFix cache. Cheap/instant,
// doesn't touch the GPS hardware itself (that's sensor.begin()'s job).
void gps_async_init();

// Call once per loop1() tick (core 1). Drains whatever GPS bytes are
// currently available, feeds them through the line parser, and folds any
// complete $GPGGA/$GPRMC/$GPGSV sentence into the shared cache. Never
// blocks -- if nothing is available it returns immediately.
void gps_service();

// Copies the latest cached GPS state into *out. Safe to call from core 0 at
// any time (loop(), command handlers, ...) -- never touches the GPS
// hardware or blocks on it, only briefly on the mutex if core 1 happens to
// be mid-update. Returns true iff a fix is currently held (fix_quality > 0
// as of the last GGA sentence); *out is always written either way, so
// callers can still show sat_count/sats_in_view while has_fix is false.
bool gps_get_latest(GpsFix* out);

#endif  // GPS_ASYNC_H
