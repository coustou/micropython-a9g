/*
 * Coordinate conversion for modgps.c, separated for host tests.
 *
 * NMEA ddmm.mmmm is parsed by minmea into fixed-point {value, scale}.
 * When a receiver reports no fix, the coordinate fields are empty and
 * minmea yields scale == 0 (and rmc.valid == false). Dividing by such a
 * scale traps on MIPS (break 7), so callers must reject it first.
 */

#ifndef MODGPS_FIX_H
#define MODGPS_FIX_H

#include <stdbool.h>
#include <stdint.h>

static inline bool modgps_coord_to_degrees(bool valid, int32_t value, int32_t scale, double *out) {
    if (!valid || scale <= 0) {
        return false;
    }
    int32_t temp = value / scale / 100;
    *out = temp + (double)(value - temp * scale * 100) / scale / 60.0;
    return true;
}

/* Проверяет и преобразует пару координат; при ошибке lat_out и lon_out не трогает. */
static inline bool modgps_fix_to_degrees(bool valid,
        int32_t lat_value, int32_t lat_scale,
        int32_t lon_value, int32_t lon_scale,
        double *lat_out, double *lon_out) {
    double lat;
    double lon;
    if (!modgps_coord_to_degrees(valid, lat_value, lat_scale, &lat) ||
        !modgps_coord_to_degrees(valid, lon_value, lon_scale, &lon)) {
        return false;
    }
    *lat_out = lat;
    *lon_out = lon;
    return true;
}

#endif
