#include <math.h>
#include <stdio.h>
#include "modgps_fix.h"

static int failures = 0;

static void check(const char *name, bool cond) {
    printf("%s - %s\n", cond ? "ok" : "FAIL", name);
    if (!cond) {
        failures++;
    }
}

int main(void) {
    double deg = 123.0;
    double lat = 123.0;
    double lon = 456.0;

    // No-fix RMC: minmea produces value=0, scale=0 -> must not divide.
    check("zero scale rejected", !modgps_coord_to_degrees(true, 0, 0, &deg));
    check("zero scale keeps output untouched", deg == 123.0);
    check("invalid RMC rejected", !modgps_coord_to_degrees(false, 56293160, 10000, &deg));
    check("negative scale rejected", !modgps_coord_to_degrees(true, 56293160, -10000, &deg));
    check("zero scale with non-zero value rejected", !modgps_coord_to_degrees(true, 12345, 0, &deg));

    check("north latitude", modgps_coord_to_degrees(true, 56293160, 10000, &deg) &&
          fabs(deg - 56.4886) < 1e-9);
    check("east longitude", modgps_coord_to_degrees(true, 84571320, 10000, &deg) &&
          fabs(deg - 84.9522) < 1e-9);
    check("south latitude", modgps_coord_to_degrees(true, -56293160, 10000, &deg) &&
          fabs(deg + 56.4886) < 1e-9);
    check("west longitude", modgps_coord_to_degrees(true, -84571320, 10000, &deg) &&
          fabs(deg + 84.9522) < 1e-9);
    check("integer degree", modgps_coord_to_degrees(true, 56000000, 10000, &deg) &&
          fabs(deg - 56.0) < 1e-9);
    check("scale one", modgps_coord_to_degrees(true, 5600, 1, &deg) &&
          fabs(deg - 56.0) < 1e-9);

    // Пара координат: любая невалидная/пустая координата отменяет фикс.
    check("pair rejects empty latitude",
          !modgps_fix_to_degrees(true, 0, 0, 84571320, 10000, &lat, &lon) &&
          lat == 123.0 && lon == 456.0);
    check("pair rejects empty longitude",
          !modgps_fix_to_degrees(true, 56293160, 10000, 0, 0, &lat, &lon) &&
          lat == 123.0 && lon == 456.0);
    check("pair rejects invalid RMC",
          !modgps_fix_to_degrees(false, 56293160, 10000, 84571320, 10000, &lat, &lon) &&
          lat == 123.0 && lon == 456.0);
    check("pair valid fix", modgps_fix_to_degrees(true, 56293160, 10000, 84571320, 10000, &lat, &lon) &&
          fabs(lat - 56.4886) < 1e-9 && fabs(lon - 84.9522) < 1e-9);

    if (failures) {
        printf("FAILED: %d\n", failures);
        return 1;
    }
    printf("OK: modgps fix conversion\n");
    return 0;
}
