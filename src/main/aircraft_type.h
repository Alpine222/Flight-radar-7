#pragma once
#include <stddef.h>

// Looks up aircraft type (e.g. "Airbus A320 214") from an ICAO24 hex code
// using the free adsbdb.com API. Results are cached, lookups run in a
// background task so the UI never blocks.

typedef void (*AircraftTypeUpdatedCb)(void);

// Call once at start-up. `onUpdated` is called from the lookup task
// whenever a result arrives (take the LVGL lock inside it before touching UI).
void AircraftType_Init(AircraftTypeUpdatedCb onUpdated);

// Copies the text to show for this aircraft into `out`.
// If it isn't known yet, writes "Looking up..." and queues a lookup.
void AircraftType_Get(const char *icao24, char *out, size_t outLen);

// Returns a size class for the radar icon, using the same numbers as
// OpenSky's category field (2 light, 4 large, 6 heavy, 7 fast,
// 8 helicopter, 9 glider). Returns 0 while unknown and queues a lookup.
int AircraftType_GetClass(const char *icao24);
