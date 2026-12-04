#pragma once
#include <stddef.h>

// Looks up aircraft type (e.g. "Airbus A320 214") from an ICAO24 hex code
// using the free adsbdb.com API. Results are cached, lookups run in a
// background task so the UI never blocks.

typedef void (*AircraftTypeUpdatedCb)(void);

// Call once after Wi-Fi is up. `onUpdated` is called from the lookup task
// whenever a result arrives (take the LVGL lock inside it before touching UI).
void AircraftType_Init(AircraftTypeUpdatedCb onUpdated);

// Copies the text to show for this aircraft into `out`.
// If it isn't known yet, writes "Looking up..." and queues a lookup.
void AircraftType_Get(const char *icao24, char *out, size_t outLen);
