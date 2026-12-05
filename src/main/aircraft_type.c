#include "aircraft_type.h"

#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define TAG "ac_type"
#define CACHE_SIZE 256
#define QUEUE_LEN 64
#define TEXT_LEN 48
#define RESP_BUF_LEN 2048

typedef enum { ENTRY_EMPTY, ENTRY_PENDING, ENTRY_DONE } EntryState;

typedef struct {
    char icao[8];
    char text[TEXT_LEN];
    int8_t cls;  // OpenSky-style category number, 0 = unknown
    EntryState state;
    uint32_t lastUsed;
} CacheEntry;

// Kept in external PSRAM so the fast internal RAM stays free for Wi-Fi/TLS
static CacheEntry *sCache;
static uint32_t sTick;
static SemaphoreHandle_t sLock;
static QueueHandle_t sQueue;
static AircraftTypeUpdatedCb sOnUpdated;

// ---- size class from the aircraft model -------------------------------------

// Entries ending in '$' must match exactly; others match as a prefix
static bool starts_with_any(const char *s, const char *const *list)
{
    for (; *list; list++) {
        size_t n = strlen(*list);
        if ((*list)[n - 1] == '$') {
            if (strlen(s) == n - 1 && strncmp(s, *list, n - 1) == 0) return true;
        } else if (strncmp(s, *list, n) == 0) {
            return true;
        }
    }
    return false;
}

static bool contains_any(const char *s, const char *const *list)
{
    for (; *list; list++) {
        if (strstr(s, *list)) return true;
    }
    return false;
}

// code = ICAO type designator (e.g. "B738"), manu = manufacturer name
static int class_from_model(const char *code, const char *manu)
{
    static const char *const heliMakers[] = {
        "Helicopter", "Robinson", "Bell ", "Sikorsky", "Eurocopter", "Agusta",
        "Hughes", "Enstrom", "Kaman", "Bell Textron", NULL};
    static const char *const heliCodes[] = {
        "R22", "R44", "R66", "EC2", "EC3", "EC4", "EC5", "EC7", "H160", "B06",
        "B40", "B41", "B42", "B43", "B50", "B21", "S76", "S92", "S61", "A109",
        "A119", "A139", "A169", "A189", "AS32", "AS35", "AS50", "AS55", "AS65",
        "BK17", "UH1", "H60", "H47", "H64", "MD52", "MD60", "EN28", "EN48",
        "S300", "H500", "MI8", "MI17", NULL};
    static const char *const gliderMakers[] = {
        "Schleicher", "Schempp", "DG Flug", "Glaser", "Rolladen", "Stemme",
        NULL};
    static const char *const heavyCodes[] = {
        "B74", "B76", "B77", "B78", "A30", "A33", "A34", "A35", "A38", "MD11",
        "DC10", "C5M$", "C17$", "A124", "A225", "IL76", "IL96", "A400", "K35",
        "KC10", "B52$", "E3CF$", "E3TF$", "E6$", NULL};
    static const char *const largeCodes[] = {
        "A31", "A32", "A20N$", "A21N$", "BCS", "B71", "B72", "B73", "B37", "B38",
        "B39", "B3X", "B75", "E17",
        "E19", "E29", "E75", "CRJ", "DH8", "AT4", "AT7", "MD8", "MD9", "B46",
        "F100", "F70", "SU95", "C130", "C30J", "P8", "A3ST", NULL};
    static const char *const fastCodes[] = {
        "F15", "F16", "F18", "F22", "F35", "FA18", "T38", "T45", "A10$", "EUFI",
        "TOR$", "HAWK", "B1$", "B2$", "F5$", "F14$", NULL};

    if (!code) code = "";
    if (!manu) manu = "";

    if (contains_any(manu, heliMakers) || starts_with_any(code, heliCodes))
        return 8;  // helicopter
    if (strcmp(code, "GLID") == 0 || contains_any(manu, gliderMakers))
        return 9;  // glider
    if (starts_with_any(code, heavyCodes))
        return 6;  // heavy
    if (starts_with_any(code, largeCodes))
        return 4;  // airliner
    if (starts_with_any(code, fastCodes))
        return 7;  // fast / military jet
    if (code[0] || manu[0])
        return 2;  // anything else we know about: light / small
    return 0;
}

// ---- cache helpers (call with sLock held) ---------------------------------

static CacheEntry *find_entry(const char *icao)
{
    for (int i = 0; i < CACHE_SIZE; i++) {
        if (sCache[i].state != ENTRY_EMPTY && strcmp(sCache[i].icao, icao) == 0) {
            return &sCache[i];
        }
    }
    return NULL;
}

static CacheEntry *alloc_entry(void)
{
    CacheEntry *oldest = NULL;
    for (int i = 0; i < CACHE_SIZE; i++) {
        if (sCache[i].state == ENTRY_EMPTY) return &sCache[i];
        if (sCache[i].state == ENTRY_DONE &&
            (!oldest || sCache[i].lastUsed < oldest->lastUsed)) {
            oldest = &sCache[i];
        }
    }
    return oldest;  // NULL only if every slot is pending
}

static void set_result(const char *icao, const char *text, int cls, bool keep)
{
    xSemaphoreTake(sLock, portMAX_DELAY);
    CacheEntry *e = find_entry(icao);
    if (e) {
        if (keep) {
            strlcpy(e->text, text, sizeof(e->text));
            e->cls = (int8_t)cls;
            e->state = ENTRY_DONE;
        } else {
            e->state = ENTRY_EMPTY;  // network error: allow a retry later
        }
    }
    xSemaphoreGive(sLock);
}

// Normalises the code to lower case; returns false if it's empty
static bool normalise(const char *icao24, char icao[8])
{
    size_t i = 0;
    for (; icao24 && icao24[i] && i < 7; i++) {
        icao[i] = (char)tolower((unsigned char)icao24[i]);
    }
    icao[i] = '\0';
    return i > 0;
}

// Finds the entry, or creates one and queues a lookup. Call with sLock held.
static CacheEntry *find_or_queue(const char *icao)
{
    CacheEntry *e = find_entry(icao);
    if (e) {
        e->lastUsed = ++sTick;
        return e;
    }
    e = alloc_entry();
    if (e && xQueueSend(sQueue, icao, 0) == pdTRUE) {
        strlcpy(e->icao, icao, sizeof(e->icao));
        e->text[0] = '\0';
        e->cls = 0;
        e->state = ENTRY_PENDING;
        e->lastUsed = ++sTick;
        return e;
    }
    return NULL;  // queue full: we'll try again on the next refresh
}

// ---- HTTP lookup ------------------------------------------------------------

// Returns HTTP status (200, 404, ...) or -1 on network error.
static int fetch(const char *url, char *buf, size_t bufLen)
{
    esp_http_client_config_t cfg = {
        .url = url,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = 8000,
    };
    esp_http_client_handle_t c = esp_http_client_init(&cfg);
    if (!c) return -1;

    int status = -1;
    if (esp_http_client_open(c, 0) == ESP_OK) {
        esp_http_client_fetch_headers(c);
        status = esp_http_client_get_status_code(c);
        int total = 0, n;
        while (total < (int)bufLen - 1 &&
               (n = esp_http_client_read(c, buf + total, bufLen - 1 - total)) > 0) {
            total += n;
        }
        buf[total] = '\0';
    }
    esp_http_client_close(c);
    esp_http_client_cleanup(c);
    return status;
}

static const char *json_str(const cJSON *obj, const char *key)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(obj, key);
    return (cJSON_IsString(v) && v->valuestring[0]) ? v->valuestring : NULL;
}

// Returns false if we should back off (network error or rate limited)
static bool lookup_one(const char *icao)
{
    static char *buf;  // only used by the single lookup task (PSRAM)
    if (!buf) buf = heap_caps_malloc(RESP_BUF_LEN, MALLOC_CAP_SPIRAM);
    if (!buf) return false;

    char url[80];
    snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/aircraft/%s", icao);

    int status = fetch(url, buf, RESP_BUF_LEN);
    if (status == 404) {
        set_result(icao, "Unknown type", 0, true);
        return true;
    }
    if (status != 200) {
        ESP_LOGW(TAG, "lookup %s failed (status %d)", icao, status);
        set_result(icao, "", 0, false);
        return false;
    }

    char text[TEXT_LEN] = "Unknown type";
    int cls = 0;
    cJSON *root = cJSON_Parse(buf);
    const cJSON *resp = cJSON_GetObjectItemCaseSensitive(root, "response");
    const cJSON *ac = cJSON_GetObjectItemCaseSensitive(resp, "aircraft");
    if (cJSON_IsObject(ac)) {
        const char *manu = json_str(ac, "manufacturer");  // "Airbus"
        const char *type = json_str(ac, "type");          // "A320 214"
        const char *code = json_str(ac, "icao_type");     // "A320"
        if (manu && type)      snprintf(text, sizeof(text), "%s %s", manu, type);
        else if (type)         snprintf(text, sizeof(text), "%s", type);
        else if (code)         snprintf(text, sizeof(text), "%s", code);
        cls = class_from_model(code, manu);
    }
    cJSON_Delete(root);

    set_result(icao, text, cls, true);
    return true;
}

static void lookup_task(void *arg)
{
    char icao[8];
    for (;;) {
        if (xQueueReceive(sQueue, icao, portMAX_DELAY) == pdTRUE) {
            bool ok = lookup_one(icao);
            if (sOnUpdated) sOnUpdated();
            // Be polite to the free API; back off for a while after errors
            vTaskDelay(pdMS_TO_TICKS(ok ? 300 : 30000));
        }
    }
}

// ---- public API -------------------------------------------------------------

void AircraftType_Init(AircraftTypeUpdatedCb onUpdated)
{
    sOnUpdated = onUpdated;
    sLock = xSemaphoreCreateMutex();
    sQueue = xQueueCreate(QUEUE_LEN, sizeof(char[8]));
    sCache = heap_caps_calloc(CACHE_SIZE, sizeof(CacheEntry), MALLOC_CAP_SPIRAM);

    // Task stack lives in PSRAM; only the small task control block is internal
    static StaticTask_t tcb;
    const uint32_t stackSize = 6144;
    StackType_t *stack = heap_caps_malloc(stackSize, MALLOC_CAP_SPIRAM);
    if (!sCache || !stack || !sQueue) {
        ESP_LOGW(TAG, "not enough memory, aircraft type lookup disabled");
        sCache = NULL;
        return;
    }
    xTaskCreateStatic(lookup_task, "ac_type", stackSize, NULL, 3, stack, &tcb);
}

void AircraftType_Get(const char *icao24, char *out, size_t outLen)
{
    char icao[8];
    if (!sCache || !normalise(icao24, icao)) {
        strlcpy(out, "Unknown type", outLen);
        return;
    }

    xSemaphoreTake(sLock, portMAX_DELAY);
    CacheEntry *e = find_or_queue(icao);
    strlcpy(out, (e && e->state == ENTRY_DONE) ? e->text : "Looking up...", outLen);
    xSemaphoreGive(sLock);
}

int AircraftType_GetClass(const char *icao24)
{
    char icao[8];
    if (!sCache || !normalise(icao24, icao)) return 0;

    xSemaphoreTake(sLock, portMAX_DELAY);
    CacheEntry *e = find_or_queue(icao);
    int cls = (e && e->state == ENTRY_DONE) ? e->cls : 0;
    xSemaphoreGive(sLock);
    return cls;
}
