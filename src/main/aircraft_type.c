#include "aircraft_type.h"

#include <ctype.h>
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
#define CACHE_SIZE 64
#define TEXT_LEN 48
#define RESP_BUF_LEN 2048

typedef enum { ENTRY_EMPTY, ENTRY_PENDING, ENTRY_DONE } EntryState;

typedef struct {
    char icao[8];
    char text[TEXT_LEN];
    EntryState state;
    uint32_t lastUsed;
} CacheEntry;

// Kept in external PSRAM so the fast internal RAM stays free for Wi-Fi/TLS
static CacheEntry *sCache;
static uint32_t sTick;
static SemaphoreHandle_t sLock;
static QueueHandle_t sQueue;
static AircraftTypeUpdatedCb sOnUpdated;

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

static void set_result(const char *icao, const char *text, bool keep)
{
    xSemaphoreTake(sLock, portMAX_DELAY);
    CacheEntry *e = find_entry(icao);
    if (e) {
        if (keep) {
            strlcpy(e->text, text, sizeof(e->text));
            e->state = ENTRY_DONE;
        } else {
            e->state = ENTRY_EMPTY;  // network error: allow a retry later
        }
    }
    xSemaphoreGive(sLock);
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

static void lookup_one(const char *icao)
{
    static char *buf;  // only used by the single lookup task (PSRAM)
    if (!buf) buf = heap_caps_malloc(RESP_BUF_LEN, MALLOC_CAP_SPIRAM);
    if (!buf) return;
    char url[80];
    snprintf(url, sizeof(url), "https://api.adsbdb.com/v0/aircraft/%s", icao);

    int status = fetch(url, buf, RESP_BUF_LEN);
    if (status == 404) {
        set_result(icao, "Unknown type", true);
        return;
    }
    if (status != 200) {
        ESP_LOGW(TAG, "lookup %s failed (status %d)", icao, status);
        set_result(icao, "", false);
        return;
    }

    char text[TEXT_LEN] = "Unknown type";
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
    }
    cJSON_Delete(root);

    set_result(icao, text, true);
}

static void lookup_task(void *arg)
{
    char icao[8];
    for (;;) {
        if (xQueueReceive(sQueue, icao, portMAX_DELAY) == pdTRUE) {
            lookup_one(icao);
            if (sOnUpdated) sOnUpdated();
            vTaskDelay(pdMS_TO_TICKS(250));  // be polite to the free API
        }
    }
}

// ---- public API -------------------------------------------------------------

void AircraftType_Init(AircraftTypeUpdatedCb onUpdated)
{
    sOnUpdated = onUpdated;
    sLock = xSemaphoreCreateMutex();
    sQueue = xQueueCreate(8, sizeof(char[8]));
    sCache = heap_caps_calloc(CACHE_SIZE, sizeof(CacheEntry), MALLOC_CAP_SPIRAM);

    // Task stack lives in PSRAM; only the small task control block is internal
    static StaticTask_t tcb;
    const uint32_t stackSize = 6144;
    StackType_t *stack = heap_caps_malloc(stackSize, MALLOC_CAP_SPIRAM);
    if (!sCache || !stack) {
        ESP_LOGW(TAG, "not enough PSRAM, aircraft type lookup disabled");
        return;
    }
    xTaskCreateStatic(lookup_task, "ac_type", stackSize, NULL, 3, stack, &tcb);
}

void AircraftType_Get(const char *icao24, char *out, size_t outLen)
{
    char icao[8];
    size_t i = 0;
    for (; icao24 && icao24[i] && i < sizeof(icao) - 1; i++) {
        icao[i] = (char)tolower((unsigned char)icao24[i]);
    }
    icao[i] = '\0';
    if (i == 0) {
        strlcpy(out, "Unknown type", outLen);
        return;
    }

    if (!sCache) {
        strlcpy(out, "Unknown type", outLen);
        return;
    }

    xSemaphoreTake(sLock, portMAX_DELAY);
    CacheEntry *e = find_entry(icao);
    if (e) {
        e->lastUsed = ++sTick;
        strlcpy(out, e->state == ENTRY_DONE ? e->text : "Looking up...", outLen);
    } else {
        e = alloc_entry();
        if (e && xQueueSend(sQueue, icao, 0) == pdTRUE) {
            strlcpy(e->icao, icao, sizeof(e->icao));
            e->state = ENTRY_PENDING;
            e->lastUsed = ++sTick;
        }
        strlcpy(out, "Looking up...", outLen);
    }
    xSemaphoreGive(sLock);
}
