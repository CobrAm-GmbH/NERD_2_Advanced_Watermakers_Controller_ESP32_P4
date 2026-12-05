#include "nerd_valve_client.h"
#include "nerd_http_worker.h"

#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "cJSON.h"

#define VALVE_BASE "http://192.168.0.82"
#define VALVE_STATUS VALVE_BASE "/status"
#define MAX_COMMAND_STEPS 800

static nerd_valve_status_t status_cache = {0};
static SemaphoreHandle_t status_mutex;

static bool get_bool(const cJSON *root, const char *key, bool fallback)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);
    return cJSON_IsBool(item) ? cJSON_IsTrue(item) : fallback;
}

static double get_num(const cJSON *root, const char *key, double fallback)
{
    const cJSON *item = cJSON_GetObjectItemCaseSensitive(root, key);
    return cJSON_IsNumber(item) ? item->valuedouble : fallback;
}

static esp_err_t valve_cb(
    int http_status,
    const char *body,
    size_t len,
    void *ctx
)
{
    (void)len;
    (void)ctx;

    if(http_status != 200 || !body) {
        if(status_mutex &&
           xSemaphoreTake(status_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            status_cache.online = false;
            xSemaphoreGive(status_mutex);
        }
        return ESP_FAIL;
    }

    cJSON *root = cJSON_Parse(body);
    if(!root)
        return ESP_ERR_INVALID_RESPONSE;

    nerd_valve_status_t next = {
        .online = true,
        .homed = get_bool(root, "homed", false),
        .tmc_uart_ok = get_bool(root, "tmc_uart", false),
        .moving = get_bool(root, "moving", false),
        .turns = (float)get_num(root, "turns", 0.0),
        .max_turns = (float)get_num(root, "max_turns", 0.0),
        .current_steps = (int32_t)get_num(root, "current_steps", 0.0),
        .speed_delay_us =
            (uint16_t)get_num(root, "speed_delay_us", 0.0)
    };

    if(status_mutex &&
       xSemaphoreTake(status_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        status_cache = next;
        xSemaphoreGive(status_mutex);
    }

    cJSON_Delete(root);
    return ESP_OK;
}

static esp_err_t pressure_cb(
    int http_status,
    const char *body,
    size_t len,
    void *ctx
)
{
    (void)body;
    (void)len;
    (void)ctx;

    return http_status == 200 ? ESP_OK : ESP_FAIL;
}

static bool submit(const char *url)
{
    return nerd_http_worker_submit_get(
        url,
        NERD_HTTP_PRIORITY_HIGH,
        valve_cb,
        NULL
    );
}

bool nerd_valve_client_move_open_steps(uint32_t steps)
{
    if(steps < 1 || steps > MAX_COMMAND_STEPS)
        return false;

    char url[128];
    snprintf(url, sizeof(url),
             VALVE_BASE "/move/open?steps=%lu",
             (unsigned long)steps);

    return submit(url);
}

bool nerd_valve_client_move_close_steps(uint32_t steps)
{
    if(steps < 1 || steps > MAX_COMMAND_STEPS)
        return false;

    char url[128];
    snprintf(url, sizeof(url),
             VALVE_BASE "/move/close?steps=%lu",
             (unsigned long)steps);

    return submit(url);
}

bool nerd_valve_client_set_speed(nerd_valve_speed_t speed)
{
    const char *path = NULL;

    switch(speed) {
        case NERD_VALVE_SPEED_LOW:  path = "/speed/low";  break;
        case NERD_VALVE_SPEED_MID:  path = "/speed/mid";  break;
        case NERD_VALVE_SPEED_HIGH: path = "/speed/high"; break;
        default: return false;
    }

    char url[96];
    snprintf(url, sizeof(url), VALVE_BASE "%s", path);
    return submit(url);
}

bool nerd_valve_client_set_pressure(float pressure_bar, bool valid)
{
    /*
     * Invalid pressure is deliberately not sent.
     * The Valve Node expires the last report after 5 seconds and then
     * re-enables StallGuard automatically.
     */
    if(!valid)
        return false;

    if(pressure_bar < 0.0f)
        pressure_bar = 0.0f;

    if(pressure_bar > 100.0f)
        pressure_bar = 100.0f;

    char url[128];

    snprintf(
        url,
        sizeof(url),
        VALVE_BASE "/pressure?bar=%.1f",
        pressure_bar
    );

    return nerd_http_worker_submit_get(
        url,
        NERD_HTTP_PRIORITY_HIGH,
        pressure_cb,
        NULL
    );
}

bool nerd_valve_client_home_open(void)
{
    return submit(VALVE_BASE "/home_open");
}

bool nerd_valve_client_request_status(void)
{
    return submit(VALVE_STATUS);
}

nerd_valve_status_t nerd_valve_client_get_status(void)
{
    nerd_valve_status_t copy = {0};

    if(status_mutex &&
       xSemaphoreTake(status_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        copy = status_cache;
        xSemaphoreGive(status_mutex);
    }

    return copy;
}

esp_err_t nerd_valve_client_init(void)
{
    if(!status_mutex)
        status_mutex = xSemaphoreCreateMutex();

    if(!status_mutex)
        return ESP_ERR_NO_MEM;

    const nerd_http_poll_job_t job = {
        .name = "valve",
        .url = VALVE_STATUS,
        .interval_ms = 1000,
        .priority = NERD_HTTP_PRIORITY_NORMAL,
        .callback = valve_cb,
        .ctx = NULL
    };

    return nerd_http_worker_register_poll(&job);
}
