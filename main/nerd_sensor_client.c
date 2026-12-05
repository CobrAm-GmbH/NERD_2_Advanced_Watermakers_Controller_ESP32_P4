#include "nerd_sensor_client.h"
#include "nerd_http_worker.h"

#include <stdbool.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "cJSON.h"

#include "bsp/esp-bsp.h"
#include "ui_logic.h"

#define SENSOR_URL "http://192.168.0.81/status"
#define SENSOR_POLL_INTERVAL_MS 1000
#define SENSOR_OFFLINE_THRESHOLD 3

#define TDS_MAX_VOLTAGE 2.3f
#define TDS_MAX_PPM 999.0f
#define TDS_CORRECTION_FACTOR 1.000f

#define PRESSURE_SENSOR_MAX_VOLTAGE 5.0f
#define PRESSURE_SENSOR_MAX_BAR 100.0f
#define PRESSURE_DIVIDER_TOP_OHM 10000.0f
#define PRESSURE_DIVIDER_BOTTOM_OHM 22000.0f
#define PRESSURE_CORRECTION_FACTOR 1.077f

static const char *TAG = "NERD_SENSOR_CLIENT";
static int consecutive_errors = 0;

typedef struct {
    float feed_water_c;
    bool feed_water_valid;

    float hp_pump_c;
    bool hp_pump_valid;

    float feed_pump_c;
    bool feed_pump_valid;

    float hp_relay_c;
    bool hp_relay_valid;

    float relays_box_c;
    bool relays_box_valid;
} sensor_temperature_values_t;

static int tds_voltage_to_ppm(float voltage)
{
    if(voltage <= 0.0f) return 0;

    float ppm =
        (voltage / TDS_MAX_VOLTAGE) *
        TDS_MAX_PPM *
        TDS_CORRECTION_FACTOR;

    if(ppm < 0.0f) ppm = 0.0f;
    if(ppm > TDS_MAX_PPM) ppm = TDS_MAX_PPM;

    return (int)(ppm + 0.5f);
}

static float pressure_voltage_to_bar(float gpio_voltage)
{
    if(gpio_voltage <= 0.0f) return 0.0f;

    const float divider_ratio =
        PRESSURE_DIVIDER_BOTTOM_OHM /
        (PRESSURE_DIVIDER_TOP_OHM + PRESSURE_DIVIDER_BOTTOM_OHM);

    float sensor_voltage = gpio_voltage / divider_ratio;

    float pressure_bar =
        (sensor_voltage / PRESSURE_SENSOR_MAX_VOLTAGE) *
        PRESSURE_SENSOR_MAX_BAR *
        PRESSURE_CORRECTION_FACTOR;

    if(pressure_bar < 0.0f) pressure_bar = 0.0f;
    if(pressure_bar > PRESSURE_SENSOR_MAX_BAR)
        pressure_bar = PRESSURE_SENSOR_MAX_BAR;

    return pressure_bar;
}

static void update_sensor_ui(
    int tds_ppm,
    float pressure_bar,
    float flow_hz,
    bool valid,
    const sensor_temperature_values_t *temperatures
)
{
    esp_err_t err = bsp_display_lock(5000);

    if(err == ESP_OK) {
        ui_logic_set_tds(tds_ppm, valid);
        ui_logic_set_pressure(pressure_bar, valid);
        ui_logic_set_flow_hz(flow_hz, valid);

        if(valid && temperatures) {
            ui_logic_set_temperatures(
                temperatures->feed_water_c,
                temperatures->feed_water_valid,
                temperatures->hp_pump_c,
                temperatures->hp_pump_valid,
                temperatures->feed_pump_c,
                temperatures->feed_pump_valid,
                temperatures->hp_relay_c,
                temperatures->hp_relay_valid,
                temperatures->relays_box_c,
                temperatures->relays_box_valid
            );
        } else {
            ui_logic_set_temperatures(
                0.0f, false,
                0.0f, false,
                0.0f, false,
                0.0f, false,
                0.0f, false
            );
        }

        bsp_display_unlock();
    } else {
        ESP_LOGW(
            TAG,
            "Could not obtain display lock: %s",
            esp_err_to_name(err)
        );
    }
}

static void parse_temperature_item(
    const cJSON *item,
    sensor_temperature_values_t *temperatures
)
{
    if(!cJSON_IsObject(item) || !temperatures)
        return;

    const cJSON *name =
        cJSON_GetObjectItemCaseSensitive(item, "name");
    const cJSON *celsius =
        cJSON_GetObjectItemCaseSensitive(item, "c");
    const cJSON *valid =
        cJSON_GetObjectItemCaseSensitive(item, "valid");

    if(!cJSON_IsString(name) ||
       !name->valuestring ||
       !cJSON_IsNumber(celsius) ||
       !cJSON_IsBool(valid)) {
        return;
    }

    float value = (float)celsius->valuedouble;
    bool is_valid = cJSON_IsTrue(valid);

    if(strcmp(name->valuestring, "feed_water_temp") == 0) {
        temperatures->feed_water_c = value;
        temperatures->feed_water_valid = is_valid;
    } else if(strcmp(name->valuestring, "hp_pump_temp") == 0) {
        temperatures->hp_pump_c = value;
        temperatures->hp_pump_valid = is_valid;
    } else if(strcmp(name->valuestring, "feed_pump_temp") == 0) {
        temperatures->feed_pump_c = value;
        temperatures->feed_pump_valid = is_valid;
    } else if(strcmp(name->valuestring, "hp_relay_temp") == 0) {
        temperatures->hp_relay_c = value;
        temperatures->hp_relay_valid = is_valid;
    } else if(strcmp(name->valuestring, "relays_box_temp") == 0) {
        temperatures->relays_box_c = value;
        temperatures->relays_box_valid = is_valid;
    }
}

static bool parse_sensor_values(
    const char *json_text,
    float *tds_voltage,
    float *pressure_voltage,
    float *flow_hz,
    sensor_temperature_values_t *temperatures
)
{
    if(!json_text ||
       !tds_voltage ||
       !pressure_voltage ||
       !flow_hz ||
       !temperatures) {
        return false;
    }

    memset(temperatures, 0, sizeof(*temperatures));

    cJSON *root = cJSON_Parse(json_text);
    if(!root)
        return false;

    const cJSON *node =
        cJSON_GetObjectItemCaseSensitive(root, "node");
    const cJSON *type =
        cJSON_GetObjectItemCaseSensitive(root, "type");
    const cJSON *ok =
        cJSON_GetObjectItemCaseSensitive(root, "ok");
    const cJSON *eth =
        cJSON_GetObjectItemCaseSensitive(root, "eth");
    const cJSON *tds =
        cJSON_GetObjectItemCaseSensitive(root, "tds_voltage");
    const cJSON *pressure =
        cJSON_GetObjectItemCaseSensitive(root, "pressure_voltage");
    const cJSON *flow =
        cJSON_GetObjectItemCaseSensitive(root, "flow_hz");
    const cJSON *temperature_array =
        cJSON_GetObjectItemCaseSensitive(root, "temperatures");

    bool valid =
        cJSON_IsString(node) &&
        node->valuestring &&
        strcmp(node->valuestring, "nerd-s3-sensor-node-2") == 0 &&
        cJSON_IsString(type) &&
        type->valuestring &&
        strcmp(type->valuestring, "sensor") == 0 &&
        cJSON_IsBool(ok) &&
        cJSON_IsTrue(ok) &&
        cJSON_IsBool(eth) &&
        cJSON_IsTrue(eth) &&
        cJSON_IsNumber(tds) &&
        cJSON_IsNumber(pressure) &&
        cJSON_IsNumber(flow);

    if(valid) {
        *tds_voltage = (float)tds->valuedouble;
        *pressure_voltage = (float)pressure->valuedouble;
        *flow_hz = (float)flow->valuedouble;

        /*
         * Temperature entries are matched by their stable "name" field,
         * not by array position. This keeps the protocol robust if the
         * Sensor Node changes the order of the entries.
         */
        if(cJSON_IsArray(temperature_array)) {
            const cJSON *item = NULL;

            cJSON_ArrayForEach(item, temperature_array) {
                parse_temperature_item(item, temperatures);
            }
        }
    }

    cJSON_Delete(root);
    return valid;
}

static esp_err_t sensor_response_cb(
    int http_status,
    const char *body,
    size_t body_len,
    void *ctx
)
{
    (void)body_len;
    (void)ctx;

    if(http_status != 200 || !body) {
        consecutive_errors++;

        if(consecutive_errors >= SENSOR_OFFLINE_THRESHOLD)
            update_sensor_ui(0, 0.0f, 0.0f, false, NULL);

        return ESP_FAIL;
    }

    float tds_voltage = 0.0f;
    float pressure_voltage = 0.0f;
    float flow_hz = 0.0f;
    sensor_temperature_values_t temperatures = {0};

    if(!parse_sensor_values(
        body,
        &tds_voltage,
        &pressure_voltage,
        &flow_hz,
        &temperatures
    )) {
        consecutive_errors++;

        ESP_LOGW(TAG, "Sensor JSON missing or invalid: %s", body);

        if(consecutive_errors >= SENSOR_OFFLINE_THRESHOLD)
            update_sensor_ui(0, 0.0f, 0.0f, false, NULL);

        return ESP_ERR_INVALID_RESPONSE;
    }

    int tds_ppm = tds_voltage_to_ppm(tds_voltage);
    float pressure_bar = pressure_voltage_to_bar(pressure_voltage);

    consecutive_errors = 0;

    ESP_LOGI(
        TAG,
        "FLOW=%.2f Hz | TDS raw=%.3f V -> %d ppm | "
        "PRESS raw=%.3f V -> %.1f bar | "
        "TEMP FW=%.2f HP=%.2f FP=%.2f HPR=%.2f BOX=%.2f",
        flow_hz,
        tds_voltage,
        tds_ppm,
        pressure_voltage,
        pressure_bar,
        temperatures.feed_water_c,
        temperatures.hp_pump_c,
        temperatures.feed_pump_c,
        temperatures.hp_relay_c,
        temperatures.relays_box_c
    );

    update_sensor_ui(
        tds_ppm,
        pressure_bar,
        flow_hz,
        true,
        &temperatures
    );

    return ESP_OK;
}

esp_err_t nerd_sensor_client_init(void)
{
    const nerd_http_poll_job_t job = {
        .name = "sensor",
        .url = SENSOR_URL,
        .interval_ms = SENSOR_POLL_INTERVAL_MS,
        .priority = NERD_HTTP_PRIORITY_NORMAL,
        .callback = sensor_response_cb,
        .ctx = NULL
    };

    ESP_LOGI(TAG, "Registering Sensor Node polling: %s", SENSOR_URL);

    return nerd_http_worker_register_poll(&job);
}
