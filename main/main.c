#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bsp/esp-bsp.h"
#include "bsp/display.h"
#include "bsp_board_extra.h"

#include "ui.h"

#include "ethernet_manager.h"
#include "nerd_http_worker.h"
#include "nerd_sensor_client.h"
#include "nerd_valve_client.h"
#include "nerd_m31.h"

void app_main(void)
{
    /*
     * Allow the MIPI display and GT911 touch controller power rails
     * to stabilize before BSP initialization.
     */
    vTaskDelay(pdMS_TO_TICKS(500));

    bsp_display_cfg_t cfg = {
        .lv_adapter_cfg = ESP_LV_ADAPTER_DEFAULT_CONFIG(),
        .rotation = ESP_LV_ADAPTER_ROTATE_90,
        .tear_avoid_mode = ESP_LV_ADAPTER_TEAR_AVOID_MODE_TRIPLE_PARTIAL,
        .touch_flags = {
            .swap_xy = 1,
            .mirror_x = 1,
            .mirror_y = 0,
        },
    };

    bsp_display_start_with_config(&cfg);
    bsp_display_backlight_on();

    ethernet_manager_start();
    nerd_m31_start();

    bsp_display_lock(-1);
    ui_init();
    bsp_display_unlock();

    ESP_ERROR_CHECK(nerd_http_worker_start());
    ESP_ERROR_CHECK(nerd_sensor_client_init());
    ESP_ERROR_CHECK(nerd_valve_client_init());

    while(true)
        vTaskDelay(pdMS_TO_TICKS(1000));
}
