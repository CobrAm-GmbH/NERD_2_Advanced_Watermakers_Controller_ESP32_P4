#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    NERD_VALVE_SPEED_LOW = 0,
    NERD_VALVE_SPEED_MID,
    NERD_VALVE_SPEED_HIGH
} nerd_valve_speed_t;

typedef struct {
    bool online;
    bool homed;
    bool tmc_uart_ok;
    bool moving;
    float turns;
    float max_turns;
    int32_t current_steps;
    uint16_t speed_delay_us;
} nerd_valve_status_t;

esp_err_t nerd_valve_client_init(void);

bool nerd_valve_client_move_open_steps(uint32_t steps);
bool nerd_valve_client_move_close_steps(uint32_t steps);
bool nerd_valve_client_set_speed(nerd_valve_speed_t speed);
bool nerd_valve_client_set_pressure(float pressure_bar, bool valid);
bool nerd_valve_client_home_open(void);
bool nerd_valve_client_request_status(void);

nerd_valve_status_t nerd_valve_client_get_status(void);
