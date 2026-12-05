#include "ui.h"
#include "ui_logic.h"
#include <stdio.h>
#include <stdint.h>
#include "driver/temperature_sensor.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "nerd_m31.h"
#include "nerd_valve_client.h"

extern lv_obj_t * ui_main_screen_label_valve_top;

#define VALVE_TOP_LABEL_ALT_MS 1000U

static bool feed_pump_on = false;
static bool hp_pump_on = false;
static bool flushing_cycle_on = false;
static bool water_to_tank = true;

/*
 * Tank/Test diverting valve mode.
 *
 * Default at boot:
 *   WATER TO TANK -> M31 DO4 / coil 3 OFF
 *
 * Button cycle:
 *   WATER TO TANK -> WATER TO TEST -> AUTO DIVERT -> WATER TO TANK
 */
typedef enum
{
    DIVERT_MODE_WATER_TO_TANK = 0,
    DIVERT_MODE_WATER_TO_TEST,
    DIVERT_MODE_AUTO
} divert_mode_t;

static divert_mode_t divert_mode = DIVERT_MODE_WATER_TO_TANK;
static lv_timer_t * divert_blink_timer = NULL;
static int divert_blink_elapsed_seconds = 0;
static bool divert_blink_on = false;

#define AUTO_DIVERT_TDS_TO_TANK_PPM  490
#define AUTO_DIVERT_TDS_TO_TEST_PPM  510
#define AUTO_DIVERT_SLOW_BLINK_SEC      3
#define AUTO_DIVERT_FAST_BLINK_SEC      1

static int autom_time_minutes = 0;
static int autom_liters = 0;

static bool auto_production_on = false;
static bool start_auto_on = false;

/*
 * AUTO PRODUCTION monitors production already in progress.
 * Reaching TIME or LITERS calls the common soft AUTO STOP.
 */
static lv_timer_t * auto_production_timer = NULL;
static int auto_time_remaining_seconds = 0;
static float auto_liters_produced = 0.0f;
static bool auto_running_liters_mode = false;

static bool hp_pump_fan_on = false;
static bool auxiliary_fan_on = false;
static bool tank_2_selected = false;

static lv_timer_t * tds_buzzer_timer = NULL;
static int tds_buzzer_delay_seconds = 0;
static int tds_buzzer_pattern_phase = 0;
static bool tds_buzzer_armed = false;
static bool tds_buzzer_output_on = false;

#define TDS_BUZZER_DELAY_SECONDS 300
#define TDS_BUZZER_ON_SECONDS      1
#define TDS_BUZZER_OFF_SECONDS     2

static int pressure_preset_bar = 5;
static bool auto_pressure_on = false;

/*
 * Stage 13 - real Valve Node startup homing and conservative manual motion.
 *
 * Closing below 45 bar:
 *   repeated blocks of at most 0.50 turn while the button remains pressed.
 *
 * Closing at/above 45 bar:
 *   one small 0.05-turn impulse for each distinct press.
 *
 * Opening:
 *   repeated blocks of at most 0.50 turn while held.
 *
 * Every block is separated by a mandatory pause. The Valve Node HTTP
 * endpoint is synchronous, so completion of one block is confirmed before
 * the shared HTTP worker can execute the next command.
 */
typedef enum
{
    VALVE_STARTUP_WAITING_NODE = 0,
    VALVE_STARTUP_HOME_REQUESTED,
    VALVE_STARTUP_HOMING,
    VALVE_STARTUP_READY,
    VALVE_STARTUP_FAULT
} valve_startup_state_t;

static valve_startup_state_t valve_startup_state =
    VALVE_STARTUP_WAITING_NODE;

static lv_timer_t * valve_control_timer = NULL;
static bool valve_close_pressed = false;
static bool valve_open_pressed = false;
static bool valve_high_pressure_close_consumed = false;
static uint32_t valve_next_command_ms = 0;
static uint32_t valve_homing_started_ms = 0;
static uint32_t auto_stop_homing_started_ms = 0;
static bool valve_homing_seen_active = false;
static bool auto_stop_homing_seen_active = false;

#define VALVE_STEPS_PER_REV                 1600U
#define VALVE_MANUAL_BLOCK_STEPS             160U
#define VALVE_MANUAL_HIGH_PRESSURE_STEPS      80U
#define VALVE_MANUAL_HIGH_PRESSURE_BAR      45.0f
#define VALVE_MANUAL_MAX_TURNS               4.0f
#define VALVE_MANUAL_BLOCK_PAUSE_MS         1500U
#define VALVE_STARTUP_HOME_TIMEOUT_MS      60000U

#define AUTO_STOP_COUNTDOWN_SECONDS           30
#define AUTO_STOP_HOMING_TIMEOUT_MS        60000U

#define PRESSURE_PRESET_MIN_BAR                5
#define PRESSURE_PRESET_MAX_BAR               60


/*
 * Stage 14 - first Automatic Pressure controller.
 *
 * This is intentionally slow and conservative.
 * It never performs continuous motion. It sends one small valve pulse,
 * waits for pressure stabilization, then evaluates again.
 *
 * AUTO PRESSURE activation is bumpless:
 * when the operator switches from manual production to automatic pressure,
 * the preset is captured from the current measured pressure.
 */
typedef enum
{
    AUTO_PRESSURE_PHASE_OFF = 0,
    AUTO_PRESSURE_PHASE_STABILIZING,
    AUTO_PRESSURE_PHASE_HOLD
} auto_pressure_phase_t;

static auto_pressure_phase_t auto_pressure_phase = AUTO_PRESSURE_PHASE_OFF;
static uint32_t auto_pressure_next_action_ms = 0;

#define AUTO_PRESSURE_DEADBAND_BAR             1.0f
#define AUTO_PRESSURE_PULSE_STEPS               40U
#define AUTO_PRESSURE_INITIAL_STABILIZE_MS    3000U
#define AUTO_PRESSURE_AFTER_MOVE_PAUSE_MS     3000U
#define AUTO_PRESSURE_HOLD_RECHECK_MS         1000U

static float input_pressure_bar = 0.0f;
static bool input_pressure_valid = false;

static int input_tds_ppm = 0;
static bool input_tds_valid = false;

static float input_flow_hz = 0.0f;
static bool input_flow_hz_valid = false;

static float input_flow_lph = 0.0f;
static bool input_flow_valid = false;

static float temp_feed_water_c = 0.0f;
static float temp_hp_pump_c = 0.0f;
static float temp_feed_pump_c = 0.0f;
static float temp_hp_relay_c = 0.0f;
static float temp_relays_box_c = 0.0f;
static float temp_p4_cpu_c = 0.0f;

static bool temp_feed_water_valid = false;
static bool temp_hp_pump_valid = false;
static bool temp_feed_pump_valid = false;
static bool temp_hp_relay_valid = false;
static bool temp_relays_box_valid = false;
static bool temp_p4_cpu_valid = false;

static temperature_sensor_handle_t p4_temp_sensor = NULL;

static int settings_flush_runtime_index = 1;
static int settings_flow_fine_runtime_index = 3;
static int settings_flow_sensor_runtime_index = 0;
static int settings_step_speed_runtime_index = 0;

static int settings_flush_saved_index = 1;
static int settings_flow_fine_saved_index = 3;
static int settings_flow_sensor_saved_index = 0;
static int settings_step_speed_saved_index = 0;

static lv_timer_t * flushing_timer = NULL;
static int flushing_remaining_seconds = 0;

/* Persistent totals and resettable partial production logs. */
static uint64_t log_total_hp_seconds = 0;
static uint64_t log_total_water_ml = 0;
static uint64_t log_partial_hp_seconds = 0;
static uint64_t log_partial_water_ml = 0;
static uint64_t log_filters_hp_seconds = 0;

static double log_total_water_fraction_ml = 0.0;
static double log_partial_water_fraction_ml = 0.0;

static lv_timer_t * log_runtime_timer = NULL;
static int log_seconds_since_save = 0;
static bool log_previous_hp_pump_on = false;

typedef enum
{
    LOG_RESET_NONE = 0,
    LOG_RESET_HOURS,
    LOG_RESET_LITERS,
    LOG_RESET_FILTERS
} log_reset_target_t;

static log_reset_target_t log_reset_pending = LOG_RESET_NONE;
static lv_timer_t * log_reset_timer = NULL;
static int log_reset_seconds_remaining = 0;

#define LOG_SAVE_INTERVAL_SECONDS 60
#define LOG_RESET_CONFIRM_SECONDS 10

/*
 * AUTO STOP - Stage 15
 *
 * Normal soft stop now performs real S3 Valve Node homing first.
 * The 30 second countdown starts only after the valve has completed
 * open hard-stop homing and the S3 reports homed=true and moving=false.
 */
typedef enum
{
    AUTO_STOP_VISUAL_IDLE = 0,
    AUTO_STOP_VISUAL_HOMING,
    AUTO_STOP_VISUAL_COUNTDOWN,
    AUTO_STOP_VISUAL_HP_OFF,
    AUTO_STOP_VISUAL_COMPLETE,
    AUTO_STOP_VISUAL_ABORT_DELAY,
    AUTO_STOP_VISUAL_ABORT_HOMING
} auto_stop_visual_state_t;

static auto_stop_visual_state_t auto_stop_visual_state = AUTO_STOP_VISUAL_IDLE;
static lv_timer_t * auto_stop_visual_timer = NULL;
static int auto_stop_visual_countdown_seconds = 0;
static int auto_stop_visual_phase_seconds = 0;

/*
 * Overpressure protection.
 *
 * The shut-off threshold is adjustable from the Debug screen.
 * Allowed range: 10...65 bar.
 * The saved value is loaded from NVS; default is 65 bar.
 */
#define OVERPRESSURE_LIMIT_MIN_BAR      10
#define OVERPRESSURE_LIMIT_MAX_BAR      65
#define OVERPRESSURE_LIMIT_DEFAULT_BAR  65

static int overpressure_limit_runtime_bar =
    OVERPRESSURE_LIMIT_DEFAULT_BAR;

static int overpressure_limit_saved_bar =
    OVERPRESSURE_LIMIT_DEFAULT_BAR;

typedef enum
{
    OVERPRESSURE_IDLE = 0,
    OVERPRESSURE_HOMING,
    OVERPRESSURE_COMPLETE
} overpressure_state_t;

static overpressure_state_t overpressure_state = OVERPRESSURE_IDLE;
static lv_timer_t * overpressure_timer = NULL;
static int overpressure_phase_seconds = 0;
static uint32_t overpressure_homing_started_ms = 0;
static bool overpressure_homing_seen_active = false;



/*
 * M31 base digital-output map.
 *
 * DO1 / coil 0 = Feed Pump
 * DO2 / coil 1 = HP Pump
 * DO3 / coil 2 = Auxiliary 1
 * DO4 / coil 3 = Auxiliary 2
 */
#define M31_COIL_FEED_PUMP          0
#define M31_COIL_HP_PUMP            1
#define M31_COIL_FLUSH_VALVE        2
#define M31_COIL_TANK_TEST_DIVERT   3
#define M31_COIL_HP_PUMP_FAN        4
#define M31_COIL_AUXILIARY_FAN      5
#define M31_COIL_TANK_1_2_DIVERT    6
#define M31_COIL_TDS_ALARM_BUZZER   7

typedef enum
{
    DO_FEED_PUMP = 0,
    DO_HP_PUMP,
    DO_FLUSH_VALVE,
    DO_TANK_TEST_DIVERT,
    DO_HP_PUMP_FAN,
    DO_AUXILIARY_FAN,
    DO_TANK_1_2_DIVERT,
    DO_ALARM_RELAY,
    DO_COUNT
} machine_output_t;

static bool machine_outputs[DO_COUNT] = { false };


#define SETTINGS_FLUSH_MAX_INDEX       10
#define SETTINGS_FLOW_FINE_MAX_INDEX    6
#define SETTINGS_FLOW_SENSOR_MAX_INDEX  2
#define SETTINGS_STEP_SPEED_MAX_INDEX   2
/*
 * Fattori Hz -> litri/ora ricavati da test reali a 180 l/h.
 *
 * Sensor A: 312 Hz -> 180 l/h
 * Sensor B:  20 Hz -> 180 l/h
 * Sensor C:  40 Hz -> 180 l/h
 */
#define FLOW_FACTOR_SENSOR_A  0.577f
#define FLOW_FACTOR_SENSOR_B  9.0f
#define FLOW_FACTOR_SENSOR_C  4.5f

static const float flow_fine_tuning_factors[] = {
    0.85f,  // -15%
    0.90f,  // -10%
    0.95f,  //  -5%
    1.00f,  //   0%
    1.05f,  //  +5%
    1.10f,  // +10%
    1.15f   // +15%
};

static int clamp_int(int value, int min, int max)
{
    if(value < min)
        return min;

    if(value > max)
        return max;

    return value;
}


static float get_saved_flow_sensor_factor(void)
{
    switch(settings_flow_sensor_saved_index) {
        case 0:
            return FLOW_FACTOR_SENSOR_A;

        case 1:
            return FLOW_FACTOR_SENSOR_B;

        case 2:
            return FLOW_FACTOR_SENSOR_C;

        default:
            return FLOW_FACTOR_SENSOR_A;
    }
}

static float get_saved_flow_fine_tuning_factor(void)
{
    int index = clamp_int(
        settings_flow_fine_saved_index,
        0,
        SETTINGS_FLOW_FINE_MAX_INDEX
    );

    return flow_fine_tuning_factors[index];
}

static void save_settings_to_nvs(void);
static void load_settings_from_nvs(void);
static void apply_saved_settings_to_rollers(void);

static void save_logs_to_nvs(void);
static void load_logs_from_nvs(void);
static void update_log_screen_values(void);


static void set_checked(lv_obj_t * btn, bool checked)
{
    if(!btn) return;

    if(checked)
        lv_obj_add_state(btn, LV_STATE_CHECKED);
    else
        lv_obj_remove_state(btn, LV_STATE_CHECKED);
}

static void update_machine_outputs(void)
{
    machine_outputs[DO_FEED_PUMP] = feed_pump_on;
    machine_outputs[DO_HP_PUMP] = hp_pump_on;
    machine_outputs[DO_FLUSH_VALVE] = flushing_cycle_on;
    machine_outputs[DO_TANK_TEST_DIVERT] = !water_to_tank;

    machine_outputs[DO_HP_PUMP_FAN] = hp_pump_fan_on;
    machine_outputs[DO_AUXILIARY_FAN] = auxiliary_fan_on;
    machine_outputs[DO_TANK_1_2_DIVERT] = tank_2_selected;
    machine_outputs[DO_ALARM_RELAY] = tds_buzzer_output_on;

    // Future:
    // nerd_io_write_outputs(machine_outputs);
}

static void update_feed_pump_state(void)
{
    set_checked(ui_main_btn_feed_pump, feed_pump_on);
    set_checked(ui_settings_btn_feed_pump, feed_pump_on);
    set_checked(ui_autom_btn_feed_pump, feed_pump_on);
    set_checked(ui_log_btn_feed_pump, feed_pump_on);
    set_checked(ui_aux_btn_feed_pump, feed_pump_on);
}

static void update_hp_pump_state(void)
{
    set_checked(ui_main_btn_hp_pump, hp_pump_on);
    set_checked(ui_settings_btn_hp_pump, hp_pump_on);
    set_checked(ui_autom_btn_hp_pump, hp_pump_on);
    set_checked(ui_log_btn_hp_pump, hp_pump_on);
    set_checked(ui_aux_btn_hp_pump, hp_pump_on);
}

static void update_flushing_cycle_state(void)
{
    set_checked(ui_main_btn_flushing_cycle, flushing_cycle_on);
    set_checked(ui_settings_btn_flushing_cycle, flushing_cycle_on);
    set_checked(ui_autom_btn_flushing_cycle, flushing_cycle_on);
    set_checked(ui_log_btn_flushing_cycle, flushing_cycle_on);
    set_checked(ui_aux_btn_flushing_cycle, flushing_cycle_on);

    if(ui_settings_screen_label_ttg_flushing_text) {
        if(flushing_cycle_on)
            lv_obj_set_style_text_color(ui_settings_screen_label_ttg_flushing_text, lv_color_hex(0x00C853), LV_PART_MAIN | LV_STATE_DEFAULT);
        else
            lv_obj_set_style_text_color(ui_settings_screen_label_ttg_flushing_text, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_DEFAULT);
    }
}

static void auto_stop_visual_set_label(const char * text);
static bool auto_stop_visual_is_active(void);
static bool auto_stop_start(const char * source);
static void auto_stop_visual_emergency_abort(void);

static void auto_production_stop_tracking(const char * status_text);
static void update_auto_production_state(void);
static void update_start_auto_state(void);
static void update_autom_target_set_label(void);

static void update_auto_pressure_state(void);
static void update_debug_screen_text(void);

static bool valve_motion_permitted(void);
static bool valve_send_manual_move(bool closing, uint32_t steps);
static void valve_cancel_manual_hold(void);

static bool overpressure_is_active(void);
static void overpressure_trigger(void);
static void update_overpressure_limit_debug_ui(void);

static void update_water_labels(void);
static void divert_evaluate_auto(void);
static void divert_stop_blink_timer(void);
static void tds_buzzer_cancel(void);
static void tds_buzzer_evaluate(void);

static void divert_set_all_labels(const char * text)
{
    if(ui_main_label_tank_test)
        lv_label_set_text(ui_main_label_tank_test, text);

    if(ui_settings_label_tank_test)
        lv_label_set_text(ui_settings_label_tank_test, text);

    if(ui_autom_label_tank_test)
        lv_label_set_text(ui_autom_label_tank_test, text);

    if(ui_log_label_tank_test)
        lv_label_set_text(ui_log_label_tank_test, text);

    if(ui_aux_label_tank_test)
        lv_label_set_text(ui_aux_label_tank_test, text);
}

static void divert_set_all_checked(bool checked)
{
    set_checked(ui_main_btn_tank_test, checked);
    set_checked(ui_settings_btn_tank_test, checked);
    set_checked(ui_autom_btn_tank_test, checked);
    set_checked(ui_log_btn_tank_test, checked);
    set_checked(ui_aux_btn_tank_test, checked);
}

static void divert_apply_output(bool divert_to_test)
{
    bool new_water_to_tank = !divert_to_test;
    bool output_changed = water_to_tank != new_water_to_tank;

    water_to_tank = new_water_to_tank;
    update_machine_outputs();

    /*
     * Physical output:
     * M31 DO4 / coil 3 OFF = WATER TO TANK
     * M31 DO4 / coil 3 ON  = WATER TO TEST
     */
    if(output_changed) {
        nerd_m31_write_coil(
            M31_COIL_TANK_TEST_DIVERT,
            divert_to_test
        );

        printf(
            "TANK/TEST DIVERT: %s | DO4 coil 3 -> %s\n",
            divert_to_test ? "WATER TO TEST" : "WATER TO TANK",
            divert_to_test ? "ON" : "OFF"
        );
    }
}

static void update_water_labels(void)
{
    tds_buzzer_cancel();

    switch(divert_mode) {
        case DIVERT_MODE_WATER_TO_TANK:
            divert_set_all_labels("WATER\nTO TANK");
            divert_set_all_checked(false);
            break;

        case DIVERT_MODE_WATER_TO_TEST:
            divert_set_all_labels("WATER\nTO TEST");
            divert_set_all_checked(true);
            break;

        case DIVERT_MODE_AUTO:
            /*
             * In AUTO mode the physical route is represented by
             * water_to_tank, while the glow indicates that AUTO is active.
             */
            if(!input_tds_valid) {
                divert_set_all_labels(
                    divert_blink_on ? "TDS\nINVALID" : "AUTO\nDIVERT"
                );
            } else if(!water_to_tank) {
                divert_set_all_labels(
                    divert_blink_on ? "WATER\nTO TEST" : "AUTO\nDIVERT"
                );
            } else {
                divert_set_all_labels(
                    divert_blink_on ? "WATER\nTO TANK" : "AUTO\nDIVERT"
                );
            }

            divert_set_all_checked(divert_blink_on);
            break;

        default:
            divert_mode = DIVERT_MODE_WATER_TO_TANK;
            divert_set_all_labels("WATER\nTO TANK");
            divert_set_all_checked(false);
            break;
    }
}

static void divert_blink_timer_cb(lv_timer_t * timer)
{
    (void)timer;

    if(divert_mode != DIVERT_MODE_AUTO)
        return;

    divert_blink_elapsed_seconds++;

    /*
     * Slow blink while automatic routing is safely going to the tank.
     * Fast blink while diverted to test or while TDS is invalid.
     */
    int blink_period_seconds =
        (input_tds_valid && water_to_tank)
            ? AUTO_DIVERT_SLOW_BLINK_SEC
            : AUTO_DIVERT_FAST_BLINK_SEC;

    if(divert_blink_elapsed_seconds >= blink_period_seconds) {
        divert_blink_elapsed_seconds = 0;
        divert_blink_on = !divert_blink_on;
        update_water_labels();
    }
}

static void divert_start_blink_timer(void)
{
    if(divert_blink_timer) {
        lv_timer_del(divert_blink_timer);
        divert_blink_timer = NULL;
    }

    divert_blink_elapsed_seconds = 0;
    divert_blink_on = true;
    update_water_labels();

    divert_blink_timer =
        lv_timer_create(divert_blink_timer_cb, 1000, NULL);
}

static void divert_stop_blink_timer(void)
{
    if(divert_blink_timer) {
        lv_timer_del(divert_blink_timer);
        divert_blink_timer = NULL;
    }

    divert_blink_elapsed_seconds = 0;
    divert_blink_on = false;
}

static void tds_buzzer_write(bool on)
{
    if(tds_buzzer_output_on == on)
        return;

    tds_buzzer_output_on = on;
    update_machine_outputs();
    nerd_m31_write_coil(M31_COIL_TDS_ALARM_BUZZER, on);

    printf("TDS BUZZER: %s | DO8 coil 7 -> %s\n",
           on ? "SOUND" : "SILENT",
           on ? "ON" : "OFF");
}

static void tds_buzzer_cancel(void)
{
    if(tds_buzzer_timer) {
        lv_timer_del(tds_buzzer_timer);
        tds_buzzer_timer = NULL;
    }

    tds_buzzer_armed = false;
    tds_buzzer_delay_seconds = 0;
    tds_buzzer_pattern_phase = 0;
    tds_buzzer_write(false);
}

static bool tds_buzzer_anomaly_still_active(void)
{
    return divert_mode == DIVERT_MODE_AUTO &&
           input_tds_valid &&
           !water_to_tank;
}

static void tds_buzzer_timer_cb(lv_timer_t * timer)
{
    (void)timer;

    if(!tds_buzzer_anomaly_still_active()) {
        tds_buzzer_cancel();
        return;
    }

    if(tds_buzzer_delay_seconds < TDS_BUZZER_DELAY_SECONDS) {
        tds_buzzer_delay_seconds++;

        if(tds_buzzer_delay_seconds >= TDS_BUZZER_DELAY_SECONDS) {
            tds_buzzer_pattern_phase = 0;
            tds_buzzer_write(true);
            printf("TDS BUZZER: 5 minute delay elapsed\n");
        }

        return;
    }

    tds_buzzer_pattern_phase =
        (tds_buzzer_pattern_phase + 1) %
        (TDS_BUZZER_ON_SECONDS + TDS_BUZZER_OFF_SECONDS);

    tds_buzzer_write(
        tds_buzzer_pattern_phase < TDS_BUZZER_ON_SECONDS
    );
}

static void tds_buzzer_arm(void)
{
    if(tds_buzzer_armed)
        return;

    tds_buzzer_armed = true;
    tds_buzzer_delay_seconds = 0;
    tds_buzzer_pattern_phase = 0;
    tds_buzzer_write(false);

    if(tds_buzzer_timer) {
        lv_timer_del(tds_buzzer_timer);
        tds_buzzer_timer = NULL;
    }

    tds_buzzer_timer = lv_timer_create(tds_buzzer_timer_cb, 1000, NULL);

    printf("TDS BUZZER: armed - 5 minute delay started\n");
}

static void tds_buzzer_evaluate(void)
{
    if(divert_mode == DIVERT_MODE_AUTO &&
       input_tds_valid &&
       input_tds_ppm > AUTO_DIVERT_TDS_TO_TEST_PPM &&
       !water_to_tank) {
        tds_buzzer_arm();
        return;
    }

    if(tds_buzzer_armed && tds_buzzer_anomaly_still_active())
        return;

    tds_buzzer_cancel();
}

static void divert_evaluate_auto(void)
{
    if(divert_mode != DIVERT_MODE_AUTO)
        return;

    bool divert_to_test = !water_to_tank;

    /*
     * Fail-safe:
     * invalid TDS always diverts product water to test/waste.
     */
    if(!input_tds_valid) {
        divert_to_test = true;
    } else if(input_tds_ppm > AUTO_DIVERT_TDS_TO_TEST_PPM) {
        divert_to_test = true;
    } else if(input_tds_ppm < AUTO_DIVERT_TDS_TO_TANK_PPM) {
        divert_to_test = false;
    }
    /*
     * 490...510 ppm:
     * keep the current physical route to provide hysteresis.
     */

    bool route_changed = water_to_tank == divert_to_test;

    divert_apply_output(divert_to_test);

    if(route_changed) {
        divert_blink_elapsed_seconds = 0;
        divert_blink_on = true;
    }

    update_water_labels();
    tds_buzzer_evaluate();
}

static void feed_pump_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    bool requested_on = !feed_pump_on;

    if(requested_on && flushing_cycle_on) {
        printf("FEED PUMP: START REJECTED - FLUSHING CYCLE is active\n");
        update_feed_pump_state();
        return;
    }

    /*
     * During AUTO STOP, an OFF request is an emergency override:
     * both pumps are switched OFF immediately and the normal sequence
     * is aborted. ON requests are ignored while AUTO STOP is active.
     */
    if(overpressure_is_active()) {
        printf("FEED PUMP command ignored - overpressure homing active\n");
        return;
    }

    if(auto_stop_visual_is_active()) {
        if(!requested_on)
            auto_stop_visual_emergency_abort();

        return;
    }

    /*
     * Feed Pump may always be started or stopped manually.
     *
     * If Feed Pump is stopped while HP Pump is running,
     * HP Pump is stopped immediately as a logical safety interlock.
     */
    if(!requested_on && hp_pump_on) {
        hp_pump_on = false;
        update_hp_pump_state();

        /*
         * Safety order: HP Pump OFF first, then Feed Pump OFF.
         */
        nerd_m31_write_coil(M31_COIL_HP_PUMP, false);

        printf("HP PUMP: OFF because FEED PUMP was stopped\n");
    }

    feed_pump_on = requested_on;

    update_feed_pump_state();
    update_machine_outputs();

    nerd_m31_write_coil(M31_COIL_FEED_PUMP, feed_pump_on);

    printf(
        "FEED PUMP: %s | HP PUMP: %s\n",
        feed_pump_on ? "ON" : "OFF",
        hp_pump_on ? "ON" : "OFF"
    );
}

static void hp_pump_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    bool requested_on = !hp_pump_on;

    if(requested_on && flushing_cycle_on) {
        printf("HP PUMP: START REJECTED - FLUSHING CYCLE is active\n");
        update_hp_pump_state();
        return;
    }

    /*
     * During AUTO STOP, an OFF request is an emergency override.
     * ON requests are ignored until the sequence has finished.
     */
    if(overpressure_is_active()) {
        printf("HP PUMP command ignored - overpressure homing active\n");
        return;
    }

    if(auto_stop_visual_is_active()) {
        if(!requested_on)
            auto_stop_visual_emergency_abort();

        return;
    }

    /*
     * HP Pump start permissive:
     * it may start only when Feed Pump is already ON.
     *
     * HP Pump may always be stopped manually.
     */
    if(requested_on && !feed_pump_on) {
        hp_pump_on = false;
        update_hp_pump_state();
        update_machine_outputs();

        printf("HP PUMP: START REJECTED - FEED PUMP is OFF\n");
        return;
    }

    hp_pump_on = requested_on;

    update_hp_pump_state();
    update_machine_outputs();

    nerd_m31_write_coil(M31_COIL_HP_PUMP, hp_pump_on);

    printf(
        "HP PUMP: %s | FEED PUMP: %s\n",
        hp_pump_on ? "ON" : "OFF",
        feed_pump_on ? "ON" : "OFF"
    );
}

static void start_flushing_countdown(void);
static void stop_flushing_countdown(void);

static void flushing_cycle_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    if(flushing_cycle_on) {
        flushing_cycle_on = false;
        stop_flushing_countdown();
        update_flushing_cycle_state();
        update_machine_outputs();

        nerd_m31_write_coil(M31_COIL_FLUSH_VALVE, false);

        printf("FLUSHING CYCLE: cancelled - DO3 coil 2 OFF\n");
        return;
    }

    if(feed_pump_on || hp_pump_on) {
        printf("FLUSHING CYCLE: START REJECTED - pumps must be OFF\n");
        update_flushing_cycle_state();
        return;
    }

    if(auto_stop_visual_is_active() || overpressure_is_active()) {
        printf("FLUSHING CYCLE: START REJECTED - stop sequence active\n");
        update_flushing_cycle_state();
        return;
    }

    settings_flush_runtime_index = clamp_int(
        (int)lv_roller_get_selected(ui_settings_screen_roller_flush_preset),
        0,
        SETTINGS_FLUSH_MAX_INDEX
    );

    flushing_cycle_on = true;
    start_flushing_countdown();
    update_flushing_cycle_state();
    update_machine_outputs();

    nerd_m31_write_coil(M31_COIL_FLUSH_VALVE, true);

    printf(
        "FLUSHING CYCLE: started for %d seconds - DO3 coil 2 ON\n",
        flushing_remaining_seconds
    );
}

static void tank_test_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    switch(divert_mode) {
        case DIVERT_MODE_WATER_TO_TANK:
            /*
             * First click:
             * WATER TO TEST, fixed glow, relay ON.
             */
            divert_stop_blink_timer();
            divert_mode = DIVERT_MODE_WATER_TO_TEST;
            divert_apply_output(true);
            update_water_labels();
            break;

        case DIVERT_MODE_WATER_TO_TEST:
            /*
             * Second click:
             * AUTO DIVERT. Evaluate the current TDS immediately.
             */
            divert_mode = DIVERT_MODE_AUTO;
            divert_evaluate_auto();
            divert_start_blink_timer();
            break;

        case DIVERT_MODE_AUTO:
        default:
            /*
             * Third click:
             * return to default WATER TO TANK, relay OFF, glow OFF.
             */
            divert_stop_blink_timer();
            divert_mode = DIVERT_MODE_WATER_TO_TANK;
            divert_apply_output(false);
            update_water_labels();
            break;
    }
}

static void update_target_mode_label(void)
{
    if(!ui_autom_screen_roller_target_mode || !ui_autom_screen_label_target_mode_output)
        return;

    uint32_t sel = lv_roller_get_selected(ui_autom_screen_roller_target_mode);

    if(sel == 0)
        lv_label_set_text(ui_autom_screen_label_target_mode_output, "LITERS MODE");
    else
        lv_label_set_text(ui_autom_screen_label_target_mode_output, "TIME MODE");

    update_autom_target_set_label();
}

static void target_mode_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED)
        return;

    if(start_auto_on) {
        lv_roller_set_selected(
            ui_autom_screen_roller_target_mode,
            auto_running_liters_mode ? 0 : 1,
            LV_ANIM_OFF
        );
        return;
    }

    update_target_mode_label();
}

static bool autom_is_liters_mode(void)
{
    if(!ui_autom_screen_roller_target_mode)
        return false;

    return lv_roller_get_selected(ui_autom_screen_roller_target_mode) == 0;
}

static void update_autom_target_set_label(void)
{
    if(!ui_autom_screen_label_countdown_time_set)
        return;

    static char buf[32];

    if(autom_is_liters_mode()) {
        snprintf(buf, sizeof(buf), "%d LITERS", autom_liters);
    } else {
        int h = autom_time_minutes / 60;
        int m = autom_time_minutes % 60;

        if(h > 0 && m > 0)
            snprintf(buf, sizeof(buf), "%d H %d MIN", h, m);
        else if(h > 0)
            snprintf(buf, sizeof(buf), "%d HOURS", h);
        else
            snprintf(buf, sizeof(buf), "%d MIN", m);
    }

    lv_label_set_text(ui_autom_screen_label_countdown_time_set, buf);

    if(ui_autom_screen_countdown_ttg_ltg) {
        static char short_buf[16];

        if(autom_is_liters_mode()) {
            snprintf(short_buf, sizeof(short_buf), "%d L.", autom_liters);
        } else {
            int h = autom_time_minutes / 60;
            int m = autom_time_minutes % 60;
            snprintf(short_buf, sizeof(short_buf), "%d:%02d", h, m);
        }

        lv_label_set_text(ui_autom_screen_countdown_ttg_ltg, short_buf);
    }
}

static void autom_target_plus_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    if(start_auto_on)
        return;

    if(autom_is_liters_mode()) {
        if(autom_liters < 1005)
            autom_liters += 15;

        if(autom_liters > 1005)
            autom_liters = 1005;
    } else {
        if(autom_time_minutes < 300)
            autom_time_minutes += 15;

        if(autom_time_minutes > 300)
            autom_time_minutes = 300;
    }

    update_autom_target_set_label();
}

static void autom_target_minus_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    if(start_auto_on)
        return;

    if(autom_is_liters_mode()) {
        if(autom_liters >= 15)
            autom_liters -= 15;
        else
            autom_liters = 0;
    } else {
        if(autom_time_minutes >= 15)
            autom_time_minutes -= 15;
        else
            autom_time_minutes = 0;
    }

    update_autom_target_set_label();
}

static void update_auto_production_state(void)
{
    if(ui_autom_screen_label_auto_prod_set) {
        if(start_auto_on) {
            lv_label_set_text(ui_autom_screen_label_auto_prod_set, "RUNNING");
            lv_obj_set_style_text_color(
                ui_autom_screen_label_auto_prod_set,
                lv_color_hex(0x00C853),
                LV_PART_MAIN | LV_STATE_DEFAULT
            );
        } else if(auto_production_on) {
            lv_label_set_text(ui_autom_screen_label_auto_prod_set, "ENABLED");
            lv_obj_set_style_text_color(
                ui_autom_screen_label_auto_prod_set,
                lv_color_hex(0x00C853),
                LV_PART_MAIN | LV_STATE_DEFAULT
            );
        } else {
            lv_label_set_text(ui_autom_screen_label_auto_prod_set, "DISABLED");
            lv_obj_set_style_text_color(
                ui_autom_screen_label_auto_prod_set,
                lv_color_hex(0x1D47A5),
                LV_PART_MAIN | LV_STATE_DEFAULT
            );
        }
    }

    set_checked(ui_autom_screen_btn_on_off, auto_production_on);
}

static void update_start_auto_state(void)
{
    if(ui_autom_screen_label_start_auto) {
        lv_label_set_text(
            ui_autom_screen_label_start_auto,
            start_auto_on ? "STOP AUTO" : "START AUTO"
        );
    }

    set_checked(ui_autom_screen_btn_start_auto, start_auto_on);
}

static void auto_production_update_runtime_label(void)
{
    if(!ui_autom_screen_countdown_ttg_ltg)
        return;

    static char buf[24];

    if(!start_auto_on) {
        update_autom_target_set_label();
        return;
    }

    if(auto_running_liters_mode) {
        float remaining = (float)autom_liters - auto_liters_produced;

        if(remaining < 0.0f)
            remaining = 0.0f;

        snprintf(buf, sizeof(buf), "%.1f L", remaining);
    } else {
        int hours = auto_time_remaining_seconds / 3600;
        int minutes = (auto_time_remaining_seconds % 3600) / 60;
        int seconds = auto_time_remaining_seconds % 60;

        if(hours > 0)
            snprintf(buf, sizeof(buf), "%d:%02d:%02d", hours, minutes, seconds);
        else
            snprintf(buf, sizeof(buf), "%d:%02d", minutes, seconds);
    }

    lv_label_set_text(ui_autom_screen_countdown_ttg_ltg, buf);
}

static void auto_production_stop_tracking(const char * status_text)
{
    if(auto_production_timer) {
        lv_timer_del(auto_production_timer);
        auto_production_timer = NULL;
    }

    start_auto_on = false;
    auto_time_remaining_seconds = 0;
    auto_liters_produced = 0.0f;

    update_start_auto_state();
    update_auto_production_state();
    update_autom_target_set_label();

    if(status_text && ui_autom_screen_label_auto_prod_set)
        lv_label_set_text(ui_autom_screen_label_auto_prod_set, status_text);
}

static void auto_production_timer_cb(lv_timer_t * timer)
{
    (void)timer;

    if(!start_auto_on)
        return;

    bool target_reached = false;

    if(auto_running_liters_mode) {
        /*
         * Integrate current production once per second:
         * liters added = l/h / 3600.
         */
        if(input_flow_valid && input_flow_lph > 0.0f)
            auto_liters_produced += input_flow_lph / 3600.0f;

        if(auto_liters_produced >= (float)autom_liters)
            target_reached = true;
    } else {
        if(auto_time_remaining_seconds > 0)
            auto_time_remaining_seconds--;

        if(auto_time_remaining_seconds <= 0)
            target_reached = true;
    }

    auto_production_update_runtime_label();

    if(target_reached) {
        const char * source =
            auto_running_liters_mode ? "LITERS TARGET" : "TIME TARGET";

        auto_production_stop_tracking("TARGET REACHED");
        auto_stop_start(source);
    }
}

static bool auto_production_start_tracking(void)
{
    if(start_auto_on)
        return false;

    if(!auto_production_on) {
        if(ui_autom_screen_label_auto_prod_set)
            lv_label_set_text(ui_autom_screen_label_auto_prod_set, "ENABLE FIRST");
        return false;
    }

    if(auto_stop_visual_is_active() || overpressure_is_active()) {
        if(ui_autom_screen_label_auto_prod_set)
            lv_label_set_text(ui_autom_screen_label_auto_prod_set, "STOP ACTIVE");
        return false;
    }

    auto_running_liters_mode = autom_is_liters_mode();

    if(auto_running_liters_mode) {
        if(autom_liters <= 0) {
            if(ui_autom_screen_label_auto_prod_set)
                lv_label_set_text(ui_autom_screen_label_auto_prod_set, "SET TARGET");
            return false;
        }

        auto_liters_produced = 0.0f;
    } else {
        if(autom_time_minutes <= 0) {
            if(ui_autom_screen_label_auto_prod_set)
                lv_label_set_text(ui_autom_screen_label_auto_prod_set, "SET TARGET");
            return false;
        }

        auto_time_remaining_seconds = autom_time_minutes * 60;
    }

    start_auto_on = true;

    if(auto_production_timer) {
        lv_timer_del(auto_production_timer);
        auto_production_timer = NULL;
    }

    auto_production_timer =
        lv_timer_create(auto_production_timer_cb, 1000, NULL);

    update_start_auto_state();
    update_auto_production_state();
    auto_production_update_runtime_label();

    printf(
        "AUTO PRODUCTION: started in %s mode\n",
        auto_running_liters_mode ? "LITERS" : "TIME"
    );

    return true;
}

static void auto_production_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    /*
     * Disabling cancels only target monitoring, not the pumps.
     */
    if(auto_production_on && start_auto_on)
        auto_production_stop_tracking(NULL);

    auto_production_on = !auto_production_on;
    update_auto_production_state();
}

static void start_auto_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    if(start_auto_on) {
        /*
         * STOP AUTO cancels only target monitoring.
         * Production keeps running.
         */
        auto_production_stop_tracking("CANCELLED");
        printf("AUTO PRODUCTION: target monitoring cancelled\n");
        return;
    }

    auto_production_start_tracking();
}

static void update_hp_pump_fan_state(void)
{
    set_checked(ui_aux_screen_btn_hp_fan, hp_pump_fan_on);
}

static void hp_pump_fan_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    hp_pump_fan_on = !hp_pump_fan_on;
    update_hp_pump_fan_state();
    update_machine_outputs();
    nerd_m31_write_coil(M31_COIL_HP_PUMP_FAN, hp_pump_fan_on);
}

static void update_auxiliary_fan_state(void)
{
    set_checked(ui_aux_screen_btn_aux, auxiliary_fan_on);
}

static void auxiliary_fan_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    auxiliary_fan_on = !auxiliary_fan_on;
    update_auxiliary_fan_state();
    update_machine_outputs();
    nerd_m31_write_coil(M31_COIL_AUXILIARY_FAN, auxiliary_fan_on);
}

static void update_tank_diverting_state(void)
{
    if(ui_aux_screen_label__tank_diverting) {
        if(tank_2_selected)
            lv_label_set_text(ui_aux_screen_label__tank_diverting, "TANK 2");
        else
            lv_label_set_text(ui_aux_screen_label__tank_diverting, "TANK 1");
    }

    set_checked(ui_aux_screen_btn_tank_diverting, tank_2_selected);
}

static void tank_diverting_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    tank_2_selected = !tank_2_selected;
    update_tank_diverting_state();
    update_overpressure_limit_debug_ui();
    update_machine_outputs();
    update_log_screen_values();

    nerd_m31_write_coil(
        M31_COIL_TANK_1_2_DIVERT,
        tank_2_selected
    );
}

static void update_settings_flushing_ttg(void)
{
    if(!ui_settings_screen_roller_flush_preset || !ui_settings_screen_label_ttg_time)
        return;

    uint32_t sel = lv_roller_get_selected(ui_settings_screen_roller_flush_preset);

    const char * values[] = {
        "2 MIN",
        "3 MIN",
        "4 MIN",
        "5 MIN",
        "6 MIN",
        "7 MIN",
        "8 MIN",
        "9 MIN",
        "10 MIN",
        "15 MIN",
        "20 MIN"
    };

    if(sel < 11)
        lv_label_set_text(ui_settings_screen_label_ttg_time, values[sel]);
}

static void update_settings_flushing_text_color(void)
{
    if(!ui_settings_screen_label_ttg_flushing_text)
        return;

    if(flushing_cycle_on)
        lv_obj_set_style_text_color(ui_settings_screen_label_ttg_flushing_text, lv_color_hex(0x00C853), LV_PART_MAIN | LV_STATE_DEFAULT);
    else
        lv_obj_set_style_text_color(ui_settings_screen_label_ttg_flushing_text, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_DEFAULT);
}

static void update_pressure_preset_label(void)
{
    if(ui_main_screen_label_bar_preset) {
        static char bar_buf[16];
        snprintf(bar_buf, sizeof(bar_buf), "%d", pressure_preset_bar);
        lv_label_set_text(ui_main_screen_label_bar_preset, bar_buf);
    }

    if(ui_main_screen_label_psi_preset) {
        static char psi_buf[16];
        int psi = (int)(pressure_preset_bar * 14.5f);
        snprintf(psi_buf, sizeof(psi_buf), "- %d", psi);
        lv_label_set_text(ui_main_screen_label_psi_preset, psi_buf);
    }
}

static void pressure_preset_set_bar(int bar)
{
    pressure_preset_bar = clamp_int(
        bar,
        PRESSURE_PRESET_MIN_BAR,
        PRESSURE_PRESET_MAX_BAR
    );

    update_pressure_preset_label();
}

static bool pressure_preset_capture_current_pressure(void)
{
    if(!input_pressure_valid)
        return false;

    /*
     * No libm dependency: simple nearest-integer rounding.
     * Clamp keeps the operator range at 5..60 bar.
     */
    int captured = (int)(input_pressure_bar + 0.5f);

    pressure_preset_set_bar(captured);

    printf(
        "AUTO PRESSURE: preset captured from current pressure %.1f bar -> %d bar\n",
        input_pressure_bar,
        pressure_preset_bar
    );

    return true;
}

static void auto_pressure_reset_controller(void)
{
    auto_pressure_phase = AUTO_PRESSURE_PHASE_OFF;
    auto_pressure_next_action_ms = 0;
}

static void auto_pressure_enter_stabilizing(uint32_t now, uint32_t delay_ms)
{
    auto_pressure_phase = AUTO_PRESSURE_PHASE_STABILIZING;
    auto_pressure_next_action_ms = now + delay_ms;
}

static void auto_pressure_rearm_after_preset_change(void)
{
    if(!auto_pressure_on)
        return;

    auto_pressure_enter_stabilizing(
        lv_tick_get(),
        AUTO_PRESSURE_INITIAL_STABILIZE_MS
    );

    printf(
        "AUTO PRESSURE: preset changed to %d bar - stabilizing\n",
        pressure_preset_bar
    );
}

static void auto_pressure_force_off(const char * reason)
{
    auto_pressure_on = false;
    auto_pressure_reset_controller();
    update_auto_pressure_state();

    printf(
        "AUTO PRESSURE: OFF - %s\n",
        reason ? reason : "fault"
    );
}

static bool auto_pressure_send_pulse(bool closing, uint32_t now)
{
    nerd_valve_status_t status = nerd_valve_client_get_status();

    if(!status.online || !status.homed || status.moving)
        return false;

    /*
     * Automatic pressure always uses LOW speed, regardless of the manual
     * STEP SPEED setting. This keeps regulation predictable and gentle.
     */
    nerd_valve_client_set_speed(NERD_VALVE_SPEED_LOW);

    bool queued = closing
        ? nerd_valve_client_move_close_steps(AUTO_PRESSURE_PULSE_STEPS)
        : nerd_valve_client_move_open_steps(AUTO_PRESSURE_PULSE_STEPS);

    if(queued) {
        auto_pressure_enter_stabilizing(
            now,
            AUTO_PRESSURE_AFTER_MOVE_PAUSE_MS
        );

        valve_next_command_ms =
            now + AUTO_PRESSURE_AFTER_MOVE_PAUSE_MS;

        printf(
            "AUTO PRESSURE: %s pulse %lu steps | pressure %.1f bar | preset %d bar\n",
            closing ? "CLOSE" : "OPEN",
            (unsigned long)AUTO_PRESSURE_PULSE_STEPS,
            input_pressure_bar,
            pressure_preset_bar
        );
    }

    return queued;
}

static void auto_pressure_tick(uint32_t now, nerd_valve_status_t status)
{
    if(!auto_pressure_on) {
        auto_pressure_reset_controller();
        return;
    }

    if(auto_stop_visual_is_active() || overpressure_is_active()) {
        auto_pressure_force_off("stop sequence active");
        return;
    }

    if(!status.online || !status.homed) {
        auto_pressure_force_off("valve not ready");
        return;
    }

    if(!input_pressure_valid) {
        auto_pressure_force_off("pressure invalid");
        return;
    }

    if(status.moving)
        return;

    if((int32_t)(now - auto_pressure_next_action_ms) < 0)
        return;

    if(auto_pressure_phase == AUTO_PRESSURE_PHASE_STABILIZING) {
        auto_pressure_phase = AUTO_PRESSURE_PHASE_HOLD;
    }

    float error_bar =
        input_pressure_bar - (float)pressure_preset_bar;

    if(error_bar < -AUTO_PRESSURE_DEADBAND_BAR) {
        /*
         * Pressure is too low: close the needle valve slightly.
         */
        auto_pressure_send_pulse(true, now);
    } else if(error_bar > AUTO_PRESSURE_DEADBAND_BAR) {
        /*
         * Pressure is too high: open the needle valve slightly.
         */
        auto_pressure_send_pulse(false, now);
    } else {
        auto_pressure_phase = AUTO_PRESSURE_PHASE_HOLD;
        auto_pressure_next_action_ms =
            now + AUTO_PRESSURE_HOLD_RECHECK_MS;
    }
}

static nerd_valve_speed_t get_manual_valve_speed(void)
{
    switch(settings_step_speed_saved_index) {
        case 0:
            return NERD_VALVE_SPEED_LOW;

        case 1:
            return NERD_VALVE_SPEED_MID;

        case 2:
            return NERD_VALVE_SPEED_HIGH;

        default:
            return NERD_VALVE_SPEED_LOW;
    }
}

static uint32_t valve_limit_manual_steps(bool closing,
                                        uint32_t requested_steps,
                                        nerd_valve_status_t status)
{
    if(!closing)
        return requested_steps;

    /*
     * Manual closing is deliberately limited to 4 turns.
     * This keeps long-press operation safe even if the operator keeps
     * pressing + for too long. Automatic pressure is not affected here.
     */
    long manual_max_steps =
        (long)(VALVE_MANUAL_MAX_TURNS * (float)VALVE_STEPS_PER_REV);

    long current =
        (long)(status.turns * (float)VALVE_STEPS_PER_REV + 0.5f);

    if(current < 0)
        current = 0;

    if(current >= manual_max_steps)
        return 0;

    long remaining = manual_max_steps - current;

    if(remaining <= 0)
        return 0;

    if((long)requested_steps > remaining)
        return (uint32_t)remaining;

    return requested_steps;
}

static bool valve_send_manual_long_press_close(uint32_t steps)
{
    if(!valve_motion_permitted())
        return false;

    nerd_valve_status_t status = nerd_valve_client_get_status();

    if(!status.online || !status.homed || status.moving)
        return false;

    uint32_t limited_steps =
        valve_limit_manual_steps(true, steps, status);

    if(limited_steps == 0) {
        printf(
            "MANUAL VALVE: long-press CLOSE stopped at %.1f turns\n",
            (double)VALVE_MANUAL_MAX_TURNS
        );

        valve_close_pressed = false;
        valve_high_pressure_close_consumed = false;
        return false;
    }

    return valve_send_manual_move(true, limited_steps);
}

static bool valve_motion_permitted(void)
{
    if(valve_startup_state != VALVE_STARTUP_READY)
        return false;

    if(auto_pressure_on)
        return false;

    if(auto_stop_visual_is_active() || overpressure_is_active())
        return false;

    return true;
}

static void update_valve_position_labels(void)
{
    nerd_valve_status_t status = nerd_valve_client_get_status();
	
	        if(ui_main_screen_label_valve_top) {
        static char top_buf[48];

        bool show_state =
            ((lv_tick_get() / VALVE_TOP_LABEL_ALT_MS) % 2U) == 0U;

        float max_turns =
            status.max_turns > 0.0f ? status.max_turns : 6.5f;

        bool valve_homing_active =
            auto_stop_visual_state == AUTO_STOP_VISUAL_HOMING ||
            overpressure_state == OVERPRESSURE_HOMING ||
            valve_startup_state == VALVE_STARTUP_HOMING;

        /*
         * The S3 "homed" flag means "calibrated", not necessarily
         * "currently at the home/backoff position".
         *
         * Therefore VALVE HOMED is shown only near the real homed/backoff
         * position, around 0.50 turns. In all other idle positions we show
         * the static numeric position only.
         */
        bool valve_at_home_position =
            status.online &&
            status.homed &&
            !status.moving &&
            status.turns >= 0.45f &&
            status.turns <= 0.55f;

        lv_color_t text_color = lv_color_hex(0xD2DCF2);
        const char * state_text = NULL;
        bool alternate_with_position = false;

        if(!status.online) {
            snprintf(top_buf, sizeof(top_buf), "VALVE OFFLINE");
            text_color = lv_color_hex(0xFF9800);
        } else if(valve_homing_active) {
            state_text = "VALVE HOMING";
            text_color = lv_color_hex(0xFFC107);
            alternate_with_position = true;
        } else if(valve_close_pressed) {
            /*
             * Prefer the local button state over status.moving.
             * The S3 move is asynchronous and status.moving can be false
             * between short 0.1-turn blocks, while the operator is still
             * holding the button.
             */
            state_text = "VALVE CLOSING";
            text_color = lv_color_hex(0xFFC107);
            alternate_with_position = true;
        } else if(valve_open_pressed) {
            state_text = "VALVE OPENING";
            text_color = lv_color_hex(0xFFC107);
            alternate_with_position = true;
        } else if(status.moving) {
            if(auto_pressure_on)
                state_text = "VALVE AUTO";
            else
                state_text = "VALVE MOVING";

            text_color = lv_color_hex(0xFFC107);
            alternate_with_position = true;
        } else if(valve_at_home_position) {
            state_text = "VALVE HOMED";
            text_color = lv_color_hex(0x00C853);
            alternate_with_position = true;
        } else if(status.homed) {
            /*
             * Calibrated but not at the 0.50-turn home/backoff position:
             * show only the static position.
             */
            snprintf(
                top_buf,
                sizeof(top_buf),
                "VALVE %.2f / %.1f",
                status.turns,
                max_turns
            );

            text_color = lv_color_hex(0xD2DCF2);
        } else {
            snprintf(top_buf, sizeof(top_buf), "VALVE NOT HOMED");
            text_color = lv_color_hex(0xFF9800);
        }

        if(state_text) {
            if(alternate_with_position && !show_state) {
                snprintf(
                    top_buf,
                    sizeof(top_buf),
                    "VALVE %.2f / %.1f",
                    status.turns,
                    max_turns
                );

                text_color = lv_color_hex(0xD2DCF2);
            } else {
                snprintf(top_buf, sizeof(top_buf), "%s", state_text);
            }
        }

        lv_label_set_text(ui_main_screen_label_valve_top, top_buf);
        lv_obj_set_style_text_color(
            ui_main_screen_label_valve_top,
            text_color,
            LV_PART_MAIN | LV_STATE_DEFAULT
        );
    }

    /*
     * The current Main Screen no longer contains valve-position labels.
     * Valve diagnostics are shown only on the Debug Screen.
     */
    if(ui_debug_screen_label_valve_status) {
        const char *state_text = "NOT READY";

        switch(valve_startup_state) {
            case VALVE_STARTUP_WAITING_NODE:
                state_text = status.online ? "WAITING" : "OFFLINE";
                break;

            case VALVE_STARTUP_HOME_REQUESTED:
                state_text = "HOME REQUEST";
                break;

            case VALVE_STARTUP_HOMING:
                state_text = "HOMING";
                break;

            case VALVE_STARTUP_READY:
                state_text = "READY";
                break;

            case VALVE_STARTUP_FAULT:
            default:
                state_text = "HOME FAULT";
                break;
        }

        static char status_buf[64];

        snprintf(
            status_buf,
            sizeof(status_buf),
            "S3 VALVE NODE: %s%s",
            state_text,
            status.tmc_uart_ok ? " | TMC OK" : ""
        );

        lv_label_set_text(
            ui_debug_screen_label_valve_status,
            status_buf
        );
    }

    if(ui_debug_screen_label_valve_position) {
        static char position_buf[64];

        if(!status.online) {
            lv_label_set_text(
                ui_debug_screen_label_valve_position,
                "POSITION: -- / 6.50 turns"
            );
        } else {
            snprintf(
                position_buf,
                sizeof(position_buf),
                "POSITION: %.2f / %.2f turns",
                status.turns,
                status.max_turns > 0.0f ? status.max_turns : 6.5f
            );

            lv_label_set_text(
                ui_debug_screen_label_valve_position,
                position_buf
            );
        }
    }
}

static void valve_cancel_manual_hold(void)
{
    valve_close_pressed = false;
    valve_open_pressed = false;
    valve_high_pressure_close_consumed = false;
}

static bool valve_send_manual_move(bool closing, uint32_t steps)
{
    if(!valve_motion_permitted())
        return false;

    nerd_valve_status_t status = nerd_valve_client_get_status();

    if(!status.online || !status.homed || status.moving)
        return false;

    /*
     * Speed selection and movement are queued in order through the single
     * HTTP worker. Automatic pressure always forces LOW speed separately.
     *
     * Stage 15 FIX1:
     * The 4-turn safety cap is applied only to automatic long-press repeats,
     * not to the first deliberate tap/press.
     */
    nerd_valve_client_set_speed(get_manual_valve_speed());

    bool queued = closing
        ? nerd_valve_client_move_close_steps(steps)
        : nerd_valve_client_move_open_steps(steps);

    if(queued) {
        valve_next_command_ms =
            lv_tick_get() + VALVE_MANUAL_BLOCK_PAUSE_MS;

        printf(
            "MANUAL VALVE: %s %lu steps (%.3f turn)\n",
            closing ? "CLOSE" : "OPEN",
            (unsigned long)steps,
            (double)steps / (double)VALVE_STEPS_PER_REV
        );
    }

    return queued;
}

static void pressure_plus_event(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    if(auto_pressure_on) {
        if(code == LV_EVENT_CLICKED) {
            pressure_preset_set_bar(pressure_preset_bar + 1);
            auto_pressure_rearm_after_preset_change();
        }

        return;
    }

    if(code == LV_EVENT_PRESSED) {
        valve_close_pressed = true;
        valve_open_pressed = false;
        valve_high_pressure_close_consumed = false;

        if(!valve_motion_permitted()) {
            printf("MANUAL VALVE CLOSE rejected - valve not ready\n");
            return;
        }

        /*
         * Above 45 bar closing becomes one impulse per physical press.
         * Below 45 bar the timer may continue with half-turn blocks.
         */
        if(input_pressure_valid &&
           input_pressure_bar >= VALVE_MANUAL_HIGH_PRESSURE_BAR) {
            if(valve_send_manual_move(
                true,
                VALVE_MANUAL_HIGH_PRESSURE_STEPS
            )) {
                valve_high_pressure_close_consumed = true;
            }
        } else {
            valve_send_manual_move(
                true,
                VALVE_MANUAL_BLOCK_STEPS
            );
        }
    } else if(code == LV_EVENT_RELEASED ||
              code == LV_EVENT_PRESS_LOST) {
        valve_close_pressed = false;
        valve_high_pressure_close_consumed = false;
    }
}

static void pressure_minus_event(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    if(auto_pressure_on) {
        if(code == LV_EVENT_CLICKED) {
            pressure_preset_set_bar(pressure_preset_bar - 1);
            auto_pressure_rearm_after_preset_change();
        }

        return;
    }

    if(code == LV_EVENT_PRESSED) {
        valve_open_pressed = true;
        valve_close_pressed = false;

        if(!valve_motion_permitted()) {
            printf("MANUAL VALVE OPEN rejected - valve not ready\n");
            return;
        }

        valve_send_manual_move(
            false,
            VALVE_MANUAL_BLOCK_STEPS
        );
    } else if(code == LV_EVENT_RELEASED ||
              code == LV_EVENT_PRESS_LOST) {
        valve_open_pressed = false;
    }
}

static void update_auto_pressure_state(void)
{
    set_checked(ui_main_screen_switch_auto_pressure, auto_pressure_on);

    if(ui_main_screen_switch_auto_pressure) {
        if(valve_startup_state == VALVE_STARTUP_READY)
            lv_obj_remove_state(
                ui_main_screen_switch_auto_pressure,
                LV_STATE_DISABLED
            );
        else
            lv_obj_add_state(
                ui_main_screen_switch_auto_pressure,
                LV_STATE_DISABLED
            );
    }
}

static void auto_pressure_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED)
        return;

    if(valve_startup_state != VALVE_STARTUP_READY) {
        auto_pressure_on = false;
        auto_pressure_reset_controller();
        update_auto_pressure_state();
        return;
    }

    valve_cancel_manual_hold();

    bool requested_on = lv_obj_has_state(
        ui_main_screen_switch_auto_pressure,
        LV_STATE_CHECKED
    );

    if(!requested_on) {
        auto_pressure_on = false;
        auto_pressure_reset_controller();
        update_auto_pressure_state();

        printf("AUTO PRESSURE: MANUAL SELECTED\n");
        return;
    }

    if(!pressure_preset_capture_current_pressure()) {
        auto_pressure_on = false;
        auto_pressure_reset_controller();
        update_auto_pressure_state();

        printf("AUTO PRESSURE: START REJECTED - pressure invalid\n");
        return;
    }

    auto_pressure_on = true;
    auto_pressure_enter_stabilizing(
        lv_tick_get(),
        AUTO_PRESSURE_INITIAL_STABILIZE_MS
    );

    update_auto_pressure_state();

    printf(
        "AUTO PRESSURE: SELECTED - preset %d bar, stabilizing\n",
        pressure_preset_bar
    );
}

static void valve_control_timer_cb(lv_timer_t * timer)
{
    (void)timer;

    nerd_valve_status_t status = nerd_valve_client_get_status();
    uint32_t now = lv_tick_get();

    switch(valve_startup_state) {
        case VALVE_STARTUP_WAITING_NODE:
            if(status.online) {
                valve_startup_state = VALVE_STARTUP_HOME_REQUESTED;
                update_auto_pressure_state();

                /*
                 * Homing is mandatory at every P4 startup, even if the Valve
                 * Node reports a previous homed state.
                 */
                if(nerd_valve_client_home_open()) {
                    valve_homing_started_ms = now;
                    valve_homing_seen_active = false;
                    valve_startup_state = VALVE_STARTUP_HOMING;
                    printf("VALVE STARTUP: HOME OPEN requested\n");
                }
            }
            break;

        case VALVE_STARTUP_HOME_REQUESTED:
            if(!status.online) {
                valve_startup_state = VALVE_STARTUP_WAITING_NODE;
            } else if(nerd_valve_client_home_open()) {
                valve_homing_started_ms = now;
                valve_homing_seen_active = false;
                valve_startup_state = VALVE_STARTUP_HOMING;
                printf("VALVE STARTUP: HOME OPEN requested\n");
            }
            break;

        case VALVE_STARTUP_HOMING:
            if(!status.online) {
                valve_startup_state = VALVE_STARTUP_FAULT;
                valve_cancel_manual_hold();
                printf("VALVE STARTUP: communication lost during homing\n");
            } else {
                /*
                 * /home_open is asynchronous. The first status sample may
                 * still be the old idle/homed state, so do not accept READY
                 * until the real S3 homing cycle has first been observed.
                 */
                if(status.moving || !status.homed)
                    valve_homing_seen_active = true;

                if(valve_homing_seen_active &&
                   status.homed &&
                   !status.moving) {
                    valve_startup_state = VALVE_STARTUP_READY;
                    valve_next_command_ms =
                        now + VALVE_MANUAL_BLOCK_PAUSE_MS;

                    update_auto_pressure_state();

                    printf(
                        "VALVE STARTUP: READY at %.2f turns\n",
                        status.turns
                    );
                } else if((uint32_t)(now - valve_homing_started_ms) >
                          VALVE_STARTUP_HOME_TIMEOUT_MS) {
                    valve_startup_state = VALVE_STARTUP_FAULT;
                    valve_cancel_manual_hold();
                    update_auto_pressure_state();
                    printf("VALVE STARTUP: HOMING TIMEOUT\n");
                }
            }
            break;

        case VALVE_STARTUP_READY:
            if(auto_stop_visual_state == AUTO_STOP_VISUAL_HOMING ||
               overpressure_state == OVERPRESSURE_HOMING) {
                /*
                 * AUTO STOP or OVERPRESSURE owns the real S3 homing cycle.
                 * During /home_open the S3 temporarily reports homed=false;
                 * do not let normal startup supervision launch a second homing.
                 */
                auto_pressure_on = false;
                auto_pressure_reset_controller();
                valve_cancel_manual_hold();
                update_auto_pressure_state();
                break;
            }

            if(!status.online || !status.homed) {
                valve_startup_state = VALVE_STARTUP_WAITING_NODE;
                auto_pressure_on = false;
                auto_pressure_reset_controller();
                valve_cancel_manual_hold();
                update_auto_pressure_state();
                printf("VALVE: lost ready state - rehoming required\n");
                break;
            }

            if((int32_t)(now - valve_next_command_ms) < 0)
                break;

            if(auto_pressure_on) {
                auto_pressure_tick(now, status);
                break;
            }

            if(valve_open_pressed) {
                valve_send_manual_move(
                    false,
                    VALVE_MANUAL_BLOCK_STEPS
                );
            } else if(valve_close_pressed) {
                if(input_pressure_valid &&
                   input_pressure_bar >=
                       VALVE_MANUAL_HIGH_PRESSURE_BAR) {
                    /*
                     * Deliberately no repeat above 45 bar.
                     * Release and press again for each small closing impulse.
                     */
                } else if(!valve_high_pressure_close_consumed) {
                    /*
                     * Long-press repeat only:
                     * allow continuous manual closing up to 4.0 turns.
                     * Single taps are still allowed beyond this limit.
                     */
                    valve_send_manual_long_press_close(
                        VALVE_MANUAL_BLOCK_STEPS
                    );
                }
            }
            break;

        case VALVE_STARTUP_FAULT:
        default:
            valve_cancel_manual_hold();
            auto_pressure_on = false;
            auto_pressure_reset_controller();
            update_auto_pressure_state();
            break;
    }

    update_valve_position_labels();
    update_debug_screen_text();
}


static void update_pressure_input(float pressure_bar, bool valid)
{
    input_pressure_bar = pressure_bar;
    input_pressure_valid = valid;

    /*
     * Keep the Valve Node informed of the current hydraulic pressure.
     * Above 20 bar the Valve Node ignores StallGuard completely.
     * Invalid pressure is not transmitted; after 5 seconds without a
     * fresh report the Valve Node automatically re-enables StallGuard.
     */
    nerd_valve_client_set_pressure(
        input_pressure_bar,
        input_pressure_valid
    );

    if(input_pressure_valid &&
       input_pressure_bar > (float)overpressure_limit_saved_bar &&
       !overpressure_is_active()) {
        overpressure_trigger();
    }

    if(ui_main_screen_label_bar_gauge_bar) {
        static char bar_buf[24];

        if(input_pressure_valid)
            snprintf(bar_buf, sizeof(bar_buf), "%.1f bar", input_pressure_bar);
        else
            snprintf(bar_buf, sizeof(bar_buf), "-- bar");

        lv_label_set_text(ui_main_screen_label_bar_gauge_bar, bar_buf);
    }

    if(ui_main_screen_label_bar_gauge_psi) {
        static char psi_buf[24];

        if(input_pressure_valid)
            snprintf(psi_buf, sizeof(psi_buf), "%.0f psi", input_pressure_bar * 14.5038f);
        else
            snprintf(psi_buf, sizeof(psi_buf), "-- psi");

        lv_label_set_text(ui_main_screen_label_bar_gauge_psi, psi_buf);
    }
}

void ui_logic_set_pressure(float bar, bool valid)
{
    if(bar < 0.0f)
        bar = 0.0f;

    if(bar > 100.0f)
        bar = 100.0f;

    update_pressure_input(bar, valid);
}

static void update_tds_input(int tds_ppm, bool valid)
{
    input_tds_ppm = tds_ppm;
    input_tds_valid = valid;

    /*
     * AUTO DIVERT reacts immediately to each new TDS sample.
     */
    divert_evaluate_auto();

    static char center_buf[16];
    static char upper_buf[16];
    static char lower_buf[16];

    if(!input_tds_valid) {
        snprintf(center_buf, sizeof(center_buf), "--");
        snprintf(upper_buf, sizeof(upper_buf), "--");
        snprintf(lower_buf, sizeof(lower_buf), "--");
    } else {
        snprintf(center_buf, sizeof(center_buf), "%d", input_tds_ppm);
        snprintf(upper_buf, sizeof(upper_buf), "%d", input_tds_ppm - 1);
        snprintf(lower_buf, sizeof(lower_buf), "%d", input_tds_ppm + 1);
    }

    if(ui_main_screen_label_tds_gauge_center)
        lv_label_set_text(ui_main_screen_label_tds_gauge_center, center_buf);

    if(ui_main_screen_label_tds_gauge_upper)
        lv_label_set_text(ui_main_screen_label_tds_gauge_upper, upper_buf);

    if(ui_main_screen_label_tds_gauge_lower)
        lv_label_set_text(ui_main_screen_label_tds_gauge_lower, lower_buf);

    if(ui_main_screen_label_tds_gauge_center) {
        if(!input_tds_valid) {
            lv_obj_set_style_text_color(ui_main_screen_label_tds_gauge_center, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_DEFAULT);
        } else if(input_tds_ppm <= 500) {
            lv_obj_set_style_text_color(ui_main_screen_label_tds_gauge_center, lv_color_hex(0x00C853), LV_PART_MAIN | LV_STATE_DEFAULT);
        } else if(input_tds_ppm <= 750) {
            lv_obj_set_style_text_color(ui_main_screen_label_tds_gauge_center, lv_color_hex(0xFF9800), LV_PART_MAIN | LV_STATE_DEFAULT);
        } else {
            lv_obj_set_style_text_color(ui_main_screen_label_tds_gauge_center, lv_color_hex(0xFF1744), LV_PART_MAIN | LV_STATE_DEFAULT);
        }
    }
}

void ui_logic_set_tds(int ppm, bool valid)
{
    if(ppm < 0)
        ppm = 0;

    if(ppm > 999)
        ppm = 999;

    update_tds_input(ppm, valid);
}

static void update_flow_input(float flow_lph, bool valid)
{
    input_flow_lph = flow_lph;
    input_flow_valid = valid;

    static char lph_buf[24];
    static char gpd_buf[24];

    if(!input_flow_valid) {
        snprintf(lph_buf, sizeof(lph_buf), "-- l/h");
        snprintf(gpd_buf, sizeof(gpd_buf), "-- gpd");
    } else {
        float gpd = input_flow_lph * 6.34013f;

        snprintf(lph_buf, sizeof(lph_buf), "%.0f l/h", input_flow_lph);
        snprintf(gpd_buf, sizeof(gpd_buf), "%.0f gpd", gpd);
    }

    if(ui_main_screen_label_lph_gauge_lph)
        lv_label_set_text(ui_main_screen_label_lph_gauge_lph, lph_buf);

    if(ui_main_screen_label_lph_gauge_gpd)
        lv_label_set_text(ui_main_screen_label_lph_gauge_gpd, gpd_buf);
}

void ui_logic_set_flow_hz(float hz, bool valid)
{
    input_flow_hz = hz;
    input_flow_hz_valid = valid;

    if(!valid) {
        update_flow_input(0.0f, false);
        return;
    }

    if(hz < 0.0f)
        hz = 0.0f;

    float sensor_factor =
        get_saved_flow_sensor_factor();

    float fine_tuning_factor =
        get_saved_flow_fine_tuning_factor();

    float flow_lph =
        hz *
        sensor_factor *
        fine_tuning_factor;

    update_flow_input(flow_lph, true);
}

static void set_temperature_label(
    lv_obj_t * label,
    float temperature_c,
    bool valid
)
{
    if(!label)
        return;

    char buf[24];

    if(valid)
        snprintf(buf, sizeof(buf), "%.1f °C", temperature_c);
    else
        snprintf(buf, sizeof(buf), "--- °C");

    lv_label_set_text(label, buf);
}

static void update_aux_temperature_labels(void)
{
    /*
     * AUX screen mapping:
     * INPUT 4 = Feed Water
     * INPUT 5 = HP Pump
     * INPUT 6 = Feed Pump
     * INPUT 7 = HP Relay
     * INPUT 8 = Relays Box
     * INPUT 9 = P4 CPU
     */
    set_temperature_label(
        ui_aux_screen_label_input_4_value,
        temp_feed_water_c,
        temp_feed_water_valid
    );

    set_temperature_label(
        ui_aux_screen_label_input_5_value,
        temp_hp_pump_c,
        temp_hp_pump_valid
    );

    set_temperature_label(
        ui_aux_screen_label_input_6_value,
        temp_feed_pump_c,
        temp_feed_pump_valid
    );

    set_temperature_label(
        ui_aux_screen_label_input_7_value,
        temp_hp_relay_c,
        temp_hp_relay_valid
    );

    set_temperature_label(
        ui_aux_screen_label_input_8_value,
        temp_relays_box_c,
        temp_relays_box_valid
    );

    set_temperature_label(
        ui_aux_screen_label_input_9_value,
        temp_p4_cpu_c,
        temp_p4_cpu_valid
    );
}

void ui_logic_set_temperatures(
    float feed_water_c,
    bool feed_water_valid,
    float hp_pump_c,
    bool hp_pump_valid,
    float feed_pump_c,
    bool feed_pump_valid,
    float hp_relay_c,
    bool hp_relay_valid,
    float relays_box_c,
    bool relays_box_valid
)
{
    temp_feed_water_c = feed_water_c;
    temp_feed_water_valid = feed_water_valid;

    temp_hp_pump_c = hp_pump_c;
    temp_hp_pump_valid = hp_pump_valid;

    temp_feed_pump_c = feed_pump_c;
    temp_feed_pump_valid = feed_pump_valid;

    temp_hp_relay_c = hp_relay_c;
    temp_hp_relay_valid = hp_relay_valid;

    temp_relays_box_c = relays_box_c;
    temp_relays_box_valid = relays_box_valid;

    update_aux_temperature_labels();
}

static void update_debug_screen_text(void)
{
    if(!ui_debug_screen_textarea_1)
        return;

    nerd_valve_status_t valve_status =
        nerd_valve_client_get_status();

    static char system_buf[256];

    snprintf(
        system_buf,
        sizeof(system_buf),
        "NERD 2 P4\n"
        "SW: STAGE 17 DEBUG\n"
        "IDF: 5.5.4\n"
        "LVGL: 9.2.2\n"
        "P4: 192.168.0.80\n"
        "S3 SENSOR: 192.168.0.81 %s\n"
        "S3 VALVE: 192.168.0.82 %s\n"
        "M31 MODBUS: 192.168.0.90:502\n"
        "TMC: %s",
        input_tds_valid ? "DATA" : "NO DATA",
        valve_status.online ? "ONLINE" : "OFFLINE",
        valve_status.tmc_uart_ok ? "OK" : "n.a."
    );

    lv_textarea_set_text(ui_debug_screen_textarea_1, system_buf);
}


static void init_p4_cpu_temperature_sensor(void)
{
    temperature_sensor_config_t temp_sensor_config = {
        .range_min = -10,
        .range_max = 80,
    };

    if(temperature_sensor_install(&temp_sensor_config, &p4_temp_sensor) == ESP_OK) {
        temperature_sensor_enable(p4_temp_sensor);
    }
}

static void update_p4_cpu_temperature(void)
{
    if(!p4_temp_sensor) {
        temp_p4_cpu_valid = false;
        return;
    }

    float temp_c = 0.0f;

    if(temperature_sensor_get_celsius(p4_temp_sensor, &temp_c) == ESP_OK) {
        temp_p4_cpu_c = temp_c;
        temp_p4_cpu_valid = true;
    } else {
        temp_p4_cpu_valid = false;
    }
}

static void p4_cpu_temperature_timer_cb(lv_timer_t * timer)
{
    (void) timer;

    update_p4_cpu_temperature();
    update_aux_temperature_labels();
}

static void format_hours_minutes(uint64_t total_seconds,
                                 lv_obj_t * hours_label,
                                 lv_obj_t * minutes_label)
{
    uint64_t hours = total_seconds / 3600ULL;
    uint64_t minutes = (total_seconds % 3600ULL) / 60ULL;

    char hours_buf[32];
    char minutes_buf[16];

    snprintf(hours_buf, sizeof(hours_buf), "%llu h",
             (unsigned long long)hours);
    snprintf(minutes_buf, sizeof(minutes_buf), "%llu m",
             (unsigned long long)minutes);

    if(hours_label) lv_label_set_text(hours_label, hours_buf);
    if(minutes_label) lv_label_set_text(minutes_label, minutes_buf);
}

static void update_log_screen_values(void)
{
    format_hours_minutes(
        log_total_hp_seconds,
        ui_log_screen_label_hp_pump_hours,
        ui_log_screen_label_hp_pump_minutes
    );

    format_hours_minutes(
        log_partial_hp_seconds,
        ui_log_screen_label_hp_pump_hours_partial,
        ui_log_screen_label_hp_pump_minutes_partial
    );

    if(ui_log_screen_label_water_produced_liters) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.1f L",
                 (double)log_total_water_ml / 1000.0);
        lv_label_set_text(ui_log_screen_label_water_produced_liters, buf);
    }

    if(ui_log_screen_label_water_produced_liters_partial) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%.1f L",
                 (double)log_partial_water_ml / 1000.0);
        lv_label_set_text(
            ui_log_screen_label_water_produced_liters_partial,
            buf
        );
    }

    if(ui_log_screen_label_average_prod_lh) {
        char buf[32];
        double average_lph = 0.0;

        if(log_total_hp_seconds > 0) {
            average_lph =
                ((double)log_total_water_ml / 1000.0) *
                3600.0 /
                (double)log_total_hp_seconds;
        }

        snprintf(buf, sizeof(buf), "%.1f l/h", average_lph);
        lv_label_set_text(ui_log_screen_label_average_prod_lh, buf);
    }

    if(ui_log_screen_label_filters_hours_count) {
        char buf[32];
        uint64_t hours = log_filters_hp_seconds / 3600ULL;
        uint64_t minutes = (log_filters_hp_seconds % 3600ULL) / 60ULL;

        snprintf(buf, sizeof(buf), "%llu h %llu m",
                 (unsigned long long)hours,
                 (unsigned long long)minutes);

        lv_label_set_text(ui_log_screen_label_filters_hours_count, buf);
    }
}

static void save_logs_to_nvs(void)
{
    nvs_handle_t nvs;

    esp_err_t err = nvs_open("nerd_logs", NVS_READWRITE, &nvs);
    if(err != ESP_OK)
        return;

    nvs_set_u64(nvs, "total_s", log_total_hp_seconds);
    nvs_set_u64(nvs, "total_ml", log_total_water_ml);
    nvs_set_u64(nvs, "part_s", log_partial_hp_seconds);
    nvs_set_u64(nvs, "part_ml", log_partial_water_ml);
    nvs_set_u64(nvs, "filt_s", log_filters_hp_seconds);

    nvs_commit(nvs);
    nvs_close(nvs);
}

static void load_logs_from_nvs(void)
{
    nvs_handle_t nvs;

    if(nvs_open("nerd_logs", NVS_READONLY, &nvs) != ESP_OK)
        return;

    nvs_get_u64(nvs, "total_s", &log_total_hp_seconds);
    nvs_get_u64(nvs, "total_ml", &log_total_water_ml);
    nvs_get_u64(nvs, "part_s", &log_partial_hp_seconds);
    nvs_get_u64(nvs, "part_ml", &log_partial_water_ml);
    nvs_get_u64(nvs, "filt_s", &log_filters_hp_seconds);

    nvs_close(nvs);
}

static void log_add_water_for_one_second(void)
{
    if(!input_flow_valid || input_flow_lph <= 0.0f)
        return;

    double ml_this_second = (double)input_flow_lph / 3.6;

    log_total_water_fraction_ml += ml_this_second;
    log_partial_water_fraction_ml += ml_this_second;

    if(log_total_water_fraction_ml >= 1.0) {
        uint64_t whole_ml = (uint64_t)log_total_water_fraction_ml;
        log_total_water_ml += whole_ml;
        log_total_water_fraction_ml -= (double)whole_ml;
    }

    if(log_partial_water_fraction_ml >= 1.0) {
        uint64_t whole_ml = (uint64_t)log_partial_water_fraction_ml;
        log_partial_water_ml += whole_ml;
        log_partial_water_fraction_ml -= (double)whole_ml;
    }
}

static void log_runtime_timer_cb(lv_timer_t * timer)
{
    (void)timer;

    if(hp_pump_on) {
        log_total_hp_seconds++;
        log_partial_hp_seconds++;
        log_filters_hp_seconds++;

        log_add_water_for_one_second();

        log_seconds_since_save++;

        if(log_seconds_since_save >= LOG_SAVE_INTERVAL_SECONDS) {
            save_logs_to_nvs();
            log_seconds_since_save = 0;
        }
    }

    if(log_previous_hp_pump_on && !hp_pump_on) {
        save_logs_to_nvs();
        log_seconds_since_save = 0;
    }

    log_previous_hp_pump_on = hp_pump_on;
    update_log_screen_values();
}

static lv_obj_t * log_reset_label(log_reset_target_t target)
{
    switch(target) {
        case LOG_RESET_HOURS:
            return ui_log_screen_label_reset_hours;
        case LOG_RESET_LITERS:
            return ui_log_screen_label_reset_liters;
        case LOG_RESET_FILTERS:
            return ui_log_screen_label_reset_filters;
        default:
            return NULL;
    }
}

static lv_obj_t * log_reset_button(log_reset_target_t target)
{
    switch(target) {
        case LOG_RESET_HOURS:
            return ui_log_screen_btn_reset_hours;
        case LOG_RESET_LITERS:
            return ui_log_screen_btn_reset_liters;
        case LOG_RESET_FILTERS:
            return ui_log_screen_btn_reset_filters;
        default:
            return NULL;
    }
}

static void log_reset_cancel_confirmation(void)
{
    if(log_reset_timer) {
        lv_timer_del(log_reset_timer);
        log_reset_timer = NULL;
    }

    lv_obj_t * label = log_reset_label(log_reset_pending);
    lv_obj_t * button = log_reset_button(log_reset_pending);

    if(label)
        lv_label_set_text(label, "RESET");

    set_checked(button, false);

    log_reset_pending = LOG_RESET_NONE;
    log_reset_seconds_remaining = 0;
}

static void log_reset_timer_cb(lv_timer_t * timer)
{
    (void)timer;

    if(log_reset_seconds_remaining > 0)
        log_reset_seconds_remaining--;

    if(log_reset_seconds_remaining <= 0)
        log_reset_cancel_confirmation();
}

static void log_reset_apply(log_reset_target_t target)
{
    switch(target) {
        case LOG_RESET_HOURS:
            log_partial_hp_seconds = 0;
            break;

        case LOG_RESET_LITERS:
            log_partial_water_ml = 0;
            log_partial_water_fraction_ml = 0.0;
            break;

        case LOG_RESET_FILTERS:
            log_filters_hp_seconds = 0;
            break;

        default:
            return;
    }

    log_reset_cancel_confirmation();
    update_log_screen_values();
    save_logs_to_nvs();
}

static void log_reset_request(log_reset_target_t target)
{
    if(log_reset_pending == target &&
       log_reset_seconds_remaining > 0) {
        log_reset_apply(target);
        return;
    }

    log_reset_cancel_confirmation();

    log_reset_pending = target;
    log_reset_seconds_remaining = LOG_RESET_CONFIRM_SECONDS;

    lv_obj_t * label = log_reset_label(target);
    lv_obj_t * button = log_reset_button(target);

    if(label)
        lv_label_set_text(label, "PRESS AGAIN\nWITHIN 10 SEC");

    set_checked(button, true);

    log_reset_timer = lv_timer_create(log_reset_timer_cb, 1000, NULL);
}

static void log_reset_hours_event(lv_event_t * e)
{
    if(lv_event_get_code(e) == LV_EVENT_CLICKED)
        log_reset_request(LOG_RESET_HOURS);
}

static void log_reset_liters_event(lv_event_t * e)
{
    if(lv_event_get_code(e) == LV_EVENT_CLICKED)
        log_reset_request(LOG_RESET_LITERS);
}

static void log_reset_filters_event(lv_event_t * e)
{
    if(lv_event_get_code(e) == LV_EVENT_CLICKED)
        log_reset_request(LOG_RESET_FILTERS);
}

static void settings_save_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    settings_flush_saved_index = settings_flush_runtime_index;
    settings_flow_fine_saved_index = settings_flow_fine_runtime_index;
    settings_flow_sensor_saved_index = settings_flow_sensor_runtime_index;
    settings_step_speed_saved_index = settings_step_speed_runtime_index;

    save_settings_to_nvs();
	
	ui_logic_set_flow_hz(
    input_flow_hz,
    input_flow_hz_valid
);

    printf("Settings saved: flush=%d fine=%d sensor=%d speed=%d\n",
           settings_flush_saved_index,
           settings_flow_fine_saved_index,
           settings_flow_sensor_saved_index,
           settings_step_speed_saved_index);
}

static void settings_flush_preset_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED)
        return;

    settings_flush_runtime_index = clamp_int(
        (int)lv_roller_get_selected(ui_settings_screen_roller_flush_preset),
        0,
        SETTINGS_FLUSH_MAX_INDEX
    );

    if(!flushing_cycle_on)
        update_settings_flushing_ttg();
}

static void settings_flow_fine_tuning_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED)
        return;

    settings_flow_fine_runtime_index = clamp_int(
        (int)lv_roller_get_selected(ui_settings_screen_roller_flow_fine_tuning),
        0,
        SETTINGS_FLOW_FINE_MAX_INDEX
    );
}

static void settings_flow_sensor_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED)
        return;

    settings_flow_sensor_runtime_index = clamp_int(
        (int)lv_roller_get_selected(ui_settings_screen_roller_flow_sens_selector),
        0,
        SETTINGS_FLOW_SENSOR_MAX_INDEX
    );
}

static void settings_step_speed_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED)
        return;

    settings_step_speed_runtime_index = clamp_int(
        (int)lv_roller_get_selected(ui_settings_screen_roller_step_speed),
        0,
        SETTINGS_STEP_SPEED_MAX_INDEX
    );
}

static void save_settings_to_nvs(void)
{
    nvs_handle_t nvs;

    esp_err_t err = nvs_open("nerd_settings", NVS_READWRITE, &nvs);
    if(err != ESP_OK)
        return;

    nvs_set_i32(nvs, "flush", settings_flush_saved_index);
    nvs_set_i32(nvs, "flowfine", settings_flow_fine_saved_index);
    nvs_set_i32(nvs, "flowsens", settings_flow_sensor_saved_index);
    nvs_set_i32(nvs, "stepspeed", settings_step_speed_saved_index);
    nvs_set_i32(nvs, "oplimit", overpressure_limit_saved_bar);

    nvs_commit(nvs);
    nvs_close(nvs);
}

static void load_settings_from_nvs(void)
{
    nvs_handle_t nvs;

    esp_err_t err = nvs_open("nerd_settings", NVS_READONLY, &nvs);
    if(err != ESP_OK)
        return;

    int32_t value = 0;

    if(nvs_get_i32(nvs, "flush", &value) == ESP_OK)
        settings_flush_saved_index = clamp_int((int)value, 0, SETTINGS_FLUSH_MAX_INDEX);

    if(nvs_get_i32(nvs, "flowfine", &value) == ESP_OK)
        settings_flow_fine_saved_index = clamp_int((int)value, 0, SETTINGS_FLOW_FINE_MAX_INDEX);

    if(nvs_get_i32(nvs, "flowsens", &value) == ESP_OK)
        settings_flow_sensor_saved_index = clamp_int((int)value, 0, SETTINGS_FLOW_SENSOR_MAX_INDEX);

    if(nvs_get_i32(nvs, "stepspeed", &value) == ESP_OK)
        settings_step_speed_saved_index = clamp_int((int)value, 0, SETTINGS_STEP_SPEED_MAX_INDEX);

    if(nvs_get_i32(nvs, "oplimit", &value) == ESP_OK) {
        overpressure_limit_saved_bar = clamp_int(
            (int)value,
            OVERPRESSURE_LIMIT_MIN_BAR,
            OVERPRESSURE_LIMIT_MAX_BAR
        );
    }

    overpressure_limit_runtime_bar =
        overpressure_limit_saved_bar;

    nvs_close(nvs);
}

static void apply_saved_settings_to_rollers(void)
{
    settings_flush_runtime_index = settings_flush_saved_index;
    settings_flow_fine_runtime_index = settings_flow_fine_saved_index;
    settings_flow_sensor_runtime_index = settings_flow_sensor_saved_index;
    settings_step_speed_runtime_index = settings_step_speed_saved_index;

    if(ui_settings_screen_roller_flush_preset)
        lv_roller_set_selected(ui_settings_screen_roller_flush_preset, settings_flush_runtime_index, LV_ANIM_OFF);

    if(ui_settings_screen_roller_flow_fine_tuning)
        lv_roller_set_selected(ui_settings_screen_roller_flow_fine_tuning, settings_flow_fine_runtime_index, LV_ANIM_OFF);

    if(ui_settings_screen_roller_flow_sens_selector)
        lv_roller_set_selected(ui_settings_screen_roller_flow_sens_selector, settings_flow_sensor_runtime_index, LV_ANIM_OFF);

    if(ui_settings_screen_roller_step_speed)
        lv_roller_set_selected(ui_settings_screen_roller_step_speed, settings_step_speed_runtime_index, LV_ANIM_OFF);

    update_settings_flushing_ttg();
}

static int get_flush_seconds_from_index(int index)
{
    const int values_min[] = {2, 3, 4, 5, 6, 7, 8, 9, 10, 15, 20};

    if(index < 0 || index >= 11)
        index = 1; // default 3 min

    return values_min[index] * 60;
}

static void update_flushing_countdown_label(void)
{
    if(!ui_settings_screen_label_ttg_time)
        return;

    static char buf[16];

    int min = flushing_remaining_seconds / 60;
    int sec = flushing_remaining_seconds % 60;

    snprintf(buf, sizeof(buf), "%d:%02d", min, sec);
    lv_label_set_text(ui_settings_screen_label_ttg_time, buf);
}

static void flushing_timer_cb(lv_timer_t * timer)
{
    (void) timer;

    if(flushing_remaining_seconds > 0)
        flushing_remaining_seconds--;

    update_flushing_countdown_label();

    if(flushing_remaining_seconds <= 0) {
        flushing_cycle_on = false;

        if(flushing_timer) {
            lv_timer_del(flushing_timer);
            flushing_timer = NULL;
        }

        update_flushing_cycle_state();
        update_machine_outputs();
        nerd_m31_write_coil(M31_COIL_FLUSH_VALVE, false);
        update_settings_flushing_ttg();

        printf("FLUSHING CYCLE: complete - DO3 coil 2 OFF\n");
    }
}

static void start_flushing_countdown(void)
{
    flushing_remaining_seconds = get_flush_seconds_from_index(settings_flush_runtime_index);

    update_flushing_countdown_label();

    if(flushing_timer) {
        lv_timer_del(flushing_timer);
        flushing_timer = NULL;
    }

    flushing_timer = lv_timer_create(flushing_timer_cb, 1000, NULL);
}

static void stop_flushing_countdown(void)
{
    if(flushing_timer) {
        lv_timer_del(flushing_timer);
        flushing_timer = NULL;
    }

    flushing_remaining_seconds = 0;
    update_settings_flushing_ttg();
}



static void update_overpressure_limit_debug_ui(void)
{
    if(ui_debug_screen_label_overpressure_value) {
        static char value_buf[16];

        snprintf(
            value_buf,
            sizeof(value_buf),
            "%d bar",
            overpressure_limit_runtime_bar
        );

        lv_label_set_text(
            ui_debug_screen_label_overpressure_value,
            value_buf
        );
    }

    if(ui_debug_screen_label_overpressure_save) {
        lv_label_set_text(
            ui_debug_screen_label_overpressure_save,
            overpressure_limit_runtime_bar ==
                overpressure_limit_saved_bar
                    ? "SETTINGS STORED"
                    : "PRESS TO SAVE"
        );
    }
}

static void overpressure_limit_minus_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    overpressure_limit_runtime_bar = clamp_int(
        overpressure_limit_runtime_bar - 1,
        OVERPRESSURE_LIMIT_MIN_BAR,
        OVERPRESSURE_LIMIT_MAX_BAR
    );

    update_overpressure_limit_debug_ui();
}

static void overpressure_limit_plus_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    overpressure_limit_runtime_bar = clamp_int(
        overpressure_limit_runtime_bar + 1,
        OVERPRESSURE_LIMIT_MIN_BAR,
        OVERPRESSURE_LIMIT_MAX_BAR
    );

    update_overpressure_limit_debug_ui();
}

static void overpressure_limit_save_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    overpressure_limit_saved_bar = clamp_int(
        overpressure_limit_runtime_bar,
        OVERPRESSURE_LIMIT_MIN_BAR,
        OVERPRESSURE_LIMIT_MAX_BAR
    );

    overpressure_limit_runtime_bar =
        overpressure_limit_saved_bar;

    save_settings_to_nvs();
    update_overpressure_limit_debug_ui();

    printf(
        "OVERPRESSURE LIMIT: saved %d bar\n",
        overpressure_limit_saved_bar
    );
}

static bool overpressure_is_active(void)
{
    return overpressure_state != OVERPRESSURE_IDLE;
}

static void overpressure_reset(void)
{
    if(overpressure_timer) {
        lv_timer_del(overpressure_timer);
        overpressure_timer = NULL;
    }

    overpressure_state = OVERPRESSURE_IDLE;
    overpressure_phase_seconds = 0;
    overpressure_homing_started_ms = 0;
    overpressure_homing_seen_active = false;

    /*
     * Pumps remain OFF.
     * After homing completes, a new start requires a fresh manual command.
     */
    set_checked(ui_main_screen_btn_auto_stop, false);
    auto_stop_visual_set_label("AUTO\nSTOP");
}

static void overpressure_timer_cb(lv_timer_t * timer)
{
    (void) timer;

    switch(overpressure_state) {
        case OVERPRESSURE_HOMING: {
            nerd_valve_status_t status =
                nerd_valve_client_get_status();

            uint32_t now = lv_tick_get();

            /*
             * /home_open is asynchronous. The first status sample can still
             * be the previous idle/homed state. First observe the real cycle.
             */
            if(status.online &&
               (status.moving || !status.homed)) {
                overpressure_homing_seen_active = true;
            }

            if(status.online &&
               overpressure_homing_seen_active &&
               status.homed &&
               !status.moving) {
                overpressure_state = OVERPRESSURE_COMPLETE;
                overpressure_phase_seconds = 2;

                auto_stop_visual_set_label("COMPLETE");

                printf(
                    "OVERPRESSURE: real valve homing complete at %.2f turns\n",
                    status.turns
                );
            } else if(overpressure_homing_started_ms != 0 &&
                      (uint32_t)(
                          now - overpressure_homing_started_ms
                      ) > AUTO_STOP_HOMING_TIMEOUT_MS) {
                overpressure_state = OVERPRESSURE_COMPLETE;
                overpressure_phase_seconds = 4;

                auto_stop_visual_set_label("HOME\nFAIL");

                printf(
                    "OVERPRESSURE: valve homing timeout - pumps remain OFF\n"
                );
            } else {
                auto_stop_visual_set_label(
                    status.online
                        ? "VALVE\nHOMING"
                        : "VALVE\nOFFLINE"
                );
            }

            break;
        }

        case OVERPRESSURE_COMPLETE:
            if(overpressure_phase_seconds > 0)
                overpressure_phase_seconds--;

            if(overpressure_phase_seconds <= 0)
                overpressure_reset();
            break;

        case OVERPRESSURE_IDLE:
        default:
            overpressure_reset();
            break;
    }
}

static void overpressure_trigger(void)
{
    if(overpressure_is_active())
        return;

    if(start_auto_on)
        auto_production_stop_tracking("OVERPRESSURE");

    /*
     * Overpressure has priority over AUTO STOP.
     * Stop any AUTO STOP timer/sequence before proceeding.
     */
    if(auto_stop_visual_timer) {
        lv_timer_del(auto_stop_visual_timer);
        auto_stop_visual_timer = NULL;
    }

    auto_stop_visual_state = AUTO_STOP_VISUAL_IDLE;
    auto_stop_visual_countdown_seconds = 0;
    auto_stop_visual_phase_seconds = 0;
    auto_stop_homing_started_ms = 0;
    auto_stop_homing_seen_active = false;

    /*
     * Stop every valve command source before emergency homing.
     */
    auto_pressure_on = false;
    auto_pressure_reset_controller();
    valve_cancel_manual_hold();
    update_auto_pressure_state();

    /*
     * Immediate physical shutdown:
     * HP Pump OFF first, then Feed Pump OFF.
     */
    hp_pump_on = false;
    feed_pump_on = false;

    update_hp_pump_state();
    update_feed_pump_state();
    update_machine_outputs();

    nerd_m31_write_coil(M31_COIL_HP_PUMP, false);
    nerd_m31_write_coil(M31_COIL_FEED_PUMP, false);

    set_checked(ui_main_screen_btn_auto_stop, true);
    auto_stop_visual_set_label("OVERPRESSURE");

    printf(
        "OVERPRESSURE: %.2f bar > %.2f bar - both pumps OFF immediately\n",
        input_pressure_bar,
        (float)overpressure_limit_saved_bar
    );

    /*
     * Immediately request the real S3 open-side homing cycle.
     * Pumps remain OFF regardless of command success or valve status.
     */
    nerd_valve_status_t status =
        nerd_valve_client_get_status();

    if(!status.online) {
        overpressure_state = OVERPRESSURE_COMPLETE;
        overpressure_phase_seconds = 4;

        auto_stop_visual_set_label("VALVE\nOFFLINE");

        printf(
            "OVERPRESSURE: Valve Node offline - homing not started, pumps remain OFF\n"
        );
    } else if(!nerd_valve_client_home_open()) {
        overpressure_state = OVERPRESSURE_COMPLETE;
        overpressure_phase_seconds = 4;

        auto_stop_visual_set_label("HOME\nCMD FAIL");

        printf(
            "OVERPRESSURE: home_open command not queued - pumps remain OFF\n"
        );
    } else {
        overpressure_state = OVERPRESSURE_HOMING;
        overpressure_phase_seconds = 0;
        overpressure_homing_started_ms = lv_tick_get();
        overpressure_homing_seen_active = false;

        auto_stop_visual_set_label("VALVE\nHOMING");

        printf(
            "OVERPRESSURE: real valve HOME OPEN requested\n"
        );
    }

    if(overpressure_timer) {
        lv_timer_del(overpressure_timer);
        overpressure_timer = NULL;
    }

    overpressure_timer =
        lv_timer_create(overpressure_timer_cb, 1000, NULL);
}

static void auto_stop_visual_set_label(const char * text)
{
    if(ui_main_screen_label_auto_stop)
        lv_label_set_text(ui_main_screen_label_auto_stop, text);
}

static bool auto_stop_visual_is_active(void)
{
    return auto_stop_visual_state != AUTO_STOP_VISUAL_IDLE;
}

static void auto_stop_visual_reset(void)
{
    if(auto_stop_visual_timer) {
        lv_timer_del(auto_stop_visual_timer);
        auto_stop_visual_timer = NULL;
    }

    auto_stop_visual_state = AUTO_STOP_VISUAL_IDLE;
    auto_stop_visual_countdown_seconds = 0;
    auto_stop_visual_phase_seconds = 0;

    set_checked(ui_main_screen_btn_auto_stop, false);
    auto_stop_visual_set_label("AUTO\nSTOP");

    update_start_auto_state();
    update_auto_production_state();
}

static void auto_stop_visual_emergency_abort(void)
{
    if(!auto_stop_visual_is_active())
        return;

    /*
     * Highest-priority manual override:
     * HP Pump OFF first, then Feed Pump OFF.
     */
    hp_pump_on = false;
    feed_pump_on = false;

    update_hp_pump_state();
    update_feed_pump_state();
    update_machine_outputs();

    nerd_m31_write_coil(M31_COIL_HP_PUMP, false);
    nerd_m31_write_coil(M31_COIL_FEED_PUMP, false);

    auto_stop_visual_state = AUTO_STOP_VISUAL_ABORT_DELAY;
    auto_stop_visual_phase_seconds = 2;

    set_checked(ui_main_screen_btn_auto_stop, true);
    auto_stop_visual_set_label("EMERGENCY\nSTOP");

    printf("AUTO STOP: emergency manual abort - both pumps OFF\n");
}

static void auto_stop_visual_timer_cb(lv_timer_t * timer)
{
    (void) timer;

    static char countdown_buf[24];

    switch(auto_stop_visual_state) {
        case AUTO_STOP_VISUAL_HOMING: {
            nerd_valve_status_t status = nerd_valve_client_get_status();
            uint32_t now = lv_tick_get();

            if(status.online && (status.moving || !status.homed))
                auto_stop_homing_seen_active = true;

            if(status.online &&
               auto_stop_homing_seen_active &&
               status.homed &&
               !status.moving) {
                auto_stop_visual_state = AUTO_STOP_VISUAL_COUNTDOWN;
                auto_stop_visual_countdown_seconds =
                    AUTO_STOP_COUNTDOWN_SECONDS;

                snprintf(
                    countdown_buf,
                    sizeof(countdown_buf),
                    "STOP IN\n%d s",
                    auto_stop_visual_countdown_seconds
                );

                auto_stop_visual_set_label(countdown_buf);

                printf(
                    "AUTO STOP: valve homing complete at %.2f turns - countdown started\n",
                    status.turns
                );
            } else if(auto_stop_homing_started_ms != 0 &&
                      (uint32_t)(now - auto_stop_homing_started_ms) >
                          AUTO_STOP_HOMING_TIMEOUT_MS) {
                /*
                 * Fail safe: if valve homing does not complete, do not keep
                 * the HP pump running forever. Stop HP now and continue with
                 * the existing Feed Pump OFF delay.
                 */
                hp_pump_on = false;
                update_hp_pump_state();
                update_machine_outputs();
                nerd_m31_write_coil(M31_COIL_HP_PUMP, false);

                auto_stop_visual_state = AUTO_STOP_VISUAL_HP_OFF;
                auto_stop_visual_phase_seconds = 2;
                auto_stop_visual_set_label("HOME FAIL\nHP OFF");

                printf("AUTO STOP: valve homing timeout - HP Pump OFF\n");
            } else {
                auto_stop_visual_set_label(
                    status.online ? "VALVE\nHOMING" : "VALVE\nOFFLINE"
                );
            }
            break;
        }

        case AUTO_STOP_VISUAL_COUNTDOWN:
            if(auto_stop_visual_countdown_seconds > 0)
                auto_stop_visual_countdown_seconds--;

            if(auto_stop_visual_countdown_seconds > 0) {
                snprintf(
                    countdown_buf,
                    sizeof(countdown_buf),
                    "STOP IN\n%d s",
                    auto_stop_visual_countdown_seconds
                );

                auto_stop_visual_set_label(countdown_buf);
            } else {
                /*
                 * Normal AUTO STOP:
                 * HP Pump OFF first.
                 */
                hp_pump_on = false;
                update_hp_pump_state();
                update_machine_outputs();
                nerd_m31_write_coil(M31_COIL_HP_PUMP, false);

                auto_stop_visual_state = AUTO_STOP_VISUAL_HP_OFF;
                auto_stop_visual_phase_seconds = 2;
                auto_stop_visual_set_label("HP PUMP\nOFF");

                printf("AUTO STOP: HP Pump OFF\n");
            }
            break;

        case AUTO_STOP_VISUAL_HP_OFF:
            if(auto_stop_visual_phase_seconds > 0)
                auto_stop_visual_phase_seconds--;

            if(auto_stop_visual_phase_seconds <= 0) {
                /*
                 * Two seconds after HP Pump OFF:
                 * Feed Pump OFF and sequence complete.
                 */
                feed_pump_on = false;
                update_feed_pump_state();
                update_machine_outputs();
                nerd_m31_write_coil(M31_COIL_FEED_PUMP, false);

                auto_stop_visual_state = AUTO_STOP_VISUAL_COMPLETE;
                auto_stop_visual_phase_seconds = 2;
                auto_stop_visual_set_label("COMPLETE");

                printf("AUTO STOP: Feed Pump OFF - sequence complete\n");
            }
            break;

        case AUTO_STOP_VISUAL_ABORT_DELAY:
            /*
             * Both pumps are already OFF.
             * Wait approximately two seconds before simulated homing.
             */
            if(auto_stop_visual_phase_seconds > 0)
                auto_stop_visual_phase_seconds--;

            if(auto_stop_visual_phase_seconds <= 0) {
                auto_stop_visual_state = AUTO_STOP_VISUAL_ABORT_HOMING;
                auto_stop_visual_phase_seconds = 2;
                auto_stop_visual_set_label("VALVE\nHOMING");

                printf("AUTO STOP abort: simulated valve homing\n");
            }
            break;

        case AUTO_STOP_VISUAL_ABORT_HOMING:
            if(auto_stop_visual_phase_seconds > 0)
                auto_stop_visual_phase_seconds--;

            if(auto_stop_visual_phase_seconds <= 0) {
                auto_stop_visual_state = AUTO_STOP_VISUAL_COMPLETE;
                auto_stop_visual_phase_seconds = 2;
                auto_stop_visual_set_label("COMPLETE");
            }
            break;

        case AUTO_STOP_VISUAL_COMPLETE:
            if(auto_stop_visual_phase_seconds > 0)
                auto_stop_visual_phase_seconds--;

            if(auto_stop_visual_phase_seconds <= 0)
                auto_stop_visual_reset();
            break;

        case AUTO_STOP_VISUAL_IDLE:
        default:
            auto_stop_visual_reset();
            break;
    }
}

static bool auto_stop_start(const char * source)
{
    /*
     * Single soft-stop entry point:
     * Main Screen, TIME target and LITERS target all call this.
     */
    if(overpressure_is_active() || auto_stop_visual_is_active())
        return false;

    nerd_valve_status_t status = nerd_valve_client_get_status();

    if(!status.online) {
        set_checked(ui_main_screen_btn_auto_stop, false);
        auto_stop_visual_set_label("VALVE\nOFFLINE");
        printf("AUTO STOP: rejected - Valve Node offline\n");
        return false;
    }

    if(start_auto_on)
        auto_production_stop_tracking(NULL);

    auto_pressure_on = false;
    auto_pressure_reset_controller();
    valve_cancel_manual_hold();
    update_auto_pressure_state();

    auto_stop_visual_state = AUTO_STOP_VISUAL_HOMING;
    auto_stop_visual_countdown_seconds = 0;
    auto_stop_visual_phase_seconds = 0;
    auto_stop_homing_started_ms = lv_tick_get();
    auto_stop_homing_seen_active = false;

    set_checked(ui_main_screen_btn_auto_stop, true);
    auto_stop_visual_set_label("VALVE\nHOMING");

    if(auto_stop_visual_timer) {
        lv_timer_del(auto_stop_visual_timer);
        auto_stop_visual_timer = NULL;
    }

    auto_stop_visual_timer =
        lv_timer_create(auto_stop_visual_timer_cb, 1000, NULL);

    if(!nerd_valve_client_home_open()) {
        auto_stop_visual_reset();
        auto_stop_visual_set_label("HOME\nCMD FAIL");
        printf("AUTO STOP: rejected - home_open command not queued\n");
        return false;
    }

    printf(
        "AUTO STOP: started by %s - real valve homing requested\n",
        source ? source : "UNKNOWN"
    );

    return true;
}

static void auto_stop_visual_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    auto_stop_start("MAIN SCREEN");
}

static void debug_valve_home_event(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_LONG_PRESSED)
        return;

    if(auto_stop_visual_is_active() || overpressure_is_active()) {
        printf("DEBUG VALVE HOME ignored - stop sequence active\n");
        return;
    }

    nerd_valve_status_t status = nerd_valve_client_get_status();

    if(!status.online) {
        printf("DEBUG VALVE HOME rejected - Valve Node offline\n");
        return;
    }

    if(valve_startup_state == VALVE_STARTUP_HOMING) {
        printf("DEBUG VALVE HOME ignored - homing already active\n");
        return;
    }

    auto_pressure_on = false;
    auto_pressure_reset_controller();
    valve_cancel_manual_hold();
    update_auto_pressure_state();

    if(nerd_valve_client_home_open()) {
        valve_homing_started_ms = lv_tick_get();
        valve_homing_seen_active = false;
        valve_startup_state = VALVE_STARTUP_HOMING;
        valve_next_command_ms =
            valve_homing_started_ms + VALVE_MANUAL_BLOCK_PAUSE_MS;

        printf("DEBUG VALVE HOME: HOME OPEN requested\n");
    } else {
        printf("DEBUG VALVE HOME rejected - command not queued\n");
    }
}




void ui_logic_init(void)
{

    // Persistent settings
    esp_err_t nvs_err = nvs_flash_init();
    if(nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    load_settings_from_nvs();
    apply_saved_settings_to_rollers();
    load_logs_from_nvs();

    /*
     * Refresh the Debug screen with the value loaded from NVS.
     * The generated label text is only the visual default ("65 bar").
     */
    update_overpressure_limit_debug_ui();

    // Initial UI state sync
    update_water_labels();
    update_feed_pump_state();
    update_hp_pump_state();
    update_flushing_cycle_state();
    update_settings_flushing_ttg();
    update_settings_flushing_text_color();
    update_pressure_preset_label();
    update_autom_target_set_label();
    update_auto_production_state();
    update_start_auto_state();
    update_auto_pressure_state();
    update_hp_pump_fan_state();
    update_auxiliary_fan_state();
    update_tank_diverting_state();
    update_machine_outputs();

    /*
     * Safe startup state on the physical M31.
     * HP Pump is switched OFF before Feed Pump.
     */
    nerd_m31_write_coil(M31_COIL_HP_PUMP, false);
    nerd_m31_write_coil(M31_COIL_FEED_PUMP, false);
    nerd_m31_write_coil(M31_COIL_FLUSH_VALVE, false);
    nerd_m31_write_coil(M31_COIL_TANK_TEST_DIVERT, false);
    nerd_m31_write_coil(M31_COIL_HP_PUMP_FAN, false);
    nerd_m31_write_coil(M31_COIL_AUXILIARY_FAN, false);
    nerd_m31_write_coil(M31_COIL_TANK_1_2_DIVERT, false);
    nerd_m31_write_coil(M31_COIL_TDS_ALARM_BUZZER, false);

    // Temporary simulated values. Replace with real LAN/Modbus values later.
    update_pressure_input(0.0f, false);
    // update_pressure_input(55.4f, true);

    update_tds_input(0, false);
    // update_tds_input(154, true);

    update_flow_input(0.0f, false);
    // update_flow_input(100.0f, true);

	
	init_p4_cpu_temperature_sensor();
	update_p4_cpu_temperature();

    update_aux_temperature_labels();
	
	lv_timer_create(p4_cpu_temperature_timer_cb, 5000, NULL);

    log_previous_hp_pump_on = hp_pump_on;
    log_runtime_timer = lv_timer_create(log_runtime_timer_cb, 1000, NULL);
	
    update_debug_screen_text();

    /*
     * Valve Node supervision starts after UI creation. It waits for the
     * shared HTTP client to see 192.168.0.82, then performs mandatory homing.
     */
    update_valve_position_labels();
    update_auto_pressure_state();

    valve_control_timer =
        lv_timer_create(valve_control_timer_cb, 250, NULL);


    // Global buttons
    if(ui_main_btn_tank_test) lv_obj_add_event_cb(ui_main_btn_tank_test, tank_test_event, LV_EVENT_CLICKED, NULL);
    if(ui_settings_btn_tank_test) lv_obj_add_event_cb(ui_settings_btn_tank_test, tank_test_event, LV_EVENT_CLICKED, NULL);
    if(ui_autom_btn_tank_test) lv_obj_add_event_cb(ui_autom_btn_tank_test, tank_test_event, LV_EVENT_CLICKED, NULL);
    if(ui_log_btn_tank_test) lv_obj_add_event_cb(ui_log_btn_tank_test, tank_test_event, LV_EVENT_CLICKED, NULL);
    if(ui_aux_btn_tank_test) lv_obj_add_event_cb(ui_aux_btn_tank_test, tank_test_event, LV_EVENT_CLICKED, NULL);

    if(ui_main_btn_feed_pump) lv_obj_add_event_cb(ui_main_btn_feed_pump, feed_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_settings_btn_feed_pump) lv_obj_add_event_cb(ui_settings_btn_feed_pump, feed_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_autom_btn_feed_pump) lv_obj_add_event_cb(ui_autom_btn_feed_pump, feed_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_log_btn_feed_pump) lv_obj_add_event_cb(ui_log_btn_feed_pump, feed_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_aux_btn_feed_pump) lv_obj_add_event_cb(ui_aux_btn_feed_pump, feed_pump_event, LV_EVENT_CLICKED, NULL);

    if(ui_main_btn_hp_pump) lv_obj_add_event_cb(ui_main_btn_hp_pump, hp_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_settings_btn_hp_pump) lv_obj_add_event_cb(ui_settings_btn_hp_pump, hp_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_autom_btn_hp_pump) lv_obj_add_event_cb(ui_autom_btn_hp_pump, hp_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_log_btn_hp_pump) lv_obj_add_event_cb(ui_log_btn_hp_pump, hp_pump_event, LV_EVENT_CLICKED, NULL);
    if(ui_aux_btn_hp_pump) lv_obj_add_event_cb(ui_aux_btn_hp_pump, hp_pump_event, LV_EVENT_CLICKED, NULL);

    if(ui_main_btn_flushing_cycle) lv_obj_add_event_cb(ui_main_btn_flushing_cycle, flushing_cycle_event, LV_EVENT_CLICKED, NULL);
    if(ui_settings_btn_flushing_cycle) lv_obj_add_event_cb(ui_settings_btn_flushing_cycle, flushing_cycle_event, LV_EVENT_CLICKED, NULL);
    if(ui_autom_btn_flushing_cycle) lv_obj_add_event_cb(ui_autom_btn_flushing_cycle, flushing_cycle_event, LV_EVENT_CLICKED, NULL);
    if(ui_log_btn_flushing_cycle) lv_obj_add_event_cb(ui_log_btn_flushing_cycle, flushing_cycle_event, LV_EVENT_CLICKED, NULL);
    if(ui_aux_btn_flushing_cycle) lv_obj_add_event_cb(ui_aux_btn_flushing_cycle, flushing_cycle_event, LV_EVENT_CLICKED, NULL);

    // AUTOM screen
    if(ui_autom_screen_roller_target_mode) {
        lv_obj_add_event_cb(
            ui_autom_screen_roller_target_mode,
            target_mode_event,
            LV_EVENT_VALUE_CHANGED,
            NULL
        );

        update_target_mode_label();
    }

    if(ui_autom_screen_btn_countdown_plus) {
        lv_obj_add_event_cb(ui_autom_screen_btn_countdown_plus, autom_target_plus_event, LV_EVENT_CLICKED, NULL);
    }

    if(ui_autom_screen_btn_countdown_minus) {
        lv_obj_add_event_cb(ui_autom_screen_btn_countdown_minus, autom_target_minus_event, LV_EVENT_CLICKED, NULL);
    }

    if(ui_autom_screen_btn_on_off) {
        lv_obj_add_event_cb(ui_autom_screen_btn_on_off, auto_production_event, LV_EVENT_CLICKED, NULL);
    }

    if(ui_autom_screen_btn_start_auto) {
        lv_obj_add_event_cb(ui_autom_screen_btn_start_auto, start_auto_event, LV_EVENT_CLICKED, NULL);
    }

    // LOG screen
    if(ui_log_screen_btn_reset_hours) {
        lv_obj_add_event_cb(
            ui_log_screen_btn_reset_hours,
            log_reset_hours_event,
            LV_EVENT_CLICKED,
            NULL
        );
    }

    if(ui_log_screen_btn_reset_liters) {
        lv_obj_add_event_cb(
            ui_log_screen_btn_reset_liters,
            log_reset_liters_event,
            LV_EVENT_CLICKED,
            NULL
        );
    }

    if(ui_log_screen_btn_reset_filters) {
        lv_obj_add_event_cb(
            ui_log_screen_btn_reset_filters,
            log_reset_filters_event,
            LV_EVENT_CLICKED,
            NULL
        );
    }

    // AUX screen
    if(ui_aux_screen_btn_hp_fan) {
        lv_obj_add_event_cb(ui_aux_screen_btn_hp_fan, hp_pump_fan_event, LV_EVENT_CLICKED, NULL);
    }

    if(ui_aux_screen_btn_aux) {
        lv_obj_add_event_cb(ui_aux_screen_btn_aux, auxiliary_fan_event, LV_EVENT_CLICKED, NULL);
    }

    if(ui_aux_screen_btn_tank_diverting) {
        lv_obj_add_event_cb(ui_aux_screen_btn_tank_diverting, tank_diverting_event, LV_EVENT_CLICKED, NULL);
    }

    // SETTINGS screen
    if(ui_settings_screen_roller_flush_preset) {
        lv_obj_add_event_cb(ui_settings_screen_roller_flush_preset, settings_flush_preset_event, LV_EVENT_VALUE_CHANGED, NULL);
    }

    if(ui_settings_screen_roller_flow_fine_tuning) {
        lv_obj_add_event_cb(ui_settings_screen_roller_flow_fine_tuning, settings_flow_fine_tuning_event, LV_EVENT_VALUE_CHANGED, NULL);
    }

    if(ui_settings_screen_roller_flow_sens_selector) {
        lv_obj_add_event_cb(ui_settings_screen_roller_flow_sens_selector, settings_flow_sensor_event, LV_EVENT_VALUE_CHANGED, NULL);
    }

    if(ui_settings_screen_roller_step_speed) {
        lv_obj_add_event_cb(ui_settings_screen_roller_step_speed, settings_step_speed_event, LV_EVENT_VALUE_CHANGED, NULL);
    }

    if(ui_settings_screen_btn_save) {
        lv_obj_add_event_cb(ui_settings_screen_btn_save, settings_save_event, LV_EVENT_CLICKED, NULL);
    }

    // MAIN screen
    if(ui_main_screen_glow_3) {
        lv_obj_add_event_cb(ui_main_screen_glow_3, pressure_plus_event, LV_EVENT_ALL, NULL);
    }

    if(ui_main_screen_glow_4) {
        lv_obj_add_event_cb(ui_main_screen_glow_4, pressure_minus_event, LV_EVENT_ALL, NULL);
    }

    if(ui_main_screen_btn_auto_stop) {
        lv_obj_add_event_cb(
            ui_main_screen_btn_auto_stop,
            auto_stop_visual_event,
            LV_EVENT_CLICKED,
            NULL
        );
    }

    if(ui_main_screen_switch_auto_pressure) {
        lv_obj_add_event_cb(ui_main_screen_switch_auto_pressure, auto_pressure_event, LV_EVENT_VALUE_CHANGED, NULL);
    }

    // DEBUG screen - valve service controls
    if(ui_debug_screen_btn_valve_open) {
        lv_obj_add_event_cb(
            ui_debug_screen_btn_valve_open,
            pressure_minus_event,
            LV_EVENT_ALL,
            NULL
        );
    }

    if(ui_debug_screen_btn_valve_close) {
        lv_obj_add_event_cb(
            ui_debug_screen_btn_valve_close,
            pressure_plus_event,
            LV_EVENT_ALL,
            NULL
        );
    }

    if(ui_debug_screen_btn_valve_zero_open) {
        lv_obj_add_event_cb(
            ui_debug_screen_btn_valve_zero_open,
            debug_valve_home_event,
            LV_EVENT_ALL,
            NULL
        );
    }

    if(ui_debug_screen_btn_overpressure_minus) {
        lv_obj_add_event_cb(
            ui_debug_screen_btn_overpressure_minus,
            overpressure_limit_minus_event,
            LV_EVENT_CLICKED,
            NULL
        );
    }

    if(ui_debug_screen_btn_overpressure_plus) {
        lv_obj_add_event_cb(
            ui_debug_screen_btn_overpressure_plus,
            overpressure_limit_plus_event,
            LV_EVENT_CLICKED,
            NULL
        );
    }

    if(ui_debug_screen_btn_overpressure_save) {
        lv_obj_add_event_cb(
            ui_debug_screen_btn_overpressure_save,
            overpressure_limit_save_event,
            LV_EVENT_CLICKED,
            NULL
        );
    }
}
