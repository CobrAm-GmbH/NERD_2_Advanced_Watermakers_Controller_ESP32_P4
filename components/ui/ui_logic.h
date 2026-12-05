#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

void ui_logic_init(void);

/**
 * Aggiorna il valore TDS mostrato nella UI.
 *
 * ppm   = valore 0...999
 * valid = false mostra "--"
 */
void ui_logic_set_tds(int ppm, bool valid);

/**
 * Aggiorna il valore pressione mostrato nella UI.
 *
 * bar   = pressione in bar
 * valid = false mostra "-- bar" e "-- psi"
 */
void ui_logic_set_pressure(float bar, bool valid);

/**
 * Aggiorna il flusso partendo dalla frequenza ricevuta
 * dal Sensor Node.
 *
 * hz    = frequenza del sensore in Hz
 * valid = false mostra "-- l/h" e "-- gpd"
 */
void ui_logic_set_flow_hz(float hz, bool valid);

/**
 * Aggiorna le cinque temperature ricevute dal Sensor Node 2.
 *
 * Ogni valore possiede il proprio flag valid.
 * Un valore non valido viene mostrato come "--- °C".
 */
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
);

#ifdef __cplusplus
}
#endif
