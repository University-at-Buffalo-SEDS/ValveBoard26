#ifndef VALVE_SENSORS_REPORT_H
#define VALVE_SENSORS_REPORT_H
/* Board glue for valve_sensors.h: reads the pins, owns the stored U6 zero and
 * publishes VALVE_POWER_RAILS / VALVE_SIGNALS. Every function runs on the
 * Data Acquisition thread; VALVE_COMMAND 17 reaches it as a thread_comm flag
 * (thread_comm_note_current_zero_request).
 * Reporting only: nothing here moves a valve or feeds an abort. */
#include <stdint.h>

/* Loads the stored no-load zero; call once from the Data Acquisition thread
 * before the first power pass. */
void valve_sensors_init(void);
/* Total current (A) from the U6 V1-V2 pin differential; NaN stays NaN. */
float valve_sensors_total_current_a(float diff_v);
/* After each 1 Hz LTC2990 pass: rails[4] = U7 V1..V4 (V), vcc_v = U7 VCC,
 * diff_v = U6 V1-V2. Advances a requested zero capture and publishes
 * VALVE_POWER_RAILS. */
void valve_sensors_power_pass(const float rails[4], float vcc_v, float diff_v);
/* Every Data Acquisition pass (and LTC2990 wait): VALVE_SIGNALS on a
 * debounced change (at most one per 500 ms) and every second. */
void valve_sensors_poll_signals(void);
#endif
