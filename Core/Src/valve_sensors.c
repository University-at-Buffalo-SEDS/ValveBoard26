#include "valve_sensors.h"
#include "valve_sensors_report.h"

#include "board_text.h"
#include "ltc2990.h"
#include "main.h"
#include "persistent_store.h"
#include "telemetry.h"
#include "thread_comm.h"
#include "tx_api.h"

/* LaunchCore persistent store key of the U6 no-load zero ("VCZ0"). Not one
 * of the recovery-critical keys: a missing record only means no zero. */
#define VALVE_CURRENT_ZERO_KEY UINT32_C(0x56435A30)

static valve_current_zero_t g_zero;
static valve_current_zero_capture_t g_capture;
static valve_signals_t g_signals;
volatile uint32_t g_valve_rails_published;
volatile uint32_t g_valve_rails_rejected;
volatile uint32_t g_valve_signals_published;
volatile uint32_t g_valve_current_zero_store_errors;

static float amps_per_volt(void)
{
    return 1.0f / (RSENSE_OHM * CURRENT_DIVIDER_RATIO);
}

float valve_sensors_total_current_a(float diff_v)
{
    return valve_current_amps(diff_v, &g_zero, amps_per_volt(), CURRENT_DRAW_GAIN,
                              CURRENT_DRAW_OFFSET_A);
}

void valve_sensors_init(void)
{
    uint8_t record[VALVE_CURRENT_ZERO_RECORD_BYTES];
    size_t size = sizeof(record);
    /* NOT_FOUND (never captured) leaves the bench fit in use. */
    if (persistent_store_get(VALVE_CURRENT_ZERO_KEY, record, &size) == LAUNCHCORE_PERSIST_OK &&
        valve_current_zero_decode(&g_zero, record, size) != 0) {
        ++g_valve_current_zero_store_errors;
    }
}

static uint8_t pilot_commanded(void)
{
    /* The output latch the solenoid driver writes: the command, read only. */
    return (Solenoid_GPIO_Port->ODR & Solenoid_Pin) != 0U ? 1U : 0U;
}

static void report_text(const char *text)
{
#ifdef TELEMETRY_ENABLED
    (void)log_telemetry_string_asynchronous(SEDS_DT_WARNING, text);
#else
    (void)text;
#endif
}

static void report_zero_result(valve_zero_result_t result, const valve_current_zero_t *zero)
{
    static const char *const reasons[] = {
        [VALVE_ZERO_REFUSED_NOT_IDLE] = "not in Startup or Idle, or Abort latched",
        [VALVE_ZERO_REFUSED_PILOT_ON] = "pilot solenoid on",
        [VALVE_ZERO_REFUSED_NO_READING] = "current monitor not reading",
        [VALVE_ZERO_REFUSED_UNSTABLE] = "current changed during the capture",
        [VALVE_ZERO_REFUSED_OUT_OF_RANGE] = "offset beyond 50 mV",
    };
    char text[112];
    board_text_t out;
    board_text_begin(&out, text, sizeof(text));
    board_text_put(&out, "Valve Board current zero ");
    if (result == VALVE_ZERO_CAPTURED) {
        /* uV and cV keep float formatting out of the image:
         * "captured: %ld uV at VBATT %ld.%02ld V" */
        const long micro = (long)valve_centi(zero->zero_v * 10000.0f);
        const long vbatt = (long)valve_centi(zero->vbatt_v);
        board_text_put(&out, "captured: ");
        board_text_put_signed(&out, micro);
        board_text_put(&out, " uV at VBATT ");
        board_text_put_signed(&out, vbatt / 100L);
        board_text_put(&out, ".");
        board_text_put_unsigned(&out, (unsigned long)((vbatt < 0 ? -vbatt : vbatt) % 100L), 2u);
        board_text_put(&out, " V");
    } else if (result == VALVE_ZERO_PENDING) {
        board_text_put(&out, "not stored: storage error");
    } else {
        board_text_put(&out, "refused: ");
        board_text_put(&out, reasons[result]);
    }
    report_text(text);
}

static void service_zero(float diff_v, float vbatt_v)
{
    if (thread_comm_take_current_zero_request() != 0U) {
        valve_current_zero_capture_begin(&g_capture);
    }
    if (!g_capture.active) return;
    const uint8_t state = thread_comm_get_flight_state();
    const uint8_t idle = (uint8_t)((state == VALVE_FLIGHT_STATE_STARTUP ||
                                    state == VALVE_FLIGHT_STATE_IDLE) &&
                                   thread_comm_get_abort() == 0U);
    valve_current_zero_t captured = g_zero;
    const valve_zero_result_t result = valve_current_zero_capture_step(
        &g_capture, diff_v, vbatt_v, idle, (uint8_t)!pilot_commanded(), &captured);
    if (result == VALVE_ZERO_PENDING) return;
    if (result == VALVE_ZERO_CAPTURED) {
        uint8_t record[VALVE_CURRENT_ZERO_RECORD_BYTES];
        uint8_t verified[VALVE_CURRENT_ZERO_RECORD_BYTES];
        size_t size = sizeof(verified);
        valve_current_zero_t check;
        valve_current_zero_encode(&captured, record);
        /* Applied only once stored and read back, so the board never runs
         * on a zero it would lose at the next reset. */
        if (persistent_store_set(VALVE_CURRENT_ZERO_KEY, record, sizeof(record)) != LAUNCHCORE_PERSIST_OK ||
            persistent_store_get(VALVE_CURRENT_ZERO_KEY, verified, &size) != LAUNCHCORE_PERSIST_OK ||
            valve_current_zero_decode(&check, verified, size) != 0) {
            ++g_valve_current_zero_store_errors;
            report_zero_result(VALVE_ZERO_PENDING, &captured);
            return;
        }
        g_zero = check;
    }
    report_zero_result(result, &g_zero);
}

void valve_sensors_power_pass(const float rails[4], float vcc_v, float diff_v)
{
    service_zero(diff_v, rails[1]);
    float values[VALVE_POWER_RAILS_COUNT];
    values[VALVE_RAIL_12V_V] = rails[0];
    values[VALVE_RAIL_VBATT_V] = rails[1];
    values[VALVE_RAIL_7V_V] = rails[2];
    values[VALVE_RAIL_7V_DUMP_V] = rails[3];
    values[VALVE_RAIL_3V3_V] = vcc_v;
    values[VALVE_RAIL_CURRENT_A] = valve_sensors_total_current_a(diff_v);
    values[VALVE_RAIL_CURRENT_DIFF_V] = diff_v;
    values[VALVE_RAIL_CURRENT_ZERO_V] = g_zero.valid ? g_zero.zero_v : NAN;
    values[VALVE_RAIL_CURRENT_ZERO_VBATT_V] = g_zero.valid ? g_zero.vbatt_v : NAN;
#ifdef TELEMETRY_ENABLED
    if (log_telemetry_asynchronous(SEDS_DT_VALVE_POWER_RAILS, values, VALVE_POWER_RAILS_COUNT,
                                   sizeof(values[0])) == SEDS_OK)
        ++g_valve_rails_published;
    else
        ++g_valve_rails_rejected;
#else
    (void)values;
#endif
}

void valve_sensors_poll_signals(void)
{
    const uint8_t raw = (uint8_t)(
        ((HAL_GPIO_ReadPin(Continuity_GPIO_Port, Continuity_Pin) == GPIO_PIN_SET) << VALVE_SIGNAL_CONTINUITY) |
        ((HAL_GPIO_ReadPin(NO_SIGNAL_GPIO_Port, NO_SIGNAL_Pin) == GPIO_PIN_SET) << VALVE_SIGNAL_NO) |
        ((HAL_GPIO_ReadPin(DUMP_SIGNAL_GPIO_Port, DUMP_SIGNAL_Pin) == GPIO_PIN_SET) << VALVE_SIGNAL_DUMP) |
        ((HAL_GPIO_ReadPin(PILOT_SIGNAL_GPIO_Port, PILOT_SIGNAL_Pin) == GPIO_PIN_SET) << VALVE_SIGNAL_PILOT) |
        (pilot_commanded() << VALVE_SIGNAL_PILOT_COMMAND));
    const uint32_t now = HAL_GetTick();
    const uint8_t bits = valve_signals_debounce(&g_signals, raw, now);
    if (!valve_signals_due(&g_signals, bits, now)) return;
#ifdef TELEMETRY_ENABLED
    float values[VALVE_SIGNALS_COUNT];
    valve_signals_values(bits, values);
    if (log_telemetry_asynchronous(SEDS_DT_VALVE_SIGNALS, values, VALVE_SIGNALS_COUNT,
                                   sizeof(values[0])) != SEDS_OK)
        return;
    ++g_valve_signals_published;
#endif
    valve_signals_mark_sent(&g_signals, bits, now);
}
