#include "VB-Threads.h"
#include <math.h>

#include "ltc2990.h"
#include "pressure_transducer_driver.h"
#include "pressure_sd.h"
#include "telemetry.h"
#include "tx_api.h"
#include "telemetry_rates.h"
#include "power_i2c_recovery.h"
#include "valve_sensors_report.h"

#include <math.h>

extern I2C_HandleTypeDef hi2c2;
extern ADC_HandleTypeDef hadc3;
extern TIM_HandleTypeDef htim3;

TX_THREAD data_acq_thread;

/* Publishing from this thread reaches SEDSnet's queue admission
 * (make_shared_queue_room) whenever the shared transmit queue is over budget,
 * and the LTC2990 wait service can nest a pressure report under a
 * power-monitor read. With SEDSnet's fair admission (dropped in SEDSnet 12)
 * that path measured about 5 KiB in the network simulation: 5.5 KiB left about
 * 600 bytes and failed the 1 KiB floor, 7 KiB kept about 2 KiB. The Release
 * ELF's call graph (frames from the linked code) shows the admission path
 * 504 B shallower without it on SEDSnet 11 main (688 B on the 12.0 preview).
 * The size stays at 7 KiB until the simulation's stack probe re-measures it:
 * the whole-graph static bound (about 14.2 KiB, router paths that cannot all
 * nest at run time) cannot size it. */
#define DATA_ACQ_THREAD_STACK_SIZE (7U * 1024U)
#define DATA_ACQ_REPORT_PERIOD_TICKS ((ULONG)TX_TIMER_TICKS_PER_SECOND)
#define DATA_ACQ_POWER_RETRY_TICKS (5U * TX_TIMER_TICKS_PER_SECOND)
#define DATA_ACQ_STARTUP_DELAY_TICKS (1U * TX_TIMER_TICKS_PER_SECOND)
#define DATA_ACQ_PRESSURE_PERIOD_TICKS VALVE_PRESSURE_REPORT_TICKS
/* Below the Main (control) thread, priority 6. An LTC2990 transaction that
 * fails busy-waits inside HAL (up to LTC2990_TIMEOUT_MS, and HAL's own fixed
 * 25 ms BUSY-flag wait) without yielding; at equal priority with no time
 * slice that held off overpressure and command handling for the whole wait.
 * One level lower, the control loop preempts any such wait at its next tick.
 * The 50 Hz pressure sample keeps its place above the PT SD worker (8). */
#define DATA_ACQ_THREAD_PRIORITY 7U
_Static_assert(TX_TIMER_TICKS_PER_SECOND <= 1000U && 1000U % TX_TIMER_TICKS_PER_SECOND == 0U, "wrapping ms clock");

static LTC2990_Handle_t ltc2990_voltage_handle;
static LTC2990_Handle_t ltc2990_current_handle;
static uint8_t ltc2990_voltage_ready;
static uint8_t ltc2990_current_ready;
static float ltc2990_latest_voltages[4];
static volatile uint32_t data_acq_voltage_init_fail_count;
static volatile uint32_t data_acq_current_init_fail_count;
static volatile uint32_t data_acq_pressure_init_fail_count;
static volatile uint32_t data_acq_pressure_read_fail_count;
static volatile uint32_t data_acq_cycle_count;
static volatile uint32_t data_acq_power_reconfig_count;
/* OX_TANK_PRESSURE publishes the router refused (BOARD_HEALTH word 18). */
volatile uint32_t g_data_acq_pressure_publish_refusals;
static ULONG data_acq_last_power_ticks;
static ULONG data_acq_last_power_retry_ticks;
static ULONG data_acq_last_pressure_ticks;
static ULONG data_acq_thread_stack[DATA_ACQ_THREAD_STACK_SIZE / sizeof(ULONG)];

/* Written only by this thread, read by the control owner. */
static overpressure_sample_t data_acq_pressure_snapshot;

static pressure_transducer_t ox_tank_pressure = {
    .hadc = &hadc3,
    .trigger_timer = &htim3,
    .channel = ADC_CHANNEL_5,
    .min_adc = PRESSURE_TRANSDUCER_MIN_ADC,
    .max_adc = PRESSURE_TRANSDUCER_MAX_ADC,
    .min_pressure = PRESSURE_TRANSDUCER_MIN_PRESSURE,
    .max_pressure = PRESSURE_TRANSDUCER_MAX_PRESSURE,
    .timeout_ms = PRESSURE_TRANSDUCER_ADC_TIMEOUT_MS,
};

void data_acq_latest_pressure(overpressure_sample_t *out)
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    *out = data_acq_pressure_snapshot;
    TX_RESTORE
}

void data_acq_get_latest_voltages(float voltages[4])
{
    if (voltages == TX_NULL) {
        return;
    }

    for (uint8_t i = 0U; i < 4U; i++) {
        voltages[i] = ltc2990_latest_voltages[i];
    }
}

static void data_acq_ltc2990_init(void)
{
    if (power_i2c_needs_recovery(&hi2c2)) {
        ltc2990_voltage_ready = 0U;
        ltc2990_current_ready = 0U;
        if (power_i2c_recover(&hi2c2) != HAL_OK) {
            data_acq_last_power_retry_ticks = tx_time_get();
            return;
        }
    }
    if (ltc2990_voltage_ready == 0U) {
        ltc2990_voltage_ready =
            (LTC2990_Init(&ltc2990_voltage_handle,
                          &hi2c2,
                          LTC2990_I2C_ADDRESS_VOLTAGE,
                          LTC2990_ROLE_VOLTAGE) == 0)
                ? 1U
                : 0U;
        if (ltc2990_voltage_ready == 0U) {
            data_acq_voltage_init_fail_count++;
        }
    }

    if (ltc2990_current_ready == 0U) {
        ltc2990_current_ready =
            (LTC2990_Init(&ltc2990_current_handle,
                          &hi2c2,
                          LTC2990_I2C_ADDRESS_CURRENT,
                          LTC2990_ROLE_CURRENT) == 0)
                ? 1U
                : 0U;
        if (ltc2990_current_ready == 0U) {
            data_acq_current_init_fail_count++;
        }
    }
    data_acq_last_power_retry_ticks = tx_time_get();
}

/* A sensor missing during startup must not remain disabled for the whole
 * run. Retry only failed devices; retain the working current/voltage channel. */
static void data_acq_retry_power_init(void)
{
    const ULONG now = tx_time_get();
    if ((ltc2990_voltage_ready == 0U || ltc2990_current_ready == 0U ||
         power_i2c_needs_recovery(&hi2c2)) &&
        (ULONG)(now - data_acq_last_power_retry_ticks) >= DATA_ACQ_POWER_RETRY_TICKS) {
        data_acq_ltc2990_init();
    }
}

static void data_acq_pressure_init(void)
{
    if (pressureTransducerInit(&ox_tank_pressure) != HAL_OK) {
        data_acq_pressure_init_fail_count++;
    }
}

static void data_acq_report_pressure(void)
{
    pressure_transducer_sample_t sample;
    const ULONG now = tx_time_get();

    if ((ULONG)(now - data_acq_last_pressure_ticks) < DATA_ACQ_PRESSURE_PERIOD_TICKS) {
        return;
    }

    if (pressureTransducerRead(&ox_tank_pressure, &sample) == HAL_OK) {
        /* Settling after power-up: never published, never tank pressure, but
         * still a live acquisition for the overpressure stale check. */
        const uint8_t settling = pressureTransducerSettled(HAL_GetTick()) == 0U;
        /* The published psi, classified once: clamped/full-scale or
         * miscalibrated conversions are faults, never tank pressure. */
        const overpressure_sample_t snapshot = {
            .seq = data_acq_pressure_snapshot.seq + 1U == 0U ? 1U : data_acq_pressure_snapshot.seq + 1U,
            .at_ms = (uint32_t)now * (1000U / TX_TIMER_TICKS_PER_SECOND),
            .raw_adc = sample.raw_adc,
            .psi = sample.pressure,
            .valid = !settling && overpressure_sample_valid(sample.raw_adc, sample.pressure,
                                                            ox_tank_pressure.min_adc,
                                                            ox_tank_pressure.max_adc,
                                                            ox_tank_pressure.max_pressure),
            .settling = settling,
        };
        TX_INTERRUPT_SAVE_AREA
        TX_DISABLE
        data_acq_pressure_snapshot = snapshot;
        TX_RESTORE
        data_acq_last_pressure_ticks = now;
#ifdef TELEMETRY_ENABLED
        /* An invalid sample (clamped, full scale or miscalibrated) is
         * published as NaN, never as the clamped 2000 psi: no consumer may
         * take a railed or disconnected transducer for tank pressure. */
        const float published = snapshot.valid ? sample.pressure : NAN;
        /* A refused publish is a lost telemetry sample: counted for
         * BOARD_HEALTH word 18 ("TXD1"), nothing else changes. */
        if (!settling &&
            log_telemetry_asynchronous(SEDS_DT_OX_TANK_PRESSURE, &published, 1U,
                                       sizeof(published)) != SEDS_OK)
            g_data_acq_pressure_publish_refusals++;
#endif
    } else {
        data_acq_pressure_read_fail_count++;
    }
}

/* Sensor reporting beyond the tank PT (valve_sensors_report.h): the rails
 * and zero capture after each power pass, the digital levels every pass.
 * Kept apart from the pressure path. */
static void data_acq_report_sensors(void)
{
    float rails[4] = {NAN, NAN, NAN, NAN};
    if (ltc2990_voltage_ready != 0U) {
        LTC2990_Get_Values(&ltc2990_voltage_handle, rails);
    }
    valve_sensors_power_pass(rails,
                             ltc2990_voltage_ready != 0U ? LTC2990_Get_Vcc_V(&ltc2990_voltage_handle) : NAN,
                             ltc2990_current_ready != 0U
                                 ? LTC2990_Get_Differential_V(&ltc2990_current_handle, CURRENT_TELEMETRY_CHANNEL_INDEX)
                                 : NAN);
}

/* LTC2990 conversion waits: the 50 Hz pressure sample, then the signals. */
static void data_acq_wait_service(void)
{
    data_acq_report_pressure();
    valve_sensors_poll_signals();
}

/* A monitor reset by a supply dip (servo-move transient) still ACKs but
 * returns to its power-on mode, internal temperature only: its voltage or
 * current never converts again until it is configured anew. */
static uint8_t data_acq_power_monitor_lost(LTC2990_Handle_t *handle, uint8_t *ready)
{
    if ((*ready == 0U) || (LTC2990_Configuration_Lost(handle) == 0)) {
        return 0U;
    }
    *ready = 0U;
    data_acq_power_reconfig_count++;
    return 1U;
}

static void data_acq_report_power(void)
{
    const ULONG now = tx_time_get();

    if ((ULONG)(now - data_acq_last_power_ticks) < DATA_ACQ_REPORT_PERIOD_TICKS) {
        return;
    }

    data_acq_cycle_count++;

    if (ltc2990_voltage_ready != 0U) {
        telemetry_ltc2990_update_voltage(&ltc2990_voltage_handle);
        LTC2990_Get_Values(&ltc2990_voltage_handle, ltc2990_latest_voltages);
    }

    /* Failed transactions busy-wait their HAL timeout without a sleep; the
     * Main thread preempts them (DATA_ACQ_THREAD_PRIORITY). */
    data_acq_report_pressure();
    if (ltc2990_current_ready != 0U) {
        telemetry_ltc2990_update_current(&ltc2990_current_handle);
    }

    data_acq_last_power_ticks = now;
    data_acq_report_pressure();
    data_acq_report_sensors();
    const uint8_t lost = data_acq_power_monitor_lost(&ltc2990_voltage_handle, &ltc2990_voltage_ready) |
                         data_acq_power_monitor_lost(&ltc2990_current_handle, &ltc2990_current_ready);
    if (lost != 0U) {
        data_acq_ltc2990_init();
    }
}

void data_acq_thread_entry(ULONG initial_input)
{
    (void)initial_input;

    tx_thread_sleep(DATA_ACQ_STARTUP_DELAY_TICKS);
    /* Pressure first: its settle window starts before slow power-sensor I2C. */
    data_acq_pressure_init();
    /* The power monitors share this thread. A monitor that stops converting
     * (a reset by a servo-move transient leaves only TINT enabled) holds each
     * read up to 100 ms per channel; keep the 50 Hz pressure sample, which the
     * overpressure stale check and the station rely on, running inside it. */
    LTC2990_Set_Wait_Service(data_acq_wait_service);
    data_acq_ltc2990_init();
    valve_sensors_init();

    for (;;) {
        const ULONG cycle_started = tx_time_get();
        data_acq_report_pressure();
        valve_sensors_poll_signals();
        data_acq_retry_power_init();
        if ((ltc2990_voltage_ready != 0U) || (ltc2990_current_ready != 0U)) {
            data_acq_report_power();
        }
        tx_thread_sleep(valve_pressure_sleep_ticks((ULONG)(tx_time_get() - cycle_started)));
    }
}

UINT create_data_acq_thread(TX_BYTE_POOL *byte_pool)
{
    (void)byte_pool;
#ifdef TELEMETRY_ENABLED
    const UINT pressure_status = pressure_sd_init(&ox_tank_pressure);
    if (pressure_status != TX_SUCCESS) return pressure_status;
#endif

    return tx_thread_create(&data_acq_thread,
                            "Data Acquisition Thread",
                            data_acq_thread_entry,
                            0,
                            data_acq_thread_stack,
                            DATA_ACQ_THREAD_STACK_SIZE,
                            DATA_ACQ_THREAD_PRIORITY,
                            DATA_ACQ_THREAD_PRIORITY,
                            TX_NO_TIME_SLICE,
                            TX_AUTO_START);
}
