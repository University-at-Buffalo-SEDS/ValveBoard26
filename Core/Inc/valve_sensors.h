#ifndef VALVE_SENSORS_H
#define VALVE_SENSORS_H
/* Valve Board sensor reporting: pure logic, no RTOS, HAL or SDK calls, so the
 * host tests compile it as is (tests/test_valve_sensors.py).
 *
 * Two telemetry types report what the board measures beyond the tank PT
 * (docs/data-pipeline.md section 3.1, docs/hardware/total-current-sense.md):
 *
 * - VALVE_POWER_RAILS f32[9], 1 Hz, after each LTC2990 pass: every U7 rail,
 *   U7's own VCC (the 3.3 V rail), the corrected U6 total current, the raw U6
 *   differential and the stored no-load zero with the VBATT it was taken at.
 * - VALVE_SIGNALS f32[5], 0/1 levels: the umbilical inputs and the pilot
 *   solenoid command, sent on any change (checked every 20 ms) and every 1 s.
 *
 * Reporting only. Nothing here feeds a valve, abort or interlock decision. */
#include <math.h>
#include <stdint.h>
#include <string.h>

/* VALVE_POWER_RAILS element order. A value that could not be read is NaN. */
enum {
    VALVE_RAIL_12V_V = 0,       /* U7 V1, /4 divider */
    VALVE_RAIL_VBATT_V = 1,     /* U7 V2, /5.7 (also BATTERY_VOLTAGE) */
    VALVE_RAIL_7V_V = 2,        /* U7 V3, /2.5 */
    VALVE_RAIL_7V_DUMP_V = 3,   /* U7 V4, /2.5 */
    VALVE_RAIL_3V3_V = 4,       /* U7 VCC register: its own 3.3 V supply */
    VALVE_RAIL_CURRENT_A = 5,   /* U6 total current, as BATTERY_CURRENT */
    VALVE_RAIL_CURRENT_DIFF_V = 6, /* U6 V1-V2 at the LTC2990 pins */
    VALVE_RAIL_CURRENT_ZERO_V = 7, /* stored no-load V1-V2, NaN when none */
    VALVE_RAIL_CURRENT_ZERO_VBATT_V = 8, /* VBATT when it was captured */
    VALVE_POWER_RAILS_COUNT = 9,
};

/* VALVE_SIGNALS element order, each 0.0 or 1.0 (pin level, 1 = high). */
enum {
    VALVE_SIGNAL_CONTINUITY = 0,    /* PB15, pull-down: 1 = loop closed */
    VALVE_SIGNAL_NO = 1,            /* PC6 N.O._SIGNAL, umbilical J7 pin 3 */
    VALVE_SIGNAL_DUMP = 2,          /* PB12 DUMP_SIGNAL, umbilical J7 pin 5 */
    VALVE_SIGNAL_PILOT = 3,         /* PC7 PILOT, umbilical J7 pin 4 */
    VALVE_SIGNAL_PILOT_COMMAND = 4, /* PB11 Solenoid output latch (ODR) */
    VALVE_SIGNALS_COUNT = 5,
};

#define VALVE_SIGNALS_PERIOD_MS 1000U

typedef struct {
    uint8_t last_bits;
    uint8_t sent;
    uint32_t last_sent_ms;
} valve_signals_t;

/* 1 when VALVE_SIGNALS should go out now: the first sample, any change, or
 * a full period since the last accepted publication. */
static inline uint8_t valve_signals_due(const valve_signals_t *s, uint8_t bits, uint32_t now_ms)
{
    return (uint8_t)(!s->sent || bits != s->last_bits ||
                     (uint32_t)(now_ms - s->last_sent_ms) >= VALVE_SIGNALS_PERIOD_MS);
}

/* Call only after the publication was accepted, so a refused change is
 * offered again on the next poll. */
static inline void valve_signals_mark_sent(valve_signals_t *s, uint8_t bits, uint32_t now_ms)
{
    s->last_bits = bits;
    s->sent = 1U;
    s->last_sent_ms = now_ms;
}

static inline void valve_signals_values(uint8_t bits, float out[VALVE_SIGNALS_COUNT])
{
    for (unsigned i = 0U; i < (unsigned)VALVE_SIGNALS_COUNT; ++i)
        out[i] = ((bits >> i) & 1U) ? 1.0f : 0.0f;
}

/* ---- U6 total current: stored no-load zero ----------------------------
 *
 * U6 reads the 20 mOhm shunt R30 through two separate 71.5k/10k dividers,
 * one per shunt side. Both sides sit at VBATT, so any ratio mismatch between
 * the dividers appears as a differential voltage that is not current. The
 * zero is V1-V2 measured with the board idle; it is subtracted before the
 * shunt scaling. It also contains the board's own idle draw, so after a
 * capture the current reads the draw above the idle board.
 *
 * Capture: VALVE_COMMAND 17, only in Startup or Idle, not aborted, pilot
 * solenoid off. The next VALVE_CURRENT_ZERO_SAMPLES valid 1 Hz conversions
 * are averaged; they must agree within VALVE_CURRENT_ZERO_MAX_SPREAD_V and
 * the mean must lie within VALVE_CURRENT_ZERO_MAX_ABS_V. */
#define VALVE_CURRENT_ZERO_SAMPLES 4U
/* 1 mV at the pins is about 0.41 A at the shunt: a load switching during
 * the capture. The LTC2990 differential LSB is 19.42 uV. */
#define VALVE_CURRENT_ZERO_MAX_SPREAD_V 0.001f
/* Worst-case 1 % divider parts give about 36 mV at a 16.85 V battery
 * (docs/hardware/total-current-sense.md); more is a wiring or part fault. */
#define VALVE_CURRENT_ZERO_MAX_ABS_V 0.05f
/* Persistent store record: magic, zero V1-V2 (V), VBATT at capture (V). */
#define VALVE_CURRENT_ZERO_MAGIC 0x315A4356UL /* "VCZ1" little-endian */
#define VALVE_CURRENT_ZERO_RECORD_BYTES 12U

typedef struct {
    float zero_v;
    float vbatt_v;
    uint8_t valid;
} valve_current_zero_t;

typedef enum {
    VALVE_ZERO_PENDING = 0,
    VALVE_ZERO_CAPTURED,
    VALVE_ZERO_REFUSED_NOT_IDLE,
    VALVE_ZERO_REFUSED_PILOT_ON,
    VALVE_ZERO_REFUSED_NO_READING,
    VALVE_ZERO_REFUSED_UNSTABLE,
    VALVE_ZERO_REFUSED_OUT_OF_RANGE,
} valve_zero_result_t;

typedef struct {
    uint8_t active;
    uint8_t count;
    uint8_t misses;
    float sum_v, min_v, max_v;
    float vbatt_sum_v;
    uint8_t vbatt_count;
} valve_current_zero_capture_t;

/* Conversions that may fail in a row before the capture gives up. */
#define VALVE_CURRENT_ZERO_MAX_MISSES 3U

static inline void valve_current_zero_capture_begin(valve_current_zero_capture_t *c)
{
    memset(c, 0, sizeof(*c));
    c->active = 1U;
}

/* One 1 Hz conversion. diff_v / vbatt_v are NaN when unread. idle: Startup or
 * Idle and not aborted; pilot_off: the solenoid output is low. On
 * VALVE_ZERO_CAPTURED *out holds the new zero; any other final result leaves
 * *out unchanged. The capture ends (active = 0) on every final result. */
static inline valve_zero_result_t valve_current_zero_capture_step(
    valve_current_zero_capture_t *c, float diff_v, float vbatt_v,
    uint8_t idle, uint8_t pilot_off, valve_current_zero_t *out)
{
    if (!c->active) return VALVE_ZERO_PENDING;
    valve_zero_result_t result = VALVE_ZERO_PENDING;
    if (!idle) result = VALVE_ZERO_REFUSED_NOT_IDLE;
    else if (!pilot_off) result = VALVE_ZERO_REFUSED_PILOT_ON;
    else if (!isfinite(diff_v)) {
        if (++c->misses > VALVE_CURRENT_ZERO_MAX_MISSES) result = VALVE_ZERO_REFUSED_NO_READING;
    } else {
        c->misses = 0U;
        if (c->count == 0U || diff_v < c->min_v) c->min_v = diff_v;
        if (c->count == 0U || diff_v > c->max_v) c->max_v = diff_v;
        c->sum_v += diff_v;
        c->count++;
        if (isfinite(vbatt_v) && vbatt_v > 0.0f) {
            c->vbatt_sum_v += vbatt_v;
            c->vbatt_count++;
        }
        if (c->max_v - c->min_v > VALVE_CURRENT_ZERO_MAX_SPREAD_V) {
            result = VALVE_ZERO_REFUSED_UNSTABLE;
        } else if (c->count >= VALVE_CURRENT_ZERO_SAMPLES) {
            const float mean = c->sum_v / (float)c->count;
            if (!(fabsf(mean) <= VALVE_CURRENT_ZERO_MAX_ABS_V)) {
                result = VALVE_ZERO_REFUSED_OUT_OF_RANGE;
            } else {
                out->zero_v = mean;
                out->vbatt_v = c->vbatt_count ? c->vbatt_sum_v / (float)c->vbatt_count : NAN;
                out->valid = 1U;
                result = VALVE_ZERO_CAPTURED;
            }
        }
    }
    if (result != VALVE_ZERO_PENDING) c->active = 0U;
    return result;
}

static inline uint32_t valve_zero_get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void valve_zero_put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static inline void valve_current_zero_encode(const valve_current_zero_t *z,
                                             uint8_t out[VALVE_CURRENT_ZERO_RECORD_BYTES])
{
    uint32_t bits;
    valve_zero_put32(out, (uint32_t)VALVE_CURRENT_ZERO_MAGIC);
    memcpy(&bits, &z->zero_v, 4U); valve_zero_put32(out + 4, bits);
    memcpy(&bits, &z->vbatt_v, 4U); valve_zero_put32(out + 8, bits);
}

/* 0 and *z valid on a well-formed record; -1 (and *z untouched) otherwise. */
static inline int valve_current_zero_decode(valve_current_zero_t *z, const uint8_t *in, size_t size)
{
    if (size != VALVE_CURRENT_ZERO_RECORD_BYTES || valve_zero_get32(in) != (uint32_t)VALVE_CURRENT_ZERO_MAGIC)
        return -1;
    valve_current_zero_t decoded;
    uint32_t bits = valve_zero_get32(in + 4); memcpy(&decoded.zero_v, &bits, 4U);
    bits = valve_zero_get32(in + 8); memcpy(&decoded.vbatt_v, &bits, 4U);
    if (!(fabsf(decoded.zero_v) <= VALVE_CURRENT_ZERO_MAX_ABS_V)) return -1;
    if (!isnan(decoded.vbatt_v) && !(decoded.vbatt_v > 0.0f && decoded.vbatt_v < 100.0f)) return -1;
    decoded.valid = 1U;
    *z = decoded;
    return 0;
}

/* Total current (A) from the U6 differential (V at the LTC2990 pins).
 * amps_per_volt converts pin volts to shunt amps (1 / (R30 x divider)); gain
 * and offset_a are the bench fit in ltc2990.h. With a stored zero the fit
 * offset is replaced: the zero is subtracted before scaling, so the idle
 * board reads 0 A. Without one the existing fit is unchanged. */
static inline float valve_current_amps(float diff_v, const valve_current_zero_t *z,
                                       float amps_per_volt, float gain, float offset_a)
{
    if (!isfinite(diff_v)) return NAN;
    if (z && z->valid) return (diff_v - z->zero_v) * amps_per_volt * gain;
    return diff_v * amps_per_volt * gain + offset_a;
}

/* Fixed-point text for WARNING reports without float printf: value x 100,
 * rounded, e.g. 12.345 -> 1235 ("12.35"). Saturates at +-2e9. */
static inline int32_t valve_centi(float value)
{
    if (!isfinite(value)) return 0;
    const float scaled = value * 100.0f;
    if (scaled >= 2.0e9f) return 2000000000L;
    if (scaled <= -2.0e9f) return -2000000000L;
    return (int32_t)(scaled + (scaled >= 0.0f ? 0.5f : -0.5f));
}

#endif
