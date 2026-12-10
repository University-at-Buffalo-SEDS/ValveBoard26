#ifndef OVERPRESSURE_H
#define OVERPRESSURE_H
#include <stdint.h>

/* Board-local tank overpressure protection. Pure decision logic: no RTOS,
 * HAL or SDK calls. The main control thread owns one instance and applies its
 * actions through the shared state owner.
 *
 * The values mirror the GroundStation defaults (overpressure_relief_psi,
 * overpressure_abort_psi, overpressure_pilot_ms, SUSTAIN_MS, MAX_STEP_PSI,
 * STEP_MS, SETTLE_MS, FRESH_MS).
 * They are fixed at compile time; GroundStation configuration only changes
 * the GroundStation layer, which can still act earlier but never disables
 * this one. */
#define OVERPRESSURE_RELIEF_PSI 850.0f
#define OVERPRESSURE_ABORT_PSI 950.0f
#define OVERPRESSURE_PILOT_MS 3000U
#define OVERPRESSURE_FRESH_MS 2000U
/* A trip needs every counted reading at or above the threshold for this long,
 * measured on acquisition timestamps (13 samples at 50 Hz). Tank pressure
 * rises over seconds; a floating input or solenoid switching glitch lasts tens
 * of milliseconds. A gap longer than this between readings restarts it. */
#define OVERPRESSURE_SUSTAIN_MS 250U
/* A step larger than MAX_STEP_PSI per STEP_MS (7500 psi/s) between consecutive
 * readings is not tank pressure: it resets the trip timers and reports an
 * implausible-sensor fault. Readings count again only after SETTLE_MS with no
 * further implausible step, so a glitch that sits high cannot trip. */
#define OVERPRESSURE_MAX_STEP_PSI 150.0f
#define OVERPRESSURE_STEP_MS 20U
#define OVERPRESSURE_SETTLE_MS 1000U
/* Trust. A reading counts toward the relief or abort trip only while the
 * series is trusted ("alive"). Trust is lost on the first reading after boot
 * or transducer settle, on any invalid or stale sample and on any implausible
 * step. It is earned on the trend, not on single samples: the PT reads with
 * up to 20 psi of noise, connected or floating. The trend is a first-order
 * low-pass of the valid readings (time constant TRUST_FILTER_MS), restarted
 * from the reading after any invalid sample, stale gap or implausible step.
 * Trust is earned by any of:
 *  (A) stable window, trend at or above TRUST_FLOOR_PSI: valid readings with
 *      no implausible step for TRUST_STABLE_MS, the trend never more than
 *      TRUST_STABLE_DROP_PSI below its highest in the window (a rise is fine,
 *      a fade is not). Below the floor (C) applies instead, and an
 *      exponential fade's tail near 0 would look stable;
 *  (B) the trend at or below TRUST_ZERO_PSI (about 0 psi with its noise);
 *  (C) the trend below TRUST_FLOOR_PSI, except when the first reading after
 *      boot or settle was above ABORT_PSI: a transducer unplugged at power-up
 *      reads full scale and fades to 0, so that start earns trust only by (A)
 *      or (B).
 * The reading that earns trust restarts the sustain timers: a trip always
 * needs SUSTAIN_MS of trusted readings. Trips stay on raw readings.
 * An untrusted reading held at or above relief for SUSTAIN_MS only closes the
 * supplies and reports [U]: no Dump/Vent relief, Actuator Board abort, PILOT
 * or Abort.
 *
 * TRUST_FILTER_MS (about 12 samples at 50 Hz) cuts 20 psi peak noise to a few
 * psi of trend while a real fade or fill still shows within a fraction of a
 * second. TRUST_STABLE_MS is three times SETTLE_MS, so a jump that holds is
 * first settled and then watched for two more seconds; solenoid spikes (2-3
 * samples) and fades restart it. TRUST_STABLE_DROP_PSI is 1.5 times the
 * 20 psi peak noise, on the filtered trend: a steady connected sensor stays
 * well inside it, while an unplugged input fading faster than 10 psi/s (any
 * fade above relief with a time constant under about 85 s) never looks
 * stable. A railed
 * value never earns trust: it stays invalid. TRUST_ZERO_PSI accepts an empty
 * tank read with 20 psi of noise. TRUST_FLOOR_PSI is the 750 psi N2O
 * regulator setting: a fill climbs through it from below. */
#define OVERPRESSURE_TRUST_FILTER_MS 250U
#define OVERPRESSURE_TRUST_STABLE_MS 3000U
#define OVERPRESSURE_TRUST_STABLE_DROP_PSI 30.0f
#define OVERPRESSURE_TRUST_ZERO_PSI 30.0f
#define OVERPRESSURE_TRUST_FLOOR_PSI 750.0f
/* 12-bit ADC rail. A sample at or above the calibrated full-scale code is a
 * clamped conversion, never a measurement. */
#define OVERPRESSURE_ADC_MAX_CODE 4095U

typedef struct {
    uint32_t seq;      /* Increments per acquisition; 0 means none yet. */
    uint32_t at_ms;    /* Monotonic acquisition time (wrapping). */
    uint32_t raw_adc;
    float psi;         /* Same calibrated value published as OX_TANK_PRESSURE. */
    uint8_t valid;
    /* Transducer still in its bounded post-start settle window: acquisition
     * is running but there is no usable reading yet (valid is 0). */
    uint8_t settling;
} overpressure_sample_t;

enum {
    OVERPRESSURE_IDLE = 0,
    OVERPRESSURE_RELIEF = 1,  /* Dump and vent open, supplies commanded closed. */
    OVERPRESSURE_PILOT = 2,   /* Also main valve open for OVERPRESSURE_PILOT_MS. */
    OVERPRESSURE_ABORTED = 3, /* Main valve closed and Abort requested. */
    OVERPRESSURE_ALARM = 4    /* Tripped after Launch admission: report only. */
};

enum {
    OVERPRESSURE_ACT_RELIEF = 1U << 0,
    OVERPRESSURE_ACT_PILOT_OPEN = 1U << 1,
    OVERPRESSURE_ACT_PILOT_CLOSE = 1U << 2,
    OVERPRESSURE_ACT_ABORT = 1U << 3,
    OVERPRESSURE_ACT_REPORT = 1U << 4,
    OVERPRESSURE_ACT_FAULT = 1U << 5,
    /* Untrusted reading at or above relief for SUSTAIN_MS: report [U]. */
    OVERPRESSURE_ACT_UNTRUSTED = 1U << 6,
    /* With it, before Launch only: command Nitrogen and Nitrous closed. */
    OVERPRESSURE_ACT_SUPPLY_CLOSE = 1U << 7
};

enum {
    OVERPRESSURE_FAULT_NONE = 0,
    OVERPRESSURE_FAULT_INVALID = 1,
    OVERPRESSURE_FAULT_STALE = 2,
    OVERPRESSURE_FAULT_IMPLAUSIBLE = 3 /* Unphysical step: unconnected/floating PT. */
};

enum {
    OVERPRESSURE_ACK_CLEARED = 0,
    OVERPRESSURE_ACK_NOT_LATCHED = 1,
    OVERPRESSURE_ACK_PILOT_RUNNING = 2,
    OVERPRESSURE_ACK_NO_FRESH_SAMPLE = 3,
    OVERPRESSURE_ACK_STILL_HIGH = 4
};

typedef struct {
    uint32_t last_seq;
    uint32_t started_ms;
    uint32_t last_valid_ms;
    uint32_t pilot_open_ms;
    uint32_t fault_raw;     /* Raw ADC (invalid) or rounded psi (implausible). */
    uint32_t relief_since_ms;
    uint32_t abort_since_ms;
    uint32_t settle_from_ms;
    float last_valid_psi;
    float peak_psi;
    float untrusted_psi;    /* Reading that raised the last [U] report. */
    uint16_t trips;
    uint8_t relief_streak;  /* At or above relief since relief_since_ms. */
    uint8_t abort_streak;   /* At or above abort since abort_since_ms. */
    uint8_t settling;       /* Implausible step seen less than SETTLE_MS ago. */
    uint8_t stage;
    uint8_t started;
    uint8_t have_valid;
    uint8_t fault;
    uint8_t alarm_abort;
    /* Trusted ("alive"): only then may a reading trip relief or abort. */
    uint8_t trusted;
    uint8_t startup_seen;   /* First reading after boot/settle classified. */
    uint8_t startup_high;   /* It was above abort: routes (A) and (B) only. */
    uint8_t window_open;    /* Route (A) stable window running. */
    uint8_t trend_valid;    /* trend_psi follows the readings. */
    uint32_t window_from_ms;
    float window_max_psi;   /* Highest trend in the window. */
    float trend_psi;        /* Low-passed valid readings (TRUST_FILTER_MS). */
    /* The untrusted [U] action ran in this untrusted episode. */
    uint8_t untrusted_acted;
} overpressure_t;

/* A reading is usable only when the calibration is sane and the conversion
 * did not clamp: raw strictly below the calibrated full-scale code and the
 * ADC rail, and a finite psi below full-scale pressure. */
uint8_t overpressure_sample_valid(uint32_t raw_adc, float psi, float min_adc,
                                  float max_adc, float max_psi);
/* Feed the latest acquisition (repeats are ignored) and the current time.
 * burn: Launch admitted/running or flight state Launch or later. */
uint32_t overpressure_step(overpressure_t *op, const overpressure_sample_t *sample,
                           uint32_t now_ms, uint8_t burn);
/* The state owner refused the relief/pilot effect for Launch: report only. */
void overpressure_demote(overpressure_t *op);
/* The board Abort already closed the main valve and opened dump and vent. */
uint8_t overpressure_abort_observed(overpressure_t *op);
uint8_t overpressure_acknowledge(overpressure_t *op, uint32_t now_ms);
uint8_t overpressure_owns_valves(const overpressure_t *op);
/* Operator/automatic commands refused while relief owns the valves. */
uint8_t overpressure_refuses_command(const overpressure_t *op, uint32_t command);
char overpressure_report_code(const overpressure_t *op);
/* Operator-readable WARNING text with a machine tag, for example
 * "Valve Board overpressure relief, limit 850 psi: 912 psi [R3]". The bracket holds the
 * stage code (R relief, P main valve open, A Abort, L launch alarm,
 * C acknowledged, F invalid sensor, S stale sensor, I implausible sensor,
 * U untrusted reading at or above relief, not acted on) and the trip number.
 * GroundStation parses the tag and takes the last whole number before it as
 * the value. sent: the Actuator Board commands of this trip are on their way.
 * Returns the length. */
uint32_t overpressure_format_report(char *out, uint32_t size, char code,
                                    uint32_t value, uint32_t trip, uint8_t sent);
#define OVERPRESSURE_REPORT_MAX 160U

#endif
