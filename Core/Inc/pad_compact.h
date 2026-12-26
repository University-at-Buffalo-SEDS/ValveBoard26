#ifndef PAD_COMPACT_H
#define PAD_COMPACT_H
/*
 * Persistent-store compaction on the pad (LaunchCore
 * launchcore_persist_reserve_strict). A store write that finds its bank full
 * compacts first, and the page erase stalls code fetches from the flash bank
 * (about 20 ms on the G4). When the valve board enters a pad state (network
 * FLIGHT_STATE Fill or Armed), the telemetry thread (where the flight state
 * is persisted) makes room for every store write possible from there on, so
 * none of them compacts at or after Launch. The network has no Postinit:
 * Fill and Armed are the pad states before Launch.
 *
 * A failure is counted and logged, nothing else: no launch, valve or abort
 * path waits on it, and the result does not change store readiness
 * (persistent_store_try_reserve does not go through result()). A busy store
 * (another owner holds it) is retried on the next pass while the state lasts;
 * if it stays busy until the state leaves Fill and Armed, the reserve is
 * skipped without a report (g_pad_compact_busy counts the busy passes).
 */
#include <stdbool.h>
#include <stdint.h>
#include "launchcore/persist.h"

/* persistent_data_write_size of Bootloader/storage_internal_flash.c
 * (tests/test_pad_compact.py checks they agree). */
#define PAD_COMPACT_WRITE_UNIT 8u
#define PAD_COMPACT_SPAN(size) LAUNCHCORE_PERSIST_RECORD_SPAN((size), PAD_COMPACT_WRITE_UNIT)
/* Store writes possible from Fill on, twice over:
 * - the flight state (1 byte): Armed, Launch, InFlight, Landed, Aborted and
 *   back to Idle/Fill, 8 changes;
 * - the recovery floor (16 bytes) and the recovery boot generation (8 bytes).
 * 656 B of a 2 KiB bank. */
#define PAD_COMPACT_FLIGHT_STATES 8u
#define PAD_COMPACT_BUDGET_BYTES (2u * (PAD_COMPACT_FLIGHT_STATES * PAD_COMPACT_SPAN(1u) + \
    PAD_COMPACT_SPAN(16u) + PAD_COMPACT_SPAN(8u)))

/* Telemetry thread only, once per loop pass, with the cached network
 * FLIGHT_STATE (flight_state_cache_value()). Reserves once per entry into
 * Fill or Armed. */
void pad_compact_on_state(uint8_t network_state);

/* Provided by telemetry_thread.c (host tests provide their own). */
bool pad_compact_on_telemetry_thread(void);
void pad_compact_report_failure(uint32_t status);

extern volatile uint32_t g_pad_compact_runs;         /* reserves run */
extern volatile uint32_t g_pad_compact_compactions;  /* of which compacted */
extern volatile uint32_t g_pad_compact_failures;     /* of which failed */
extern volatile uint32_t g_pad_compact_busy;         /* passes the store was busy */
extern volatile uint32_t g_pad_compact_status;       /* last launchcore_persist_status_t */
extern volatile uint32_t g_pad_compact_free;         /* free bytes after the last run */
extern volatile uint32_t g_pad_compact_wrong_thread; /* calls refused off the telemetry thread */
#endif
