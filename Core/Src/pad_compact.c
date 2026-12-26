#include "pad_compact.h"
#include "flight_state_cache.h"
#include "persistent_store.h"

volatile uint32_t g_pad_compact_runs __attribute__((used));
volatile uint32_t g_pad_compact_compactions __attribute__((used));
volatile uint32_t g_pad_compact_failures __attribute__((used));
volatile uint32_t g_pad_compact_busy __attribute__((used));
volatile uint32_t g_pad_compact_status __attribute__((used));
volatile uint32_t g_pad_compact_free __attribute__((used));
volatile uint32_t g_pad_compact_wrong_thread __attribute__((used));

static uint8_t last_state = FLIGHT_STATE_NET_INVALID;
static bool pending;

void pad_compact_on_state(uint8_t network_state)
{
    if (network_state != last_state) {
        last_state = network_state;
        pending = network_state == FLIGHT_STATE_NET_FILL || network_state == FLIGHT_STATE_NET_ARMED;
    }
    if (!pending) return;
    if (!pad_compact_on_telemetry_thread()) {
        ++g_pad_compact_wrong_thread;
        pending = false;
        return;
    }
    bool compacted = false, busy = false;
    uint32_t free_bytes = 0U;
    const launchcore_persist_status_t status =
        persistent_store_try_reserve(PAD_COMPACT_BUDGET_BYTES, &compacted, &free_bytes, &busy);
    if (busy) { ++g_pad_compact_busy; return; } /* next pass, while the state lasts */
    pending = false;
    ++g_pad_compact_runs;
    g_pad_compact_status = (uint32_t)status;
    g_pad_compact_free = free_bytes;
    if (compacted) ++g_pad_compact_compactions;
    if (status != LAUNCHCORE_PERSIST_OK) {
        ++g_pad_compact_failures;
        pad_compact_report_failure((uint32_t)status);
    }
}
