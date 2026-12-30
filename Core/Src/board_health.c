#include "board_health.h"
#include "board_temperature.h"
#include "board_uptime.h"
#include "board_watchdog.h"
#include "telemetry.h"
#include "main.h"
#include "seds/core/health.h"
#include <stdint.h>
#include <stdbool.h>
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "Board diagnostic words require little-endian encoding"
#endif
#ifdef TELEMETRY_USE_TLSF
extern volatile uint32_t g_telemetry_tlsf_live_bytes, g_telemetry_tlsf_peak_bytes, g_telemetry_tlsf_region_bytes, g_telemetry_tlsf_failures;
#endif
extern uint32_t board_health_can_rx_drops(void);
/* Delivery counters (monotonic since boot), reported in words 13..21 under
 * the "TXD1" tag so the station can tell which stage lost tank-pressure
 * data (docs/data-pipeline.md "Delivery counters"). Read only here. */
extern volatile uint32_t g_pressure_sd_capture_drops, g_pressure_sd_publish_drops,
    g_pressure_sd_deferral_windows, g_pressure_sd_max_retained_age_ms;
extern volatile uint32_t g_can_tx_rejected, g_can_tx_expired, g_can_tx_high_water;
extern volatile uint32_t g_fdcan_bus_off_count;
extern volatile uint32_t g_data_acq_pressure_publish_refusals;
#define BOARD_HEALTH_TXD_TAG 0x31445854U /* "TXD1" little-endian */
extern int telemetry_router_enter(void);
extern int telemetry_router_leave(void);
/* telemetry.c: optional services that failed (0x10 safety types). */
extern volatile uint32_t g_telemetry_service_faults;

void board_health_poll(SedsRouter *router)
{
#ifdef TELEMETRY_ENABLED
  static uint32_t last_report_ms;
  static uint32_t failures;
  if (!router) return;
  const uint64_t uptime = board_uptime_ticks();
  const uint32_t now = (uint32_t)uptime;
  if ((uint32_t)(now - last_report_ms) < 5000U) return;
  last_report_ms = now;
  board_temperature_poll();

  /* Words 0..4 and the TLSF words are the layout every board shares
   * (CoreLib HEALTH); word 6 and words 11..23 are this board's. */
  uint32_t words[SEDS_CORE_HEALTH_WORDS];
  seds_core_health_begin(words, uptime, BOARD_UPTIME_FREQUENCY_HZ);
  const uint32_t saved = __get_PRIMASK(); __disable_irq();
  /* Word 6: watchdog missing mask in bits 0..15, failed optional services in
   * bits 16..23 (0x10 << 16: safety types not declared), as PowerBoard26. */
  words[5] = g_watchdog_reset_flags;
  words[6] = (g_watchdog_missing_mask & 0xFFFFU) | ((g_telemetry_service_faults & 0xFFU) << 16U);
#ifdef TELEMETRY_USE_TLSF
  /* Exact existing occupied-byte counters. Avoid interrupt-disabled heap
   * walks, and do not mislabel occupied headroom as contiguous free space. */
  seds_core_health_put_tlsf(words, g_telemetry_tlsf_live_bytes, g_telemetry_tlsf_peak_bytes,
                            g_telemetry_tlsf_region_bytes, g_telemetry_tlsf_failures);
#endif
  words[12] = board_health_can_rx_drops();
  words[13] = BOARD_HEALTH_TXD_TAG;
  words[14] = g_pressure_sd_capture_drops;
  words[15] = g_pressure_sd_publish_drops;
  words[16] = g_pressure_sd_deferral_windows;
  words[17] = g_pressure_sd_max_retained_age_ms;
  words[18] = g_data_acq_pressure_publish_refusals;
  words[19] = g_can_tx_rejected;
  words[20] = g_can_tx_expired;
  words[21] = g_fdcan_bus_off_count;
  words[22] = g_can_tx_high_water;
  __set_PRIMASK(saved);
  words[11] = (uint32_t)seds_memory_admission_rejected();
  words[23] = failures;
  words[1] |= board_temperature_health_flags();
  if (!telemetry_router_enter()) { ++failures; return; }
  /* Static UInt32 schema + exact little-endian bytes: use the existing
   * bounded byte path without pulling every generic numeric converter in. */
  const SedsResult result = seds_router_log_bytes_ex(router, SEDS_DT_BOARD_HEALTH,
      (const uint8_t *)words, sizeof(words), NULL, true);
  const int released = telemetry_router_leave();
  if (result != SEDS_OK || !released) ++failures;
#else
  (void)router;
#endif
}
