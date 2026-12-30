# Valve Board data pipeline

This document traces every Valve Board (VB) input, from the pin to where the
Ground Station (GS) stores it. Every number below comes from the source. File
and line references are relative to this repository unless they name
`GroundStation26/` or `DAQ-Board/`. Values were checked against the `dev`
branch of all three repositories on 2026-11-22.

The VB has **no SD card**. It does two things with the OX-tank pressure
transducer:

- It publishes a decimated live stream (`OX_TANK_PRESSURE`, 50 Hz) to the GS.
- It sends a lossless 250 Hz archive stream (`VALVE_PRESSURE_SD_V1`) to the
  DAQ board, which writes it to its own SD card.

## 1. Overview

```mermaid
flowchart LR
  subgraph Sensors
    PT["OX-tank PT<br/>PB13 PRESS_IN"]
    CONT["Launch continuity<br/>PB15 GPIO in"]
    UMB["Umbilical inputs<br/>PC6 N.O., PB12 dump, PC7 pilot"]
    PWR["LTC2990 x2<br/>I2C2 0x4D volts + VCC, 0x4C amps"]
    DIE["MCU die temp + VREFINT<br/>ADC1 internal"]
  end
  subgraph Acquisition
    TIM3["TIM3 TRGO 500 Hz"] --> ADC3["ADC3 IN5, 12-bit"]
    PT --> ADC3
    ADC3 --> DMA["DMA1 Ch1 circular<br/>16-sample ring"]
    DMA -->|"HT/TC IRQ every 16 ms"| ISR["capture() ISR<br/>4 alternate samples"]
    DMA -->|"latest sample, polled every 20 ms"| DAQT["Data Acquisition thread"]
    PWR -->|"polled 1 Hz"| DAQT
    UMB -->|"polled 50 Hz"| DAQT
    CONT -->|"polled 100 Hz"| SAFE["Safety thread"]
    DIE -->|"polled 0.2 Hz"| HEALTH["board_health_poll"]
  end
  ISR -->|"TX_QUEUE, 32 batches"| SDT["PT SD transmit thread"]
  DAQT -->|"overpressure_sample_t snapshot"| MAIN["Main thread<br/>overpressure, vent, valves"]
  SAFE -->|"abort request, continuity-loss time"| MAIN
  DAQT -->|"OX_TANK_PRESSURE 50 Hz<br/>BATTERY_VOLTAGE/CURRENT, VALVE_POWER_RAILS 1 Hz<br/>VALVE_SIGNALS on debounced change (≤ 2/s) + 1 Hz"| ROUTER["SEDSnet router<br/>Telemetry thread"]
  SDT -->|"VALVE_PRESSURE_SD_V1 62.5 pkt/s"| ROUTER
  MAIN -->|"UMBILICAL_STATUS, WARNING, ACTUATOR_COMMAND, FLIGHT_STATE"| ROUTER
  HEALTH -->|"BOARD_HEALTH 0.2 Hz"| ROUTER
  ROUTER --> CAN["FDCAN2 to gateway"]
  CAN -->|"VALVE_PRESSURE_LOG endpoint"| DAQ["DAQ board SD<br/>DAQ / DAQ_LAUNCH CSV"]
  CAN -->|"GROUND_STATION endpoint"| GS["Ground Station<br/>rolling SQLite ring"]
  GS -->|"VALVE_COMMAND, HEARTBEAT, FLIGHT_STATE, ABORT"| CAN
```

The sampling, control and publishing schedule:

```mermaid
sequenceDiagram
  participant T3 as TIM3/ADC3/DMA (500 Hz)
  participant ISR as DMA HT/TC ISR (prio 6)
  participant SD as PT SD transmit (thread 8)
  participant ACQ as Data Acq (thread 6)
  participant MAIN as Main (thread 6)
  participant SAFE as Safety (thread 5)
  participant NET as Telemetry (thread 5)
  loop every 2 ms
    T3->>T3: convert IN5 into the 16-sample ring
  end
  loop every 16 ms (half ring)
    ISR->>SD: tx_queue_send 4 raw codes + first_ms + sequence
    SD->>NET: VALVE_PRESSURE_SD_V1 (44 B) after admission check
  end
  loop every 20 ms (VALVE_PRESSURE_REPORT_TICKS)
    ACQ->>ACQ: latest DMA sample -> psi -> snapshot
    ACQ->>NET: OX_TANK_PRESSURE (f32, NaN if invalid), unless settling
  end
  loop every 1 s
    ACQ->>NET: BATTERY_VOLTAGE, BATTERY_CURRENT, VALVE_POWER_RAILS (LTC2990)
  end
  loop every 20 ms (and during LTC2990 waits)
    ACQ->>NET: VALVE_SIGNALS on a debounced change (at most one per 500 ms; Pilot Command at once), else every 1 s
  end
  loop every 10 ms
    SAFE->>SAFE: heartbeat age, continuity pin
  end
  loop every 1 tick (1 ms) + work
    MAIN->>MAIN: overpressure_step, vent countdown, up to 4 commands
    MAIN->>NET: UMBILICAL_STATUS on change and every 500 ms
  end
  loop every 1 tick
    NET->>NET: CAN RX, discovery, timesync, queues (1 ms budget)
  end
```


**CAN link format v2** (`Core/Inc/can_link.h`, identical on every board): frames
carry no payload header. The 11-bit identifier is band (bits 8..7: `0x000`
controls/ACKs/heartbeat, `0x080` metadata, `0x100` data) | board token (bits
6..3) | frame kind (bits 2..0: SINGLE, FIRST, MIDDLE, LAST, plus a PAD bit whose
frame ends in its pad length). A side frame of up to 64 B is one frame; up to
128 B (`CAN_LINK_MAX_PACKET`, the SDK CAN side frame cap) is FIRST + LAST of 64
B each. Band and board order arbitration exactly as the version 1 identifiers
`band | board` did. Reassembly keeps one 128-byte slot per (board, band) stream
(`CAN_BUS_REASM_SLOTS`); a lost fragment leaves an orphan or a packet that
fails its SEDSnet CRC32. Version 1 sent a 9-byte `'S' 'D'` header in every
frame (55 B per fragment).

## 2. Threads, ISRs, timers and DMA

ThreadX ticks at 1000 Hz (`Core/Inc/tx_user.h:240`). A lower number means a
higher priority. No thread uses time slicing.

| Context | Priority | Period / trigger | Work | Source |
|---|---|---|---|---|
| Telemetry thread | 5 | `tx_thread_sleep(1)` loop | CAN RX drain (16 ms budget), discovery and `BOARD_HEALTH` poll, timesync, OTA, `process_all_queues_timeout(1)`, abort-report retry (at most 1/s) | `Core/Src/telemetry_thread.c:91-140`, `Core/Src/can_bus.c:188` |
| Safety thread | 5 | every 10 ticks (`SAFETY_CHECK_PERIOD_TICKS`) | GS heartbeat timeout (10 s), continuity pin (debounced, 4 samples) | `Core/Src/safety_thread.c:17-19,131-158` |
| Main thread | 6 | `tx_thread_sleep(1)` loop | overpressure, post-Launch vent, Launch sequence, up to 4 commands per pass, status publication | `Core/Src/main_thread.c:36,634-735` |
| Data Acquisition thread | 7 (below Main, so an LTC2990 busy-wait never holds off control) | 20 ticks, minus work time, at least 1 | PT live sample and snapshot. LTC2990 power at 1 s, with failed-device retry every 5 s | `Core/Src/data_acq_thread.c:18-22,215-258`, `Core/Inc/telemetry_rates.h:5-27` |
| PT SD transmit thread | 8 | blocks on capture queue | Converts and encodes 4-sample batches and publishes `VALVE_PRESSURE_SD_V1` | `Core/Src/pressure_sd.c:172-238` |
| DMA1_Channel1 IRQ (ADC3) | NVIC 6 | DMA half and full transfer, every 16 ms | `HAL_ADC_ConvHalfCpltCallback` / `ConvCpltCallback` → `capture()` | `Core/Src/main.c:607`, `Core/Src/pressure_sd.c:73-117` |
| FDCAN2 IT0/IT1 IRQ | NVIC 6 | CAN frame RX/TX | Drains FIFO into a 64-frame ring | `Core/Src/stm32g4xx_hal_msp.c:267-269`, `Core/Src/can_bus.c:181` |
| USB_LP IRQ | NVIC 5 | USB | CDC debug only | `Core/Src/stm32g4xx_hal_msp.c:533` |
| TIM6 (HAL tick) | NVIC 15 | 1 kHz | `HAL_IncTick` | `Core/Inc/stm32g4xx_hal_conf.h:184`, `Core/Src/main.c:867-879` |
| TIM3 | – (no IRQ) | 170 MHz / 1700 / 200 = 500 Hz TRGO | ADC3 trigger | `Core/Src/main.c:514-549` |
| TIM2 CH1/CH2 PWM | – | 170 MHz / 170 / 20000 = 50 Hz | Dump servo (PA0), Normally-open / vent servo (PA1) | `Core/Src/main.c:455-511`, `Drivers/Servo/servo_driver.h:8-20` |

FDCAN2 runs FD without BRS. The nominal bit uses 2 × (1+19+4) = 48 PCLK1
clocks (`Core/Src/main.c:376-384`). With PCLK1 = 170 MHz (`main.c:212-229`)
that is about 3.54 Mbit/s.

**CAN time-sync transmit stamps.** A time sync send (priority 254) asks
`can_tx_queue_watch_next()` to watch the next submit; the FDCAN TX-complete
interrupt stamps its last fragment and `telemetry_poll_timesync()` passes the
stamp to `seds_router_note_frame_sent()`. Every path that loses the watched
packet returns the watch to idle so the next exchange arms again: expiry
(`CAN_TX_MAX_AGE_MS`) or reset while queued, the bus-off reset of a hardware
buffer, a refused or oversize submit, a send refused before the queue
(`can_tx_queue_watch_disarm()` after `can_bus_send_large`), and a completion
that never arrives (abandoned after `CAN_TX_MAX_AGE_MS`).
`g_can_tx_watch_abandoned` counts them; `tests/test_can_tx_queue.py` covers
each path. Before this, an expiry or a bus-off left the watch stuck and CAN
time sync used queue-handoff stamps until reboot. The code is the same as on
GW, PB, RF and DAQ.
`tests/test_can_timesync_clock.py` runs this queue between two real SEDSnet
routers: the board's network time and the age of a station stamp (what the
Launch and Deploy checks read) stay within 1 ms of the station before and after
each of those losses, and transmit stamps resume.

## 3. Channels and streams

### 3.1 Sensor channels

| Item | OX-tank pressure (live) | OX-tank pressure (archive) | Battery voltage | Battery current | Continuity | Die temperature |
|---|---|---|---|---|---|---|
| Sensor | Tank PT, 0–2000 psi span | same PT | LTC2990 @0x4D, V2 × 5.7 divider | LTC2990 @0x4C, 20 mΩ shunt | Launch continuity wire | STM32 TS + VREFINT |
| Pin / ADC | PB13, ADC3 IN5, 47.5-cycle sample (`pressure_transducer_driver.c:111`) | same | I2C2 | I2C2 | PB15 input, pull-down: an open wire reads broken (`main.c:646-650`) | ADC1 internal, 640.5 cycles (`board_temperature.c:62-63`) |
| Sample rate | 500 Hz, TIM3 | 500 Hz | on demand: trigger, then 10 ms conversion (`ltc2990.c:150-152`) | same | – | on demand |
| Read rate | 50 Hz: newest ring entry (`pressure_transducer_driver.c:119-131`) | 250 Hz: every second conversion of each half ring (`pressure_sd.c:104`) | 1 Hz (`data_acq_thread.c:19,189`) | 1 Hz | 100 Hz | 0.2 Hz (`board_temperature.c:16`) |
| Filtering | none. Point sample, ≤ 2 ms old. Decimation without anti-aliasing | none. Decimation by 2 | none | none | **no debounce**: one sample acts | none |
| Processing | linear: `psi = (code − 0)·2000/(3103 − 0)`. Codes ≤ 8 give 0 psi; result clamped to 0–2000 (`pressure_transducer_driver.c:6-28,77-103`). Not published for 1000 ms after ADC start (`PRESSURE_TRANSDUCER_SETTLE_MS`) | same conversion, done in the thread (`pressure_sd.c:195`). The ISR drops samples during the settle window (`pressure_sd.c:76`) | `code·5/16384·5.7` (`ltc2990.h:25,31`, `ltc2990.c:281-299`) | `code·19.42 µV/(0.02·10k/81.5k)`, then `·0.58047616 − 1.4267476`; with a stored no-load zero `(V1 − V2 − zero)·407.5 A/V·0.58047616` (`valve_sensors.h` `valve_current_amps`) (`ltc2990.h:35-43`, `ltc2990.c:301-311,358-368`). NaN is dropped (`ltc2990.c:23-26`) | `GPIO_PIN_SET` = present (`safety_thread.c:20-22`) | factory TS_CAL1/2 and VREFINT_CAL (`board_temperature.c:19-29`) |
| Units / calibration | psi, fixed in firmware. No runtime calibration. Load-cell temperature compensation does not apply | psi plus raw 12-bit code | V | A; no-load zero captured on command ([hardware/total-current-sense.md](hardware/total-current-sense.md)) | – | 0.01 °C, packed into health word 1 |
| SD save | none on the VB | DAQ SD, every sample (see §4.3) | none | none | none | none |
| Network type | `OX_TANK_PRESSURE` (id 265512518, f32×1; was `FUEL_TANK_PRESSURE`, id 79920485). An invalid sample (clamped, full scale or miscalibrated) is sent as NaN, never as 2000 psi | `VALVE_PRESSURE_SD_V1` (id 157797238, u8×44) | `BATTERY_VOLTAGE` f32×1; also `VALVE_POWER_RAILS`[1] | `BATTERY_CURRENT` f32×1; also `VALVE_POWER_RAILS`[5] with the raw differential and zero | level in `VALVE_SIGNALS`[0] (100 ms reporting debounce); abort reasons and vent warnings carry the debounced state | `BOARD_HEALTH` u32×24 word 1 bits 16–31 |
| Send rate | 50 Hz producer target (`telemetry_rates.h:5-7`) | one packet per 16 ms half ring (62.5 pkt/s, 4 samples each) | 1 Hz | 1 Hz | – | every 5 s (`board_health.c:27`) |
| Reliability / priority | reliable Off, priority 0, endpoints GROUND_STATION + SD_CARD (`config/sedsnet.json`) | reliable Unordered, priority 0, endpoint VALVE_PRESSURE_LOG only | Unordered, 0 | Unordered, 0 | – | Off, 0 |
| Egress policy | queued (`seds_router_log_queue_typed`, `log_telemetry_asynchronous_locked` in `telemetry.c`). CAN data band `0x106` (`board_can_priority.h:20-21`). The CAN TX queue drops frames older than 1000 ms (`CAN_TX_MAX_AGE_MS` in `can_tx_queue_pump`, `can_tx_queue.c`) | Admission is refused while committed reliable traffic ≥ window − max(4, 25 %) (`pressure_sd_admission.h:254-293`). A refused batch keeps its bytes and clocks and retries every 1 ms; each call has a 200 ms budget (`pressure_sd.c:124-171,204-215`). Overflow of the 32-batch capture queue is a counted loss | queued, data band | queued, data band | – | `seds_router_log_bytes_ex(..., true)` (`board_health.c:49`) |
| Board latency | ≤ 2 ms sample age + ≤ 20 ms report phase + telemetry service (1 tick loop) | 14–16 ms ISR capture age. Wire timestamps are back-projected to capture time (`pressure_sd.c:88`, `pressure_sd_clock.h:312-321`) | about 10–20 ms conversion wait | same | detection ≤ 10 ms | up to 5 s |

`VALVE_PRESSURE_SD_V1` wire layout (`Core/Inc/pressure_sd_wire.h:329-362`),
little-endian:

| Bytes | Content |
|---|---|
| 0–7 | `uptime_ms` (u64) of the first sample. Advanced by sequence × 4 ms, not by HAL drift (`pressure_sd_clock.h:304-311`) |
| 8–15 | `unix_ms` (u64), back-projected network UTC. 0 if unknown |
| 16–19 | `first_sequence` (u32). Counts acquired samples, including queue drops |
| 20–43 | 4 × (raw u16 + psi f32), 4 ms apart |

The encoder rejects raw > 4095 and psi outside 0–2000 (`pressure_sd_wire.h:353-354`).

#### Power rails and digital levels (`Core/Src/valve_sensors.c`, `Core/Inc/valve_sensors.h`)

Every other sensor the schematic (rev A) wires to the MCU is published to
the GS. Both types go to `GROUND_STATION` only, reliable Unordered, priority
0. The GS records them like any f32 type.

`VALVE_POWER_RAILS` (f32 × 9, id 216877946), after each 1 Hz LTC2990 pass.
NaN marks a value that was not read.

| Index | Value | Source |
|---|---|---|
| 0 | 12 V rail (V) | U7 V1, ÷4 |
| 1 | VBATT (V), same as `BATTERY_VOLTAGE` | U7 V2, ÷5.7 |
| 2 | 7 V rail (V) | U7 V3, ÷2.5 |
| 3 | 7 V dump rail (V) | U7 V4, ÷2.5 |
| 4 | 3.3 V rail (V) | U7 VCC register, 2.5 V + code × 305.18 µV, read without a status wait (NaN when no new conversion) |
| 5 | Total current (A), same as `BATTERY_CURRENT` | U6, with the stored zero when there is one |
| 6 | U6 V1 − V2 at the pins (V) | raw, 19.42 µV LSB |
| 7 | Stored no-load zero (V at the pins), NaN when none | `VALVE_COMMAND` 17 |
| 8 | VBATT when the zero was captured (V) | |

`VALVE_SIGNALS` (f32 × 5, id 194638320), each 0.0 or 1.0 (pin high = 1).
The Data Acquisition thread reads the pins every pass (20 ms) and inside
LTC2990 conversion waits. A pin bit counts as changed only after it has read
the new level for `VALVE_SIGNALS_DEBOUNCE_MS` (100 ms): contact bounce is a
few ms, and an unpulled line (PC6, PB12, PC7) that reads at random must hold
one level over about five passes. A debounced change is sent at most once per
`VALVE_SIGNALS_MIN_GAP_MS` (500 ms) after the last accepted publication, and
always with the newest debounced state, so the final state is never lost;
otherwise the state is sent every 1 s. The pilot solenoid command (index 4) is
the firmware's own output latch and is neither debounced nor rate-limited: a
change in it goes out at once (it only changes on a command, and burn analysis
times the fire from it). A refused publication is offered again on the next pass.

`VALVE_SIGNALS` is reliable. Before this limit it went out on every raw bit
change, and in the 12-13 fire a chattering unpulled input during the
`VALVE_COMMAND` sequence crowded the reliable window that the tank PT SD
record (`VALVE_PRESSURE_SD_V1`) needs, so the tank PT stopped from about
T−9.6 s. It is now at most two per second.
Only the station reads it (display and the test-fire CSV); no board and no
safety decision uses it. The safety thread reads continuity itself with its
own debounce (`continuity_debounce.h`), which this does not delay.

| Index | Signal | Pin |
|---|---|---|
| 0 | Continuity (reporting debounce only, separate from the safety thread's) | PB15, pull-down |
| 1 | N.O. signal | PC6, umbilical J7 pin 3, input, no pull |
| 2 | Dump signal | PB12, umbilical J7 pin 5, input, no pull |
| 3 | Pilot signal | PC7, umbilical J7 pin 4, input, no pull |
| 4 | Pilot solenoid command | PB11 output latch (ODR), read only |

PC6, PB12 and PC7 were unconfigured before (reset state, analog). The
schematic names them but not their direction, so the firmware reads them as
plain inputs without a pull and only reports the level: an undriven line
reads at random. Their meaning needs hardware confirmation.

The total current's no-load zero, its divider-mismatch origin and the
capture rules are in [hardware/total-current-sense.md](hardware/total-current-sense.md).
The Hall current sense on PC0 (`Solenoid_Current`) is saturated as built and
is deliberately not sampled.

### 3.2 Board status and event streams

| Stream | SEDSnet type (reliable, priority) | Trigger / rate | Payload | Source |
|---|---|---|---|---|
| Valve output state | `UMBILICAL_STATUS` (Ordered, 200) | Immediately after every output change or refused command. All four are published every 500 ms, or every 500 ms while aborted. Pending reports retry every 100 ms. During Launch the pilot is reported every 100 ms | `[cmd_id, 0/1]`. IDs: 0 pilot, 1 normally-open (vent), 2 dump, 6 Launch sequence. The state is **read back from registers** (servo CCR, solenoid ODR) under the state owner, never cached (`main_thread.c:561-601`, `status_report_retry.h:20-45`). Stamped with router network time and deferred until it is known (`telemetry_publish_umbilical_snapshot_locked` in `telemetry.c`) | `main_thread.c:30,34-37,82-109,471-486` |
| Overpressure reports | `WARNING` (Unordered, 0) | On each trip, fault or acknowledgement. Re-announced every 1 s while latched. Retried every 50 ms | `Valve Board overpressure <stage>, limit <psi> psi: <psi> psi, supply closes and abort sent to Actuator Board [<code><trip>]`; limit and commands only for R, P and A, commands only once they are queued (`overpressure.c:217-243`) | `main_thread.c:310-354` |
| Auto-vent reports | `WARNING` | On state change, and every 5 s while counting or vented | `vent_countdown_format_report` | `vent_countdown.h:44-46`, `main_thread.c:542-550` |
| Pilot open or Launch refused, Launch stopped without the Actuator Board's confirmation | `WARNING` | Once per refused press, with a Pilot `UMBILICAL_STATUS`. Retried every 50 ms | `Valve Board refused Pilot open: ...`, `Valve Board refused Launch: ...`, `Valve Board stopped Launch: ...` | `main_thread.c` `service_link_refusals` |
| Automatic abort | `ABORT` string (Unordered, 0) | Once per abort epoch, retried at most 1/s | `SEDS_AUTO_ABORT_V1:<reason>`, at most 44 B (checked at compile time against `TELEMETRY_ABORT_TEXT_MAX`, 96 B) | `telemetry_thread.c:50-89` |
| Manual abort echo | `ABORT` | On a received `VALVE_COMMAND` 7 | `Valve board abort command`. `telemetry_broadcast_abort` cuts any text to `TELEMETRY_ABORT_TEXT_MAX` (96 B, the station's ABORT cap) on a UTF-8 character boundary, so a relayed copy fits one radio frame | `telemetry_broadcast_abort` and `Valve_Command_handler` in `telemetry.c` |
| Launch | `FLIGHT_STATE` (Ordered, 16) = LAUNCH | Once, when the sequence starts, stamped at the command's network time | – | `main_thread.c` `start_launch_sequence` |
| Launch confirmation | `LAUNCH_EXCHANGE` (Unordered, 200) to the Actuator Board | Every 100 ms from the accepted Launch until Pilot opens, or until a cancel is answered | 24 bytes, `launch_exchange.h` | `launch_network.c` |
| Supply close / AB abort | `ACTUATOR_COMMAND` 12 \| 0x80, 13 \| 0x80, 16 \| 0x80 | On an overpressure relief trip (12 and 13 only, without 16, on an untrusted `[U]` reading). Retried every main-loop pass until accepted. Addressed to the Actuator Board only, so that a missing station cannot hold the later ones back (Ordered type) | – | `main_thread.c:317-333,378` |
| Health | `BOARD_HEALTH` (Off, 0) | 5 s | uptime, watchdog flags, allocator counters, CAN RX drops, die temperature, delivery counters (words 13-22, below) | `board_health.c` |

The VB sends no `HEARTBEAT` in flight builds. `sim_probe_emit_heartbeat` is
compiled only with `SEDS_FIRMWARE_SIM_TEST` (`sim_network_probe.h:120-175`).

### 3.3 Commands and acknowledgements

```mermaid
sequenceDiagram
  participant GS
  participant NET as VB Telemetry thread
  participant Q as thread_comm (depth 16)
  participant MAIN as VB Main thread
  GS->>NET: VALVE_COMMAND u8 (Ordered, prio 200)
  Note over NET: 7 Abort from GS/RRLS acts first, without the stale/cutoff check (only a press from before a completed recovery is retired)
  NET->>NET: stale/cutoff check, malformed refused
  alt 7 Abort
    NET->>NET: thread_comm_request_manual_abort + ABORT echo
  else 16 Overpressure ack
    NET->>MAIN: flag only (works while aborted)
  else 0..6
    NET->>Q: admit (SEDSnet ACK only once owned)
  end
  MAIN->>Q: drain up to 4 per pass
  MAIN->>MAIN: apply under state owner
  MAIN->>GS: UMBILICAL_STATUS readback (immediately)
```

- Valve command IDs (`Core/Inc/board_commands.h`): 0 pilot open, 1 vent (NO)
  open, 2 dump open, 3 pilot close, 4 vent close, 5 dump close, 6 Launch
  sequence, 7 abort, 16 overpressure acknowledgement, 17 capture the U6
  current zero (a flag for the Data Acquisition thread; it moves nothing). Bit 0x80 tags an
  automatic command, accepted only for 0–5 (`Valve_Command_handler` in `telemetry.c`).
- The SEDSnet reliable ACK is returned only after the control queue owns the
  command. A full queue returns an error so the SDK retries
  (`network_admission_result` in `telemetry.c`). A refused command is acknowledged and not retried.
- Application confirmation is the `UMBILICAL_STATUS` readback, published
  inside the same main-loop pass that applied the command.
- Board-side latency from command receipt to output: at most one telemetry
  loop plus one main-loop pass (≈ 1–2 ms) when the main thread is not blocked.
  The Data Acquisition thread runs one priority level lower, so an LTC2990
  I2C wait no longer delays it (§5, item 2).
- Launch timeline: the pilot solenoid opens 10 000 ms after the accepted
  Launch stamp and closes after 1500 ms, only if the Actuator Board confirmed
  (`main_thread.c` `service_launch_sequence_locked`, `launch_link.c`).

### 3.4 Safety logic

| Function | Rule | Debounce / latency | Source |
|---|---|---|---|
| Overpressure relief | psi ≥ 850 sustained → open dump and vent, send N2/N2O close and AB abort | Every counted sample must be over the threshold for 250 ms of acquisition time (≈ 13 samples at 50 Hz). A gap > 250 ms restarts the timer | `overpressure.h:258-273`, `overpressure.c:23-33,96-102` |
| Overpressure abort | psi ≥ 950 sustained → relief, plus pilot open for 3000 ms, then pilot close and abort | as above, + 3000 ms | `overpressure.c:115-140` |
| After a confirmed Launch | a trip only reports (`[L...]`); no valve moves | – | `overpressure.c:120-123`, `main_thread.c:371` |
| Plausibility | a step > 150 psi per 20 ms (7500 psi/s) is a fault and resets the trip timers. Readings count again after 1000 ms without such a step | – | `overpressure.h:267-273` |
| Trust | a reading trips only while trusted; while untrusted (incl. floating) nothing automatic acts on the pressure. Lost on the first reading after boot/settle and on any invalid, stale or implausible sample. Judged on a 250 ms low-pass trend (the PT has 20 psi noise). Earned by (A) trend ≥ 750 psi and stable 3000 ms (no implausible step, trend never > 30 psi below its window high), (B) trend ≤ 30 psi, or (C) trend < 750 psi unless the first reading after boot/settle was > 950 psi. The earning reading restarts the 250 ms sustain. Untrusted ≥ 850 psi for 250 ms → N2/N2O close (before Launch) and a `[U]` warning only: not an abort | 3000 ms + 250 ms | `overpressure.h`, `overpressure.c` (`trusted`) |
| Invalid / stale | raw ≥ 3103 or ≥ 4095, NaN or out of range → `F` fault. No valid sample for 2000 ms → `S` fault | 2000 ms | `overpressure.c:10-21,107-113` |
| Acknowledge | cmd 16. Accepted only when no pilot window is running, a fresh sample exists and psi < 850. No valve moves | – | `overpressure.c:159-172` |
| Heartbeat abort | no GS heartbeat for 10 s before a confirmed Launch. Not in the overpressure main-valve window. At Startup/Idle, and before a first heartbeat, only with Vent or Dump closed or Pilot open | checked every 10 ms | `safety_thread.c` `safety_check_heartbeat`, `thread_comm.c` `link_loss_armed_locked` |
| Late manual Pilot open | refused from boot or 1.5 s without a GS heartbeat until heartbeats arrived for 1 s; then refused when stamped no later than the newest of them. Not when stamped after an accepted Launch. Nothing else is refused | checked at admission | `thread_comm.c` `pilot_open_refused_locked` (`safety-abort-reporting.md`) |
| Continuity abort | pin not `SET` for 4 consecutive samples → abort above Startup until a Launch is confirmed | 4 samples 10 ms apart: confirmed 30–40 ms after the break (`continuity_debounce.h`) | `safety_thread.c:83-102`, `thread_comm.c:835-843` |
| Post-Launch auto-vent | link loss or a continuity break starts a countdown. The vent fires 4 minutes after Launch (at least 150 s after the countdown start) or 5 s after the station's Landed, whichever comes first, never within 60 s of Launch | link loss is detected after 5 s | `post_launch_vent_rule.h`, `vent_countdown.h` |
| Abort safe state | vent open, dump open, pilot off. Statuses every 500 ms | – | `main_thread.c:168-187,461-486` |

The control latency from tank pressure crossing 850 psi to the relief command
is 250 ms (sustain) + up to 20 ms (sample phase) + up to one main-loop pass.

## 4. Where each stream is stored

### 4.1 Summary

| Stream | Saved on the VB | Saved on the DAQ SD | Reaches the GS | Saved by the GS |
|---|---|---|---|---|
| OX-tank psi, 250 Hz raw + psi | no | yes, every sample | no | only as part of a downloaded DAQ CSV attached to a capture |
| `OX_TANK_PRESSURE` 50 Hz | no | the type lists SD_CARD, but the DAQ records the 250 Hz archive instead | yes | every sample: raw row + derived `PRESSURE_TRANSDUCER_CALIBRATED` |
| `BATTERY_VOLTAGE` / `_CURRENT` | no | the type lists SD_CARD | yes | raw rows + derived battery rows |
| `VALVE_POWER_RAILS` / `VALVE_SIGNALS` | no | no | yes | rows as received (generic f32 path) |
| `UMBILICAL_STATUS` cmd 0–2 | no | – | yes | synthetic `VALVE_STATE` rows |
| `UMBILICAL_STATUS` cmd 6 | no | – | yes | **not recorded** (it only drives the GS launch clock) |
| `WARNING` (overpressure, vent) | no | the type lists SD_CARD | yes | `alerts` table |
| `ABORT` | no | the type lists SD_CARD | yes | abort state and history |
| `BOARD_HEALTH` | no | – | yes | raw row with the payload |
| `FLIGHT_STATE` (Launch) | no | the type lists SD_CARD | yes | raw row. Only the FC moves the global state |

The VB has no persistent data log. It keeps only small markers in TAMP backup
registers and internal flash (Launch latch, abort latch, vent marker), and it
has no SD hardware.

### 4.2 Ground Station

All paths are in `GroundStation26/backend/src/`.

- **Decode.** The GROUND_STATION endpoint handler handles `UMBILICAL_STATUS` at
  ingress (`main.rs:2089-2130`) and pushes everything else to the telemetry
  task (`main.rs:2132-2137`). `ABORT` has its own handler (`main.rs:2160-2170`).
  - `OX_TANK_PRESSURE` (formerly `FUEL_TANK_PRESSURE`; the GS maps the old
    name to the new one for older recordings) uses the generic f32 path. The GS treats it as sensor
    `IADC` (`telemetry_task/derived.rs:624-629`) and applies the GS `iadc`
    linear fit. The shipped fit is identity (`m = 1`, `b = 0`). The result is
    stored as `PRESSURE_TRANSDUCER_CALIBRATED` (`telemetry_task/loadcell.rs:17`).
    Each VB packet also runs the GS overpressure layer (`telemetry_task.rs:3312-3316`), which has its own
    configurable 850/950 psi defaults (`gse/overpressure.rs:5-9`).
  - `UMBILICAL_STATUS` is accepted only when cmd 0–6 comes from `VB`
    (`telemetry_task.rs:2357-2363`). It becomes an 8-wide `VALVE_STATE` row:
    pilot, NO, dump, igniter, N2, N2O, retract (`telemetry_task.rs:2099-2121`).
  - VB `WARNING` strings are parsed by tag (`gse/overpressure.rs:132-155`,
    `gse/auto_vent.rs:23-88`).
- **Rolling recording.** SQLite segments of 64 MB in
  `data/recordings/rolling/segment_<UTC>.db`, with a ring budget of up to 50 GB
  (`recording_store.rs:190-244`). Every decoded sample is kept
  (`telemetry_task/derived.rs:47-54`), with its raw packet JSON. Rows are
  batched by 256 rows or 8 ms (`telemetry_task.rs:52-53`).
- **Event captures.** All tables in the window are copied to
  `data/recordings/events/<kind>/<stamp>_<label>/recording.db`. Windows
  (pre/post): Launch 600/300 s, Abort 300/300 s, Fill 120/120 s, ValveSelfTest
  60/60 s, ColdFlow 120/180 s (`recording_store.rs:127-161`). The test-fire CSV
  includes the tank pressure, `IADC` and `PRESSURE_TRANSDUCER_CALIBRATED`
  but not `VALVE_STATE` (`test_fire_csv.rs:58-70`).
- **Burn report.** The GS has no dedicated burn report. The generic report
  studio (`recording_report.rs` and `recording_report.py`) renders any
  recording or capture to CSV, xlsx or PDF on request and stores nothing.
- **Command confirmation.** The GS sets a pending valve target and clears it
  when a matching fresh `UMBILICAL_STATUS` arrives. After 5000 ms without a
  match, both the pending and confirmed state are dropped (`state.rs:33-34`).
  `valve_report_health.rs:14-17` assumes the 500 ms board report period.

### 4.3 DAQ board SD (the VB pressure archive)

The DAQ firmware (`DAQ-Board/`) receives `VALVE_PRESSURE_SD_V1` on its
`VALVE_PRESSURE_LOG` endpoint (`Core/Src/telemetry.c:673,788`). It writes each
of the four samples as channel `valve_pressure_psi`, with the raw code and psi
unchanged (`Core/Src/sd_card.c:1043,1710`).

- When the VB UTC is known, samples from Launch acceptance up to T+20 s go to
  the `DAQ_LAUNCH_*.CSV` file. Earlier and later samples go to the ordinary
  `DAQ_*.CSV` session files (`DAQ-Board/README.md:509-520`,
  `sd_card.c:329,1030`).
- The GS can download SD files only from the DAQ (`sd_download.rs:60-63`), and
  only in Idle, Landed or Recovery. It attaches `DAQ*.CSV` files to a capture
  by UTC overlap within ±5 s, under `<capture>/board_sd/DAQ/`
  (`recording_store/board_sd.rs:58-74`).

## 5. Known gaps and bugs found

No firmware was changed. Items are ordered by operational impact.

1. **Fixed: the continuity abort had no debounce.** One 10 ms read of PB15
   that was not `SET` aborted the board in Fill or Armed, and the pin had no
   pull. PB15 now has a pull-down, so an open or cut wire reads broken
   (fail-safe; an intact loop drives it high). The safety thread changes the
   wire state only after 4 consecutive samples (30 ms span), so a real break
   aborts (or, after Launch, starts the auto-vent countdown from its first
   sample) 30–40 ms after it happens, and shorter glitches in either
   direction are ignored (`Core/Inc/continuity_debounce.h`,
   `tests/test_continuity_debounce.py`, `tests/test_safety_diagnostics.py`).
   No VB schematic is in the repository; the pull direction follows the
   firmware's `CONTINUITY_PRESENT_STATE` = `SET` and the simulator's
   "high = loop closed" model.
2. **Fixed: equal-priority blocking delayed control.** The Data Acquisition
   thread now runs at priority 7, below the Main thread (6), and the PT SD
   transmit worker moved from 7 to 8 to stay below it. A failing LTC2990
   transaction still busy-waits inside HAL, but the control loop preempts it
   at its next tick. `LTC2990_TIMEOUT_MS` is now 5 ms (was 25 ms) to bound
   the pressure-sample jitter in the same thread; HAL's own fixed 25 ms BUSY
   wait can still apply to a held bus. `tests/test_pressure_sampler_power_stall.py`
   models the preemption: during an I2C fault the control loop is at most
   0 ms late, against 29 ms with the old equal priorities.
3. **Fixed: the stream name did not match the sensor.** The OX-tank PT is
   now published as `OX_TANK_PRESSURE` (type id 265512518). The old
   `FUEL_TANK_PRESSURE` (79920485) is no longer sent; the GS keeps it as a
   decode alias for older recordings and layouts.
4. **Calibration diverges after a GS fit change.** The board psi is final
   (firmware constants, 3103 codes = 2000 psi). The GS applies its `iadc` fit
   on top for `PRESSURE_TRANSDUCER_CALIBRATED`, while the DAQ SD stores board
   psi. If anyone changes the GS fit from identity, SD and GS pressure will
   disagree.
5. **Live pressure is decimated without a filter.** A point sample is taken
   every 10th conversion. The 250 Hz archive likewise drops every second
   conversion (`pressure_sd.c:104`).
6. **Unused configured ADC, by design.** ADC2 IN6 (`Solenoid_Current`, PC0)
   is configured (`main.c:242-290`) but never started or read. The Hall
   amplifier feeding it (U13A, gain 7 on the ACS724's 0.5 V zero) is
   saturated at every current, so the channel carries no information.
7. **Stale comment.** `Core/Src/board_temperature.c:54` says "VB shares ADC12
   with pressure ADC2". The pressure ADC is ADC3 (`data_acq_thread.c:45`).
8. **Sequence state is not recorded on the GS.** `UMBILICAL_STATUS` cmd 6
   returns no row (`GroundStation26/backend/src/telemetry_task.rs:2520-2528,
   3121-3126`), so the Launch-sequence state is missing from recordings.
9. **The archive can be lost.** The capture FIFO holds 32 batches (512 ms,
   `pressure_sd.c:20`). A longer congestion or a DAQ outage drops samples.
   Drops are counted in `g_pressure_sd_capture_drops`, but nothing reports them
   over the network.

## Delivery counters (BOARD_HEALTH words 13-22)

Monotonic counts since boot, so the station can tell which stage lost tank-pressure
data (the 2026-12-13 fire lost the PT on both the DAQ SD copy and the radio for 8.8 s
while the VB kept sampling; nothing then counted it). Word 13 is the tag `TXD1`
(0x31445854 little-endian); a report without it has no counters.

| word | counter | meaning |
|---|---|---|
| 14 | `g_pressure_sd_capture_drops` | `VALVE_PRESSURE_SD_V1` samples lost because the 32-batch capture queue was full (the sequence number still advances) |
| 15 | `g_pressure_sd_publish_drops` | samples the router refused for another reason than admission |
| 16 | `g_pressure_sd_deferral_windows` | 1 ms retries while the reliable-window admission was closed |
| 17 | `g_pressure_sd_max_retained_age_ms` | longest time one batch waited for admission, ms |
| 18 | `g_data_acq_pressure_publish_refusals` | `OX_TANK_PRESSURE` publishes the router refused (the sample is lost) |
| 19 | `g_can_tx_rejected` | CAN frames refused by the CAN TX queue |
| 20 | `g_can_tx_expired` | CAN frames dropped after 1000 ms in the CAN TX queue |
| 21 | `g_fdcan_bus_off_count` | FDCAN bus-off recoveries (each clears the CAN TX queue) |
| 22 | `g_can_tx_high_water` | CAN TX queue high-water mark |

