# Board watchdog

Build with `./build.py build --release --watchdog` (or CMake
`-DENABLE_BOARD_WATCHDOG=ON`). The default is ON; use `--no-watchdog` for
diagnostics. The script explicitly configures ON/OFF to prevent stale cache
settings. ThreadX still schedules
all tasks. The watchdog belongs to this board, with no SEDSnet changes.

The independent LSI-driven IWDG has a nominal 16.384 second deadline (/256,
reload 2047). Actual timing follows the MCU's LSI tolerance. A feed requires a
fresh check-in from every monitored worker and at least 250 ms of scheduler
progress. IRQ activity alone cannot feed it. Debug globals expose the reset
cause, missing task mask, feed count, and configuration failure. Reset flags
are captured then cleared so future resets are classified independently.

ThreadX stack errors record the offending worker and its stack bounds in
`g_thread_stack_error_*`, then enter `Error_Handler` so the independent watchdog
can reset the board. This preserves the first detected error instead of
continuing with damaged task state. Simulator qualification requires zero stack
errors and at least 1 KiB of measured pressure-SD worker stack margin, alongside
the existing control, network, acquisition, and safety stack checks.

Monitored workers: network, main control, and safety. With telemetry disabled, the network bit is excluded; a gateway without
telemetry does not start the watchdog because it has no monitored worker.
This does not monitor every peripheral independently (for example the DAQ SD
writer), and a worker check-in does not prove delivery on a disconnected link.

Install the matching bootloader with the application before enabling the
watchdog: once started, IWDG survives a warm reset. Board bootloader hooks feed
it during startup, storage timing, and the application handoff. A bootloader
that does not service it may enter a reset loop. The bootloader's thermal power-down (100 C,
README) starts or re-arms the IWDG at about 4 s before Standby so the board
restarts by itself (this needs option bit IWDG_STDBY = 1, the factory default, so the IWDG keeps running in Standby; with it cleared the board stays off until power is cycled); an application built without the watchdog may then see
IWDG resets until the next power cycle if the IWDG keeps running through that
reset. Bootloader updates require a
wired factory flash. Build and native fault tests do not replace hardware
reset/soak qualification.

Valve and actuator outputs initialize to their normal safe boot state; queued
commands and active output sequences are not replayed by this watchdog.

It starts before the first access to the persistent store.

## Power loss during a store write

At start the board undoes a store write that a power loss cut off
(`launchcore_persist_repair_interrupted_strict`). Every older value stays; the
value being written is the old or the new one. Other damage is still rejected.

A half-written flash word can fail the flash ECC check when it is read, which
raises NMI. In a store read the handler clears that fault and the word counts
as damaged. So does a word that only looks erased because the ECC corrected its
one programmed bit: it cannot be written.
For other NMIs, the handler requests a processor reset immediately if the
watchdog has not started or the HAL millisecond tick is at least 30,000.
With the watchdog running and the tick below 30,000, the watchdog resets
the board. This limits rapid reset loops during startup. The 32-bit tick
also passes through this window on rollover. Host tests exercise the
handler and flash repair with simulated faults.

- [ ] Bench, no gas, no igniter: remove all power (also USB and the debug
  probe) within the first second after power-up, 100 times at varied moments.
  After each, the board must come up, answer on CAN and accept a valve command.

## Abort latch and recovery

A GSE abort is retained in the MCU backup domain (TAMP registers 30 and 31,
reserved for this board). Software resets, watchdog resets and NRST do not
clear it. Neither restored connectivity nor a launch command can rearm outputs.
The abort service keeps ThreadX, telemetry and watchdog progress running.
There is no software clear API and no flash write on the abort path.

To recover, first use GroundStation's on-screen **Clear GSE abort** control.
This returns its persisted shared state to Idle and resets operation checks;
it does not unlock the board or command outputs. Then remove all board power,
including USB/backfeed and any independent VBAT supply, and restore power.
The hardware backup-domain reset clears the board latch. Repeat the operation
checks before filling. Leaving the station in Aborted can relatch a restarted
board as soon as it receives the shared state.

Host tests model retained registers across reset classes and interrupted
marker writes. Both factory images build on macOS. Physical power removal,
backup supply wiring and watchdog reset retention still require hardware testing.
