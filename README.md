# ValveBoard26 firmware

**Firmware design** · [SDD (PDF)](docs/ValveBoard26-SDD.pdf) · [Editable source](docs/sdd/README.md) · [Overleaf ZIP](docs/ValveBoard26-SDD-Overleaf.zip)

Valve confirmations (`UMBILICAL_STATUS`) request reliable ordered delivery. Deploy
the matching schema on GroundStation and gateway/router firmware as well; older
schemas used unordered delivery. Pilot confirmations report the actual driver
state even when an open request is rejected. Ordering does not guarantee a
latency bound when packets are lost or a route is unavailable.
SEDSNet 4.0.31 uses final-destination ACKs to gate ordered streams across
shared CAN and Gateway; retries preserve order without hop-level CAN sequencing.

Battery voltage and current reports request unordered reliable delivery, so
accepted power samples are retained for acknowledgement and retry during
startup queue pressure. Their sampling rates and normal telemetry priority
are unchanged; pressure samples remain best effort.

ValveBoard26 targets the STM32G491 and controls fill-system valves while
sampling the board's ADC inputs. It exchanges commands, acknowledgements, and
telemetry over SEDSNet CAN-FD.

Debug builds send console diagnostics over USB. In Release the USB writer
discards its bytes, so the telemetry and allocator console calls evaluate
their arguments without formatting a console message. Station-bound reports
and formatted buffers use the standard C formatting functions in both builds.

CMake tracks SEDSNet `main` with an on-disk fallback when offline, and fetches
SEDS LaunchCore 4.2.0 (pinned commit `543945e`, signed tag `v4.2.0`) and SEDS CoreLib
0.1.1 (pinned commit; the shared BOARD_HEALTH words, the error log and the safety-type
declaration, see
[docs/corelib.md](docs/corelib.md)); no dependency submodules are required.
LaunchCore packages factory, application, and `.seds` OTA images according to
the BSP layout in `Bootloader/board_config.h`.
The board keeps one bootloader (`LAUNCHCORE_BOOTLOADER_COPIES 0` in
`Bootloader/launchcore_config.h`, which the application's LaunchCore sources
include too): two copies and a first stage would need about 52 KiB, more than
the 32 KiB bootloader region. The bootloader version is 3 (LaunchCore 4.0.0
builds report 2, earlier ones 1). The application updates over the air by delta only; a
new bootloader needs a wired factory flash.

The bootloader is a LaunchCore 3.0 signing bootloader: it runs only images
signed with the team key (`keys/seds-signing.pub`), so `./build.py build`
signs the image and asks for the key passphrase; `--no-sign` builds a bench
bootloader instead. The 32 KiB bootloader region moved slot A to `0x08008000`:
boards on the old layout need one wired factory flash. See
[docs/launchcore-security.md](docs/launchcore-security.md).

Bootloader thermal protection (LaunchCore `docs/thermal.md`, STM32G4 driver,
LaunchCore 3.5.0 or newer): the bootloader reads the ADC1 temperature sensor with the factory
calibration, corrected for the real VDDA with VREFINT, and from 80 C slows down
by pausing the CPU (it holds the chip at or below 90 C and speeds up again at or
below 75 C). It never changes the clock, which also drives the UART and FDCAN. At 100 C it
writes a marker to `TAMP->BKP23R` and enters Standby; the IWDG restarts it about
every 4 s, and while the chip is still at or above 95 C it goes straight back
to Standby. Boots and installs are never deferred: an install cut off this way
resumes after the restart. Before the jump the ADC is returned to reset state
for the application's own setup. Options: `Bootloader/launchcore_config.h`. The
STM32G491RET6 (temperature suffix 6) has a maximum junction temperature of
105 C; the power-down point (100 C) is below it.

Boot-info handoff (LaunchCore `docs/boot_info.md`, version 1.1): just before the
jump the bootloader writes a 128-byte no-init block at `0x20000000`, the first
bytes of SRAM, which neither image's startup code loads or zeroes and which the
bootloader's own data and stack never use. The application reads it once at
start-up (`Core/Src/board_boot_info.c`) and keeps the thermal fields: the
bootloader's last and hottest chip temperature, its slow-down step and its
flags. When the flags say the board restarted after a thermal power-down or the
chip was hot (80 C or more) in the bootloader, the application sends one
`WARNING` text to the ground station after boot. It is information only: no
valve, actuator, launch, abort, link-loss or watchdog behaviour depends on it.
A block that is missing or fails its CRC (for example after a power cycle with
no bootloader run) means "nothing known". SRAM keeps its contents over a reset, so an app started
by a debugger without the bootloader may see the previous boot's block and
send the warning again (debug only).

```sh
./build.py build --release
./build.py flash --release --method stm32prog-cli
./build.py clean
./build.py test
./build.py test --all --release
./build.py test --all --release --ultra-soak
```

A factory flash (the default `--image factory`) also erases the board's
LaunchCore persistent store, so records from an older flash layout cannot
survive into the new image and block the store. It wipes the cached flight
state, boot identity, recovery floor and boot marker. With `stm32prog-cli` and
`st-flash` (1.8.0 or newer) only the store pages are erased. `dfu` cannot erase
a page range, so it mass-erases the whole chip (including the OTA delta region)
before writing the factory image. `st-util` and `stlink-gdbserver` cannot erase
and refuse unless you pass `--keep-persist`. Pass `--keep-persist` to keep the
store, or `--erase-persist` to erase it with an app-only flash.

Bridge networking is the default and is what qualification uses. Only on Docker
hosts that cannot create bridge interfaces, prefix the command with
`SEDS_FIRMWARE_SIM_DOCKER_NETWORK=host`; the linked GroundStation then needs
permission to bind port 443, or the network stage fails. The linked test requires GroundStation
to label all seven graph nodes, attribute real payload traffic to each board,
and correlate a routed valve command with its returned state ACK.

The linked test builds every peer with `SEDS_FIRMWARE_SIM_TEST=1`. The
FlightComputer26 peer builds into and boots from its `build/Release-SimTest`
(`FC_NETWORK_SIM_BUILD_SUBDIR` in `sim/run_full.py`): FC's `build.py` builds
simulator (throwaway-key) images only into `build/*-SimTest` folders and
refuses to flash or package one, so its `build/Release` never holds one.

`--ultra-soak` keeps the normal 16-second full-network test first, then adds a
separate 600,000 ms firmware-time fault/rejoin, command/ACK, and memory-leak
qualification. Commands must execute and return an ACK throughout the soak,
including its final interval.

The default flash workflow uses the combined factory image at `0x08000000`.
See `./build.py flash --help` for alternate programmers. The full tests add
release and OTA builds, STM32G491 flash/RAM and SEDSNet-pool checks, ADC2 and
valve peripheral models, fault injection, long-duration profiling, and an
end-to-end valve command whose execution ACK must return to GroundStation.

Network definitions live in `config/sedsnet.json`; simulated hardware and
limits live in `sim/board.json`.


## Tank overpressure protection

The board protects the tank without the GroundStation link, mirroring the
GroundStation rules with fixed thresholds (`Core/Inc/overpressure.h`):

- `OX_TANK_PRESSURE` carries NaN for an invalid (clamped, full-scale or
  miscalibrated) sample, never the clamped 2000 psi.
- Fresh `OX_TANK_PRESSURE` readings continuously at or above 850 psi for
  250 ms (acquisition timestamps, about 13 samples at 50 Hz) open Dump and Vent
  and send automatic Nitrogen/Nitrous close commands to the Actuator Board.
  Real tank pressure rises over seconds; a floating input or solenoid
  switching glitch lasts tens of milliseconds and never trips.
- At or above 950 psi PILOT also opens for 3 s; the board then closes PILOT
  and takes its own Abort (`SEDS_AUTO_ABORT_V1:tank overpressure`).
- Once the Actuator Board has confirmed a Launch it only reports. A Launch that is
  not confirmed yet is ended by the relief. The flight state alone changes nothing.
- A clamped, full-scale or miscalibrated reading is a sensor fault: it is
  reported and never trips. Repeated or stale samples never count.
- A step of more than 150 psi per 20 ms (7500 psi/s) between readings is not
  tank pressure (typically an unconnected, floating transducer input). It
  resets the 250 ms timers and is reported as
  `Valve Board overpressure sensor implausible or disconnected: 1038 psi [I0]`,
  never as an overpressure. Readings count again only after 1 s with no further
  implausible step.
- A reading must be trusted ("alive") before it can trip. While the tank PT
  is untrusted (including a floating, disconnected input) nothing automatic
  acts on its pressure: no relief, no Actuator Board overpressure abort, no
  PILOT, no Abort. Trust is lost on the first reading after boot or
  transducer settle, on any invalid or stale sample and on any implausible
  step. It is judged on the trend, not on single samples, because the PT
  reads with up to 20 psi of noise, connected or floating: the trend is a
  first-order low-pass of the valid readings with a 250 ms time constant
  (`OVERPRESSURE_TRUST_FILTER_MS`), restarted after any trust loss. Trust is
  earned by any of:
  - (A) a stable window, trend at or above the 750 psi trust floor: 3 s
    (`OVERPRESSURE_TRUST_STABLE_MS`) of valid readings with no implausible
    step and the trend never more than 30 psi
    (`OVERPRESSURE_TRUST_STABLE_DROP_PSI`) below its highest in the window.
    A rise is fine, a fade is not;
  - (B) the trend at or below 30 psi (`OVERPRESSURE_TRUST_ZERO_PSI`, an empty
    tank with its noise);
  - (C) the trend below 750 psi (`OVERPRESSURE_TRUST_FLOOR_PSI`, the N2O
    regulator setting), except when the first reading after boot or settle
    was above 950 psi.

  A transducer unplugged at power-up reads full scale and fades to 0 over
  time. Starting above 950 psi it can earn trust only by (A) or (B), and its
  fade keeps restarting the stable window, so it never trips and earns trust
  at about 0 psi. A railed value never earns trust: it stays invalid. The
  window is three times the 1 s implausible settle and far longer than
  solenoid spikes (2-3 samples). 30 psi is 1.5 times the 20 psi peak noise,
  on a trend whose noise is a few psi, so a steady connected sensor counts as
  stable; over 3 s it is 10 psi/s, so only a fade slower than that above
  relief (an exponential with a time constant over about 85 s) would be taken
  for real pressure. Below the floor (A) does not apply: an exponential
  fade's tail near 0 looks stable. Trips themselves stay on raw readings, as
  before.
- The reading that earns trust restarts the 250 ms sustain: a trip always
  needs 250 ms of trusted readings. Real steady 1000 psi at boot therefore
  trips 3.25 s after its first reading (window, then sustain); a board that
  reboots mid-fill at a steady 800 psi is protected again after 3 s.
- Accepted once stable: a jump that then holds steady (it settles 1 s, then
  holds for the rest of the window) and a slow drift upward that holds above
  relief are indistinguishable from real pressure and trip after the window
  plus sustain. A fill interrupted by one glitch (invalid, stale or
  implausible) above 750 psi keeps rising, which the window accepts, so its
  protection returns 3 s later.
- An untrusted reading at or above 850 psi for 250 ms only closes the
  supplies and warns. This is not an abort and not relief: automatic
  Nitrogen and Nitrous close commands go to the Actuator Board (before Launch
  admission) with
  `Valve Board overpressure reading untrusted, not acted on: 1990 psi [U0]`.
  No Dump/Vent relief, no Actuator Board abort, no PILOT, no Abort. It repeats
  only after the trend has fallen below 850 psi. With the supplies closed
  the tank cannot keep filling while trust is re-earned, and the tank's
  mechanical relief valve remains the backstop.
- Trips already latched are unchanged (the PILOT window still ends in Abort);
  an untrusted reading never escalates a relief latch to PILOT. Manual Abort is
  never gated by any of this.
- The latch refuses closing Dump or Vent, opening PILOT and Launch admission
  until `VALVE_COMMAND` 16 acknowledges it with a fresh reading below 850 psi.
  Acknowledging moves no valve and also works while Abort is latched.

Reports are `WARNING` text, re-sent every second while latched, for example
`Valve Board overpressure relief, limit 850 psi: 912 psi, supply closes and abort sent to Actuator Board [R3]`
(stage code and trip number in brackets). The closes and the abort themselves go
to the Actuator Board only, so a missing station cannot hold them back. GroundStation overpressure settings change only its own layer.

## Hardware notes

- Sensors and pins (schematic rev A): tank PT on PB13 (ADC3 IN5, 500 Hz);
  U6 total current (0x4C) and U7 rails (0x4D: 12 V, VBATT, 7 V, 7 V dump
  and its 3.3 V VCC) on I2C2 PA8/PA9; continuity PB15; the umbilical
  N.O. signal PC6, dump signal PB12 and pilot signal PC7, read as plain
  inputs; the pilot solenoid command is the PB11 output latch. All of them
  are published (`OX_TANK_PRESSURE`, `VALVE_POWER_RAILS`, `VALVE_SIGNALS`;
  [docs/data-pipeline.md](docs/data-pipeline.md) §3.1).
- The Hall current sense (ACS724 into U13A, gain 7) is saturated as built
  (0.5 V × 7 = 3.5 V at 0 A, above the 3.3 V rail), so PC0 is not sampled,
  logged or reported.
- The U6 total current takes a stored no-load zero (`VALVE_COMMAND` 17):
  [docs/hardware/total-current-sense.md](docs/hardware/total-current-sense.md).

## Regenerating with STM32CubeMX

Open the checked-in `.ioc` file and generate with the CMake toolchain. Keep user
code enabled. The `.ioc` is the source of truth for the ThreadX and USBX pool
sizes; unit tests compare those values with the generated Azure RTOS headers so
regeneration cannot silently shrink, grow, or repartition the pools.

The top-level CMake project is board-owned and reconnects generated STM32
sources with SEDSNet, LaunchCore, its generated linker scripts, persistence, and
the simulator probes. After generation, run
`python3 build.py test --full --release` before flashing or committing.

## Hardware watchdog

[Board watchdog configuration and validation](docs/watchdog.md). Build with
`./build.py build --release --watchdog`.
Watchdogs are enabled by default and require the matching bootloader.
Use `--no-watchdog` only for a diagnostic build.

## SEDSnet build configuration

Use `python3 build.py build --release --sedsnet-ref dev` to build the current
SEDSnet `dev` commit. The same option is accepted by `test` and `flash`.
Normal builds continue to select `main`. Each branch has its own source cache;
when the network is unavailable the last usable on-disk source is retained.
The selected revision is printed during configure. An explicit CMake source
override remains local and is never fetched or reset.

### Default TLSF and compact storage

```sh
python3 build.py build --release
```

This selects the latest compatible SEDSnet `main` commit and initializes a 4096-byte,
32-handle arena before the router starts. It uses the existing allocator
pool and leaves ThreadX scheduling unchanged. Compression stays disabled.
Use `--packet-store heap` to disable the arena, including in a previously enabled build cache.
Startup fails cleanly if the reservation does not fit; router retries reuse
the arena. TLSF and compact stores are the defaults; physical hardware qualification remains separate.

`--allocator tlsf` selects the board-owned TLSF allocator for SEDSnet.
ThreadX scheduling and thread stacks retain their existing ownership. The defaults are `tlsf` and `compact`. Use `--allocator threadx --packet-store heap` for an explicit fallback.
TLSF coalesces adjacent free blocks; packet-arena compaction is a separate option.
