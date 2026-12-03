# Total current sense (U6) and its no-load zero

The Valve Board (VB) measures its total supply current with U6, an LTC2990
at I2C address 0x4C, across the 20 mΩ shunt R30 (schematic
"Instrumentation", rev A). The firmware publishes it as `BATTERY_CURRENT`
and inside `VALVE_POWER_RAILS` (see [data-pipeline.md](../data-pipeline.md)
§3.1).

## Circuit

- R30 (0.02 Ω) sits between `+RSense` and `+VBatt`.
- Each side of R30 has its own divider into U6: R33 71.5k / R37 10k into V1,
  R34 71.5k / R38 10k into V2.
- U6 runs in dual-differential mode (control `MODE_DUAL_DIFF`), so it
  converts V1 − V2 with a 19.42 µV LSB (15-bit signed).
- Divider ratio r = 10k / 81.5k = 0.1227. One amp through R30 is 20 mV
  across the shunt and 2.454 mV at the pins, so the firmware scales the pin
  differential by 1 / (0.02 × r) = 407.5 A/V; one LSB is 7.9 mA.

U7 (0x4D) reads 12 V (÷4), VBATT (÷5.7), 7 V and 7 V dump (÷2.5) single
ended, plus its own VCC (the 3.3 V rail: 2.5 V + code × 305.18 µV). The
ratios are in `Core/Inc/Drivers/ltc2990.h`.

## Why it needs a zero: divider mismatch

Both inputs sit at about VBATT × r (1.8 V at a 14.8 V battery). The
differential cancels that common mode only if the two dividers have exactly
the same ratio. A relative ratio mismatch δ leaves

- V1 − V2 error at the pins = VBATT × r × δ;
- error referred to the shunt = VBATT × δ;
- apparent current = VBATT × δ / 0.02 Ω.

With δ = 0.1 % at 15 V that is about **15 mV referred to the shunt
(1.8 mV at the pins), an apparent 0.75 A** with no current flowing. The
dividers use 1 % parts, so δ can reach about 2 × 1 % × 71.5/81.5 = 1.75 %:
up to about 36 mV at the pins (0.3 V shunt-referred, 15 A apparent) at the
16.85 V maximum battery. The LTC2990's own differential offset is a few LSB
and does not matter next to this.

The error is proportional to VBATT. A zero captured at 14.8 V and read at
16.8 V is off by (2.0 / 14.8) of the zero: for the 15 mV example, 2 mV
shunt-referred, 0.1 A. Capture the zero at the battery voltage you will
operate at, and capture it again after changing the battery.

Before this change the firmware used only a bench fit
(`CURRENT_DRAW_GAIN` 0.58047616, `CURRENT_DRAW_OFFSET_A` −1.4267476 A).
A fixed offset cannot follow a per-board mismatch, and the Nov 2026 Pi
recordings show the VB reading −0.14 to 0.55 A at rest.

## Stored no-load zero

- **Capture:** `VALVE_COMMAND` 17, or `POST /api/valve_board/current_zero`
  on the GroundStation (calibration-edit permission). The board must be in
  Startup or Idle, not aborted, with the pilot solenoid off; turn every
  load off (no servo moving). The command moves nothing.
- **Measurement:** the Data Acquisition thread averages the next four 1 Hz
  U6 conversions. They must agree within 1 mV at the pins (about 0.4 A), and
  the mean must lie within ±50 mV. Up to three failed conversions in a row
  are tolerated. A change of state or a pilot command during the capture
  refuses it.
- **Storage:** the LaunchCore persistent store, key `0x56435A30` ("VCZ0"),
  12 bytes: magic `VCZ1`, zero (V, f32), VBATT at capture (V, f32). The
  zero is applied only after it is written and read back. A factory flash
  erases the store, and with it the zero. A storage failure is handled by
  the store's normal fault policy, as for every other record.
- **Use:** current = (V1 − V2 − zero) × 407.5 A/V × `CURRENT_DRAW_GAIN`. The
  zero replaces the fit offset; the gain stays. Without a stored zero the
  firmware computes exactly what it did before.
- **Includes the idle board.** The shunt carries the board's own idle
  draw, so the zero holds it too: after a capture the current is the draw
  above the idle board.
- **Report:** a `WARNING` text, for example
  `Valve Board current zero captured: 1843 uV at VBATT 14.81 V`, or
  `Valve Board current zero refused: pilot solenoid on`.
- **Telemetry:** `VALVE_POWER_RAILS` carries the corrected current [5], the
  raw differential V1 − V2 in volts [6], the stored zero [7] (NaN when none)
  and the VBATT it was captured at [8], every second.

The zero is reporting only. No valve, abort, fill or interlock decision reads
the VB current.

## Hall current sense (U14/U13A): not used

The pilot solenoid's ACS724 (0.5 V at 0 A) feeds U13A with a gain of 7, so
its output would be 3.5 V at 0 A, above the 3.3 V rail: the amplifier is
saturated at every current. The firmware does not sample, log or report
`Solenoid_Current` (PC0, ADC2 IN6); a value pinned at the rail would be
misleading.
