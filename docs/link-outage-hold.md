# Planned link outage hold

Before the station takes the fill link down on purpose (today a Pico-Fi
Install, which restarts the bridge for an estimated 20 to 60 s), it asks this
board to hold its link-loss abort. Code: `Core/Inc/link_outage_hold.h`, the
state owner in `Core/Src/thread_comm.c`, tests in `tests/test_link_hold.py`.

## Request and answer

| Byte in `VALVE_COMMAND` | Meaning |
| --- | --- |
| 18 `CMD_LINK_HOLD` | Hold the link-loss abort for at most 20 minutes |
| 19 `CMD_LINK_HOLD_CANCEL` | End the hold now |

After the handler's usual stale-command check, network admission
(`thread_comm_admit_network`) answers it under the state owner; it never enters
the command queue and moves nothing. Every request is
answered once with `UMBILICAL_STATUS` `[18, code]`, and every end of a hold is
reported the same way:

| Code | Meaning |
| --- | --- |
| 0 | No hold (cancelled) |
| 1 | Held |
| 2 | Ended: the station link returned |
| 3 | Ended: the 20 minute limit passed |
| 4 | Ended: the board left rest (state, outputs, Abort, Launch...) |
| 16 | Refused: not in Startup or Idle |
| 17 | Refused: Abort latched |
| 18 | Refused: Pilot open, or Vent or Dump closed |
| 19 | Refused: Launch (also the latch it leaves), a Launch waiting for its age, the overpressure relief or main-valve window, or a recovery |

A repeated request while held answers 1 and keeps the first 20 minute limit.

## At rest

The board accepts only when its own state says it is at rest: flight state Startup or Idle, no Abort, no Launch or launch latch, no
overpressure relief or main-valve window, no recovery, and the commanded
outputs in the Abort position (Pilot closed, Vent and Dump open, the boot
position).
The station's view is not trusted. The link-loss rule asks the same
conditions every time it runs, so the hold covers it only while the board is
still at rest. The telemetry thread checks them on every pass and ends a hold
whose board left rest (code 4); it also publishes the answer and every end,
once each (again only if the router refused it).

## While held

The 10 s link-loss abort does not run (its time restarts, as it does at
Startup and Idle with nothing away from rest). The opening-command hold after a
loss (Pilot open refused until the link has settled) works as before.

Never held: a received ABORT acts at once, the continuity-loss abort, the overpressure relief, main-valve
window and abort, the post-Launch vent countdown and the thermal
power-down work as before; the hold only changes the link-loss rule above.

## End

- The station link returns: the first heartbeat after a gap of at least
  1.5 s (`THREAD_COMM_LINK_LOST_MS`) ends it (code 2). Link-loss supervision counts from that heartbeat,
  so it never trips on the time the link was away.
- 20 minutes after the last heartbeat before it was accepted, so never later
  than 20 minutes after the request (code 3). The normal rules then apply at
  once, measured from the last heartbeat.
- Any reset or power cycle: the hold lives only in RAM (`thread_comm_init`
  clears it too) and is never stored.
- `CMD_LINK_HOLD_CANCEL` (code 0).

With today's rules a board at rest in Startup or Idle does not trip on a link
loss in the first place (see `safety-abort-reporting.md`), so at rest the hold
changes no output. What it adds is the board's own at-rest check before the
station restarts the bridge (the station refuses the Install unless every
connected board holds) and a defined end.
