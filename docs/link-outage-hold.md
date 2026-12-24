# Planned link outage hold

Before the station takes the fill link down on purpose (today a Pico-Fi
Install, which restarts the bridge for an estimated 20 to 60 s), it asks this
board to confirm that it is at rest and to hold its link-loss abort.

What the hold really is: with today's rules a board at rest in Startup or Idle
does not trip on a link loss in the first place (`safety-abort-reporting.md`),
and the hold is only accepted at rest. So the hold changes no output and no
abort rule. It is the board's own "I am at rest" confirmation, which the
station requires from every connected board before it restarts the bridge, plus
a defined end and its reports. Code: `Core/Inc/link_outage_hold.h`, the
state owner in `Core/Src/thread_comm.c`, tests in `tests/test_link_hold.py`.

## Request and answer

| Byte in `VALVE_COMMAND` | Meaning |
| --- | --- |
| 18 `CMD_LINK_HOLD` | Hold the link-loss abort for at most 20 minutes |
| 19 `CMD_LINK_HOLD_CANCEL` | End the hold now |

After the handler's usual stale-command check, network admission
(`thread_comm_admit_network`) answers it under the state owner, also in Abort
(refusal 17); it never enters the command queue and moves nothing. A HOLD
passes the same command stamp check as every other command and must be newer
than the last CANCEL: a stale one (a late retransmission) is refused without an
answer and holds nothing. CANCEL is always taken. Every request is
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
| 17 | Refused: Abort latched (checked before the state, so also in the Aborted state) |
| 18 | Refused: Pilot open, or Vent or Dump closed |
| 19 | Refused: Launch (also the latch it leaves), a Launch waiting for its age, the overpressure relief or main-valve window, a recovery, or a command admitted but not yet taken by the control thread |

A repeated request while held answers 1 and keeps the first 20 minute limit.

## At rest

The board accepts only when its own state says it is at rest: flight state Startup or Idle, no Abort, no Launch or launch latch, no
overpressure relief or main-valve window, no recovery, and the commanded
outputs in the Abort position (Pilot closed, Vent and Dump open, the boot
position).
The station's view is not trusted. A command already in the control queue
makes the request busy (19). The telemetry thread checks the at-rest
conditions on every pass and ends a hold
whose board left rest (code 4); it also publishes the answer and every end,
once each (again only if the router refused it).

## While held

Nothing changes: the 10 s link-loss abort is not armed at Startup and Idle
with Pilot closed and Vent and Dump open, which is exactly what the hold
requires; the link-loss code has no hold gate. Leaving rest ends the hold and
the normal rule applies at once. The opening-command hold after a loss (Pilot
open refused until the link has settled) works as before. A received ABORT,
the continuity-loss abort, overpressure relief, main-valve window and abort,
the post-Launch vent countdown and the thermal power-down are never held.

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

A station link gap of 1.5 s or more between the answer and the station's
Install ends the hold (code 2), and the station then refuses the Install: a
flaky link fails safe.

Time base: the board's millisecond clock comes from the 32-bit ThreadX tick
and wraps after 2^32 ticks (49.7 days of uptime at 1 kHz). A hold across that
wrap no longer ends by time or by the link-back check (both compare with
pre-wrap times); it still ends when the board leaves rest, on cancel or on any
reset. Since a held board is at rest, where the link-loss rule does not trip,
this changes no output. The link-loss rule itself shares that time base.
