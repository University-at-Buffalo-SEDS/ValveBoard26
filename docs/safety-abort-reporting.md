# Safety timeouts and abort reporting

Heartbeat freshness uses local ThreadX uptime, not network time or UTC.
The heartbeat is sampled before the current time; a newer receive timestamp
cannot underflow into an apparent timeout.

Before Launch, 10 s without the GroundStation heartbeat aborts the board: Vent
and Dump open, Pilot closed, and the ABORT report goes out. A link that returns
within 10 s aborts nothing.

- Above Idle: in every valve position, also with Pilot open in a test.
- Station not heard since boot: in every state only when Vent or Dump is closed or
  Pilot is open, 10 s after the first of them. A bay that boots first stays quiet.
- Startup and Idle: only when Vent or Dump is closed or Pilot is open. The board boots, and a
  recovery reset to Startup or Idle returns, with both open, so an untouched bay
  does not latch when the station restarts. A bay left with Vent or Dump closed
  does. Test Fire fills at Idle. Tank pressure is not used: a disconnected sensor
  reads about 0 psi.
- Not during the overpressure main-valve window: that ends in its own Abort
  after 3 s and is not cut short. A recovery (Reset, Resync) ends the window too.
- Never once Launch is accepted, also when the 10 s were already running; the
  post-Launch auto-vent has its own rule.

A manual Pilot open sent before or during a loss of the link (no heartbeat for
1.5 s) is refused when it arrives late, so Pilot does not open by itself when the
link returns. The refusal holds from boot and from a loss until heartbeats have
arrived for 1 s. Then only an open stamped after the newest of those heartbeats
passes: press it again.

- Refused: only the operator's Pilot open. Every close, Vent, Dump, Abort,
  Launch and its Pilot opening, opens tagged automatic (cold flow, the station's
  overpressure opening) and the board's own overpressure opening pass. Pilot is
  not closed by the loss itself.
- Once a Launch is accepted, an open pressed after it passes, also late or during
  a loss. One pressed before it stays refused, so it cannot open Pilot ahead of
  the igniter.
- The refusal is final: SEDSnet gets its acknowledgement. The board publishes the
  actual Pilot state and, once per press, the `WARNING` `Valve Board refused
  Pilot open: sent before or during a connection loss. Press open again.`
- Stamps are the station's, with the network time epoch. Late heartbeats with an
  older stamp change nothing. If only older ones arrive for 1.5 s (clock set back
  without a new epoch), the 1 s starts again in the new time, so an open passes
  about 3 s after the change. Heartbeats and opens without a stamp do not count
  as new.

A continuity break aborts at once (4 samples, 30-40 ms) from Idle to Launch.

The first local safety cause is retained in `g_safety_first_abort`.
The telemetry thread submits that cause as the existing reliable ABORT data
type. Failed local submissions retry once per second; successful submissions
use SEDSNet's reliability handling. This is not proof of remote receipt during
a disconnected link. GroundStation's ABORT handler latches its abort indicator
and emits the reason as an error. Received aborts do not originate new broadcasts.

Run `./build.py test` for the production-function regression tests. They cover
newer heartbeat timestamps, the real timeout boundary, ten minutes of modeled
heartbeat checks, rejected notification submissions, retry tick wrap, and
suppression of duplicate/echo notifications. These are host tests, not a
hardware or full-network endurance qualification. A real abort stays latched;
restoring traffic does not automatically re-arm outputs.
