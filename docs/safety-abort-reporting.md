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
- Never once the Actuator Board has confirmed a Launch (below), also when the 10 s
  were already running; the post-Launch auto-vent has its own rule. The flight state
  Launch alone switches no automatic Abort off.
- A planned outage hold (`link-outage-hold.md`) is accepted only at rest,
  where this rule does not apply anyway: it is the board's at-rest confirmation
  before the station restarts the link, and changes none of the rules above.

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

A Launch is admitted up to 5 s after its stamp. The board judges that with its
own network time, so it admits none while it has no such time: after its start,
while it follows no time source, and after a step of the station's time until it
has taken over the new time. It then does not acknowledge the Launch, as the
Actuator Board does, and the station sends it again for up to 4.8 s. Admitted by
one of these copies, Pilot still opens 10 s after the stamp and the igniter comes on
5 s after it.

- If no copy is admitted within 5 s of the first, the Launch is refused for good.
  No sequence starts and nothing goes to the Actuator Board. Once per
  press the board sends the `WARNING` `Valve Board refused Launch: pressed before
  the connection came back. Treat the motor as live. Press ABORT, then Reset all
  boards.`
- The station does not undo its countdown for a refused Launch. A second press
  of Launch is not sent.
- Not covered: a Launch up to 5 s old still passes after a short loss.

## Launch confirmation between the two boards

The Valve Board and the Actuator Board agree on a Launch before anything fires
(`LAUNCH_EXCHANGE`, 24 bytes, `launch_exchange.h`; the same file on both boards).
Messages repeat every 100 ms with fresh times.
Messages from any sender other than the Actuator Board are dropped. The sender is matched by
station identity (`seds_router_sender_matches_station`): the name "AB", or on a compact
(CAN) link its wire identity "@addr:<n>" ("@addr:483403151" for "AB"). A learned
address decides alone; an identity another known name also has matches nothing, so the
exchange stops and the Launch is denied (`tests/test_launch_sender_identity.py`).

| Message | From | Content |
|---|---|---|
| COMMAND | Valve Board | this Launch, igniter in x ms |
| ACCEPTED | Actuator Board | accepted and igniter in y ms, or refused with a reason |
| CONFIRM | Valve Board | repeated until Pilot is due |
| CONFIRMED | Actuator Board | its state: armed, or why not |
| CONFIRMED with FIRED | Actuator Board | its sequence switched the igniter on for this Launch; sent at once with how late the igniter came, again only after SEDSnet gave up delivering it, until Pilot's latest time |
| REPORT with FIRED_SEEN | Valve Board | it has "fired"; also in every later CONFIRM. The Actuator Board stops telling |
| CANCEL, CANCELLED | either | repeated until the other board answers |

- Pilot opens only after the Actuator Board said "armed" and then "fired" for this
  Launch (its own sequence switched the igniter on, never by hand; same boot). "Fired"
  that arrives by Pilot's time opens Pilot at its time; one that arrives later opens
  Pilot on its arrival, up to 500 ms after Pilot's time (10.5 s after the press).
  Without it by then Pilot stays closed, the Launch ends with reason `IGNITER_OFF`
  from this board (0x1f) and a CANCEL switches the igniter off (approved by Rylan
  2026-12-12: never one without the other). A stop or a restart the Actuator Board
  reports keeps Pilot closed.
- CANCEL and CANCELLED from this board say whether Pilot opened. The Actuator Board
  keeps its latch after Pilot opened and removes it when Pilot stayed closed.
- If the Valve Board loses its link, the Actuator Board can receive the operator's
  ABORT while the Valve Board receives neither the ABORT nor any report. Pilot stays
  closed because "fired" never came (the Pair5 cases `abortcut 31` and `mix 1355`
  opened Pilot before this rule). The other way round, a lost "fired" leaves the
  igniter alone: over the radio and bus alone a last message can always be lost; only a
  hardware signal from the igniter output to the Valve Board would remove that.
- "Armed" sets the launch latch, which switches the automatic Aborts and the
  overpressure relief off until a reset. Without it both stay on, also while the
  station is in flight state Launch.
- The igniter time at the Actuator Board is late by the delay of the message. Every
  answer before the igniter gives the latest time the igniter can come on; Pilot waits
  until 5 s after the earliest such bound (answers in the last second before the
  igniter preferred, they carry the least oscillator error). Above 250 ms for the way
  there and back this board asks again. The Actuator Board's "fired" says how late its
  igniter really came on (up to 250 ms if its control task was held up) and Pilot waits
  that much longer too. So on this board's clock the igniter leads Pilot by 5 s, never
  less, and at most 250 ms more; the boards' HSI oscillators
  (about 1 % each) add up to about 0.15 s either way in real time. A link that never
  answers within 250 ms denies the Launch with reason `CLOCK`.
- Pilot open by hand is refused from the accepted Launch until Pilot has opened in the
  sequence or the Launch has ended (denied, cancelled, too late, Abort); the state report
  then shows Pilot closed. Closes by hand always pass, and after the sequence an open by
  hand works as before.
- A late Pilot stays closed: more than 500 ms after this board's Pilot time (10.5 s
  after the press) the Launch ends with reason `TOO_LATE` and a CANCEL switches the
  igniter off. The Actuator Board likewise keeps a late igniter off (more than 250 ms
  after its time) and ends the Launch.
- The Actuator Board's igniter time stays the one its sequence got: later copies of
  COMMAND no longer move it.
- No "accepted" before the igniter is due, no "armed" or "fired" by Pilot's limit (10.5 s), or only
  answers above 250 ms: the Launch ends, Pilot stays closed, and a CANCEL goes to the
  Actuator Board until it answers. The `WARNING` is `Valve Board stopped Launch: not
  confirmed by the Actuator Board, Pilot stays closed. Treat the motor as live. ...`
- The overpressure relief ends a Launch that is not confirmed yet, so the igniter and
  Pilot do not follow with Vent and Dump open.
- Not covered: the Actuator Board can be armed and cut off at the same time. Its
  igniter then comes on although this board stopped the Launch.

A continuity break aborts at once (4 samples, 30-40 ms) above Startup until a Launch
is confirmed.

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
