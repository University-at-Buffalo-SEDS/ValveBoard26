# Safety-abort diagnostics

These diagnostics do not alter fail-safe behavior. Inspect the ELF symbols with
ST-Link/GDB after reproducing the problem.

- `g_safety_first_abort`: first local safety trigger per boot. Reason 0 means
  none recorded; 1 established-heartbeat timeout; 2 initial-heartbeat timeout
  (Actuator); 3 continuity loss (Valve); 4 launch continuity timeout (unused: after
  Launch a continuity break feeds the auto-vent countdown below);
  5 ADC startup failure (Actuator).
- `at_ms` and `last_heartbeat_ms` are local monotonic milliseconds, not network
  timestamps. `flight_state` captures the phase at the trigger.
- `detail` contains the continuity GPIO level on Valve or ADC startup step on
  Actuator. Later checks cannot replace the first snapshot.
- `g_sim_last_valve_command` and `g_sim_last_valve_command_ms` identify the last
  command dispatched after the abort guard; they do not prove physical movement.

An externally latched abort is not recorded as a local safety trigger. Reason 0
does not rule out an external abort. These diagnostics reset at reboot.

Valve fail-safe opens Dump and the normally-open valve and closes Pilot.
Actuator fail-safe turns outputs off. Therefore a command can execute correctly
and then be superseded by fail-safe action. Compare the command timestamp, first
abort timestamp, and reported output state before diagnosing an ACK mapping bug.

Both boards supervise loss of an established GroundStation link before Launch.
Actuator turns its igniter, nitrogen and nitrous drives off after 1.5 s without
an Abort and latches its Abort at 10 s; Valve aborts at 10 s. At Startup and Idle a board that has nothing to close does not
latch. The rules are in `safety-abort-reporting.md` of each board. Before a
planned outage the station asks every board to confirm it is at rest, where the
link-loss abort does not trip anyway (`link-outage-hold.md`); no rule changes. Actuator keeps
its 5 s initial-heartbeat timeout above Idle. Valve sends a reason-specific abort
message on its existing transport;
the RAM snapshot remains available if that message cannot reach GroundStation.

## Post-Launch auto-vent (Valve)

After an accepted, unaborted Launch the Valve Board no longer aborts on link
or continuity loss and holds Dump and Vent closed, also across a reset. So
that nobody approaches a pressurized tank with nobody in control, it counts
down while the GroundStation link is lost (no GS heartbeat for 5 s) OR the
launch continuity wire is broken (`Core/Inc/vent_countdown.h`):

- Link loss is measured from the last GS heartbeat, continuity from the first
  sample of the break. A break counts only once 4 consecutive 10 ms samples
  agree (PB15 has a pull-down, so an open wire reads broken); the same
  debounce gates the pre-Launch continuity abort. In flight the umbilical
  continuity breaks at liftoff, so the countdown runs from then.
- When it fires is a small portable module with plain inputs
  (`Core/Inc/post_launch_vent_rule.h`, no HAL or RTOS, ready for the planned
  CAN valve board): 4 minutes after Launch, or 5 s after the board is told the
  vehicle has Landed, whichever comes first. Landed is the station's
  `FLIGHT_STATE` Landed as this board applied it; a Landed told before Launch,
  or before the last operator valve command, is ignored, and a Landed that is
  withdrawn before the 5 s are up cancels its early vent. Never within 60 s of
  Launch (a wrong Landed cannot vent during the burn), and never sooner than
  150 s after the countdown started (its trigger or the last operator command),
  except by Landed. A Landed seen at t < 55 s after Launch is therefore delayed
  by 55 − t s beyond its 5 s (the vent waits for Launch + 60 s); from t = 55 s
  on it vents 5 s after Landed.
- Both times run only inside the countdown: it still needs the link lost or
  the continuity wire broken. With the link up and continuity intact (the
  vehicle on the stand) neither the 4-minute nor the Landed vent fires, and
  nothing vents until a trigger appears (then the times above apply, with the
  150 s from that trigger; a Landed told before the trigger is ignored). That is the existing design, kept on purpose: an
  operator in control decides; in flight continuity breaks at liftoff, so the
  countdown always runs.
- It is cancelled only when the heartbeat is present AND continuity is intact,
  or by an applied operator valve command (which also restarts a full countdown
  if a trigger persists). A trigger clearing while the other persists keeps
  the original deadline.
- On expiry it drives the Abort safe state (Vent open, Dump open, Pilot off,
  same order and functions), under the shared state owner, without an Abort
  latch, and latches "vented".
- TAMP backup registers 26/27 keep the Launch elapsed time (saturating at 4
  minutes) and the vented latch. A reset after the vent stays vented; a reset
  before it holds closed and, with no heartbeat, vents at the later of 150 s
  after boot and 4 minutes after Launch, or 5 s after a Landed told after the
  reset.
- It reports as a `WARNING`: `Valve Board auto-vent in N s: link lost [LN]`
  (K continuity broken, B both), `Valve Board auto-vented: ... [Vm]` and
  `Valve Board auto-vent cancelled [X0]`, on change and every 5 s while
  counting or vented. `g_sim_vent_state` holds state | triggers << 2 |
  remaining seconds << 8.

Run `./build.py test` for compiled, mocked production safety-check regressions.
Hardware reproduction is still needed to establish the Actuator actual cause.

