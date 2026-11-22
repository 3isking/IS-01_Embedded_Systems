# Brief: robot sometimes stops for good during a U-turn at a junction

## Symptom

Sometimes, while doing a U-turn (`ROUTE_AROUND`) at a cross junction, the robot
spins slowly on the spot for about 5 s, then stops and never moves again.

Evidence from one failing run (video plus dashboard):

- Events: `FOLLOWING` → `LINE WAIT` → `JUNCTION` (3:00:11) → `LINE WAIT` (3:00:18), then nothing.
- No `OBSTACLE HOLD` or `FAULT STOP` events: the obstacle interlock didn't stop it, and it wasn't a motor fault.
- `RESTART: automatic recovery ON…` at 3:00:08 is only the power-up message, not part of this stop.
- The serial log shows the ultrasonic error count climbing quickly, about 14 per 1.5 s
  (`ultrasonic: out of range (code=511 … err=31 → 87)`).

## Root mechanism (confirmed by reading the code)

Every U-turn failure ends in `junction_route_abort()` / `junction_route_interrupt()`,
which sets `route.status.stage = ROUTE_ABORTED`. While the stage is `ROUTE_ABORTED`,
`junction_route_step()` returns `ROBOT_LINE_WAIT` on every tick
(`app_program/subsystem2/junction_route.h`, the `if (r->status.stage == ROUTE_ABORTED)` block).
Nothing clears `ROUTE_ABORTED` except a reboot: the reset at
`new_junction && (stage == ROUTE_IDLE || stage == ROUTE_DONE)` doesn't cover it.
So any single failed check in the U-turn leaves the robot stuck for good.

## Which check gives up: candidates, most likely first

All of these are in `app_program/subsystem2/junction_route.h`, `junction_route_step()` and its helpers.

1. **The slow IR sweep reaches its limit without seeing the line.**
   The U-turn first pivots fast (`ROBOT_ROUTE_TURN_DUTY` 24 %) to `ROBOT_UTURN_ALIGN_START_MDEG`,
   then sweeps slowly (`ROBOT_UTURN_ALIGN_DUTY` 16 %) up to `ROBOT_UTURN_ALIGN_LIMIT_MDEG`
   (188° total from entry). It aborts if the limit is reached before `junction_return_line()` returns true.
   `junction_return_line()` only accepts a line seen *after* `r->align_start`. So if the fast
   pivot slides past the return line on the mat, the slow sweep never sees it.
   Log signature: last stage before `ABORTED` is `SCAN FOR EXIT TAPE`.
2. **Waiting after the turn for the ultrasonic to report CLEAR takes too long.**
   In `ROUTE_SETTLE_EXIT` with `ROUTE_AROUND`, the robot waits for a fresh `ROBOT_RANGE_CLEAR`
   that is newer than `still_since`. CLEAR needs `S5_CLEAR_COUNT` (3) consecutive pings above `S5_CLEAR_CM`
   (30 cm) at `S5_US_PERIOD_MS` (70 ms) each, and any bad ping resets the count
   (`app_program/subsystem5/task_ultrasonic.c`). If CLEAR hasn't arrived after `ROBOT_ROUTE_SETTLE_MAX_MS`
   (1000 ms), the turn aborts.
   Log signature: last stage before `ABORTED` is `SETTLE AFTER TURN`, and no `CLEAR` range change appears after the pivot.
3. **The line-finding wiggle fails.** `junction_wiggle_step()` aborts if `line->state != ROBOT_LINE_FOUND`
   (for example, both sensors black while sitting on the crossbar), if `ROBOT_UTURN_WIGGLE_MS`
   (1800 ms) runs out, or if both arcs finish without a live edge.
   Log signature: last stage before `ABORTED` is `FIND LINE: WIGGLE RIGHT/LEFT`.

## Current state of the working tree (uncommitted, not yet tested on hardware)

- **Stage logging now runs in every build.** `app_program/subsystem2/task_motor.c` emits `DIAG_JUNCTION_PHASE`
  on each stage change; previously only `APP_IR_JUNCTION` builds did. It prints as
  `JUNCTION: <stage> action=… mode=… duty=L/R enc=…`.
- **Mitigation for candidate 1:** `ROBOT_UTURN_ALIGN_START_MDEG` changed from 145000 to 120000 in
  `app_program/robot_config.h`, so the slow sweep starts well before the return line.
- The `ROBOT_RANGE_PIVOT` state, the `robot_uturn_pivot_*` flag and the settle-exit CLEAR wait
  (the code behind candidate 2) are also among the uncommitted changes. Run `git diff` to see them.

## Tasks

1. **Build and flash** the current tree. Run the existing host tests first, at least
   `testing/integration/test_junction_route.c` and `test_robot_control.c`, and fix any failures.
2. **Reproduce on the track:** run several U-turns at the cross junction. In the dashboard's serial
   log, filter on `JUNCTION` and note the last stage printed before `ABORTED` on each failure.
3. **Fix by candidate**, keeping changes minimal:
   - Candidate 1 (`SCAN FOR EXIT TAPE`): tune `ROBOT_UTURN_ALIGN_START_MDEG` lower, or reduce the fast-pivot
     duty or coast before the sweep. Keep the `_Static_assert` window rules in `junction_route.h` satisfied.
   - Candidate 2 (`SETTLE AFTER TURN`): give `ROUTE_AROUND` its own settle-exit deadline long enough for
     3 clean pings plus margin (for example ≥ `120 + 4 * 70` ms + jitter), or investigate why the ultrasonic
     produces bad pings. Do **not** weaken the rule that only fresh `CLEAR` permits forward motion.
   - Candidate 3 (`WIGGLE`): check that the robot isn't sitting on the crossbar when the wiggle starts,
     and review `ROBOT_UTURN_WIGGLE_MM` / `_MS`.
4. **Add a host test** in `testing/integration/test_junction_route.c` reproducing whichever abort was found,
   and showing the fix makes the U-turn complete.
5. **Optional, ask the user first:** should `ROUTE_ABORTED` stay latched until a reboot (safe, current behaviour)
   or allow a bounded retry or recovery? This is a design decision. Don't change it without approval.

## Constraints and gotchas

- **IR sensor sides:** GP26 is physically on the robot's **right** (`ROBOT_STEER_DIRECTION` = -1).
  Use `ROBOT_IR_LEFT_BIT` and the related macros; never hard-code GP26 as left.
- Safety interlocks (obstacle stop, fault latch, stale-sensor rules) must stay intact.
- In Bash, don't prefix commands with `cd <dir> &&`. Use relative paths from the repo root.
- Don't commit unless asked. The branch is `Final-Integration-Push`.

## Done when

- Repeated U-turns at the cross junction complete and line following resumes, with no stuck `LINE WAIT`.
- The `JUNCTION:` log shows the full sequence for a U-turn:
  `DETECTED: ENTER` → `SETTLE BEFORE TURN` → `TURNING` → `SCAN FOR EXIT TAPE` → `SETTLE AFTER TURN` → `FIND LINE: WIGGLE …` → `DONE`.
- Host tests pass, including the new one.
