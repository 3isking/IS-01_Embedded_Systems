# Subsystem 2 motor controls

All integration changes are inside this folder. The existing app_main.c already
calls subsystem2_init() and subsystem2_start(); do not add another main(). The
makefile automatically compiles the new .c files.

- drv_motor.c / drv_motor.h: your motor API, adapted to the repository BSP.
- motor_config.h: GP8/GP9 left, GP10/GP11 right, direction polarities,
  100 Hz PWM, duty limit, demo timing and ENABLE_DEMO.
- task_motor.c: the original main loop as a micro T-Kernel task. It calls
  motor_update() and yields with tk_dly_tsk(1).
- subsystem2.c: initializes the driver and starts the motor task on core 1
  (or the single available core when SMP=0).

The original sample producer, memory pool and semaphore remain because
Subsystems 3 and 4 still use them. Their samples are still synthetic values,
not motor feedback. Removing that example requires coordinated changes outside
Subsystem2. Shared app_main.c and TEAM.md descriptions remain unchanged.

## Using the controls

From another subsystem's task, include:

```c
#include "../subsystem2/subsystem2.h"

/* After the normal subsystem startup: forward at 40% for one second. */
if (!motor_straight_for(40.0f, 1000)) {
    /* Command rejected; inspect motor_get_status(). */
}
```

This returns immediately; the motor task services the deadline. Other commands:

```c
motor_forward(40.0f);                 /* continuous until replaced or stopped */
motor_stop();
/* Allow physical settling before reversing either wheel. */
tk_dly_tsk(2000);
motor_reverse(40.0f);
motor_stop();
tk_dly_tsk(2000);
motor_left_for(40.0f, 500);           /* timed pivot */
/* Alternatives: motor_right_for(40.0f, 500), motor_u_turn_for(40.0f, 1000). */
```

Check each command's boolean return in application code. An accepted command
is not necessarily completed. Use motor_get_status() or motor_get_feedback().
New commands replace the active command. Coordinate command ownership between
subsystems; mutex protection prevents races, but does not arbitrate intentions.
Calls are for task context only, never interrupt/cyclic-handler context.
Do not call motor_init() again: subsystem2_init() already calls it once.

Invalid duties, NaN/infinity and direct wheel reversals latch MOTOR_FAULT and
stop the outputs until restart, matching the supplied prototype. Stop and allow
physical settling before reversing. Both pins LOW is the stop command; the
motor driver determines the physical brake/coast behavior.

## Demo and build

ENABLE_DEMO defaults to 0, so boot leaves motors stopped. To run the supplied
sequence once after a five-second startup delay, set ENABLE_DEMO to 1 in
motor_config.h. Lift the wheels for direction checks. Use each polarity setting
to correct its wheel's forward direction. Turn durations need floor calibration;
there are no encoders or measured angles, speed or distance.

Build using the repository's configured WSL/toolchain environment:

```sh
cd build_make
make -j8
# Optional zero-output subsystem self-tests (demo suppressed):
make TEST=1 -j8
```

Use the existing firmware flashing procedure. No new Pico SDK dependencies or
shared makefile changes are required. The port uses the BSP's SYSCLK setting,
PWM slices 4 and 5, and kernel monotonic time (millisecond resolution). Keep
USE_PTMR=0: the optional physical timer facility shares the PWM peripheral.
Reserve GP8-GP11 and slices 4/5 with the team; do not use their other GPIO aliases
for PWM in another subsystem. TEAM.md was not edited to keep this change local.

Timed stopping depends on task scheduling: tk_dly_tsk(1) is a request, not a
hard one-millisecond guarantee. If the service task cannot run, PWM continues.
Feedback timestamp_us is expressed in microseconds but has kernel-time
resolution. The demo's waits also service motor_update().

## Validation

Host GCC syntax checks cover single/dual-core and normal/test configurations.
The added S2-M01 through S2-M03 on-target tests exercise stopped feedback and
zero-output command expiry without commanding movement. They still need running
on the board. Full ARM linking and physical PWM/direction/timing checks have not
been performed in this workspace environment.
