#ifndef TERRAIN_CONFIG_H
#define TERRAIN_CONFIG_H

/* Calibration from supplied LSM303D serial readings (sensor at 0x1d).
 * Use settled groups, not the -398/1137 cdeg handling/acceleration spikes:
 * rest ~1.90 deg; 10 mm ramp ~9.60 deg; 23 mm ramp mean 16.34 deg
 * (1635, 1657, 1619, 1624, 1635 cdeg). References are RELATIVE to rest. */
#define TERRAIN_REST_PITCH_CDEG 190
#define TERRAIN_1CM_PITCH_CDEG 960
#define TERRAIN_23MM_PITCH_CDEG 1634
#define TERRAIN_SECOND_HEIGHT_MM 23
#ifndef TERRAIN_CALIBRATION_TILT_CDEG
#define TERRAIN_CALIBRATION_TILT_CDEG (TERRAIN_1CM_PITCH_CDEG - TERRAIN_REST_PITCH_CDEG)
#endif
#if TERRAIN_CALIBRATION_TILT_CDEG < 0 || TERRAIN_CALIBRATION_TILT_CDEG >= 9000
#error "Reference tilt must be 0 (unset) or between 1 and 8999 centidegrees"
#endif

/* Continuous piecewise-linear interpolation in sin(relative tilt):
 * (0, 0 mm), (7.70 deg, 10 mm), (14.44 deg, 23 mm).
 * Set the second reference to 0 to use the original one-point sine model.
 * Beyond 23 mm, continue the last segment (extrapolation, not validated). */
#ifndef TERRAIN_SECOND_CALIBRATION_TILT_CDEG
#define TERRAIN_SECOND_CALIBRATION_TILT_CDEG (TERRAIN_23MM_PITCH_CDEG - TERRAIN_REST_PITCH_CDEG)
#endif
#if TERRAIN_SECOND_CALIBRATION_TILT_CDEG != 0 && \
    (TERRAIN_CALIBRATION_TILT_CDEG <= 0 || \
     TERRAIN_SECOND_CALIBRATION_TILT_CDEG <= TERRAIN_CALIBRATION_TILT_CDEG || \
     TERRAIN_SECOND_CALIBRATION_TILT_CDEG >= 9000)
#error "Second reference must be 0 (disabled) or above the first reference and below 90 degrees"
#endif

/* Reuse the measured rest offset, even if powered on while tilted or moving.
 * 0 opts into zeroing from 25 stable IMU samples: physically hold level/still.
 * No mode consults motor status, speed, distance or encoders. Healthy IMU data
 * is always required before publishing valid height. */
#ifndef TERRAIN_USE_PRESET_BASELINE
#define TERRAIN_USE_PRESET_BASELINE 1
#endif

/* Normal height estimation, with verbose IMU serial diagnostics disabled.
 * One concise maximum-height result still prints per completed valid ramp.
 * For future capture, enable BOTH switches to print absolute raw sensor values.
 * These switches do not change other subsystems' logging or motor settings. */
#ifndef TERRAIN_RAW_DEBUG
#define TERRAIN_RAW_DEBUG 0
#endif
#ifndef TERRAIN_SERIAL_DEBUG
#define TERRAIN_SERIAL_DEBUG 0
#endif

/* Low-rate diagnostics ONLY while CALIBRATING/INVALID. This allows a Serial
 * connection opened after the original fault to see why detection is blocked.
 * Set 0 to silence these reminders after diagnosis; normal operation is quiet. */
#define TERRAIN_UNAVAILABLE_REPORT_MS 2000u

/* Brief ramp-entry/exit bumps: reject dynamic samples without using them as
 * tilt or peak. Keep the partial ramp for at most this gap in reliable data;
 * longer disturbances invalidate it. Affected results are labelled estimates. */
#define TERRAIN_MOTION_GRACE_MS 150u

/* Relative to the rest baseline. Above observed settled noise, below 1 cm tilt. */
#define TERRAIN_ENTER_DEG 1.0f
#define TERRAIN_EXIT_DEG 0.6f
#define TERRAIN_FALL_DEG 0.4f

#endif
