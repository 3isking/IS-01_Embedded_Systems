#ifndef ROBOT_MODEL_H
#define ROBOT_MODEL_H

#include <stdbool.h>
#include <stdint.h>
#include "subsystem4/terrain.h"

/* One bit per owner. A network/terrain measurement fault alone is noncritical.
 * Sensor stops recover only through the controller's healthy-data dwell;
 * motor/system/terrain stop latches still require reset. */
enum {
    ROBOT_FAULT_NETWORK = 1u << 0,
    ROBOT_FAULT_MOTOR   = 1u << 1,
    ROBOT_FAULT_LINE    = 1u << 2,
    ROBOT_FAULT_TERRAIN = 1u << 3,
    ROBOT_FAULT_RANGE   = 1u << 4,
    ROBOT_FAULT_SYSTEM  = 1u << 5,
    ROBOT_SENSOR_FAULTS = ROBOT_FAULT_LINE | ROBOT_FAULT_RANGE
};
enum {
    ROBOT_INITIALISING, ROBOT_DISARMED, ROBOT_FOLLOWING,
    ROBOT_LINE_WAIT, ROBOT_OBSTACLE_HOLD, ROBOT_FAULT_STOP,
    ROBOT_BYPASSING, /* driving around an obstacle (subsystem2/obstacle_bypass.h) */
    ROBOT_JUNCTION, ROBOT_JUNCTION_DONE /* one-shot IR test, remains stopped */
};
enum { ROBOT_LINE_INIT, ROBOT_LINE_FOUND, ROBOT_LINE_LOST,
       ROBOT_LINE_AMBIGUOUS, ROBOT_LINE_FAULT };
enum { ROBOT_RANGE_INIT, ROBOT_RANGE_CLEAR, ROBOT_RANGE_BLOCKED, ROBOT_RANGE_FAULT,
       ROBOT_RANGE_PIVOT }; /* healthy echo, not a forward clearance measurement */

typedef struct {
    uint32_t timestamp_ms;
    uint16_t raw[3]; /* GP26 steering-left / GP27 steering-right / GP28 barcode */
    int16_t error;   /* -1000 left .. +1000 right, not a motor command */
    uint8_t state;
    uint8_t black_mask; /* instantaneous calibrated GP26/GP27 black bits */
    uint8_t edge_mask;  /* last unambiguous tape edge sampled by the IR task */
    uint32_t edge_ms;
    uint8_t barcode_char; /* latest complete single-character frame, or 0 */
    bool junction_recent; /* fast IR task confirmed consecutive simultaneous both-black samples */
    uint32_t barcode_seq; /* increments once per scan, including repeated characters */
} RobotLine;

typedef struct {
    uint32_t timestamp_ms;
    uint16_t distance_cm; /* 0 invalid; 511 echo beyond max range (Tribunal CR1) */
    uint8_t state, error;
} RobotRange;

/* Wire values for the dashboard's route status. */
enum { ROUTE_NONE, ROUTE_LEFT, ROUTE_RIGHT, ROUTE_AROUND, ROUTE_FORWARD };
enum { ROUTE_IDLE, ROUTE_WAIT, ROUTE_ENTER, ROUTE_SETTLE_TURN, ROUTE_TURN,
       ROUTE_SETTLE_EXIT, ROUTE_DONE, ROUTE_ABORTED, ROUTE_ALIGN_UTURN,
       ROUTE_WIGGLE_RIGHT, ROUTE_WIGGLE_LEFT, ROUTE_OVERSHOOT_UTURN };
typedef struct { uint8_t character, action, stage; } RobotRouteStatus;

typedef struct {
    uint32_t timestamp_ms;
    int32_t distance_mm; /* only meaningful when measured_valid */
    int16_t speed_mm_s;
    int8_t left_duty, right_duty;
    int32_t left_count, right_count; /* x4, positive vehicle-forward */
    int32_t heading_mdeg; /* encoder yaw estimate; positive counterclockwise */
    uint32_t left_encoder_invalid, right_encoder_invalid;
    bool measured_valid; /* both encoders initialised, no lost/ambiguous edges */
    RobotRouteStatus route;
} RobotMotor;

/* Last obstacle-scan decision (subsystem 5). Information only: it never
 * authorizes motion; the car stays in OBSTACLE_HOLD. timestamp 0 = none yet. */
typedef struct {
    uint32_t timestamp_ms;
    uint16_t count;          /* scans since boot */
    uint8_t side;            /* OBS_SIDE_xxx: 0 none/stay, 1 left, 2 right */
    uint8_t why;             /* OBS_WHY_xxx (subsystem5/obstacle_decision.h) */
    uint16_t closest_cm, width_cm, clear_left_cm, clear_right_cm, shift_cm;
    uint16_t measured_width_cm; /* beam-corrected estimate without the bypass margin */
    bool width_clipped;         /* one edge outside sweep: only a lower bound */
    int8_t closest_deg;      /* servo angle, left negative */
} RobotObstacle;

typedef struct {
    RobotLine line;
    RobotRange range;
    RobotMotor motor;
    TerrainTelemetry terrain;
    uint32_t motor_gap_max_ms, motor_missed_deadlines;
    uint8_t mode, faults, stop_latched;
    RobotObstacle obstacle;
} RobotSnapshot;

typedef struct { int32_t left, right; bool valid; } RobotWheels;

typedef struct {
    RobotRouteStatus status;
    uint32_t seen_seq, since, still_since;
    int32_t origin[2], target[2];
    uint32_t align_start;
    bool resync;
} RobotRoute;

typedef struct {
    uint32_t ready_since, lost_since, crossing_since, junction_probe_since;
    bool junction_hold; /* first junction claimed: measured entry, then hold until reset */
    bool crossing_pending; /* one crossing until steering sensors centre again */
    bool junction_probe; /* already observing this one-sided edge */
    bool probe_saw_black; /* grant the threshold-crossing grace only once per approach */
    uint32_t recovery_since, recovery_checked, recovery_range_timestamp;
    uint8_t recovery_samples;
    bool recovery_pending;
    int16_t last_error;
    uint8_t turn_ticks;
    bool ready_pending, lost_pending, started, obstacle;
    bool hump_high; /* entry height reached on the current climb */
    bool hump_descended; /* no reboost on the same hump after a confirmed drop */
    uint8_t latched;
    RobotRoute route;
} RobotControl;

typedef struct {
    int8_t left_duty, right_duty;
    uint8_t mode, stop_causes;
} RobotDecision;

/* Pure policy; no RTOS, hardware, network or shared state. */
RobotDecision robot_control_step(RobotControl *control, const RobotSnapshot *input,
                                uint32_t now_ms, bool drive_enabled);
RobotDecision robot_control_with_wheels(RobotControl *control, const RobotSnapshot *input,
                                       uint32_t now_ms, bool drive_enabled, const RobotWheels *wheels);
uint8_t robot_line_classify(const uint16_t raw[3], const uint16_t white[3],
                            const uint16_t black[3], int16_t *error);
/* Bit 0 is GP26, bit 1 is GP27, each at the junction black threshold. */
uint8_t robot_line_classify_mask(const uint16_t raw[3], const uint16_t white[3],
                                 const uint16_t black[3], int16_t *error, uint8_t *black_mask);
#endif
