#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H
#include "app.h"
#include "robot_model.h"

ER robot_state_init(void);
ER robot_snapshot(RobotSnapshot *out); /* bounded 1-tick lock; check return */
UB robot_stop_latched(void);          /* hard latches + current sensor stop requests */
BOOL robot_scan_active(void);        /* motor inhibit while sensor faces sideways */
void robot_scan_begin(void);         /* ultrasonic owner only */
void robot_scan_end(void);           /* only after sensor is centred */
BOOL robot_uturn_pivot_active(void); /* only the powered in-place junction U-turn phases */
void robot_uturn_pivot_set(BOOL active); /* motor task owns this flag */
BOOL robot_bypass_active(void);      /* motor task is driving around an obstacle */
void robot_bypass_set(BOOL active);  /* motor task only; ultrasonic defers scans */
BOOL robot_range_blocked(void);       /* lock-free read of current obstacle hold */
UW robot_now_ms(void);                /* common monotonic 32-bit clock */
void robot_wait_period(UW start_ms, UW period_ms, BOOL interruptible);
void robot_set_motor_task(ID tid);
void robot_set_armed(void);           /* motor task, once launch conditions pass */
void robot_request_stop(UB cause);    /* immediate request independent of snapshot mutex */
ER robot_publish_line(const RobotLine *line);
ER robot_publish_range(const RobotRange *range);
ER robot_publish_terrain(const TerrainTelemetry *terrain);
ER robot_publish_obstacle(const RobotObstacle *obstacle); /* info only, no stop/fault effect */
ER robot_publish_motor(const RobotMotor *motor, UB mode, UW max_gap, UW misses);
ER robot_network_status(BOOL connected); /* telemetry owns ONLY network fault bit */
#endif
