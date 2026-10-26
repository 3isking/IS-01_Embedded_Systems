/*
 *	subsystem4_test.c
 *	On-target tests for subsystem 4.  Built only with: make TEST=1
 *	Record results in testing/subsystem4/TEST_LOG.md.
 */

#include "../app.h"
#include "terrain.h"
#include "../test_report.h"

#if APP_TEST

EXPORT void subsystem4_test(void)
{
	TEST_INIT();

	/* Pure algorithm checks use their own state: no sensor access and no
	   modification of the running terrain task's simulated odometry. */
	Terrain terrain;
	terrain_init(&terrain);
	TerrainAccel accel = {0, 0, 1, 0, true};
	MotorTelemetry motor = {0, 0, 0, false, true, true};
	for (UW i = 1; i <= 25; ++i) {
		accel.timestamp_ms = motor.timestamp_ms = i * 20;
		terrain_update(&terrain, &accel, &motor, i * 20);
	}
	TEST_CHECK("S4-U03", terrain.calibrated &&
		   terrain.output.state == TERRAIN_LEVEL &&
		   (terrain.output.flags & TERRAIN_VALID),
		   "terrain calibrates from 25 stationary level samples");
	accel.valid = false;
	terrain_update(&terrain, &accel, &motor, 520);
	TEST_CHECK("S4-U04", terrain.output.state == TERRAIN_INVALID &&
		   (terrain.output.faults & TERRAIN_SENSOR_FAULT) &&
		   !(terrain.output.flags & TERRAIN_VALID),
		   "missing sensor invalidates terrain output");

	TEST_SUMMARY("subsystem4");
}

#endif /* APP_TEST */
