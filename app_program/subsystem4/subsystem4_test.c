/*
 *	subsystem4_test.c
 *	On-target tests for subsystem 4.  Built only with: make TEST=1
 *	Record results in testing/subsystem4/TEST_LOG.md.
 */

#include "../app.h"
#include "terrain.h"
#include "terrain_config.h"
#include "../test_report.h"

#if APP_TEST

EXPORT void subsystem4_test(void)
{
	TEST_INIT();

	/* Pure algorithm checks use their own state: no sensor access and no
	   modification of the running terrain task's state. */
	Terrain terrain;
	terrain_init(&terrain);
	TerrainAccel accel = {0, 0, 1, 0, true};
#if TERRAIN_USE_PRESET_BASELINE
	/* Representative supplied rest sample (~1.91 degrees). */
	accel.x_g = 0.034f; accel.y_g = -0.036f; accel.z_g = 1.020f;
#endif
	for (UW i = 1; i <= 25; ++i) {
		accel.timestamp_ms = i * 20;
		terrain_update(&terrain, &accel, i * 20);
	}
	TEST_CHECK("S4-U03", terrain.calibrated &&
		   terrain.output.state == TERRAIN_LEVEL &&
		   (terrain.output.flags & TERRAIN_TILT_VALID) &&
		   !!(terrain.output.flags & TERRAIN_VALID) == (TERRAIN_CALIBRATION_TILT_CDEG > 0),
		   "terrain accepts level samples with configured baseline/height calibration");
	accel.valid = false;
	terrain_update(&terrain, &accel, 520);
	TEST_CHECK("S4-U04", terrain.output.state == TERRAIN_INVALID &&
		   (terrain.output.faults & TERRAIN_SENSOR_FAULT) &&
		   !(terrain.output.flags & TERRAIN_VALID),
		   "missing sensor invalidates terrain output");

	TEST_SUMMARY("subsystem4");
}

#endif /* APP_TEST */
