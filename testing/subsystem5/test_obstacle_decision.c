/* Host tests for the FR9 obstacle side decision (pure policy, no kernel).
 * IDs S5-D01.. ; run with: bash tools/test_robot.sh
 */
#include <assert.h>
#include <stdio.h>
#include "../../app_program/subsystem5/obstacle_decision.h"

/* Car 15 cm + 5 cm each side -> a gap needs 25 cm; half car + clr = 13 cm */
static ObstacleInput box(int16_t lx, int16_t rx, uint16_t cl, uint16_t cr)
{
	ObstacleInput in = { OBS_SCAN_OK, lx, rx, cl, cr, 15, 5, 0, 0 };
	return in;
}

static void expect(const char *id, ObstacleInput in, uint8_t side, uint8_t why)
{
	ObstacleDecision d = obstacle_decide(&in);
	if (d.side != side || d.why != why) {
		printf("%s FAIL: side %u why %u (%s), expected side %u why %u\n",
		       id, d.side, d.why, obstacle_why_str(d.why), side, why);
		assert(0);
	}
	if (side == OBS_SIDE_NONE)
		assert(d.shift_cm == 0);
}

int main(void)
{
	ObstacleInput in;
	ObstacleDecision d;

	/* D01-D02: nothing to plan with -> stay stopped (FR12) */
	in = box(-5, 5, 100, 100);
	in.scan = OBS_SCAN_INVALID;
	expect("S5-D01", in, OBS_SIDE_NONE, OBS_WHY_INVALID);
	in.scan = OBS_SCAN_NO_OBJECT;
	expect("S5-D02", in, OBS_SIDE_NONE, OBS_WHY_NO_OBJECT);
	in.scan = 99;
	expect("S5-D03b", in, OBS_SIDE_NONE, OBS_WHY_INVALID);

	/* D03: object wider than the sweep -> guess the more open sweep end */
	in = box(-16, 16, 0, 0);
	in.scan = OBS_SCAN_CLIPPED;
	in.end_left_cm = 40; in.end_right_cm = 511;	/* nothing seen right */
	d = obstacle_decide(&in);
	assert(d.side == OBS_SIDE_RIGHT && d.why == OBS_WHY_GUESS);
	assert(d.shift_cm == 13 + 16);
	in.end_left_cm = 60; in.end_right_cm = 35;
	expect("S5-D03b", in, OBS_SIDE_LEFT, OBS_WHY_GUESS);
	in.end_left_cm = 0; in.end_right_cm = 30;	/* BAD end = least open */
	expect("S5-D03c", in, OBS_SIDE_RIGHT, OBS_WHY_GUESS);
	in.end_left_cm = in.end_right_cm = 511;
	expect("S5-D03d", in, OBS_DEFAULT_SIDE, OBS_WHY_GUESS);

	/* D04: no FR9 gap, but the bare car fits (17 cm): tight, centred */
	in = box(-5, 5, 24, 20);
	d = obstacle_decide(&in);
	assert(d.side == OBS_SIDE_LEFT && d.why == OBS_WHY_TIGHT);
	assert(d.shift_cm == 5 + 24 / 2);
	expect("S5-D04b", box(-5, 5, 10, 17), OBS_SIDE_RIGHT, OBS_WHY_TIGHT);
	/* narrower than the car with a wall seen: the only stay-put geometry */
	expect("S5-D04c", box(-5, 5, 16, 16), OBS_SIDE_NONE, OBS_WHY_NO_ROOM);

	/* D05: exactly the minimum gap is enough; only one side fits */
	expect("S5-D05", box(-5, 5, 25, 24), OBS_SIDE_LEFT, OBS_WHY_ONLY_SIDE);
	expect("S5-D06", box(-5, 5, 10, 40), OBS_SIDE_RIGHT, OBS_WHY_ONLY_SIDE);

	/* D07: only side wins even when it is the longer detour */
	expect("S5-D07", box(-20, 2, 10, 60), OBS_SIDE_RIGHT, OBS_WHY_ONLY_SIDE);

	/* D08: both fit; object sits right of centre -> left is shorter,
	   even though the right gap is wider */
	in = box(-2, 12, 40, 80);
	d = obstacle_decide(&in);
	assert(d.side == OBS_SIDE_LEFT && d.why == OBS_WHY_SHORTER);
	assert(d.shift_cm == 13 + 2);		/* half car + clr - obj_left_x */
	/* mirror image */
	in = box(-12, 2, 80, 40);
	d = obstacle_decide(&in);
	assert(d.side == OBS_SIDE_RIGHT && d.why == OBS_WHY_SHORTER);
	assert(d.shift_cm == 13 + 2);

	/* D09: shifts within OBS_TIE_CM -> the wider gap wins */
	expect("S5-D09", box(-6, 5, 30, 50), OBS_SIDE_RIGHT, OBS_WHY_MORE_ROOM);
	expect("S5-D09b", box(-5, 6, 50, 30), OBS_SIDE_LEFT, OBS_WHY_MORE_ROOM);

	/* D10: full tie -> configured default side */
	expect("S5-D10", box(-5, 5, 40, 40), OBS_DEFAULT_SIDE, OBS_WHY_DEFAULT);

	/* D11: shift is never negative (object entirely off to one side) */
	in = box(20, 30, 60, 60);
	d = obstacle_decide(&in);
	assert(d.side == OBS_SIDE_LEFT && d.shift_cm == 0);

	/* D12: NULL input is a safe NONE */
	d = obstacle_decide(0);
	assert(d.side == OBS_SIDE_NONE);

	/* every reason has a printable name */
	for (unsigned i = 0; i < OBS_WHY_COUNT; ++i)
		assert(obstacle_why_str((uint8_t)i)[0] != '?');
	assert(obstacle_why_str(OBS_WHY_COUNT)[0] == '?');

	puts("Obstacle decision tests passed.");
	return 0;
}
