/*
 *	obstacle_decision.h
 *	Subsystem 5 -- which way around the obstacle (FR9 decision only).
 *
 *	Pure policy: no RTOS, no hardware, no shared state, so it is unit
 *	tested on the host (testing/subsystem5/test_obstacle_decision.c).
 *	It DECIDES only.  Nothing here moves the robot: the car stays in
 *	OBSTACLE_HOLD and the choice is published for logging/telemetry.
 *
 *	Inputs come from scan_analyse() (cm, x = sideways, left negative):
 *	  obj_left_x / obj_right_x  object edges incl. width margin
 *	  clear_left / clear_right  free space beside the object
 *
 *	Rules, in order.  Staying put is a last resort: every forward leg of
 *	the bypass is guarded by the forward ultrasonic.
 *	  1. invalid scan / no object in path -> NONE (nothing to plan with)
 *	     object wider than the sweep -> GUESS: the sweep end that reads
 *	     farther away
 *	  2. a side is usable if its gap fits the car plus FR9 clearance on
 *	     both sides; if neither does, a gap fitting the car plus
 *	     OBS_TIGHT_CLEAR_CM each side -> TIGHT (car centred in the gap);
 *	     narrower than that with a wall seen -> NONE
 *	  3. one side usable -> that side
 *	  4. both usable -> the side needing the SMALLER sideways shift
 *	     (shorter detour, easier to reacquire the line within 50 cm, FR10).
 *	     Shifts within OBS_TIE_CM of each other count as equal; then the
 *	     side with MORE room wins; a full tie goes to OBS_DEFAULT_SIDE.
 */

#ifndef OBSTACLE_DECISION_H
#define OBSTACLE_DECISION_H

#include <stdint.h>

/* Same values as S5_SIDE_xxx in scan.h */
enum { OBS_SIDE_NONE = 0, OBS_SIDE_LEFT = 1, OBS_SIDE_RIGHT = 2 };

/* Why that decision (published with it, so a NONE is explainable) */
enum {
	OBS_WHY_ONLY_SIDE = 0,	/* exactly one side has room             */
	OBS_WHY_SHORTER,	/* both fit; smaller sideways shift      */
	OBS_WHY_MORE_ROOM,	/* both fit, equal shift; wider gap      */
	OBS_WHY_DEFAULT,	/* both fit, full tie; default side      */
	OBS_WHY_INVALID,	/* too many bad readings (FR12)          */
	OBS_WHY_NO_OBJECT,	/* nothing close enough in the car's path */
	OBS_WHY_CLIPPED,	/* object runs past the sweep: edges unknown */
	OBS_WHY_NO_ROOM,	/* neither gap fits even the bare car    */
	OBS_WHY_TIGHT,		/* fits only with OBS_TIGHT_CLEAR_CM each side */
	OBS_WHY_GUESS,		/* object wider than sweep: more open end */
	OBS_WHY_COUNT
};

/* Result of scan_analyse(), mapped so this header needs no kernel types */
enum { OBS_SCAN_OK = 0, OBS_SCAN_INVALID, OBS_SCAN_NO_OBJECT, OBS_SCAN_CLIPPED };

#ifndef OBS_TIE_CM
#define OBS_TIE_CM		3	/* shifts this close count as equal */
#endif
#ifndef OBS_TIGHT_CLEAR_CM
#define OBS_TIGHT_CLEAR_CM	1	/* last-resort gap each side of the car */
#endif
#ifndef OBS_DEFAULT_SIDE
#define OBS_DEFAULT_SIDE	OBS_SIDE_RIGHT	/* matches the old tie-break */
#endif

typedef struct {
	uint8_t		scan;		/* OBS_SCAN_xxx */
	int16_t		obj_left_x;	/* cm, left negative */
	int16_t		obj_right_x;
	uint16_t	clear_left_cm;
	uint16_t	clear_right_cm;
	uint16_t	car_width_cm;
	uint16_t	clearance_cm;	/* FR9 gap on EACH side of the car */
	uint16_t	end_left_cm;	/* reading at each sweep end: 0 bad, 511 none */
	uint16_t	end_right_cm;
} ObstacleInput;

typedef struct {
	uint8_t		side;		/* OBS_SIDE_xxx */
	uint8_t		why;		/* OBS_WHY_xxx */
	uint16_t	shift_cm;	/* sideways move to pass (0 if NONE) */
} ObstacleDecision;

/* Sideways distance the car centre must move so its body passes the
   object edge with the clearance kept.  Never negative. */
static inline uint16_t obstacle_shift_cm(const ObstacleInput *in, uint8_t side)
{
	int32_t half = (in->car_width_cm + 1) / 2 + in->clearance_cm;
	int32_t s = (side == OBS_SIDE_LEFT) ? half - in->obj_left_x
					    : half + in->obj_right_x;
	return (uint16_t)(s < 0 ? 0 : s);
}

static inline ObstacleDecision obstacle_decide(const ObstacleInput *in)
{
	ObstacleDecision d = { OBS_SIDE_NONE, OBS_WHY_INVALID, 0 };
	uint32_t need;
	int l, r;
	uint16_t sl, sr;

	if (in == 0) {
		return d;
	}
	switch (in->scan) {
	case OBS_SCAN_OK:	 break;
	case OBS_SCAN_NO_OBJECT: d.why = OBS_WHY_NO_OBJECT; return d;
	case OBS_SCAN_CLIPPED: {
		/* Object wider than the sweep: no edge known.  Guess the end
		 * that reads farther away (511 = nothing = most open, 0 = bad
		 * = least).  Only guarded motion follows: every forward leg of
		 * the bypass stops on a BLOCKED forward reading. */
		uint16_t el = in->end_left_cm, er = in->end_right_cm;
		d.side = (el > er) ? OBS_SIDE_LEFT :
			 (er > el) ? OBS_SIDE_RIGHT : OBS_DEFAULT_SIDE;
		d.why = OBS_WHY_GUESS;
		d.shift_cm = obstacle_shift_cm(in, d.side);
		return d;
	}
	default:		 return d;		/* INVALID */
	}

	need = (uint32_t)in->car_width_cm + 2u * in->clearance_cm;
	l = in->clear_left_cm  >= need;
	r = in->clear_right_cm >= need;
	if (!l && !r) {
		/* Last resort before staying put: a gap the bare car fits with
		 * OBS_TIGHT_CLEAR_CM each side.  A gap narrower than that, with a
		 * wall actually seen, is never attempted. */
		uint32_t tight = (uint32_t)in->car_width_cm + 2u * OBS_TIGHT_CLEAR_CM;
		l = in->clear_left_cm  >= tight;
		r = in->clear_right_cm >= tight;
		if (!l && !r) {
			d.why = OBS_WHY_NO_ROOM;
			return d;
		}
		d.side = (l && r) ? ((in->clear_left_cm > in->clear_right_cm) ? OBS_SIDE_LEFT
									      : OBS_SIDE_RIGHT)
				  : (l ? OBS_SIDE_LEFT : OBS_SIDE_RIGHT);
		d.why = OBS_WHY_TIGHT;
		{	/* centre the car in the gap, not FR9-offset into the wall */
			int32_t s = (d.side == OBS_SIDE_LEFT)
				? -in->obj_left_x + in->clear_left_cm / 2
				:  in->obj_right_x + in->clear_right_cm / 2;
			d.shift_cm = (uint16_t)(s < 0 ? 0 : s);
		}
		return d;
	}
	sl = obstacle_shift_cm(in, OBS_SIDE_LEFT);
	sr = obstacle_shift_cm(in, OBS_SIDE_RIGHT);
	if (l != r) {
		d.side = l ? OBS_SIDE_LEFT : OBS_SIDE_RIGHT;
		d.why  = OBS_WHY_ONLY_SIDE;
	} else if (sl + OBS_TIE_CM < sr) {
		d.side = OBS_SIDE_LEFT;
		d.why  = OBS_WHY_SHORTER;
	} else if (sr + OBS_TIE_CM < sl) {
		d.side = OBS_SIDE_RIGHT;
		d.why  = OBS_WHY_SHORTER;
	} else if (in->clear_left_cm != in->clear_right_cm) {
		d.side = (in->clear_left_cm > in->clear_right_cm) ? OBS_SIDE_LEFT
								  : OBS_SIDE_RIGHT;
		d.why  = OBS_WHY_MORE_ROOM;
	} else {
		d.side = OBS_DEFAULT_SIDE;
		d.why  = OBS_WHY_DEFAULT;
	}
	d.shift_cm = (d.side == OBS_SIDE_LEFT) ? sl : sr;
	return d;
}

static inline const char *obstacle_why_str(uint8_t why)
{
	static const char *const s[OBS_WHY_COUNT] = {
		"only side with room", "shorter detour", "more room",
		"tie, default side", "invalid scan", "no object in path",
		"object wider than sweep", "no gap fits the car",
		"tight gap, last resort", "wide object, best guess"
	};
	return (why < OBS_WHY_COUNT) ? s[why] : "?";
}

#endif /* OBSTACLE_DECISION_H */
