/*
 *	telemetry.c
 *	Telemetry (Buddy 1) -- event queue, status snapshot and JSON formatting.
 *
 *	Teammates' tasks call telem_log() / telem_set_*()      (their task context)
 *	mqtt_utk.c calls telem_net_*_json() every 200 ms        (WiFi task context)
 */

#include "telemetry.h"
#include "telemetry_net.h"

#define TELEM_EVT_SLOTS		32u	/* events the queue can hold */
#define TELEM_JSON_MIN		128	/* smallest buffer mqtt_utk.c may pass */

typedef struct {
	UW	time_ms;	/* ms since boot */
	UB	src;		/* TELEM_SRC_* */
	UB	evt;		/* TELEM_EVT_* */
	H	value;		/* distance mm, PWM %, barcode char ... */
} T_TELEM_EVT;			/* 8 bytes */

typedef struct {
	UB	state;
	H	spd_l, spd_r;
	W	enc_l, enc_r;
	H	obs_mm;
} T_TELEM_STATUS;

LOCAL ID		mbf_telem;	/* event queue */
LOCAL ID		mtx_status;	/* protects g_status */
LOCAL T_TELEM_STATUS	g_status;
LOCAL volatile UW	dropped;	/* events lost because the queue was full */
LOCAL volatile BOOL	ready = FALSE;

LOCAL const char *const src_name[] = { "?", "motor", "ultra", "line", "barcode", "imu", "nav" };
LOCAL const char *const evt_name[] = { "?", "obstacle", "clear", "stall", "barcode", "state", "hump" };
#define NAME(tbl, i)	(((UINT)(i) < (sizeof(tbl) / sizeof((tbl)[0]))) ? (tbl)[(i)] : "?")

EXPORT ER telemetry_init(void)
{
	T_CMBF	cmbf = {0};
	T_CMTX	cmtx = {0};

	cmbf.mbfatr = TA_TFIFO;
	cmbf.bufsz  = TELEM_EVT_SLOTS * (sizeof(T_TELEM_EVT) + 4u);	/* +4: kernel's per-message header */
	cmbf.maxmsz = sizeof(T_TELEM_EVT);
	mbf_telem = tk_cre_mbf(&cmbf);
	if (mbf_telem < E_OK) {
		return mbf_telem;
	}

	cmtx.mtxatr = TA_INHERIT;					/* priority inheritance */
	mtx_status = tk_cre_mtx(&cmtx);
	if (mtx_status < E_OK) {
		return mtx_status;
	}

	ready = TRUE;
	return E_OK;
}

/* ---------- called by teammates' tasks ---------- */

EXPORT void telem_log(UB src, UB evt, H value)
{
	T_TELEM_EVT	e;
	SYSTIM		now;

	if (!ready) {
		return;
	}
	tk_get_tim(&now);
	e.time_ms = now.lo;
	e.src     = src;
	e.evt     = evt;
	e.value   = value;
	if (tk_snd_mbf(mbf_telem, &e, sizeof(e), TMO_POL) != E_OK) {
		dropped++;		/* queue full: drop it, never stall the caller */
	}
}

EXPORT void telem_set_motor(H spd_l, H spd_r, W enc_l, W enc_r)
{
	if (!ready) {
		return;
	}
	tk_loc_mtx(mtx_status, TMO_FEVR);
	g_status.spd_l = spd_l;
	g_status.spd_r = spd_r;
	g_status.enc_l = enc_l;
	g_status.enc_r = enc_r;
	tk_unl_mtx(mtx_status);
}

EXPORT void telem_set_obstacle(H obs_mm)
{
	if (!ready) {
		return;
	}
	tk_loc_mtx(mtx_status, TMO_FEVR);
	g_status.obs_mm = obs_mm;
	tk_unl_mtx(mtx_status);
}

EXPORT void telem_set_state(UB state)
{
	if (!ready) {
		return;
	}
	tk_loc_mtx(mtx_status, TMO_FEVR);
	g_status.state = state;
	tk_unl_mtx(mtx_status);
}

/* ---------- called only by mqtt_utk.c, inside the WiFi task ---------- */

EXPORT int telem_net_status_json(char *buf, int max)
{
	T_TELEM_STATUS	s;

	/* tm_sprintf has no length limit, so insist on a big enough buffer
	   (the longest status line below is well under 128 characters) */
	if (!ready || (max < TELEM_JSON_MIN)) {
		return 0;
	}
	if (tk_loc_mtx(mtx_status, TMO_POL) != E_OK) {
		return 0;		/* a task holds it: skip this tick, never wait */
	}
	s = g_status;			/* copy out, unlock straight away */
	tk_unl_mtx(mtx_status);

	return tm_sprintf((UB *)buf,
		(const UB *)"{\"st\":%d,\"spd\":[%d,%d],\"enc\":[%d,%d],\"obs\":%d,\"drop\":%d}",
		(INT)s.state, (INT)s.spd_l, (INT)s.spd_r,
		(INT)s.enc_l, (INT)s.enc_r, (INT)s.obs_mm, (INT)dropped);
}

EXPORT int telem_net_event_json(char *buf, int max)
{
	T_TELEM_EVT	e;

	if (!ready || (max < TELEM_JSON_MIN)) {
		return 0;
	}
	if (tk_rcv_mbf(mbf_telem, &e, TMO_POL) != (INT)sizeof(e)) {
		return 0;		/* queue empty */
	}

	return tm_sprintf((UB *)buf,
		(const UB *)"{\"t\":%d,\"src\":\"%s\",\"evt\":\"%s\",\"v\":%d}",
		(INT)e.time_ms, NAME(src_name, e.src), NAME(evt_name, e.evt), (INT)e.value);
}

/* ---------- test stub: fake data until real subsystems report ---------- */

#if TELEM_STUB
EXPORT void telem_stub_task(INT stacd, void *exinf)
{
	INT	i = 0;
	H	obs;

	(void)stacd; (void)exinf;
	while (1) {
		obs = (H)(500 - (i % 100) * 4);			/* 500 -> 104 mm, every 10 s */
		telem_set_motor(180, 176, i * 12, i * 12);
		telem_set_obstacle(obs);
		if ((i % 10) == 0) {
			telem_log(TELEM_SRC_ULTRA, TELEM_EVT_OBSTACLE, obs);	/* 1 event/s */
		}
		i++;
		tk_dly_tsk(100);
	}
}
#endif
