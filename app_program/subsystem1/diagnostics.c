#include "diagnostics.h"
#include "../robot_state.h"
#include "../subsystem5/drv_ultrasonic.h"
#include "../subsystem5/s5_config.h"
#include "../subsystem2/encoder_decode.h"
#include "../subsystem2/drv_encoder.h"
#include "../subsystem2/obstacle_bypass.h"
#if TK_SUPPORT_SMP
#include <tk/smp.h>
#endif

static ID important_queue, routine_queue;
static volatile UW dropped;

ER diagnostics_init(void)
{
    if (important_queue > 0 && routine_queue > 0) return E_OK;
    T_CMBF c = {0};
    c.mbfatr = TA_TFIFO;
    c.maxmsz = sizeof(RobotDiagnostic);
    c.bufsz = 8u * (sizeof(RobotDiagnostic) + 4u);
    important_queue = tk_cre_mbf(&c);
    if (important_queue < E_OK) return important_queue;
    c.bufsz = 4u * (sizeof(RobotDiagnostic) + 4u);
    routine_queue = tk_cre_mbf(&c);
    return routine_queue < E_OK ? routine_queue : E_OK;
}

BOOL diagnostic_send(const RobotDiagnostic *r)
{
    BOOL routine = r->kind == DIAG_ODO || r->kind == DIAG_US_SAMPLE ||
                   r->kind == DIAG_US_TIMING || r->kind == DIAG_MOTION_WAIT;
    ID queue = routine ? routine_queue : important_queue;
    if (queue <= 0 || tk_snd_mbf(queue, r, sizeof(*r), TMO_POL) != E_OK) {
#if TK_SUPPORT_SMP
        atomic_inc((UW *)&dropped); /* rare overflow path only */
#else
        ++dropped;
#endif
        return FALSE;
    }
    return TRUE;
}

static const char *range_name(W state)
{
    static const char *const names[] = {"INIT", "CLEAR", "BLOCKED", "FAULT", "PIVOT"};
    return state >= 0 && (unsigned)state < sizeof(names) / sizeof(*names) ? names[state] : "?";
}
static void print_record(const RobotDiagnostic *r)
{
    const W *v = r->data.value;
    switch (r->kind) {
    case DIAG_ODO:
        // tm_printf((UB*)"ODO: left=%d right=%d distance=%d mm speed=%d mm/s yaw=%d mdeg valid=%u invalid=%u/%u glitch=%u/%u\n",
        //     v[0], v[1], v[2], v[3], v[4], (UW)v[5], (UW)v[6], (UW)v[7],
        //     (UW)v[8], (UW)v[9]);
        break;
    case DIAG_ENCODER_FAULT:
        tm_printf((UB*)"MOTOR: EncodeStopWhy=%u invalid_left=%u invalid_right=%u \n",
            (UW)v[0], (UW)v[4], (UW)v[5]);
        break;
    case DIAG_OBSTACLE_BYPASS:
        // tm_printf((UB*)"BYPASS: %s side=%s%s%s out=%d mm pass=%d mm attempt=%u\n",
        //     bypass_phase_str((uint8_t)v[0]),
        //     v[2] == BP_SIDE_LEFT ? "LEFT" : v[2] == BP_SIDE_RIGHT ? "RIGHT" : "-",
        //     v[1] ? " reason=" : "", v[1] ? bypass_why_str((uint8_t)v[1]) : "",
        //     v[3], v[4], (UW)v[5]);
        break;
    case DIAG_BYPASS_SKIP:
        // tm_printf((UB*)"BYPASS: not started -- %s%s (decision #%u side=%s age=%u ms mode=%u failures=%u)\n",
        //     bypass_skip_str((uint8_t)v[0]), v[1] ? ", decision went stale" : "",
        //     (UW)v[2], v[3] == BP_SIDE_LEFT ? "LEFT" : v[3] == BP_SIDE_RIGHT ? "RIGHT" : "-",
        //     (UW)v[4], (UW)v[5], (UW)v[6]);
        break;
    case DIAG_ENCODER_BYPASS:
        tm_printf((UB*)"WARNING: ENCODER FEEDBACK DISABLED -- open-loop mode; no encoder invalid/stall/wrong-direction stops or sync trim. Bad odometry remains invalid.\n");
        break;
    case DIAG_ENCODER_CAPTURE:
        // tm_printf((UB*)"ENCODER: %s invalid capture t=%u us prev=%u captured=%u cause=%u [jump=%u bothA=%u bothB=%u] edges=0x%08x count=%d\n",
        //     v[0] ? "RIGHT" : "LEFT", (UW)v[1], (UW)v[2], (UW)v[3], (UW)v[4],
        //     (UW)!!(v[4] & ENCODER_CAPTURE_PHASE_JUMP),
        //     (UW)!!(v[4] & ENCODER_CAPTURE_BOTH_A),
        //     (UW)!!(v[4] & ENCODER_CAPTURE_BOTH_B), (UW)v[5], v[6]);
        break;
    case DIAG_MOTION_PHASE: {
        static const char *const names[] = {"WAIT: release then press GP20 to start",
            "FORWARD 100 mm", "STOP/SETTLE before turn", "TURN LEFT 90 deg",
            "FINAL STOP/SETTLE", "DONE: reset required to repeat", "ABORT: reset required"};
        const char *name = v[0] >= 0 && v[0] < 7 ? names[v[0]] : "?";
        tm_printf((UB*)"MOTION TEST: %s reason=%u progress=%d/%d counts\n", name, (UW)v[1], v[2], v[3]);
        break;
    }
    case DIAG_JUNCTION_PHASE: {
        static const char *const stage[] = {"IDLE", "WAIT", "DETECTED: ENTER", "SETTLE BEFORE TURN",
                                             "TURNING", "SETTLE AFTER TURN", "DONE", "ABORTED", "SCAN FOR EXIT TAPE",
                                             "FIND LINE: WIGGLE RIGHT", "FIND LINE: WIGGLE LEFT", "IR LINE: SMALL OVERSHOOT"};
        const char *name = v[0] >= 0 && (unsigned)v[0] < sizeof(stage) / sizeof(*stage) ? stage[v[0]] : "?";
        tm_printf((UB*)"JUNCTION: %s action=%u mode=%u duty=%d/%d enc=%u\n",
                  name, (UW)v[1], (UW)v[2], v[3], v[4], (UW)v[5]);
        break;
    }
    case DIAG_MOTION_WAIT:
        tm_printf((UB*)"MOTION TEST: wheels lifted first; release then press GP20 when range CLEAR and encoders valid. Targets forward=%u/%u turn=%u/%u counts\n",
            (UW)v[0], (UW)v[1], (UW)v[2], (UW)v[3]);
        break;
    case DIAG_BARCODE: {
        /* value: character, direction, fit (1 edges, 2 peaks, 3 optical timing), RMS error per
         * mille of narrow, narrow and wide in 1/16 encoder unit (left + right
         * counts; one unit is pi * 63 mm / (2 * 2900) = 34.125 um). */
        UW narrow_um = (UW)v[4] * 34125u / 16000u, wide_um = (UW)v[5] * 34125u / 16000u;
        if (v[2] == 4) {
            tm_printf((UB*)"BARCODE: *%c* read %s, Pico guess accepted as final; mismatch %u.%02u\n",
                      (INT)v[0], v[1] < 0 ? "backward" : "forward", (UW)v[3]/100u, (UW)v[3]%100u);
            break;
        }
        if (v[2] == 3) {
            tm_printf((UB*)"BARCODE: *%c* read %s, optical pulse timing; narrow %u um, wide %u um\n",
                      (INT)v[0], v[1] < 0 ? "backward" : "forward", narrow_um, wide_um);
            break;
        }
        tm_printf((UB*)"BARCODE: *%c* read %s, %s fit, error %u.%03u narrow; narrow %u um, wide %u um\n",
                  (INT)v[0], v[1] < 0 ? "backward" : "forward", v[2] == 1 ? "edge" : "peak",
                  (UW)v[3] / 1000u, (UW)v[3] % 1000u, narrow_um, wide_um);
        break;
    }
    case DIAG_US_CHANGE:
        tm_printf((UB*)"ultrasonic: >>> %s -> %s (filtered %d cm, raw %d, rise %d us, echo %d us, err=%d)\n",
            range_name(v[0]), range_name(v[1]), v[2], v[3], v[4], v[5], v[6]);
        break;
    case DIAG_US_SAMPLE:
        // tm_printf((UB*)"ultrasonic: %d.%d cm filtered %d cm %s rise=%d us echo=%d us clear=%d/%d\n",
        //     v[0] / 10, v[0] % 10, v[1], range_name(v[2]), v[3], v[4], v[5], S5_CLEAR_COUNT);
        break;
    case DIAG_US_ERROR:
        tm_printf((UB*)"ultrasonic: %s (code=%d Trig=GP%d Echo=GP%d pin=%d rise=%d us pulse=%d us ok=%u err=%u)\n",
            us_err_str(v[0]), v[1], S5_US_TRIG_PIN, S5_US_ECHO_PIN, v[2], v[3], v[4], (UW)v[5], (UW)v[6]);
        break;
    case DIAG_US_TIMING:
        tm_printf((UB*)"ultrasonic: timing pings=%u max=%u us real=%u us period=%u ms valid_gap=%u ms decide=%u us\n",
            (UW)v[0], (UW)v[1], (UW)v[2], (UW)v[3], (UW)v[4], (UW)v[5]);
        tm_printf((UB*)"ultrasonic: stop budget detect->stop=%u ms (limit %u) %s; at %u cm/s need >=%u cm, stop=%u cm %s\n",
            (UW)v[6], S5_STOP_BUDGET_MS, v[6] <= S5_STOP_BUDGET_MS ? "OK" : "TOO SLOW",
            S5_CALC_SPEED_CMS, (UW)v[7], S5_STOP_CM, S5_STOP_CM >= v[7] ? "OK" : "-> INCREASE S5_STOP_CM");
        break;
    }
}

static void diagnostics_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
    UW reported = 0, last_report = robot_now_ms();
    for (;;) {
        RobotDiagnostic r;
        /* Fault/results first; bounded work even with continuous producers. */
        for (unsigned i = 0; i < 4; ++i) {
            if (tk_rcv_mbf(important_queue, &r, TMO_POL) != sizeof(r)) break;
            print_record(&r);
        }
        for (unsigned i = 0; i < 2; ++i) {
            if (tk_rcv_mbf(routine_queue, &r, TMO_POL) != sizeof(r)) break;
            print_record(&r);
        }
        if (robot_now_ms() - last_report >= 5000u) {
            last_report = robot_now_ms();
            UW count = dropped;
            if (reported != count) {
                tm_printf((UB*)"DIAG: records dropped=%u (bounded queue full)\n", count);
                reported = count;
            }
        }
        tk_dly_tsk(50);
    }
}
ER diagnostics_start(void)
{
    ID tid = app_start_task(diagnostics_task, 25, TP_PRC1, "diagnostics");
    return tid < E_OK ? tid : E_OK;
}
