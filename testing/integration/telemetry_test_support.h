#ifndef TELEMETRY_TEST_SUPPORT_H
#define TELEMETRY_TEST_SUPPORT_H
#include <assert.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "../../config/config.h" /* enforce the board's kernel object limit */
#include <tk/tkernel.h>
#include <tm/tmonitor.h>
/* These telemetry tests are single-threaded. */
#define DI(state) ((state) = 0u)
#define EI(state) ((void)(state))
#define ROBOT_STATE_H
#include "../../app_program/robot_model.h"
#include "../../app_program/subsystem1/telemetry_net.h"

/* Byte-budgeted fake kernel queues: tests exercise real production producers,
 * formatting and consumers. Every send/receive must be nonblocking. */
typedef struct {
    unsigned cap, max, used, head, tail, count, len[128];
    unsigned char data[128][TELEM_JSON_MAX];
} TestQueue;
static TestQueue queues[CNF_MAX_MBFID + 1]; /* 1-based IDs */
static unsigned queue_count, formatting_calls, snapshot_calls, network_updates;
static UW clock_ms, clock_us;
static BOOL snapshot_fails, network_fails;
static RobotSnapshot test_snapshot;
ID tk_cre_mbf(const T_CMBF *c)
{
    if (queue_count >= CNF_MAX_MBFID) return -1;
    assert(c->maxmsz <= TELEM_JSON_MAX);
    ++queue_count;
    queues[queue_count].cap = c->bufsz;
    queues[queue_count].max = c->maxmsz;
    return (ID)queue_count;
}
ER tk_snd_mbf(ID id, const void *data, INT len, INT timeout)
{
    assert(timeout == TMO_POL && id > 0 && (unsigned)id <= queue_count);
    TestQueue *q = &queues[id];
    unsigned cost = ((unsigned)len + 3u) / 4u * 4u + 4u;
    assert(len > 0 && (unsigned)len <= q->max);
    if (q->used + cost > q->cap || q->count == 128) return E_TMOUT;
    memcpy(q->data[q->head], data, (unsigned)len);
    q->len[q->head] = (unsigned)len;
    q->head = (q->head + 1u) % 128u;
    q->used += cost;
    ++q->count;
    return E_OK;
}
INT tk_rcv_mbf(ID id, void *out, INT timeout)
{
    assert(timeout == TMO_POL && id > 0 && (unsigned)id <= queue_count);
    TestQueue *q = &queues[id];
    if (!q->count) return E_TMOUT;
    unsigned len = q->len[q->tail];
    memcpy(out, q->data[q->tail], len);
    q->used -= (len + 3u) / 4u * 4u + 4u;
    q->tail = (q->tail + 1u) % 128u;
    --q->count;
    return (INT)len;
}
ER tk_dly_tsk(UW ms) { clock_ms += ms; return E_OK; }
ID app_start_task(FP task, INT priority, UW core, const char *name)
{
    (void)task; (void)priority; (void)core; (void)name; return 1;
}
UW in_w(UW address) { assert(address == TIMER_TIMERAWL); return clock_us++; }
UW robot_now_ms(void) { return clock_ms; }
static inline ER robot_snapshot(RobotSnapshot *out)
{
    ++snapshot_calls;
    if (snapshot_fails) return E_TMOUT;
    *out = test_snapshot;
    return E_OK;
}
static inline ER robot_network_status(BOOL connected)
{
    ++network_updates;
    if (network_fails) return E_TMOUT;
    if (connected) test_snapshot.faults &= (UB)~ROBOT_FAULT_NETWORK;
    else test_snapshot.faults |= ROBOT_FAULT_NETWORK;
    return E_OK;
}
INT tm_sprintf(UB *out, const UB *format, ...)
{
    ++formatting_calls;
    va_list ap;
    va_start(ap, format);
    int n = vsprintf((char *)out, (const char *)format, ap);
    va_end(ap);
    return n;
}
INT tm_printf(const UB *format, ...)
{
    (void)format; ++formatting_calls; return 0;
}
const char *lsm303d_error_name(uint8_t error) { (void)error; return "OK"; }
const char *terrain_state_name(uint8_t state) { (void)state; return "LEVEL"; }
#endif
