#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>
#include <tk/tkernel.h>
#define DI(saved) do { (saved) = masked; masked = 1; } while (0)
#define EI(saved) do { masked = (saved); } while (0)
#define TA_HLNG 0
#define TA_RNG0 0
static UINT masked;
static UW ticks;
static unsigned written;
static jmp_buf service_done;
typedef struct {
    void *exinf, *bufptr;
    UW tskatr, assprc, stksz;
    FP task;
    INT itskpri;
} T_CTSK;
ID tk_get_tid(void) { return 1; }
void tk_ext_tsk(void) { assert(!"Unexpected task exit"); }
ER tk_slp_tsk(UW ms) { assert(ms > 0 && !masked); longjmp(service_done, 1); }
ID tk_cre_tsk(const T_CTSK *c) { assert(c->itskpri == 20); return 1; }
ER tk_sta_tsk(ID id, INT code) { (void)id; (void)code; return E_OK; }
ER tk_del_tsk(ID id) { (void)id; return E_OK; }
UW in_w(UW address) { assert(address == TIMER_TIMERAWL); return ticks++; }
int tm_tusb_init(void) { return 1; }
void tm_tusb_service(void) {}
int tm_tusb_event_ready(void) { return 0; }
int tm_tusb_mounted(void) { return 1; }
int tm_tusb_connected(void) { return 1; }
unsigned tm_tusb_write_available(void) { return 4096; }
void tm_tusb_write_char(char value) { (void)value; assert(!masked); ++written; }
void tm_tusb_write_flush(void) {}
void tm_tusb_discard_input(void) {}
volatile UW tm_usb_irq_count, tm_usb_nvic_enabled;
volatile W tm_usb_def_int_ercd, tm_usb_service_tskid;
UW tm_tusb_diag_controller_en(void) { return 1; }
UW tm_tusb_diag_pullup_en(void) { return 1; }
UW tm_tusb_diag_bus_seen(void) { return 1; }
#include "../../lib/libtm/sysdepend/pico_rp2040/usb/usb_console.c"
int main(void)
{
    assert(tm_usb_console_start() == E_OK);
    UB record[512];
    memset(record, 'x', sizeof(record));
    for (unsigned i = 0; i < 7; ++i) tm_usb_console_put(record, sizeof(record));
    assert(tm_usb_pending() == 3584 && !masked);
    UW head = tx_head;
    tm_usb_console_put(record, sizeof(record)); /* only 511 free: reject whole record */
    assert(tx_head == head && tm_usb_pending() == 3584);
    assert(tm_usb_dropped == 512 && tm_usb_records_dropped == 1);
    tm_usb_console_put(record, 1024); /* cap checked before reading source */
    assert(tx_head == head && tm_usb_dropped == 1536);
    tm_usb_console_put(record, 0);
    assert(tm_usb_records_dropped == 2);

    if (setjmp(service_done) == 0) usb_service_task(0, NULL);
    assert(written == 256 && tm_usb_pending() == 3584 - 256);
    assert(!masked);

    /* Empty near the end of the ring, then wrap a whole record. */
    tx_tail = tx_head = 4000;
    tm_usb_console_put(record, sizeof(record));
    assert(tm_usb_pending() == 512 && tx_head == 416);
    for (unsigned i = 0; i < sizeof(record); ++i)
        assert(tx_buffer[(4000 + i) & USB_TX_MASK] == 'x');
    assert(tm_usb_enqueue_max_us > 0);
    puts("USB ring passed (whole-record overflow, bounded copy/drain, wrap, interrupt restoration).");
    return 0;
}
