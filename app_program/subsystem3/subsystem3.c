/*
 *	subsystem3.c
 *	Subsystem 3 -- Consumer: creates its objects and starts its task.
 *
 *	APIs shown: tk_cre_mbx, tk_cre_mtx
 */

#include "subsystem3.h"

EXPORT ID		mbx_samples;	/* IF-01 */
EXPORT ID		mtx_stats;	/* IF-04 */
EXPORT APP_STATS	app_stats;

EXPORT ER subsystem3_init(void)
{
	T_CMBX	cmbx = {0};
	T_CMTX	cmtx = {0};

	/* Mailbox: passes a POINTER to a message (zero copy).  The message
	   memory must stay valid until the receiver is done with it, which
	   is why subsystem 2 takes it from its memory pool. */
	cmbx.mbxatr = TA_TFIFO | TA_MFIFO;	/* FIFO waiters, FIFO messages */
	mbx_samples = tk_cre_mbx(&cmbx);
	if (mbx_samples < E_OK) {
		return mbx_samples;
	}

	/* Mutex: only one task at a time may touch app_stats.  TA_INHERIT
	   (priority inheritance) avoids priority inversion: a low-priority
	   holder is temporarily raised to the waiter's priority. */
	cmtx.mtxatr = TA_INHERIT;
	mtx_stats = tk_cre_mtx(&cmtx);
	return (mtx_stats < E_OK) ? mtx_stats : E_OK;
}

#define PIN_LEFT_SENSOR    26      // ADC0
#define PIN_RIGHT_SENSOR   27      // ADC1
#define ADC_CH_LEFT        0
#define ADC_CH_RIGHT       1

#define ADC_MAX            4095
#define BOUND_MARGIN       620     // +- around calibrated average (decimal)

// Round-robin: total rate = 48 MHz / (1 + DIV). 47999 -> 1 kHz total,
// i.e. 500 Hz per sensor.
#define ADC_CLKDIV         47999.f

#define LOCKOUT_US         500000  // 500 ms ignore window after a trigger

#define CAL_WAIT_MS        3000
#define CAL_MEASURE_MS     1000

// Steering instructions. Which one maps to which sensor is an assumption -
// swap if needed.
#define STEER_LEFT_INST    0x04    // 00000100b
#define STEER_RIGHT_INST   0xF4    // 11110100b

// ---------------------------------------------------------------------------
// Placeholder for motor controller interface - replace with real function
// ---------------------------------------------------------------------------
void STEERING_INST(uint8_t inst) {
    printf("STEERING_INST(0x%02X)\n", inst);
}

// ---------------------------------------------------------------------------
// State (shared between ISR and main -> volatile)
// ---------------------------------------------------------------------------
typedef enum { CAL_IDLE, CAL_WHITE, CAL_BLACK, CAL_DONE } cal_phase_t;
typedef enum { LEVEL_UNKNOWN, LEVEL_WHITE, LEVEL_BLACK } level_t;

enum { COLOR_WHITE = 0, COLOR_BLACK = 1 };

static volatile cal_phase_t cal_phase = CAL_IDLE;

static volatile uint32_t cal_sum[2][2];    // [sensor][color]
static volatile uint32_t cal_count[2][2];

static uint16_t bound_lo[2][2];            // [sensor][color]
static uint16_t bound_hi[2][2];

static volatile level_t   last_level[2];
static volatile uint32_t  lockout_until[2];   // time_us_32() timestamp
static volatile bool      steer_pending[2];

// ---------------------------------------------------------------------------
// Per-sample processing (runs in ISR)
// ---------------------------------------------------------------------------
static inline void process_sample(int s, uint16_t val) {
    // Calibration: accumulate
    if (cal_phase == CAL_WHITE || cal_phase == CAL_BLACK) {
        int color = (cal_phase == CAL_WHITE) ? COLOR_WHITE : COLOR_BLACK;
        cal_sum[s][color] += val;
        cal_count[s][color]++;
        return;
    }
    if (cal_phase != CAL_DONE)
        return;     // waiting period, discard

    // Classify. Outside both bounds -> ignore sample.
    level_t level;
    if (val >= bound_lo[s][COLOR_BLACK] && val <= bound_hi[s][COLOR_BLACK])
        level = LEVEL_BLACK;
    else if (val >= bound_lo[s][COLOR_WHITE] && val <= bound_hi[s][COLOR_WHITE])
        level = LEVEL_WHITE;
    else
        return;

    level_t prev = last_level[s];
    last_level[s] = level;

    // Edge: white -> black means line seen
    if (prev == LEVEL_WHITE && level == LEVEL_BLACK) {
        uint32_t now = time_us_32();
        // Signed diff handles timer wrap
        if ((int32_t)(now - lockout_until[s]) >= 0) {
            lockout_until[s] = now + LOCKOUT_US;
            steer_pending[s] = true;
        }
    }
}

// ---------------------------------------------------------------------------
// ADC FIFO interrupt. Round-robin order is ch0, ch1, ch0, ch1...
// IRQ fires when FIFO holds >= 2 samples (one pair).
// ---------------------------------------------------------------------------
static void adc_fifo_irq_handler(void) {
    while (adc_fifo_get_level() >= 2) {
        uint16_t left  = adc_fifo_get();
        uint16_t right = adc_fifo_get();
        process_sample(ADC_CH_LEFT,  left);
        process_sample(ADC_CH_RIGHT, right);
    }
}

// ---------------------------------------------------------------------------
// Setup
// ---------------------------------------------------------------------------
static void sensors_init(void) {
    adc_init();
    adc_gpio_init(PIN_LEFT_SENSOR);
    adc_gpio_init(PIN_RIGHT_SENSOR);

    adc_select_input(ADC_CH_LEFT);      // round-robin starts here
    adc_set_round_robin((1u << ADC_CH_LEFT) | (1u << ADC_CH_RIGHT));
    adc_set_clkdiv(ADC_CLKDIV);

    // enable FIFO, no DREQ, threshold 2, no error bit, no byte shift
    adc_fifo_setup(true, false, 2, false, false);
    adc_fifo_drain();

    irq_set_exclusive_handler(ADC_IRQ_FIFO, adc_fifo_irq_handler);
    adc_irq_set_enabled(true);
    irq_set_enabled(ADC_IRQ_FIFO, true);

    adc_run(true);
}

static void calibrate(void) {
    printf("Calibration start. Place sensors over WHITE.\n");
    cal_phase = CAL_IDLE;
    sleep_ms(CAL_WAIT_MS);

    printf("Measuring WHITE...\n");
    cal_phase = CAL_WHITE;
    sleep_ms(CAL_MEASURE_MS);

    cal_phase = CAL_IDLE;
    printf("Move sensors over BLACK.\n");
    sleep_ms(CAL_WAIT_MS);

    printf("Measuring BLACK...\n");
    cal_phase = CAL_BLACK;
    sleep_ms(CAL_MEASURE_MS);
    cal_phase = CAL_IDLE;

    for (int s = 0; s < 2; s++) {
        for (int c = 0; c < 2; c++) {
            uint32_t n = cal_count[s][c];
            uint32_t avg = n ? cal_sum[s][c] / n : 0;
            int32_t lo = (int32_t)avg - BOUND_MARGIN;
            int32_t hi = (int32_t)avg + BOUND_MARGIN;
            bound_lo[s][c] = lo < 0 ? 0 : lo;
            bound_hi[s][c] = hi > ADC_MAX ? ADC_MAX : hi;
            printf("%s %s: avg=%lu bounds=[%u, %u] n=%lu\n",
                   s == 0 ? "Left " : "Right",
                   c == COLOR_WHITE ? "white" : "black",
                   (unsigned long)avg, bound_lo[s][c], bound_hi[s][c],
                   (unsigned long)n);
        }
        // Overlapping bands make classification ambiguous
        if (bound_hi[s][COLOR_WHITE] >= bound_lo[s][COLOR_BLACK] &&
            bound_hi[s][COLOR_BLACK] >= bound_lo[s][COLOR_WHITE]) {
            printf("WARNING: %s sensor white/black bounds overlap\n",
                   s == 0 ? "left" : "right");
        }
        last_level[s] = LEVEL_UNKNOWN;
        lockout_until[s] = time_us_32();
        steer_pending[s] = false;
    }

    cal_phase = CAL_DONE;   // enables edge detection in ISR
    printf("Calibration done.\n");
}


EXPORT ER subsystem3_start(void)
{
	/* Pinned to core 0 (TP_PRC1): opposite core to the producer */
	ID tid = app_start_task(consumer_task, S3_PRI_CONSUMER, TP_PRC1,
				"consumer_task");
	sensors_init();
    calibrate();
	return (tid < E_OK) ? tid : E_OK;
}
