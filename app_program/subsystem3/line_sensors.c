#include "line_sensors.h"

#if defined(_PICO_RP2040_)

#include "hardware/adc.h"
#include "hardware/irq.h"
#include "hardware/structs/timer.h"
#include "subsystem3.h"
#include <tm/tmonitor.h>
#include <stddef.h>

#define PIN_LEFT_SENSOR		26
#define PIN_RIGHT_SENSOR	27
#define ADC_CH_LEFT		0
#define ADC_CH_RIGHT		1

#define ADC_MAX			4095
#define BOUND_MARGIN		620
#define ADC_CLKDIV		47999.0f
#define LOCKOUT_US		500000u

#define CAL_WAIT_MS		3000
#define CAL_MEASURE_MS		1000

#define STEER_LEFT_FLAG		0x01u
#define STEER_RIGHT_FLAG	0x02u

ER rp2040_irq_last_error(void);

typedef enum {
	CAL_IDLE,
	CAL_WHITE,
	CAL_BLACK,
	CAL_DONE
} cal_phase_t;

typedef enum {
	LEVEL_UNKNOWN,
	LEVEL_WHITE,
	LEVEL_BLACK
} level_t;

enum {
	COLOR_WHITE,
	COLOR_BLACK
};

static ID instruction_flgid;
static volatile ER sensor_status = E_OBJ;
static volatile cal_phase_t cal_phase = CAL_IDLE;
static volatile uint32_t cal_sum[2][2];
static volatile uint32_t cal_count[2][2];
static volatile ER interrupt_error = E_OK;
static uint16_t bound_lo[2][2];
static uint16_t bound_hi[2][2];
static volatile level_t last_level[2];
static volatile uint32_t lockout_until[2];

static uint32_t line_sensors_time_us(void)
{
	return timer_hw->timerawl;
}

static void process_sample(int sensor, uint16_t value)
{
	if (cal_phase == CAL_WHITE || cal_phase == CAL_BLACK) {
		int color = (cal_phase == CAL_WHITE) ? COLOR_WHITE : COLOR_BLACK;
		cal_sum[sensor][color] += value;
		cal_count[sensor][color]++;
		return;
	}
	if (cal_phase != CAL_DONE) {
		return;
	}

	level_t level;
	if (value >= bound_lo[sensor][COLOR_BLACK] &&
	    value <= bound_hi[sensor][COLOR_BLACK]) {
		level = LEVEL_BLACK;
	} else if (value >= bound_lo[sensor][COLOR_WHITE] &&
		   value <= bound_hi[sensor][COLOR_WHITE]) {
		level = LEVEL_WHITE;
	} else {
		return;
	}

	level_t previous = last_level[sensor];
	last_level[sensor] = level;

	if (previous == LEVEL_WHITE && level == LEVEL_BLACK) {
		uint32_t now = line_sensors_time_us();
		if ((int32_t)(now - lockout_until[sensor]) >= 0) {
			uint32_t flag = (sensor == ADC_CH_LEFT)
				? STEER_LEFT_FLAG : STEER_RIGHT_FLAG;
			ER er;

			lockout_until[sensor] = now + LOCKOUT_US;
			er = tk_set_flg(instruction_flgid, flag);
			if (er < E_OK) {
				interrupt_error = er;
			}
		}
	}
}

static void adc_fifo_irq_handler(void)
{
	while (adc_fifo_get_level() >= 2) {
		uint16_t left = adc_fifo_get();
		uint16_t right = adc_fifo_get();
		process_sample(ADC_CH_LEFT, left);
		process_sample(ADC_CH_RIGHT, right);
	}
}

static ER sensors_init(void)
{
	ER er;

	adc_init();
	adc_gpio_init(PIN_LEFT_SENSOR);
	adc_gpio_init(PIN_RIGHT_SENSOR);

	adc_select_input(ADC_CH_LEFT);
	adc_set_round_robin((1u << ADC_CH_LEFT) | (1u << ADC_CH_RIGHT));
	adc_set_clkdiv(ADC_CLKDIV);
	adc_fifo_setup(true, false, 2, false, false);
	adc_fifo_drain();

	irq_set_exclusive_handler(ADC_IRQ_FIFO, adc_fifo_irq_handler);
	er = rp2040_irq_last_error();
	if (er < E_OK) {
		return er;
	}
	adc_irq_set_enabled(true);
	irq_set_enabled(ADC_IRQ_FIFO, true);
	adc_run(true);
	return E_OK;
}

static ER calibrate(void)
{
	ER er;

	tm_printf((UB *)"Line sensor calibration: place sensors over WHITE.\n");
	cal_phase = CAL_IDLE;
	er = tk_dly_tsk(CAL_WAIT_MS);
	if (er < E_OK) {
		return er;
	}

	tm_printf((UB *)"Measuring WHITE...\n");
	cal_phase = CAL_WHITE;
	er = tk_dly_tsk(CAL_MEASURE_MS);
	if (er < E_OK) {
		cal_phase = CAL_IDLE;
		return er;
	}

	cal_phase = CAL_IDLE;
	tm_printf((UB *)"Move sensors over BLACK.\n");
	er = tk_dly_tsk(CAL_WAIT_MS);
	if (er < E_OK) {
		return er;
	}

	tm_printf((UB *)"Measuring BLACK...\n");
	cal_phase = CAL_BLACK;
	er = tk_dly_tsk(CAL_MEASURE_MS);
	if (er < E_OK) {
		cal_phase = CAL_IDLE;
		return er;
	}
	cal_phase = CAL_IDLE;

	for (int sensor = 0; sensor < 2; sensor++) {
		for (int color = 0; color < 2; color++) {
			uint32_t count = cal_count[sensor][color];
			if (count == 0) {
				tm_printf((UB *)"ERROR: no %s calibration samples from %s sensor\n",
					  color == COLOR_WHITE ? "white" : "black",
					  sensor == ADC_CH_LEFT ? "left" : "right");
				return E_IO;
			}

			uint32_t average = cal_sum[sensor][color] / count;
			int32_t low = (int32_t)average - BOUND_MARGIN;
			int32_t high = (int32_t)average + BOUND_MARGIN;
			bound_lo[sensor][color] = (low < 0) ? 0 : (uint16_t)low;
			bound_hi[sensor][color] =
				(high > ADC_MAX) ? ADC_MAX : (uint16_t)high;
			tm_printf((UB *)"%s %s: avg=%lu bounds=[%u, %u] n=%lu\n",
				  sensor == ADC_CH_LEFT ? "Left" : "Right",
				  color == COLOR_WHITE ? "white" : "black",
				  (unsigned long)average, bound_lo[sensor][color],
				  bound_hi[sensor][color], (unsigned long)count);
		}

		if (bound_hi[sensor][COLOR_WHITE] >=
		    bound_lo[sensor][COLOR_BLACK] &&
		    bound_hi[sensor][COLOR_BLACK] >=
		    bound_lo[sensor][COLOR_WHITE]) {
			tm_printf((UB *)"WARNING: %s sensor white/black bounds overlap\n",
				  sensor == ADC_CH_LEFT ? "left" : "right");
		}
		last_level[sensor] = LEVEL_UNKNOWN;
		lockout_until[sensor] = line_sensors_time_us();
	}

	cal_phase = CAL_DONE;
	tm_printf((UB *)"Line sensor calibration done.\n");
	return E_OK;
}

ER line_sensors_prepare(void)
{
	T_CFLG cflg = {0};

	cflg.flgatr = TA_TFIFO;
	instruction_flgid = tk_cre_flg(&cflg);
	return (instruction_flgid < E_OK) ? instruction_flgid : E_OK;
}

void line_sensors_task(INT stacd, void *exinf)
{
	ER er;

	(void)stacd;
	(void)exinf;

	er = sensors_init();
	if (er < E_OK) {
		sensor_status = er;
		CHECK(er, "line sensor initialization");
		return;
	}
	er = calibrate();
	if (er < E_OK) {
		sensor_status = er;
		CHECK(er, "line sensor calibration");
		return;
	}
	sensor_status = E_OK;

	for (;;) {
		er = tk_slp_tsk(TMO_FEVR);
		if (er < E_OK) {
			CHECK(er, "line_sensors_task sleep");
		}
	}
}

ER line_sensors_get_instructions(uint8_t instructions[2], UINT *count)
{
	UINT flags;
	ER er;

	if (instructions == NULL || count == NULL) {
		return E_PAR;
	}
	*count = 0;
	if (sensor_status < E_OK) {
		return sensor_status;
	}
	if (interrupt_error < E_OK) {
		CHECK(interrupt_error, "line sensor interrupt");
		return interrupt_error;
	}

	er = tk_wai_flg(instruction_flgid,
			STEER_LEFT_FLAG | STEER_RIGHT_FLAG,
			TWF_ORW | TWF_BITCLR, &flags, TMO_POL);
	if (er < E_OK) {
		if (interrupt_error < E_OK) {
			CHECK(interrupt_error, "line sensor interrupt");
			return interrupt_error;
		}
		return er;
	}

	if ((flags & STEER_LEFT_FLAG) != 0) {
		instructions[(*count)++] = LINE_SENSORS_STEER_LEFT_INST;
	}
	if ((flags & STEER_RIGHT_FLAG) != 0) {
		instructions[(*count)++] = LINE_SENSORS_STEER_RIGHT_INST;
	}
	if (interrupt_error < E_OK) {
		CHECK(interrupt_error, "line sensor interrupt");
		return interrupt_error;
	}
	return E_OK;
}

#endif
