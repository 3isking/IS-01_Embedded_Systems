/* One owner for all three IR ADC channels, and the calibration button (GP20). This bring-up implementation samples
 * at 10 ms, not the report's unverified 1 ms barcode rate. No decoding is faked.
 * Register-level access avoids mixing Pico SDK headers with kernel headers.
 * No IRQ is used; calibration and classification run in task context.
 * GP28 is sampled for barcode telemetry only; GP26/GP27 own steering. */
#include "line_sensors.h"
#include "../robot_state.h"
#include "../robot_config.h"

#define ADC_BASE_ADDR   0x4004C000u
#define ADC_CS_REG      (ADC_BASE_ADDR + 0x00u)
#define ADC_RESULT_REG  (ADC_BASE_ADDR + 0x04u)
#define ADC_FCS_REG     (ADC_BASE_ADDR + 0x08u)
#define ADC_DIV_REG     (ADC_BASE_ADDR + 0x10u)
#define ADC_INTE_REG    (ADC_BASE_ADDR + 0x18u)
#define CS_EN           (1u << 0)
#define CS_START_ONCE   (1u << 2)
#define CS_READY        (1u << 8)
#define CS_ERR          (1u << 9)
#define CS_ERR_STICKY   (1u << 10)
#define CS_AINSEL_POS   12
#define ATOMIC_SET      0x2000u
#define ATOMIC_CLR      0x3000u

static uint16_t white[3], black[3];

static bool ready_within_us(UW timeout)
{
    UW start = in_w(TIMER_TIMERAWL);
    while (!(in_w(ADC_CS_REG) & CS_READY)) {
        if ((UW)(in_w(TIMER_TIMERAWL) - start) >= timeout) return false;
    }
    return true;
}

static bool adc_setup(void)
{
    const UINT pins[3] = {ROBOT_LINE_LEFT_PIN, ROBOT_LINE_CENTRE_PIN, ROBOT_LINE_RIGHT_PIN};
    out_w(RESETS_RESET + ATOMIC_CLR, RESETS_RESET_ADC); /* release only; never reset */
    UW start = in_w(TIMER_TIMERAWL);
    while (!(in_w(RESETS_RESET_DONE) & RESETS_RESET_ADC)) {
        if ((UW)(in_w(TIMER_TIMERAWL) - start) >= 10000) return false;
    }
    for (unsigned i = 0; i < 3; ++i) {
        /* Analogue input: digital function off, input buffer off, no pulls. */
        out_w(GPIO_CTRL(pins[i]), GPIO_CTRL_FUNCSEL_NULL);
        out_w(GPIO(pins[i]), GPIO_OD);
    }
    out_w(ADC_INTE_REG, 0);
    out_w(ADC_FCS_REG, 0);  /* FIFO off: single polled conversions */
    out_w(ADC_DIV_REG, 0);  /* free-running divider unused */
    out_w(ADC_CS_REG, CS_EN);
    return ready_within_us(10000);
}

static bool read_channels(uint16_t raw[3])
{
    for (unsigned i = 0; i < 3; ++i) {
        /* ADC0..2 correspond to GP26..28 (fixed by RP2040 hardware). */
        out_w(ADC_CS_REG, CS_EN | CS_ERR_STICKY | (i << CS_AINSEL_POS));
        out_w(ADC_CS_REG + ATOMIC_SET, CS_START_ONCE);
        if (!ready_within_us(1000)) return false;
        if (in_w(ADC_CS_REG) & CS_ERR) return false;
        raw[i] = (uint16_t)(in_w(ADC_RESULT_REG) & 0x0FFFu);
    }
    return true;
}

#if !ROBOT_SKIP_IR_CALIBRATION
static void button_setup(void)
{
    gpio_set_pin(ROBOT_CAL_BUTTON_PIN, GPIO_MODE_IN);
    clr_w(GPIO(ROBOT_CAL_BUTTON_PIN), GPIO_PDE);
    set_w(GPIO(ROBOT_CAL_BUTTON_PIN), GPIO_PUE); /* idle HIGH, pressed = LOW */
}

/* Wait until the button reads `pressed` continuously for the debounce time. */
static void wait_button_level(bool pressed)
{
    UW stable_since = robot_now_ms();
    for (;;) {
        bool now_pressed = gpio_get_val(ROBOT_CAL_BUTTON_PIN) == 0;
        if (now_pressed != pressed) stable_since = robot_now_ms();
        else if (robot_now_ms() - stable_since >= ROBOT_BUTTON_DEBOUNCE_MS) return;
        tk_dly_tsk(5);
    }
}

/* One full press-and-release. Waiting first for release means a button held
 * at boot, or still held from the previous step, cannot trigger a measurement. */
static void wait_button_press(const char *surface)
{
    wait_button_level(false);
    tm_printf((UB*)"LINE: put LEFT (GP26) and RIGHT (GP27) steering sensors over %s, then press the GP%u button.\n",
              surface, (UINT)ROBOT_CAL_BUTTON_PIN);
    wait_button_level(true);
    wait_button_level(false); /* measure after release: hand off the robot */
}

static bool calibrate_surface(uint16_t average[3], const char *surface)
{
    wait_button_press(surface);
    tm_printf((UB*)"LINE: measuring %s; keep still for 1 second.\n", surface);
    uint32_t sum[3] = {0};
    for (unsigned n = 0; n < 100; ++n) {
        UW start = robot_now_ms();
        RobotLine line = {.state = ROBOT_LINE_INIT};
        if (!read_channels(line.raw)) return false;
        for (unsigned i = 0; i < 3; ++i) sum[i] += line.raw[i];
        line.timestamp_ms = robot_now_ms();
        (void)robot_publish_line(&line);
        robot_wait_period(start, ROBOT_LINE_PERIOD_MS, FALSE);
    }
    for (unsigned i = 0; i < 3; ++i) average[i] = (uint16_t)(sum[i] / 100);
    return true;
}
#endif

ER line_sensors_prepare(void) { return E_OK; }

void line_sensors_task(INT stacd, void *exinf)
{
    (void)stacd; (void)exinf;
#if ROBOT_SKIP_IR_CALIBRATION
    bool calibrated = adc_setup();
    white[0] = ROBOT_IR_WHITE_GP26;
    white[1] = ROBOT_IR_WHITE_GP27;
    white[2] = ROBOT_IR_WHITE_GP28;
    black[0] = ROBOT_IR_BLACK_GP26;
    black[1] = ROBOT_IR_BLACK_GP27;
    black[2] = ROBOT_IR_BLACK_GP28;
#else
    button_setup();
    bool calibrated = adc_setup() &&
        calibrate_surface(white, "WHITE") && calibrate_surface(black, "BLACK");
#endif
    int16_t unused;
    if (calibrated && robot_line_classify(white, white, black, &unused) == ROBOT_LINE_FAULT)
        calibrated = false;
    if (!calibrated) {
        RobotLine line = {.state = ROBOT_LINE_FAULT, .timestamp_ms = robot_now_ms()};
        (void)robot_publish_line(&line);
        tm_printf((UB*)"LINE: calibration/ADC failed (need >=%u counts contrast on GP26/GP27). Reset required.\n",
                  (UINT)ROBOT_MIN_IR_CONTRAST);
        tk_ext_tsk();
        return;
    }
    tm_printf((UB*)"LINE: %s. WHITE=%u/%u/%u BLACK=%u/%u/%u. Place black line BETWEEN GP26/GP27; both sensors on white.\n",
              ROBOT_SKIP_IR_CALIBRATION ? "preset calibration loaded" : "calibrated",
              white[0], white[1], white[2], black[0], black[1], black[2]);
    for (;;) {
        UW start = robot_now_ms();
        RobotLine line = {0};
        line.state = read_channels(line.raw)
            ? robot_line_classify(line.raw, white, black, &line.error) : ROBOT_LINE_FAULT;
        line.timestamp_ms = robot_now_ms();
        (void)robot_publish_line(&line);
        robot_wait_period(start, ROBOT_LINE_PERIOD_MS, FALSE);
    }
}
