/* One owner for the IR ADC and GP20 calibration. GP26/27 steer; GP28 decodes
 * *LETTER* route frames here, on the robot (barcode_decode.h), and streams the
 * decoder's bars/frames plus raw timing/ADC data for the dashboard to display.
 * Buffered telemetry never waits on serial or the network.
 * Register-level access avoids mixing SDK headers with kernel headers. */
#include "line_sensors.h"
#include "../robot_state.h"
#include "../robot_config.h"
#include "../subsystem1/telemetry.h"
#include "../runtime_stats.h"
#include "barcode_adc.h"
#include "../subsystem2/drv_encoder.h" /* read-only wheel position: barcodes in distance */
#include "../subsystem1/diagnostics.h"
#include "barcode_capture.h"
#include "barcode_decode.h"
#include "barcode_sensor.h"
#include "ir_junction.h"

#define BARCODE_DECODE_FLUSH_US 250000u /* send decoded bars at least this often */
static BarcodeDecoder barcode_decoder; /* line task only */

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
static BarcodeCapture barcode;
#if ROBOT_BARCODE_ADC_STREAM
static BarcodeAdcStream barcode_adc;
#endif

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
    tm_printf((UB*)"LINE: %s, then press and release GP%u.\n", surface, (UINT)ROBOT_CAL_BUTTON_PIN);
    wait_button_level(true);
    wait_button_level(false); /* measure after release: hand off the robot */
}

static bool calibrate_surface(uint16_t average[3], const char *surface)
{
    wait_button_press(surface);
    tm_printf((UB*)"LINE: measuring; keep still for 1 second.\n");
    uint32_t sum[3] = {0};
    for (unsigned n = 0; n < 100; ++n) {
        UW start = robot_now_ms();
        RobotLine line = {.state = ROBOT_LINE_INIT};
        if (!read_channels(line.raw)) return false;
        for (unsigned i = 0; i < 3; ++i) sum[i] += line.raw[i];
        line.timestamp_ms = robot_now_ms();
        (void)robot_publish_line(&line);
        robot_wait_period(start, 10u, FALSE); /* 100 samples over 1 second */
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
        calibrate_surface(white, "Put the IR sensors over WHITE") &&
        calibrate_surface(black, "Put the IR sensors over BLACK");
#endif
    int16_t unused;
    if (calibrated && robot_line_classify(white, white, black, &unused) == ROBOT_LINE_FAULT)
        calibrated = false;
    unsigned min_contrast = (ROBOT_JUNCTION_STOP_ONLY || APP_IR_JUNCTION == 3)
        ? ROBOT_IR_TEST_MIN_CONTRAST : ROBOT_MIN_IR_CONTRAST;
    for (unsigned i = 0; i < 2; ++i) {
        int delta = (int)black[i] - white[i];
        if ((unsigned)(delta < 0 ? -delta : delta) < min_contrast) calibrated = false;
    }
    if (!calibrated) {
        RobotLine line = {.state = ROBOT_LINE_FAULT, .timestamp_ms = robot_now_ms()};
        (void)robot_publish_line(&line);
        tm_printf((UB*)"LINE: calibration/ADC failed: GP26/GP27 white=%u/%u black=%u/%u; need >=%u counts contrast each. Reset required.\n",
                  white[0], white[1], black[0], black[1], (UINT)min_contrast);
        tk_ext_tsk();
        return;
    }
    tm_printf((UB*)"LINE: %s. WHITE=%u/%u/%u BLACK=%u/%u/%u. Place black line BETWEEN GP26/GP27; both sensors on white.\n",
              ROBOT_SKIP_IR_CALIBRATION ? "preset calibration loaded" : "calibrated",
              white[0], white[1], white[2], black[0], black[1], black[2]);
#if APP_IR_JUNCTION == 3 && !ROBOT_JUNCTION_STOP_ONLY && !ROBOT_SKIP_IR_CALIBRATION
    wait_button_press("Place the robot on the approach with the line between GP26/GP27; keep the track clear");
#endif
    barcode = (BarcodeCapture){0};
#if ROBOT_BARCODE_ADC_STREAM
    barcode_adc_init(&barcode_adc, white[2], black[2]);
#endif
    uint32_t barcode_last_flush = 0;
    bool barcode_black = false;
#if ROBOT_BARCODE_DEBUG
    BarcodeDebug debug = {.white = white[2], .black = black[2], .min_raw = 4095};
    uint32_t debug_last_status = 0, debug_last_sample = 0;
    bool debug_first = true;
#endif
    int contrast = (int)black[2] - white[2];
    bool barcode_calibrated = white[2] <= 4095 && black[2] <= 4095 &&
                              (contrast >= 200 || contrast <= -200);
    BarcodeThresholds barcode_thresholds = barcode_sensor_thresholds(white[2], black[2]);
    barcode_decode_init(&barcode_decoder, white[2], black[2]);
    barcode_decoder.guess_as_final = ROBOT_BARCODE_GUESS_AS_FINAL;
    BarcodeDecodeCursor decode_sent = {0};
    uint32_t decode_last_flush = 0;
    uint32_t barcode_seq = 0;
    uint8_t barcode_char = 0;
    if (!barcode_calibrated)
        tm_printf((UB*)"BARCODE: GP28 calibration invalid; timing capture and decoding disabled\n");
    IrJunction junction = {0};
    for (;;) {
        UW work_start = in_w(TIMER_TIMERAWL);
        runtime_begin(&runtime_line, work_start, ROBOT_LINE_PERIOD_MS * 1000u);
        UW start = robot_now_ms();
        RobotLine line = {0};
        bool adc_ok = read_channels(line.raw);
        uint32_t sample_us = in_w(TIMER_TIMERAWL);
#if ROBOT_BARCODE_DEBUG
        debug.time_us = sample_us;
        debug.raw = line.raw[2];
        debug.adc_ok = adc_ok;
        debug.enabled = barcode_calibrated;
        debug.samples++;
        if (adc_ok) {
            if (debug.raw < debug.min_raw) debug.min_raw = debug.raw;
            if (debug.raw > debug.max_raw) debug.max_raw = debug.raw;
        } else {
            debug.adc_errors++;
        }
        if (!debug_first && sample_us - debug_last_sample > debug.max_gap_us)
            debug.max_gap_us = sample_us - debug_last_sample;
        debug_last_sample = sample_us;
#endif
        line.state = adc_ok ? robot_line_classify_mask(line.raw, white, black, &line.error,
                                                       &line.black_mask) : ROBOT_LINE_FAULT;
        line.timestamp_ms = robot_now_ms();
        line.junction_recent = ir_junction_sample(&junction, line.timestamp_ms, line.black_mask,
                                                  line.state != ROBOT_LINE_FAULT);
        line.edge_mask = junction.edge_mask;
        line.edge_ms = junction.edge_ms;
        EncoderReading wheels;
        encoder_read(&wheels); /* bounded snapshot; shared with the ADC stream */
        /* Decoded here, with or without a dashboard. A frame takes effect at
         * once (junction_route.h reads barcode_seq); only the report waits. */
        if (barcode_decode_sample(&barcode_decoder, line.raw[2], sample_us,
                                  wheels.left_count, wheels.right_count,
                                  adc_ok && wheels.read_status == ENCODER_READ_OK)) {
            const BarcodeFrame *f = &barcode_decoder.frame;
            barcode_char = (uint8_t)f->character;
            ++barcode_seq;
            (void)diagnostic_send(&(RobotDiagnostic){.kind = DIAG_BARCODE, .data.value = {
                f->character, f->direction, f->method, f->error, f->narrow16, f->wide16}});
        }
        line.barcode_char = barcode_char;
        line.barcode_seq = barcode_seq;
        (void)robot_publish_line(&line);
        /* Report bars in small batches and every frame at once. A full queue
         * keeps the cursor: retried next sample, nothing waits. */
        uint32_t unsent = barcode_decoder.bar_seq - decode_sent.bars;
        if (barcode_decoder.frame_seq != decode_sent.frames ||
            (barcode_decoder.ranking.valid && barcode_decoder.ranking.seq != decode_sent.guesses) ||
            unsent >= BARCODE_REPORT_BARS - 2u ||
            (unsent && sample_us - decode_last_flush >= BARCODE_DECODE_FLUSH_US)) {
            BarcodeDecodeBatch report;
            if (barcode_decode_pending(&barcode_decoder, &decode_sent, &report) &&
                telem_barcode_decode(&report)) {
                barcode_decode_sent(&decode_sent, &report);
                decode_last_flush = sample_us;
            }
        }
#if ROBOT_BARCODE_ADC_STREAM
        /* Raw values need no calibration; a full handover queue drops the
         * batch and counts it rather than delaying acquisition. */
        int32_t wheel_pos = (int32_t)((uint32_t)wheels.left_count + (uint32_t)wheels.right_count);
        if ((adc_ok ? barcode_adc_sample(&barcode_adc, line.raw[2], sample_us, wheel_pos,
                                         wheels.read_status == ENCODER_READ_OK)
                    : barcode_adc_break(&barcode_adc)) &&
            !telem_barcode_adc(&barcode_adc.ready))
            barcode_adc_lost(&barcode_adc);
#endif
        if (adc_ok && barcode_calibrated) {
            barcode_black = barcode_sensor_raw_is_black(line.raw[2], &barcode_thresholds,
                                                         barcode_black);
#if ROBOT_BARCODE_DEBUG
            /* Normalisation is diagnostic only; no division in normal sampling. */
            int level = ((int)line.raw[2] - white[2]) * 1000 / contrast;
            debug.level = level;
            debug.black_now = barcode_black;
            if (barcode.initialized && barcode.black != barcode_black)
                debug.edges++;
#endif
            barcode_capture_sample(&barcode, barcode_black, sample_us);
        } else {
            barcode_capture_break(&barcode);
#if ROBOT_BARCODE_DEBUG
            debug.level = 0;
#endif
        }
        /* Bounded, nonblocking hand-over. Keep unaccepted timings in the ring;
         * overflow is explicit in sequence numbers and the dropped counter. */
        if (barcode.count >= BARCODE_BATCH_RUNS ||
            sample_us - barcode_last_flush >= BARCODE_FLUSH_US) {
            BarcodeRunBatch batch;
            if (barcode_capture_peek(&barcode, &batch) && telem_barcode_runs(&batch)) {
                barcode_capture_consume(&barcode, batch.count);
                barcode_last_flush = sample_us;
            }
        }
#if ROBOT_BARCODE_DEBUG
        /* Independent of NAV and transitions: raw values always stay visible. */
        if (debug_first || sample_us - debug_last_status >= ROBOT_BARCODE_STATUS_MS * 1000u) {
            if (debug.samples == debug.adc_errors) debug.min_raw = 0;
            debug.kind = BARCODE_DEBUG_STATUS;
            telem_barcode_debug(&debug);
            debug_first = false;
            debug_last_status = sample_us;
            debug.samples = debug.adc_errors = 0;
            debug.min_raw = 4095;
            debug.max_raw = 0;
            debug.max_gap_us = 0;
        }
#endif
        runtime_end(&runtime_line, work_start, in_w(TIMER_TIMERAWL));
        robot_wait_period(start, ROBOT_LINE_PERIOD_MS, FALSE);
    }
}
