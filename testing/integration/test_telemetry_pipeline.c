#include "telemetry_test_support.h"
#include "../../app_program/subsystem1/telemetry.c"
/* Run both real initializers against the same kernel object table, as at boot. */
const char *us_err_str(ER error) { (void)error; return "error"; }
#define dropped diagnostics_dropped
#include "../../app_program/subsystem1/diagnostics.c"
#undef dropped

int main(void)
{
    assert(telemetry_init() == E_OK);
    assert(diagnostics_init() == E_OK); /* subsystem5_init must succeed before motor startup */
    char packet[TELEM_JSON_MAX];
    /* Full-sized debug records and ramp reports must have live queues. */
    BarcodeDebug debug = {.kind = BARCODE_DEBUG_STATUS, .raw = 1234};
    telem_barcode_debug(&debug);
    assert(queues[mbf_barcode_debug].count == 1);
    telem_barcode_debug_drain();
    assert(queues[mbf_barcode_debug].count == 0);
    telem_ramp_complete(42, 0);
    telem_ramp_fault(1, 1000, 20, 0);
    telem_ramp_recovered();
    telem_ramp_unavailable(0, 1, 0, 0, 1000, 0, 1, 0);
    assert(queues[mbf_ramp].count == 4);
    telem_ramp_drain();
    assert(queues[mbf_ramp].count == 0);
    /* Raw timings survive debug queue overload; no decoder/classifier runs. */
    for (unsigned i = 0; i < 40; ++i) telem_barcode_debug(&debug);
    assert(barcode_debug_dropped > 0);
    BarcodeRunBatch batch = {.stream = UINT32_MAX, .first = UINT32_MAX,
        .dropped = UINT32_MAX, .time_us = UINT32_MAX,
        .black_bits = 0x555, .count = BARCODE_BATCH_RUNS};
    for (unsigned i = 0; i < BARCODE_BATCH_RUNS; ++i) batch.width_us[i] = UINT32_MAX;
    assert(telem_barcode_runs(&batch));
    assert(telem_net_barcode(packet, sizeof(packet)) == 0); /* formatting later */
    assert(telem_net_status_json(packet, sizeof(packet)) == 0);
    telem_net_connected(1);
    assert(network_updates == 0); /* network callback never locks RobotState */
    clock_ms = 200;
    test_snapshot.line.barcode_char = 'L';
    test_snapshot.motor.route = (RobotRouteStatus){'L', ROUTE_LEFT, ROUTE_WAIT};
    telem_log(TELEM_SRC_BARCODE, TELEM_EVT_BARCODE, 3);
    telem_net_prepare();
    assert(network_updates == 1 && snapshot_calls == 1);
    unsigned formatted = formatting_calls;
    assert(telem_net_barcode(packet, 1) == 0);
    int raw_len = telem_net_barcode(packet, sizeof(packet));
    assert(raw_len > 0 && raw_len < TELEM_BARCODE_JSON_MAX);
    assert(packet[raw_len] == 0 && strstr(packet, "\"seq\":4294967295"));
    assert(strstr(packet, "\"black\":1365,\"us\":[4294967295,4294967295"));
    assert(!strstr(packet, "SHORT") && !strstr(packet, "LONG"));
    assert(telem_net_barcode(packet, sizeof(packet)) == 0);
    assert(telem_net_status_json(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"t\":200"));
    assert(strstr(packet, "\"width_cm\":-1,\"clipped\":0"));
    assert(strstr(packet, "\"route\":[76,76,1,1]}") && !strstr(packet, "manual"));
    assert(strstr(packet, ROBOT_ENCODER_FEEDBACK_ENABLE ?
                  "\"encoder_fb\":1" : "\"encoder_fb\":0"));
    assert(telem_net_event_json(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"evt\":\"barcode\""));
    assert(formatting_calls == formatted); /* consumers only copy */
    assert(telem_net_event_json(packet, sizeof(packet)) == 0);
    assert(telem_net_status_json(packet, sizeof(packet)) == 0);
    assert(telem_net_status_json(packet, 1) == 0);

    test_snapshot.obstacle = (RobotObstacle){.width_cm = 21, .measured_width_cm = 18, .width_clipped = true};
    /* Never back up old status under a stalled network. */
    for (unsigned i = 2; i <= 100; ++i) {
        clock_ms = i * 200u;
        telem_net_prepare();
        assert(queues[mbf_status_packet].count == 1);
    }
    assert(telem_net_status_json(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"t\":20000"));
    assert(strstr(packet, "\"width_cm\":18,\"clipped\":1"));
    assert(network_updates == 1); /* no periodic unchanged-state mutex traffic */
    clock_ms += 1;
    telem_net_prepare();
    assert(telem_net_status_json(packet, sizeof(packet)) == 0); /* rate cap */

    /* Bounded producer overload counts drops, never waits. */
    for (unsigned i = 0; i < 1000; ++i)
        telem_log(TELEM_SRC_NAV, TELEM_EVT_STATE, 2);
    assert(dropped > 0 && queues[mbf_telem].count == TELEM_EVT_SLOTS);
    for (unsigned i = 0; i < 30; ++i) {
        clock_ms += 200;
        telem_net_prepare();
    }
    assert(queues[mbf_event_packet].used <= queues[mbf_event_packet].cap);
    assert(dropped > 900);
    telem_net_publish_failed();
    assert(publish_errors == 1);

    /* Formatter packet-queue backpressure retains every raw batch in order. */
    batch.count = 1;
    for (unsigned i = 0; i < 16; ++i) {
        batch.first = i;
        assert(telem_barcode_runs(&batch));
    }
    assert(!telem_barcode_runs(&batch)); /* no blocking, caller retains timings */
    for (unsigned i = 0; i < 8; ++i) {
        clock_ms += 200;
        telem_net_prepare();
    }
    for (unsigned i = 0; i < 16; ++i) {
        clock_ms += 200;
        telem_net_prepare();
        assert(telem_net_barcode(packet, sizeof(packet)) > 0);
        char seq_text[32];
        snprintf(seq_text, sizeof(seq_text), "\"seq\":%u,", i);
        assert(strstr(packet, seq_text));
    }
    assert(telem_net_barcode(packet, sizeof(packet)) == 0);

    /* Raw ADC batches: hex JSON at maximum field widths, formatted later. */
    BarcodeAdcBatch adc = {.stream = UINT32_MAX, .first = UINT32_MAX, .dropped = UINT32_MAX,
        .time_us = UINT32_MAX, .pos0 = INT32_MIN, .white = 65535, .black = 65535,
        .count = BARCODE_ADC_BATCH, .pos_ok = 1};
    for (unsigned i = 0; i < BARCODE_ADC_BATCH; ++i) {
        adc.raw[i] = 0xFFFF; /* formatter masks to 12 bits */
        adc.dt[i] = 255;
        adc.dp[i] = -128;
    }
    adc.raw[0] = 0xABC;
    adc.dt[0] = 0;
    adc.dp[0] = 0;
    adc.dp[1] = 127;
    assert(telem_barcode_adc(&adc));
    assert(telem_net_barcode_adc(packet, sizeof(packet)) == 0);
    clock_ms += 200;
    telem_net_prepare();
    assert(telem_net_barcode_adc(packet, 1) == 0);
    int adc_len = telem_net_barcode_adc(packet, sizeof(packet));
    assert(adc_len > 0 && adc_len < TELEM_BARCODE_ADC_JSON_MAX && packet[adc_len] == 0);
    assert(strstr(packet, "{\"v\":2,\"stream\":4294967295,\"seq\":4294967295,"));
    assert(strstr(packet, "\"tick_us\":50,\"w\":65535,\"b\":65535,\"p0\":-2147483648,\"pv\":1,"
                          "\"raw\":\"abcfff"));
    const char *hex = strstr(packet, "\"raw\":\"") + 7;
    assert(strchr(hex, '"') - hex == 3 * (int)BARCODE_ADC_BATCH);
    hex = strstr(packet, "\"dt\":\"00ffff");
    assert(hex && strchr(hex + 6, '"') - (hex + 6) == 2 * (int)BARCODE_ADC_BATCH);
    hex = strstr(packet, "\"dp\":\"007f8080");   /* two's complement: 0, +127, -128 */
    assert(hex && strchr(hex + 6, '"') - (hex + 6) == 2 * (int)BARCODE_ADC_BATCH);
    assert(strcmp(packet + adc_len - 2, "\"}") == 0);
    printf("Raw ADC JSON at maximum widths: %d of %d bytes\n", adc_len, TELEM_BARCODE_ADC_JSON_MAX);
    assert(telem_net_barcode_adc(packet, sizeof(packet)) == 0);
    adc.count = 0;
    assert(!telem_barcode_adc(&adc));
    /* While MQTT is still joining, nothing is formatted and 20 s of full
     * batches queue up (the robot took ~16 s to connect); then refusal
     * without waiting. */
    _Static_assert(TELEM_BARCODE_ADC_QUEUE * BARCODE_ADC_BATCH * 4u >= 20000u,
                   "raw ADC queue must cover a ~16 s WiFi join at 250 Hz");
    telem_net_connected(0);
    adc.count = BARCODE_ADC_BATCH;
    for (unsigned i = 0; i < TELEM_BARCODE_ADC_QUEUE; ++i) {
        adc.first = i;
        assert(telem_barcode_adc(&adc));
        if (i % 5 == 4) {                   /* 5 batches per second */
            clock_ms += 200;
            telem_net_prepare();
        }
    }
    assert(!telem_barcode_adc(&adc));
    assert(queues[mbf_barcode_adc_packet].count == 0);
    /* Connected: oldest first, TELEM_BARCODE_ADC_PER_TICK per tick, in order. */
    telem_net_connected(1);
    for (unsigned i = 0; i < TELEM_BARCODE_ADC_QUEUE; ) {
        clock_ms += 200;
        telem_net_prepare();
        for (unsigned j = 0; j < TELEM_BARCODE_ADC_PER_TICK && i < TELEM_BARCODE_ADC_QUEUE; ++j, ++i) {
            assert(telem_net_barcode_adc(packet, sizeof(packet)) > 0);
            char seq_text[32];
            snprintf(seq_text, sizeof(seq_text), "\"seq\":%u,", i);
            assert(strstr(packet, seq_text));
        }
        assert(telem_net_barcode_adc(packet, sizeof(packet)) == 0);
    }
    /* Short batches: exact hex, in order. */
    adc.count = 1;
    for (unsigned i = 0; i < TELEM_BARCODE_ADC_PER_TICK; ++i) {
        adc.first = 1000u + i;
        assert(telem_barcode_adc(&adc));
    }
    clock_ms += 200;
    telem_net_prepare();
    for (unsigned i = 0; i < TELEM_BARCODE_ADC_PER_TICK; ++i) {
        assert(telem_net_barcode_adc(packet, sizeof(packet)) > 0);
        char seq_text[32];
        snprintf(seq_text, sizeof(seq_text), "\"seq\":%u,", 1000u + i);
        assert(strstr(packet, seq_text) &&
               strstr(packet, "\"raw\":\"abc\",\"dt\":\"00\",\"dp\":\"00\"}"));
    }
    assert(telem_net_barcode_adc(packet, sizeof(packet)) == 0);

    /* The robot's decoder results: every field at its widest, formatted by
     * the low-priority task only, consumed as one ready packet. */
    BarcodeDecodeBatch decode = {.stream = UINT32_MAX, .first = UINT32_MAX, .lost = UINT32_MAX,
        .frame_seq = UINT32_MAX, .swing = INT16_MIN, .count = BARCODE_REPORT_BARS, .has_frame = 1,
        .frame = {INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN, UINT16_MAX, 'R', -1, BARCODE_FIT_PEAKS}};
    for (unsigned i = 0; i < BARCODE_REPORT_BARS; ++i)
        decode.bars[i] = (BarcodeBarReport){INT32_MIN, INT32_MIN, INT16_MIN};
    assert(telem_barcode_decode(&decode));
    assert(telem_net_barcode_decode(packet, sizeof(packet)) == 0); /* formatting later */
    formatted = formatting_calls;
    clock_ms += 200;
    telem_net_prepare();
    assert(formatting_calls > formatted);
    formatted = formatting_calls;
    assert(telem_net_barcode_decode(packet, 1) == 0);
    int decode_len = telem_net_barcode_decode(packet, sizeof(packet));
    assert(formatting_calls == formatted); /* the network owner only copies */
    assert(decode_len > 0 && decode_len < TELEM_BARCODE_DECODE_JSON_MAX && packet[decode_len] == 0);
    assert(strstr(packet, "{\"v\":1,\"stream\":4294967295,\"seq\":4294967295,\"lost\":4294967295,"
                          "\"swing\":-32768,\"bars\":[[-2147483648,-2147483648,-32768],"));
    assert(strstr(packet, "\"frame\":{\"seq\":4294967295,\"char\":\"R\",\"dir\":-1,\"fit\":\"peaks\","
                          "\"err\":65535,\"narrow16\":-2147483648,"));
    assert(strcmp(packet + decode_len - 2, "}}") == 0);
    assert(decode_len == 85 + 33 * BARCODE_REPORT_BARS - 1 + 1 + 155 + 1); /* the bound in telemetry.c */
    printf("Decoder JSON at maximum widths: %d of %d bytes\n", decode_len, TELEM_BARCODE_DECODE_JSON_MAX);
    /* Bars only, and a frame only; nothing to send is refused. */
    decode = (BarcodeDecodeBatch){.first = 7, .count = 1, .bars = {{100, 140, 512}}};
    assert(telem_barcode_decode(&decode));
    decode = (BarcodeDecodeBatch){.first = 8, .has_frame = 1, .frame_seq = 1,
        .frame = {10, 900, 600, 1500, 120, 'L', 1, BARCODE_FIT_EDGES}};
    assert(telem_barcode_decode(&decode));
    decode = (BarcodeDecodeBatch){0};
    assert(!telem_barcode_decode(&decode));
    clock_ms += 200;
    telem_net_prepare();
    assert(telem_net_barcode_decode(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"seq\":7,") && strstr(packet, "\"bars\":[[100,140,512]]}") &&
           !strstr(packet, "frame"));
    assert(telem_net_barcode_decode(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"bars\":[],\"frame\":{\"seq\":1,\"char\":\"L\",\"dir\":1,\"fit\":\"edges\","
                          "\"err\":120,\"narrow16\":600,\"wide16\":1500,\"start\":10,\"end\":900}}"));
    assert(telem_net_barcode_decode(packet, sizeof(packet)) == 0);
    decode = (BarcodeDecodeBatch){.has_guess = true, .guess = {'I','Z',-1,563,22}};
    assert(telem_barcode_decode(&decode));
    clock_ms += 200;
    telem_net_prepare();
    assert(telem_net_barcode_decode(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"bars\":[],\"guess\":{\"char\":\"I\",\"dir\":-1,\"cost\":563,\"runner\":\"Z\",\"delta\":22}}"));
    /* A stalled formatter: the queue fills, then refuses without waiting. */
    decode = (BarcodeDecodeBatch){.count = 1};
    unsigned accepted = 0;
    while (telem_barcode_decode(&decode)) ++accepted;
    assert(accepted == 16);

    /* Disconnect does no formatting; failed state publication is retried. */
    telem_net_connected(0);
    network_fails = TRUE;
    formatted = formatting_calls;
    telem_net_prepare();
    assert(formatting_calls == formatted);
    unsigned attempts = network_updates;
    network_fails = FALSE;
    telem_net_prepare();
    assert(network_updates == attempts + 1);
    assert(test_snapshot.faults & ROBOT_FAULT_NETWORK);
    telem_net_prepare();
    assert(network_updates == attempts + 1);

    /* Snapshot failure cannot publish invented fresh data. */
    telem_net_connected(1);
    snapshot_fails = TRUE;
    clock_ms += 200;
    telem_net_prepare();
    assert(telem_net_status_json(packet, sizeof(packet)) == 0);
    puts("Telemetry pipeline passed (prepared JSON, latest status, overload, transitions, timestamps).");
    return 0;
}
