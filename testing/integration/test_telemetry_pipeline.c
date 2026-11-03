#include "telemetry_test_support.h"
#include "../../app_program/subsystem1/telemetry.c"

int main(void)
{
    assert(telemetry_init() == E_OK);
    char packet[TELEM_JSON_MAX];
    assert(telem_net_status_json(packet, sizeof(packet)) == 0);
    telem_net_connected(1);
    assert(network_updates == 0); /* network callback never locks RobotState */
    clock_ms = 200;
    telem_log(TELEM_SRC_BARCODE, TELEM_EVT_BARCODE, 3);
    telem_net_prepare();
    assert(network_updates == 1 && snapshot_calls == 1);
    unsigned formatted = formatting_calls;
    assert(telem_net_status_json(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"t\":200"));
    assert(strstr(packet, ROBOT_ENCODER_FEEDBACK_ENABLE ?
                  "\"encoder_fb\":1" : "\"encoder_fb\":0"));
    assert(telem_net_event_json(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"evt\":\"barcode\""));
    assert(formatting_calls == formatted); /* consumers only copy */
    assert(telem_net_event_json(packet, sizeof(packet)) == 0);
    assert(telem_net_status_json(packet, sizeof(packet)) == 0);
    assert(telem_net_status_json(packet, 1) == 0);

    /* Never back up old status under a stalled network. */
    for (unsigned i = 2; i <= 100; ++i) {
        clock_ms = i * 200u;
        telem_net_prepare();
        assert(queues[mbf_status_packet].count == 1);
    }
    assert(telem_net_status_json(packet, sizeof(packet)) > 0);
    assert(strstr(packet, "\"t\":20000"));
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
