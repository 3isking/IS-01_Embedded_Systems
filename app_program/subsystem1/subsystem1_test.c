#include "subsystem1.h"
#include "telemetry.h"
#include "telemetry_net.h"
#include "../test_report.h"

#if APP_TEST
EXPORT void subsystem1_test(void)
{
    char json[TELEM_JSON_MAX];
    TEST_INIT();
    TEST_CHECK("S1-T01", telem_net_status_json(json, sizeof(json)) > 0 &&
               json[0] == '{', "telemetry status snapshot formats");
    TEST_CHECK("S1-T02", telem_net_status_json(json, 32) == 0,
               "telemetry rejects an undersized buffer");
    telem_log(TELEM_SRC_NAV, TELEM_EVT_STATE, 123);
    TEST_CHECK("S1-T03", telem_net_event_json(json, sizeof(json)) > 0,
               "telemetry event queue delivers a bounded event");
    TEST_SUMMARY("subsystem1");
}
#endif
