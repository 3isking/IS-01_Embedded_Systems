#include "telemetry_test_support.h"
#include "../../app_program/subsystem2/junction_manual.c"
#include "subsystem2/junction_route.h"

static void receive(const char *data) { junction_manual_receive((const uint8_t *)data); }

static void test_input(void)
{
    assert(junction_manual_init() == E_OK);
    clock_ms = 0x100;
    receive("000000ad000000f0000000261");
    assert(!junction_manual_take().id); /* no subscription */
    junction_manual_set_session(0xad);
    receive("000000ae000000f0000000261"); /* different subscription */
    receive("000000ad00000101000000261"); /* future timestamp */
    receive("000000ad000000f0000000265"); /* invalid action */
    receive("000000ad000000f00000000g1"); /* invalid hex */
    assert(!junction_manual_take().id);
    clock_ms += JUNCTION_MANUAL_FRESH_MS;
    receive("000000ad000000f0000000261"); /* old timestamp */
    assert(!junction_manual_take().id);
    clock_ms = 0x100;
    receive("000000ad000000f0000000261");
    receive("000000ad000000f0000000272"); /* bounded to one request */
    JunctionRequest request = junction_manual_take();
    assert(request.id == 0x26 && request.action == ROUTE_LEFT && request.stamp == 0xf0);
    assert(!junction_manual_take().id);
}

static const RobotWheels wheels = {.valid = true};
static RobotSnapshot ready(void)
{
    return (RobotSnapshot){.line = {.state = ROBOT_LINE_FOUND}, .manual_session = 1,
                           .range = {.state = ROBOT_RANGE_CLEAR, .distance_cm = 100}};
}
static RobotDecision advance(RobotControl *c, RobotSnapshot *s, uint32_t now, bool enabled)
{
    s->line.timestamp_ms = s->range.timestamp_ms = now;
    RobotDecision decision = robot_control_with_wheels(c, s, now, enabled, &wheels);
    s->manual_request = (JunctionRequest){0}; /* receive once, as the motor task does */
    return decision;
}
static RobotDecision send(RobotControl *c, RobotSnapshot *s, uint32_t now,
                          unsigned id, uint8_t action, bool enabled)
{
    s->manual_request = (JunctionRequest){s->manual_session, now, id, action};
    return advance(c, s, now, enabled);
}

static void test_policy(void)
{
    RobotControl c = {.started = true};
    RobotSnapshot s = ready();
    c.route.status = (RobotRouteStatus){'L', ROUTE_LEFT, ROUTE_WAIT};
    RobotDecision d = send(&c, &s, 1000, 1, ROUTE_RIGHT, true);
    assert(d.mode == ROBOT_FOLLOWING && d.left_duty > 0 && d.right_duty > 0);
    assert(c.route.status.stage == ROUTE_WAIT && c.route.status.character == 0 &&
           c.route.status.action == ROUTE_RIGHT && c.route.manual_result == MANUAL_QUEUED);
    assert(send(&c, &s, 1001, 2, ROUTE_AROUND, true).mode == ROBOT_FOLLOWING);
    s.manual_request = (JunctionRequest){1, 1000, 1, ROUTE_RIGHT}; /* replay cannot replace */
    advance(&c, &s, 1010, true);
    assert(c.route.status.action == ROUTE_AROUND && c.route.manual_id == 2);
    send(&c, &s, 1011, 3, ROUTE_NONE, true);
    assert(c.route.status.stage == ROUTE_IDLE && c.route.manual_result == MANUAL_CLEARED);

    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.junction_recent = true;
    d = send(&c, &s, 1040, 4, ROUTE_RIGHT, true);
    assert(d.mode == ROBOT_JUNCTION && c.route.status.stage == ROUTE_ENTER &&
           c.route.status.action == ROBOT_JUNCTION_DEFAULT_ACTION && c.route.manual_result == MANUAL_REJECTED);
    c = (RobotControl){.started = true}; /* separate approach with an explicit instruction */
    s.line.state = ROBOT_LINE_FOUND;
    s.line.junction_recent = false;
    advance(&c, &s, 1050, true);
    send(&c, &s, 1150, 5, ROUTE_LEFT, true);
    s.line.state = ROBOT_LINE_AMBIGUOUS;
    s.line.junction_recent = true;
    uint32_t confirmed = 1160;
    d = advance(&c, &s, confirmed, true);
    assert(d.mode == ROBOT_JUNCTION && c.route.status.stage == ROUTE_ENTER);
    s.line.state = ROBOT_LINE_FOUND;
    d = send(&c, &s, confirmed + 10, 6, ROUTE_RIGHT, true);
    assert(d.mode == ROBOT_JUNCTION && c.route.status.action == ROUTE_LEFT &&
           c.route.manual_result == MANUAL_REJECTED);
    s.range.state = ROBOT_RANGE_BLOCKED;
    d = advance(&c, &s, confirmed + 20, true);
    assert(d.mode == ROBOT_OBSTACLE_HOLD && !d.left_duty && !d.right_duty &&
           c.route.status.stage == ROUTE_ABORTED);

    c = (RobotControl){.started = true};
    s = ready();
    d = send(&c, &s, 1400, 10, ROUTE_FORWARD, false);
    assert(d.mode == ROBOT_DISARMED && !d.left_duty && !d.right_duty &&
           c.route.manual_result == MANUAL_REJECTED && c.route.status.stage == ROUTE_IDLE);
    send(&c, &s, 1410, 11, ROUTE_FORWARD, true);
    s.manual_session = 0;
    advance(&c, &s, 1420, true);
    assert(c.route.status.stage == ROUTE_IDLE && c.route.manual_result == MANUAL_NO_RESULT);
    s.manual_session = 2;
    s.manual_request = (JunctionRequest){1, 1420, 11, ROUTE_FORWARD}; /* previous session */
    advance(&c, &s, 1430, true);
    assert(c.route.status.stage == ROUTE_IDLE);
    send(&c, &s, 1440, 12, ROUTE_FORWARD, true);
    advance(&c, &s, 1440 + ROBOT_MANUAL_ROUTE_MAX_MS, true);
    assert(c.route.status.stage == ROUTE_IDLE); /* expires when no junction arrives */
}

int main(void)
{
    test_input();
    test_policy();
    puts("Manual junction input passed (session, freshness, replay, override, clear, stops, expiry).");
}
