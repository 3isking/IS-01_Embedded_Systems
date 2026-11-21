#include "telemetry_test_support.h"
const char *us_err_str(ER error) { (void)error; return "error"; }
#include "../../app_program/subsystem1/diagnostics.c"

int main(void)
{
    assert(diagnostics_init() == E_OK);
    assert(diagnostics_start() == E_OK);
    RobotDiagnostic routine = {.kind = DIAG_ODO};
    RobotDiagnostic result = {.kind = DIAG_BARCODE, .data.value = {'F', -1, 1, 123, 700, 1750}};
    unsigned before = formatting_calls;
    for (unsigned i = 0; i < 1000; ++i)
        assert(diagnostic_send(&routine) == (i < 4));
    assert(formatting_calls == before);
    assert(queues[routine_queue].count == 4 && dropped == 996);
    assert(diagnostic_send(&result)); /* independent of full routine queue */
    assert(queues[important_queue].count == 1 && dropped == 996);
    RobotDiagnostic received;
    assert(tk_rcv_mbf(important_queue, &received, TMO_POL) == sizeof(received));
    assert(received.data.value[0] == 'F' && received.data.value[5] == 1750);
    print_record(&received);
    assert(formatting_calls == before + 1);
    for (unsigned i = 0; i < 100; ++i) diagnostic_send(&result);
    assert(queues[important_queue].count == 8 && dropped == 1088);
    puts("Diagnostic queues passed (no producer formatting, bounded overflow, result isolation).");
    return 0;
}
