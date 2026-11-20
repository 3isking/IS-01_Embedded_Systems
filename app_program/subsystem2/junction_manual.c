#include "../robot_config.h"
#if ROBOT_MANUAL_JUNCTION_AVAILABLE
#include "../app.h"
#include "../robot_state.h"
#include "junction_manual.h"

static volatile uint32_t rx_session; /* single MQTT-task writer, aligned word */
static ID mailbox;

int junction_manual_init(void)
{
    T_CMBF mbf = {.mbfatr = TA_TFIFO, .maxmsz = sizeof(JunctionRequest),
                 .bufsz = sizeof(JunctionRequest) + 4u}; /* one record + kernel header */
    mailbox = tk_cre_mbf(&mbf);
    return mailbox < E_OK ? mailbox : E_OK;
}

void junction_manual_set_session(uint32_t session) { rx_session = session; }
uint32_t junction_manual_session(void) { return rx_session; }

static bool hex_word(const uint8_t *in, uint32_t *out)
{
    uint32_t value = 0;
    for (unsigned i = 0; i < 8; ++i) {
        unsigned c = in[i];
        unsigned nibble;
        if (c >= '0' && c <= '9') nibble = c - '0';
        else if (c >= 'a' && c <= 'f') nibble = c - 'a' + 10;
        else return false;
        value = (value << 4) | nibble;
    }
    *out = value;
    return true;
}

void junction_manual_receive(const uint8_t *data)
{
    JunctionRequest request = {0};
    if (mailbox <= 0 || !rx_session || !hex_word(data, &request.session) ||
        request.session != rx_session || !hex_word(data + 8, &request.stamp) ||
        robot_now_ms() - request.stamp > JUNCTION_MANUAL_FRESH_MS ||
        !hex_word(data + 16, &request.id) || !request.id || data[24] < '0' || data[24] > '4')
        return;
    request.action = data[24] - '0';
    /* Never wait in a network callback; discard when the single slot is busy. */
    (void)tk_snd_mbf(mailbox, &request, sizeof(request), TMO_POL);
}

JunctionRequest junction_manual_take(void)
{
    JunctionRequest request = {0};
    if (mailbox <= 0 || tk_rcv_mbf(mailbox, &request, TMO_POL) != (INT)sizeof(request))
        return (JunctionRequest){0};
    return request;
}
#endif
