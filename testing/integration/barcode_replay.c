/* Host adapter: replay exported ADC samples through the firmware, not a second decoder. */
#include <inttypes.h>
#include <stdio.h>
#include "subsystem3/barcode_decode.h"

int main(void)
{
    unsigned white, black, raw;
    uint32_t t;
    int32_t pos;
    if (scanf("%u%u", &white, &black) != 2) return 1;
    BarcodeDecoder d;
    barcode_decode_init(&d, white, black);
    while (scanf("%" SCNu32 "%" SCNd32 "%u", &t, &pos, &raw) == 3) {
        uint32_t first = d.bar_seq, guesses = d.ranking.seq;
        /* Only the summed wheel position is available in the export. */
        if (barcode_decode_sample(&d, raw, t, pos/2, pos-pos/2, true))
            printf("frame %c %d\n", d.frame.character, d.frame.direction);
        if (d.ranking.seq != guesses) {
            BarcodeGuess g = d.ranking.result;
            printf("guess %c %d %u runner %c delta %u\n", g.letter, g.direction,
                   (unsigned)g.cost, g.runner, (unsigned)g.delta);
        }
        while (first != d.bar_seq) {
            BarcodeBarReport b = d.report[first++ % BARCODE_REPORT_BARS];
            printf("bar %" PRId32 " %" PRId32 " %d\n", b.start, b.end, b.peak);
        }
    }
    return feof(stdin) ? 0 : 1;
}
