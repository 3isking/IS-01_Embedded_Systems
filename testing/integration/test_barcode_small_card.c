/* Regression for a narrow printed card: weak peaks can straddle grid cells. */
#include <assert.h>
#include <stddef.h>
#include <stdio.h>
#include "subsystem3/barcode_decode.h"

static const struct { uint32_t us; int pos; uint16_t raw; } scan[] = {
#include "fixtures/i_small_gp28.inc"
};

/* A 4% excursion on quiet paper is enough to nominate a bar, even when
 * the peak stays below calibrated white. It is never enough to emit a frame. */
static void test_resting_paper(void)
{
    for (int sign = -1; sign <= 1; sign += 2) {
        for (int rest = -80; rest <= 20; rest += 100) {
            BarcodeDecoder d;
            barcode_decode_init(&d, 2000, 2000 + sign * 1000);
            for (int i = 0; i < 1200; ++i) {
                int pulse = i >= 900 && i < 930 ? 40 : 0;
                int level = rest + pulse + i % 3 - 1;
                barcode_decode_sample(&d, (uint16_t)(2000 + sign * level), i * 2000u,
                                      i / 2, i - i / 2, true);
                if (i < 900) assert(d.bar_seq == 0);
            }
            assert(d.bar_seq == 1 && d.frame_seq == 0);
        }
    }
}

/* A physical speck in a wide space: process ADC and wheel positions, not
 * pre-labelled bars. The speck must remain visible in raw bar telemetry. */
static void test_extra_speck(void)
{
    const char runs[] = "010010100" "0" "100001001" "0" "010010100"; /* *A* */
    for (int rev = 0; rev <= 1; ++rev) {
        BarcodeDecoder d;
        barcode_decode_init(&d, 200, 3200);
        int x = 0;
        for (int j = -1; j <= 29; ++j) {
            int k = rev ? 28-j : j;
            int len = j < 0 || j == 29 ? 300 : runs[k] == '1' ? 90 : 30;
            for (int i = 0; i < len; ++i, ++x) {
                int raw = j >= 0 && j < 29 && !(j & 1) ? 3200 : 200;
                if (k == 15 && i >= 40 && i < 49) raw = 1000;
                barcode_decode_sample(&d, raw, 2000u*x, x/2, x-x/2, true);
            }
        }
        assert(d.bar_seq == 16 && d.frame_seq == 1);
        assert(d.frame.character == 'A' && d.frame.direction == (rev ? -1 : 1));
    }
}

static void test_reported_i_guess(void)
{
    const BarcodeBarReport bars[] = {{911,924,382},{958,999,850},{1035,1075,827},
        {1213,1224,177},{1298,1302,304},{1336,1341,329},{1369,1399,802},{1459,1464,202},
        {1495,1523,756},{1659,1665,246},{1700,1704,243},{1740,1769,779},{1800,1831,825},
        {1858,1863,363},{1910,1935,548},{1970,1987,478},{1995,2014,518}};
    BarcodeDecoder d;
    barcode_decode_init(&d, 210, 3300);
    for (unsigned i=0; i<sizeof(bars)/sizeof(*bars); ++i) bd_rank_add(&d.ranking,bars[i]);
    for (int i=0; i<32; ++i) bd_rank_tick(&d.ranking,3000);
    BarcodeDecodeCursor sent={0}; BarcodeDecodeBatch b;
    assert(barcode_decode_pending(&d,&sent,&b) && b.has_guess && !b.has_frame);
    assert(b.guess.letter=='I' && b.guess.direction==-1 && b.guess.delta>0);
    barcode_decode_sent(&sent,&b);
    assert(!barcode_decode_pending(&d,&sent,&b));
    barcode_decode_break(&d);
    assert(!d.ranking.valid && !d.ranking.count);
}

static void test_optical_separator(void)
{
    static const struct { uint32_t us; int pos; uint16_t raw; } pass[] = {
#include "fixtures/i_separator_gp28.inc"
    };
    for (int mode=0; mode<4; ++mode) {
        BarcodeDecoder d;
        barcode_decode_init(&d,210,3300);
        for (size_t i=0; i<sizeof(pass)/sizeof(*pass); ++i) {
            int x=mode==1 ? 0 : pass[i].pos; /* time alone isn't wheel travel */
            uint16_t raw=pass[i].raw;
            if (mode==2 && x>=1080 && x<=1099) raw=180; /* missing ink in a star */
            bool valid=mode!=3 || x<1370 || x>1382; /* break across payload */
            barcode_decode_sample(&d,raw,pass[i].us+UINT32_MAX-1800000u,x/2,x-x/2,valid);
        }
        if (!mode) {
            assert(d.frame_seq==1 && d.frame.character=='I' && d.frame.direction==-1);
            assert(d.frame.method==BARCODE_FIT_PULSE);
        } else assert(!d.frame_seq);
    }
    for (int letter=0; letter<26; ++letter) for (int rev=0; rev<2; ++rev) {
        uint32_t masks[2]; bd_masks(letter,&masks[0],&masks[1]);
        for (int skip=5; skip<=10; skip+=5) {
            BarcodeDecoder d; barcode_decode_init(&d,210,3300);
            uint32_t t=200000; d.swing=30;
            for (int j=0; j<16; ++j) {
                int k=j-(j>skip);
                bool ink=j!=skip && (masks[rev] & (1u<<(2*k)));
                uint32_t end=t+(j==skip ? 6000 : ink ? 86000 : 18000);
                d.pulse.p[j]=(BdPulse){t,end,(int)(t/1500),(int)(end/1500),ink ? 850 : 250};
                t=end+(j!=skip && (masks[rev] & (2u<<(2*k))) ? 136000 : 64000);
            }
            BarcodeFrame f; uint32_t qt; int32_t qp;
            assert(bd_pulse_fit(&d,skip,&f,&qt,&qp) && f.character=='A'+letter && f.direction==(rev ? -1 : 1));
        }
    }
}

/* Across the alphabet, vary the card/time scale, wheel travel and where a
 * short extra pulse lands. Mirror near-ties either side of the wide duration.
 * Every candidate goes through the same ambiguity veto as the live fallback. */
static void test_timing_variation(void)
{
    int recovered=0, ambiguous=0, rejected=0;
    for (int ch=0; ch<26; ++ch) for (int rev=0; rev<2; ++rev)
    for (int alignment=0; alignment<5; ++alignment) for (int scale=1; scale<=3; ++scale)
    for (int damage=0; damage<=3; ++damage) {
        int skip=alignment ? (alignment-1)*5 : -1;
        uint32_t masks[2]; bd_masks(ch,&masks[0],&masks[1]);
        uint32_t mask=masks[rev], t=600000; int pos=600, ties=0, warped=0;
        BarcodeDecoder d; barcode_decode_init(&d,210,3300); d.swing=30;
        for (int j=0; j<15+(skip>=0); ++j) {
            int k=j-(skip>=0 && j>skip);
            bool ink=j!=skip && (mask & (1u<<(2*k)));
            uint32_t w=j==skip ? 28 : ink ? 96 : 22;
            int peak=ink ? 840 : 330;
            if (j!=skip && !ink && ties<(damage==1 ? 2 : 1)) {
                w=rev ? 98 : 94; peak=damage==2 ? 830 : 610; ++ties;
            }
            uint32_t g=j!=skip && (mask & (2u<<(2*k))) ? 144 : 64;
            if (damage==3 && k<4) g=64; /* missing wide space in a star */
            if (j!=skip && k%5!=4 && k/5==warped && warped<2 && g==64) {
                g=238; ++warped;
            }
            /* Modest variation within a pass as well as between passes. */
            w=w*(980+(j*17+ch)%40)*scale; g=g*(975+(j*11+ch)%50)*scale;
            int wheel_rate=k<9 ? 1200 : 2300;
            d.pulse.p[j]=(BdPulse){t,t+w,pos,pos+(int)(w/wheel_rate),peak};
            pos+=(int)((w+g)/wheel_rate); t+=w+g;
        }
        bool unique=true;
        if (skip<0) unique=bd_pulse_consensus(&d,-1);
        else for (int omit=0; omit<=15; omit+=5) if (!bd_pulse_consensus(&d,omit)) unique=false;
        if (damage) {
            assert(!unique || !d.pulse.pending); ++rejected;
        } else if (!unique) {
            /* A separator pulse can be indistinguishable from the adjacent
             * symbol's narrow ink. Two different legal readings must abstain. */
            assert(skip==5 || skip==10); ++ambiguous;
        } else {
            assert(d.pulse.pending && d.pulse.candidate.character=='A'+ch &&
                   d.pulse.candidate.direction==(rev ? -1 : 1));
            ++recovered;
        }
    }
    assert(recovered>=9*(recovered+ambiguous)/10);
    printf("Pulse variations: %d correct, %d ambiguous, %d damaged rejected\n",recovered,ambiguous,rejected);
}

static void test_duration_tie_capture(void)
{
    static const struct { uint32_t us; int pos; uint16_t raw; } pass[] = {
#include "fixtures/i_duration_tie_gp28.inc"
    };
    for (int speed=3; speed<=5; ++speed) for (int polarity=0; polarity<=1; ++polarity) {
        BarcodeDecoder d;
        barcode_decode_init(&d,polarity ? 3885 : 210,polarity ? 795 : 3300);
        for (size_t i=0; i<sizeof(pass)/sizeof(*pass); ++i) {
            int x=pass[i].pos;
            uint16_t raw=polarity ? 4095-pass[i].raw : pass[i].raw;
            barcode_decode_sample(&d,raw,pass[i].us*speed/4,x/2,x-x/2,true);
        }
        assert(d.frame_seq==1 && d.frame.character=='I' && d.frame.direction==-1);
        assert(d.frame.method==BARCODE_FIT_PULSE);
    }
}

int main(void)
{
    test_duration_tie_capture();
    test_timing_variation();
    test_optical_separator();
    test_reported_i_guess();
    test_extra_speck();
    test_resting_paper();
    for (int phase = 0; phase < BARCODE_GRID_POS; ++phase) for (int mode = 0; mode < 4; ++mode) {
        BarcodeDecoder d;
        barcode_decode_init(&d, 210, 3300);
        for (size_t i = 0; i < sizeof(scan)/sizeof(scan[0]); ++i) {
            int pos = scan[i].pos;
            if (!d.tracking && pos % BARCODE_GRID_POS != phase) continue;
            uint16_t raw = scan[i].raw;
            if (mode == 1 && pos >= 1476 && pos <= 1483) raw = 182; /* missing bar */
            if (mode == 2 && pos > 1350) pos += (pos < 1410 ? pos-1350 : 60); /* unbounded gap */
            if (mode == 3 && pos > 1139) pos += (pos < 1159 ? pos-1139 : 20); /* distort a star too */
            barcode_decode_sample(&d, raw, scan[i].us + 4000, pos/2, pos-pos/2, true);
        }
        if (!mode) {
            assert(d.bar_seq == 15 && d.frame_seq == 1);
            assert(d.frame.character == 'I' && d.frame.direction == -1);
        } else assert(!d.frame_seq);
    }
    puts("Small I: correct reverse frame; missing bar, excessive gap and damaged star rejected.");
    return 0;
}
