#ifndef BARCODE_PULSE_H
#define BARCODE_PULSE_H
/* Private fallback for 15 or 16 optical pulses. A varying wheel sum can compress
 * the stop star even when the six wide ink pulses have very similar times.
 * Don't discard an arbitrary bit to improve a score: require three intact
 * five-bar symbols; clutter may abut a separator or the outside of a star,
 * never replace an element inside a symbol. */
static inline bool bd_pulse_frame(BarcodeDecoder *d, int first, int last, uint32_t narrow,
                                  uint32_t wide, int letter, int dir, BarcodeFrame *f,
                                  uint32_t *margin_us, int32_t *margin_pos)
{
    BdPulseScan *s=&d->pulse;
    uint32_t total=s->p[last].fall-s->p[first].rise;
    if (!total || !narrow || 10*wide<17*narrow || wide>4*narrow) return false;
    uint32_t qt=BARCODE_QUIET_NARROW*narrow;
    int32_t distance=s->p[last].end-s->p[first].start;
    int32_t qp=(int32_t)((int64_t)distance*qt/total);
    /* Measure quiet OUTSIDE the entire acquisition, including any clutter. */
    if (s->p[0].rise-s->before_us<qt || s->p[0].start-s->before_pos<qp) return false;
    *margin_us=qt; *margin_pos=qp;
    *f=(BarcodeFrame){(int32_t)(d->origin+(uint32_t)s->p[first].start),
        (int32_t)(d->origin+(uint32_t)s->p[last].end),
        (int32_t)((int64_t)16*distance*narrow/total),(int32_t)((int64_t)16*distance*wide/total),
        0,(char)('A'+letter),(int8_t)dir,BARCODE_FIT_PULSE};
    return true;
}
static inline bool bd_pulse_fit(BarcodeDecoder *d, int skip, BarcodeFrame *f,
                                uint32_t *margin_us, int32_t *margin_pos)
{
    BdPulseScan *s=&d->pulse;
    uint32_t total=s->p[15].fall-s->p[0].rise;
    if (!total || total>16000000u) return false; /* fallback only; also bounds products below */
    uint32_t mask=0, ink_min=UINT32_MAX, ink_max=0, thin_max=0, gap_min=UINT32_MAX, gap_max=0;
    uint32_t times[2][2]={{0}}; /* [narrow/wide][bar/space] */
    int faintest_wide=INT32_MAX;
    for (int ch=0; ch<3; ++ch) {
        int off=ch*5+(ch*5>=skip);
        const BdPulse *p=&s->p[off];
        if (p[4].end-p[0].start < 3*BARCODE_GRID_POS) return false;
        uint32_t w[5], g[4];
        int a=0,b=1,big=0;
        for (int i=0; i<5; ++i) {
            w[i]=p[i].fall-p[i].rise;
            if (!w[i] || w[i]>total) return false;
            if (i<4) {
                g[i]=p[i+1].rise-p[i].fall;
                if (!g[i] || g[i]>total) return false;
                if (g[i]>g[big]) big=i;
            }
        }
        if (w[b]>w[a]) { a=1; b=0; }
        for (int i=2; i<5; ++i) {
            if (w[i]>w[a]) { b=a; a=i; } else if (w[i]>w[b]) b=i;
        }
        int light=p[a].peak<p[b].peak ? p[a].peak : p[b].peak;
        if (light < BARCODE_MIN_CONTRAST) return false;
        if (light < faintest_wide) faintest_wide=light;
        for (int i=0; i<5; ++i) {
            bool wide=(i==a || i==b);
            times[wide][0]+=w[i];
            if (wide) {
                mask |= 1u<<(10*ch+2*i);
                if (w[i]<ink_min) ink_min=w[i];
                if (w[i]>ink_max) ink_max=w[i];
            } else {
                if (p[i].peak+d->swing>=light) return false; /* independent amplitude check */
                if (w[i]>thin_max) thin_max=w[i];
            }
            if (i<4) {
                times[i==big][1]+=g[i];
                if (i==big) {
                    mask |= 2u<<(10*ch+2*i);
                    if (g[i]<gap_min) gap_min=g[i];
                } else if (g[i]>gap_max) gap_max=g[i];
            }
        }
    }
    /* Strong, common bands across ALL three symbols. Variable-speed or
     * stop/go traces without this evidence stay with the distance decoder. */
    if (2*ink_min<3*thin_max || ink_max>2*ink_min || 5*gap_min<7*gap_max ||
        s->p[skip].peak+d->swing>=faintest_wide || s->p[skip].fall-s->p[skip].rise>thin_max) return false;
    int intact=(skip==5 ? 11 : 5);
    uint32_t limit=gap_max+gap_max/2;
    if (s->p[intact].rise-s->p[intact-1].fall>limit ||
        s->p[skip].rise-s->p[skip-1].fall>limit || s->p[skip+1].rise-s->p[skip].fall>limit) return false;
    int direction=0, letter=0;
    for (int i=0; i<26; ++i) {
        uint32_t fw,bw; bd_masks(i,&fw,&bw);
        if (mask==fw || mask==bw) { direction=mask==fw ? 1 : -1; letter=i; break; }
    }
    if (!direction) return false;
    uint32_t narrow=(times[0][0]+times[0][1])/18, wide=(times[1][0]/6+times[1][1]/3)/2;
    return bd_pulse_frame(d,0,15,narrow,wide,letter,direction,f,margin_us,margin_pos);
}

/* Test one alignment against complete Code 39 masks. A time tie alone is
 * not a bit decision: require two independently darker bars in EACH symbol,
 * then corroborate that classification with the durations of all 15 bars.
 * Return false only for conflicting valid letters/directions. */
static inline bool bd_pulse_consensus(BarcodeDecoder *d, int skip)
{
    BdPulseScan *s=&d->pulse;
    int n=skip<0 ? 15 : 16;
    uint32_t total=s->p[n-1].fall-s->p[0].rise;
    if (!total || total>16000000u) return true;
    uint32_t bits=0, widths[15], gaps[12], sorted[12];
    uint32_t short_wide=UINT32_MAX, long_wide=0, ink_sum=0, thin_sum=0;
    int lightest=INT32_MAX;
    for (int ch=0; ch<3; ++ch) {
        const BdPulse *p=&s->p[5*ch+(skip>=0 && 5*ch>=skip)];
        if (p[4].end-p[0].start<3*BARCODE_GRID_POS) return true;
        int a=p[0].peak>=p[1].peak ? 0 : 1, b=1-a;
        for (int i=2; i<5; ++i) {
            if (p[i].peak>p[a].peak) { b=a; a=i; }
            else if (p[i].peak>p[b].peak) b=i;
        }
        int light=p[b].peak, contrast=light-d->paper16/16;
        if (contrast<BARCODE_MIN_CONTRAST) return true;
        if (light<lightest) lightest=light;
        for (int i=0; i<5; ++i) {
            int j=5*ch+i;
            uint32_t w=p[i].fall-p[i].rise;
            if (!w || w>total) return true;
            widths[j]=w;
            if (i==a || i==b) {
                bits|=1u<<(2*j); ink_sum+=w;
                if (w<short_wide) short_wide=w;
                if (w>long_wide) long_wide=w;
            } else if (light-p[i].peak<2*d->swing || 10*(light-p[i].peak)<contrast) return true;
            if (i<4) {
                int k=4*ch+i;
                uint32_t g=p[i+1].rise-p[i].fall;
                if (!g || g>total) return true;
                gaps[k]=g;
                while (k && sorted[k-1]>g) { sorted[k]=sorted[k-1]; --k; }
                sorted[k]=g;
            }
        }
    }
    if (long_wide>2*short_wide) return true;
    if (skip>=0) {
        const BdPulse *extra=&s->p[skip];
        if (extra->peak+2*d->swing>=lightest || 5*(extra->fall-extra->rise)>3*short_wide) return true;
    }
    int ties=0;
    for (int i=0; i<15; ++i) if (!(bits & (1u<<(2*i)))) {
        if (3*widths[i]>2*short_wide) {
            /* One broad but demonstrably lighter pulse may overlap the wide
             * time band. Never resolve several width bits by amplitude alone. */
            if (++ties>1 || 8*widths[i]>9*short_wide) return true;
        } else thin_sum+=widths[i];
    }
    /* Nine of the twelve intra-symbol spaces must be narrow. Even two long
     * outliers leave the median inside that band. Check the unmodelled spaces
     * (separators and either side of clutter) independently. */
    uint32_t typical=(sorted[5]+sorted[6])/2;
    for (int i=0; i<n-1; ++i) {
        int kept=i-(skip>=0 && i>skip);
        if (i!=skip && i+1!=skip && kept!=4 && kept!=9) continue;
        uint32_t g=s->p[i+1].rise-s->p[i].fall;
        if (!g || 2*g>3*typical) return true;
    }
    for (int c=0; c<26; ++c) {
        uint32_t masks[2]; bd_masks(c,&masks[0],&masks[1]);
        for (int rev=0; rev<2; ++rev) {
            uint32_t mask=masks[rev];
            if ((mask & BD_BAR_RUNS)!=bits) continue; /* includes BOTH stars */
            uint32_t lo=UINT32_MAX,hi=0,sum=0,small=0; int stretched=0;
            for (int k=0; k<12; ++k) if (mask & (2u<<(10*(k/4)+2*(k%4)))) {
                uint32_t g=gaps[k]; sum+=g;
                if (g<lo) lo=g;
                if (g>hi) hi=g;
            }
            if (2*lo<3*typical || 3*hi>5*lo) continue; /* all three wide gaps supported */
            uint32_t mid=sum-lo-hi; /* median wide gap, including both framing symbols */
            bool ok=true;
            for (int ch=0; ch<3 && ok; ++ch) {
                int local=0;
                for (int i=0; i<4; ++i) if (!(mask & (2u<<(10*ch+2*i)))) {
                    uint32_t g=gaps[4*ch+i];
                    if (5*g<=4*lo && 2*g>=typical) small+=g;
                    else {
                        /* Not merely on the wide side of halfway: it must
                         * overshoot even the widest required space. */
                        ++local; ++stretched;
                        if (2*g<3*mid || g<=hi+hi/8 || g>3*mid || local>1 || stretched>2) {
                            ok=false; break;
                        }
                    }
                }
            }
            if (!ok) continue;
            BarcodeFrame f; uint32_t qt; int32_t qp;
            uint32_t narrow=(thin_sum/(9-ties)+small/(9-stretched))/2;
            uint32_t wide=(ink_sum/6+sum/3)/2;
            if (!bd_pulse_frame(d,skip==0 ? 1 : 0,n-1-(skip==15),narrow,wide,
                                c,rev ? -1 : 1,&f,&qt,&qp)) continue;
            if (s->pending && (f.character!=s->candidate.character || f.direction!=s->candidate.direction))
                return false;
            if (!s->pending || qt>s->quiet_us) s->quiet_us=qt;
            if (!s->pending || qp>s->quiet_pos) s->quiet_pos=qp;
            s->candidate=f; s->pending=true;
        }
    }
    return true;
}

static inline void bd_pulse_sample(BarcodeDecoder *d, int level, uint32_t t)
{
    BdPulseScan *s=&d->pulse;
    int paper=d->paper16/16, swing=d->swing<BARCODE_SWING_MIN ? BARCODE_SWING_MIN : d->swing;
    int high=bd_floor(d)-paper;
    if (high<swing) high=swing;
    if (!s->armed) {
        if (level<=paper+swing) { s->armed=true; s->before_us=t; s->before_pos=d->pos; }
        return;
    }
    if (!s->dark && level>=paper+2*high) {
        s->dark=true; s->pending=false;
        s->current=(BdPulse){t,0,d->pos,0,level};
    } else if (s->dark) {
        if (level>s->current.peak) s->current.peak=level;
        if (level>paper+swing) return;
        s->dark=false;
        if (s->count==16) {
            s->before_us=s->p[0].fall; s->before_pos=s->p[0].end;
            for (int i=1; i<16; ++i) s->p[i-1]=s->p[i];
            --s->count;
        }
        s->current.fall=t; s->current.end=d->pos;
        s->p[s->count++]=s->current;
        s->evaluate=s->count>=15;
    }
    if (s->dark) return;
    if (s->evaluate) {
        s->evaluate=false;
        for (int skip=5; s->count==16 && skip<=10; skip+=5) {
            BarcodeFrame f; uint32_t qt; int32_t qp;
            if (!bd_pulse_fit(d,skip,&f,&qt,&qp)) continue;
            if (s->pending && (f.character!=s->candidate.character || f.direction!=s->candidate.direction)) {
                s->pending=false; return;
            }
            s->pending=true; s->candidate=f; s->quiet_us=qt; s->quiet_pos=qp;
        }
        if (!s->pending) {
            int first=s->count==15 ? -1 : 0, last=s->count==15 ? -1 : 15;
            for (int skip=first; skip<=last; skip+=5) {
                if (!bd_pulse_consensus(d,skip)) { s->pending=false; return; }
            }
        }
    }
    if (s->pending && t-s->p[s->count-1].fall>=s->quiet_us && d->pos-s->p[s->count-1].end>=s->quiet_pos) {
        d->frame=s->candidate; ++d->frame_seq;
        d->pending=false; d->bar_count=0; d->before=d->y_last<<8;
        bd_rank_reset(&d->ranking);
        s->pending=s->armed=false; s->count=0;
    }
}
#endif
