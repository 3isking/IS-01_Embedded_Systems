#ifndef BARCODE_GUESS_H
#define BARCODE_GUESS_H
/* Internal to barcode_decode.h. Advisory only: this never creates a route
 * frame. Use the exact same 29-run masks as the strict decoder. */
static inline void bd_masks(int letter, uint32_t *forward, uint32_t *backward);
typedef struct { char letter, runner; int8_t direction; uint16_t cost, delta; } BarcodeGuess;
typedef struct {
    BarcodeBarReport bars[17]; /* positions relative to stream origin */
    int count, job, jobs, quiet_pos;
    uint16_t cost[26]; int8_t dir[26];
    BarcodeGuess result;
    uint32_t seq;
    bool valid;
} BdRanking;

static inline void bd_rank_reset(BdRanking *r)
{
    r->count = r->job = r->jobs = 0;
    r->valid = false;
}

static inline void bd_rank_add(BdRanking *r, BarcodeBarReport b)
{
    if (r->count) {
        int gap = b.start-r->bars[r->count-1].end;
        int span = r->bars[r->count-1].end-r->bars[0].start;
        if (gap <= 0 || (r->count >= 3 && gap > 6*(span/r->count))) bd_rank_reset(r);
    }
    if (r->count == 17) {
        for (int i=0; i<16; ++i) r->bars[i]=r->bars[i+1];
        --r->count;
    }
    r->bars[r->count++] = b;
    r->valid = false;
    r->job = r->jobs = 0;
    if (r->count < 15) return;
    /* 15 contiguous bars (up to two extras at ends), or 16 minus one
     * interior extra. Evaluate at most one alignment per ADC sample. */
    r->jobs = r->count-14 + 14*(r->count-15);
    r->quiet_pos = b.end + (b.end-r->bars[0].start)/16;
    for (int i=0; i<26; ++i) r->cost[i]=UINT16_MAX;
}

/* Map narrow and wide clusters to [0,100] using their medians. Values
 * outside the two clusters saturate: a stretched gap can't swamp a card. */
static inline bool bd_rank_scale(int *v, int n, int wides, bool heights)
{
    int a[15];
    for (int i=0; i<n; ++i) {
        int j=i;
        while (j && a[j-1]>v[i]) { a[j]=a[j-1]; --j; }
        a[j]=v[i];
    }
    int k=n-wides, lo=a[(k-1)/2]+a[k/2], hi=a[k+(wides-1)/2]+a[k+wides/2];
    int span=hi-lo;
    if (span<=0 || (heights ? span<200 : 10*span<3*(a[(n-1)/2]+a[n/2]))) return false;
    for (int i=0; i<n; ++i) {
        int d=2*v[i]-lo;
        v[i]=d<=0 ? 0 : d>=span ? 100 : (100*d+span/2)/span;
    }
    return true;
}

static inline void bd_rank_window(BdRanking *r, int start, int skip)
{
    int w[15], h[15], g[14], prev=0, at=start, darkest=INT16_MIN;
    for (int i=0; i<15; ++i) {
        if (at==skip) ++at;
        BarcodeBarReport b=r->bars[at++];
        w[i]=b.end-b.start; h[i]=b.peak;
        if (i) g[i-1]=b.start-prev;
        /* Bounds also keep all scaled integer products representable. */
        if (w[i]<=0 || w[i]>65535 || (i && (g[i-1]<=0 || g[i-1]>65535))) return;
        if (h[i]>darkest) darkest=h[i];
        prev=b.end;
    }
    if (darkest<BARCODE_MIN_CONTRAST || !bd_rank_scale(g,14,3,false)) return;
    bool widths=bd_rank_scale(w,15,6,false), heights=bd_rank_scale(h,15,6,true);
    if (!widths && !heights) return;
    int signal[29], base=skip>=0 ? 100 : 0;
    for (int j=0; j<15; ++j) {
        signal[2*j]=widths && heights ? (w[j]+h[j]+1)/2 : widths ? w[j] : h[j];
        base+=signal[2*j];
        if (j<14) { signal[2*j+1]=g[j]; base+=g[j]; }
    }
    for (int c=0; c<26; ++c) {
        uint32_t mask[2]; bd_masks(c,&mask[0],&mask[1]);
        for (int k=0; k<2; ++k) {
            int cost=base;
            /* Absolute error in hundredths of a narrow/wide mismatch. */
            for (int j=0; j<29; ++j) if (mask[k] & (1u<<j)) cost+=100-2*signal[j];
            if (cost<r->cost[c]) { r->cost[c]=(uint16_t)cost; r->dir[c]=k ? -1 : 1; }
        }
    }
}

static inline void bd_rank_tick(BdRanking *r, int pos)
{
    if (r->job>=r->jobs || pos<r->quiet_pos) return;
    int j=r->job++, direct=r->count-14;
    if (j<direct) bd_rank_window(r,j,-1);
    else { int start=(j-direct)/14; bd_rank_window(r,start,start+1+(j-direct)%14); }
    if (r->job<r->jobs) return;
    int first=-1, second=-1;
    for (int i=0; i<26; ++i) {
        if (r->cost[i]==UINT16_MAX) continue;
        if (first<0 || r->cost[i]<r->cost[first]) { second=first; first=i; }
        else if (second<0 || r->cost[i]<r->cost[second]) second=i;
    }
    if (second<0) return;
    r->result=(BarcodeGuess){(char)('A'+first),(char)('A'+second),r->dir[first],
                             r->cost[first],(uint16_t)(r->cost[second]-r->cost[first])};
    r->valid=true; ++r->seq;
}
#endif
