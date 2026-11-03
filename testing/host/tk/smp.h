#ifndef HOST_TEST_SMP_H
#define HOST_TEST_SMP_H
/* Sequential kernel-atomic contract stubs. These exercise SMP code paths;
 * they do not model RP2040 spinlocks or establish cross-core timing. */
static inline UW atomic_inc(UW *p) { return ++*p; }
static inline UW atomic_bitset(UW *p, UW bits) { UW old = *p; *p |= bits; return old; }
static inline UW atomic_bitclr(UW *p, UW bits) { UW old = *p; *p &= ~bits; return old; }
#endif
