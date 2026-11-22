#ifndef HOST_TEST_TKERNEL_H
#define HOST_TEST_TKERNEL_H
#include <stdint.h>
#define APP_H
#define IMPORT extern
#define EXPORT
#define LOCAL static
#ifndef USE_TMONITOR
#define USE_TMONITOR 1
#endif
#ifndef TK_SUPPORT_SMP
#define TK_SUPPORT_SMP 0
#endif
typedef uint8_t UB;
typedef int16_t H;
typedef uint16_t UH;
typedef uint32_t UW;
typedef int32_t W;
typedef unsigned int UINT;
typedef int INT;
typedef int ID;
typedef int ER;
typedef int BOOL;
typedef void (*FP)(INT, void *);
#define TRUE 1
#define FALSE 0
#define E_OK 0
#define E_TMOUT (-50)
#define TA_TFIFO 0
#define TMO_POL 0
#define TP_PRC1 1
#define TIMER_TIMERAWL 0x40054028u
typedef struct { UINT mbfatr, bufsz, maxmsz; } T_CMBF;
ID tk_cre_mbf(const T_CMBF *config);
ER tk_snd_mbf(ID id, const void *data, INT len, INT timeout);
INT tk_rcv_mbf(ID id, void *out, INT timeout);
ER tk_dly_tsk(UW ms);
ID app_start_task(FP task, INT priority, UW core, const char *name);
UW in_w(UW address);
UW robot_now_ms(void);
#endif
