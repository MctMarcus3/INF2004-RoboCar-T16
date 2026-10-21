#ifndef TEST_TKERNEL_H
#define TEST_TKERNEL_H
#include <stdint.h>
#include <stddef.h>
typedef int ID; typedef int ER; typedef int INT; typedef int BOOL;
typedef int TMO; typedef uint32_t RELTIM; typedef unsigned UW;
typedef unsigned char UB; typedef unsigned short UH; typedef unsigned SZ;
#define E_OK 0
#define E_SYS (-5)
#define E_BUSY (-65)
#define E_PAR (-17)
#define E_NOMEM (-33)
#define E_TMOUT (-50)
#define TMO_FEVR (-1)
#define TA_INHERIT 2U
#define TA_HLNG 1U
#define TA_RNG3 0U
#ifndef TK_SUPPORT_SMP
#define TK_SUPPORT_SMP 0
#endif
#define TA_ASSPRC 0x100U
#define TP_PRC1 1U
#define TRUE 1
#define FALSE 0
#define EXPORT
#define IMPORT extern
#define CONST const
#define Inline static inline
#define TM_CONSOLE_USB_CDC 1
#define in_w(x) (*(volatile UW *)(uintptr_t)(x))
typedef struct { void *exinf; unsigned mtxatr; int ceilpri; } T_CMTX;
typedef struct { void *exinf; unsigned tskatr; void (*task)(INT,void*);
                 int itskpri; unsigned stksz; unsigned assprc; } T_CTSK;
ID tk_cre_mtx(const T_CMTX *s);
ER tk_loc_mtx(ID id, TMO timeout);
ER tk_unl_mtx(ID id);
ER tk_dly_tsk(RELTIM ms);
ID tk_cre_tsk(const T_CTSK *s);
ER tk_sta_tsk(ID id, INT code);
#endif
