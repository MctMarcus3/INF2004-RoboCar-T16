#ifndef TEST_TKERNEL_H
#define TEST_TKERNEL_H
#include <stdint.h>
#include <stddef.h>
typedef int ID; typedef int ER; typedef int INT; typedef int BOOL;
typedef unsigned UINT;
typedef void (*FP)(void);
typedef int TMO; typedef uint32_t RELTIM; typedef unsigned UW;
typedef unsigned char UB; typedef unsigned short UH; typedef unsigned SZ;
#define E_OK 0
#define E_SYS (-5)
#define E_BUSY (-65)
#define E_PAR (-17)
#define E_NOMEM (-33)
#define E_TMOUT (-50)
#define TMO_FEVR (-1)
#define TMO_POL 0
#define TA_INHERIT 2U
#define TA_HLNG 1U
#define TA_STA 2U
#define TWF_ORW 1U
#define TWF_CLR 0x10U
#define TA_RNG3 0U
#ifndef TK_SUPPORT_SMP
#define TK_SUPPORT_SMP 0
#endif
#define TA_ASSPRC 0x100U
#define TP_PRC1 1U
#define TP_PRC2 2U
#define TRUE 1
#define FALSE 0
#define EXPORT
#define IMPORT extern
#define CONST const
#define Inline static inline
#define TM_CONSOLE_USB_CDC 1
#define in_w(x) (*(volatile UW *)(uintptr_t)(x))
#define out_w(x,v) (*(volatile UW *)(uintptr_t)(x) = (UW)(v))
typedef struct { unsigned int intatr; FP inthdr; } T_DINT;
typedef struct { void *exinf; unsigned int mbfatr; SZ bufsz; SZ maxmsz; void *bufptr; } T_CMBF;
ER tk_def_int(UINT number, const T_DINT *spec);
ID tk_cre_mbf(const T_CMBF *spec);
ER tk_snd_mbf(ID id, const void *message, INT size, TMO timeout);
INT tk_rcv_mbf(ID id, void *message, TMO timeout);
typedef struct { void *exinf; unsigned flgatr; UINT iflgptn; } T_CFLG;
typedef struct { void *exinf; unsigned cycatr; FP cychdr;
                 RELTIM cyctim; RELTIM cycphs; UW assprc; } T_CCYC;
ID tk_cre_flg(const T_CFLG *spec);
ER tk_del_flg(ID id);
ER tk_set_flg(ID id, UINT bits);
ER tk_wai_flg(ID id, UINT bits, UINT mode, UINT *pattern, TMO timeout);
ID tk_cre_cyc(const T_CCYC *spec);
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
