#include <tk/tkernel.h>
#include <pthread.h>
#include <assert.h>
static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
ID tk_cre_mtx(const T_CMTX *s) { assert(s->mtxatr == TA_INHERIT); return 1; }
ER tk_loc_mtx(ID id, TMO timeout) {
    assert(id == 1 && timeout == TMO_FEVR);
    return pthread_mutex_lock(&mutex) == 0 ? E_OK : E_SYS;
}
ER tk_unl_mtx(ID id) {
    assert(id == 1); return pthread_mutex_unlock(&mutex) == 0 ? E_OK : E_SYS;
}


/* Minimal one-object event flag and cyclic-handler model for host tests.
 * No wall-clock assumptions: the test supplies release instants. */
static T_CCYC fake_cycle;
static int fake_cycle_active;
static int fake_flag_active;
static UINT fake_flag_pattern;
static void (*fake_wait_hook)(void);

void fake_cyclic_set_wait_hook(void (*hook)(void)) { fake_wait_hook = hook; }
void fake_cyclic_fire(void) {
    assert(fake_cycle_active && fake_cycle.cychdr);
    ((void (*)(void *))fake_cycle.cychdr)(fake_cycle.exinf);
}
ID tk_cre_flg(const T_CFLG *spec) {
    assert(spec && !fake_flag_active);
    fake_flag_active = 1;
    fake_flag_pattern = spec->iflgptn;
    return 2;
}
ER tk_del_flg(ID id) {
    assert(id == 2 && fake_flag_active);
    fake_flag_active = 0;
    fake_flag_pattern = 0;
    return E_OK;
}
ER tk_set_flg(ID id, UINT bits) {
    assert(id == 2 && fake_flag_active);
    fake_flag_pattern |= bits;
    return E_OK;
}
ER tk_wai_flg(ID id, UINT bits, UINT mode, UINT *pattern, TMO timeout) {
    assert(id == 2 && fake_flag_active && bits == 1U);
    assert(mode == (TWF_ORW | TWF_CLR) && pattern && timeout == TMO_FEVR);
    if (fake_wait_hook) fake_wait_hook();
    if (!(fake_flag_pattern & bits)) return E_SYS;
    *pattern = fake_flag_pattern;
    fake_flag_pattern = 0;
    return E_OK;
}
ID tk_cre_cyc(const T_CCYC *spec) {
    assert(spec && !fake_cycle_active);
    assert((spec->cycatr & (TA_HLNG | TA_STA)) == (TA_HLNG | TA_STA));
    assert(spec->cyctim == 10U && spec->cycphs == 10U);
#if TK_SUPPORT_SMP
    assert((spec->cycatr & TA_ASSPRC) && spec->assprc == TP_PRC2);
#endif
    fake_cycle = *spec;
    fake_cycle_active = 1;
    return 3;
}
