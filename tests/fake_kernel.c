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
