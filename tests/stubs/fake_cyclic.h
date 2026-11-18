#ifndef BUDDY4_FAKE_CYCLIC_H
#define BUDDY4_FAKE_CYCLIC_H
/* Host-only deterministic event flag and cyclic-handler test hooks. */
void fake_cyclic_set_wait_hook(void (*hook)(void));
void fake_cyclic_fire(void);
#endif
