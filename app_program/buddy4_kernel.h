#ifndef BUDDY4_KERNEL_H
#define BUDDY4_KERNEL_H
/* Use the compiler C-library size_t in application translation units.
 * micro T-Kernel provides PROHIBIT_DEF_SIZE_T for this integration. */
#include <stddef.h>
#ifndef PROHIBIT_DEF_SIZE_T
#define PROHIBIT_DEF_SIZE_T
#endif
#include <tk/tkernel.h>
#endif
