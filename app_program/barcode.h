#ifndef BARCODE_H_
#define BARCODE_H_

#include "buddy4_kernel.h"

#define BARCODE_PIN 7

void barcode_init(void);
BOOL barcode_poll(char *out_char);

#endif /* BARCODE_H_ */
