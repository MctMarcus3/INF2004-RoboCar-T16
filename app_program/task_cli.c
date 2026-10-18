#include <tk/tkernel.h>
#include <tm/tmonitor.h>
#include "cmd_dispatcher.h"
#include "robot_state.h"

void cli_task(INT stacd, void *exinf) {
    char buf[48];
    INT idx = 0;

    tm_printf((UB*)"\n[CLI] Online. Enter: START, STOP, KP <val>, KD <val>, SPD <val>\n");

    while (1) {
        INT c = tm_getchar(0);
        if (c < 0) {
            tk_dly_tsk(40);
            continue;
        }

        if (c == '\r' || c == '\n') {
            if (idx > 0) {
                buf[idx] = '\0';
                cmd_dispatcher_execute(buf);
                idx = 0;
            }
        } else if ((c == 0x08 || c == 0x7F) && idx > 0) {
            idx--;
        } else if (idx < (INT)sizeof(buf) - 1) {
            buf[idx++] = (char)c;
        }
    }
}
