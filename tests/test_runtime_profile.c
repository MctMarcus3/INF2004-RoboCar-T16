#include "runtime_profile.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static const char valid[] =
    "ROBOCFG1 526f626f744c6162 726f626f7431323334 1 3139322e3136382e312e3130 1883 - - "
    "726f626f742f74656c656d65747279 726f626f742f686561727462656174 726f626f742f636f6d6d616e64";
int main(void)
{
    RuntimeProfile p, before;
    memset(&p, 0xa5, sizeof(p));
    assert(runtime_profile_decode(valid, strlen(valid), &p));
    assert(!strcmp(p.ssid, "RobotLab") && !strcmp(p.host, "192.168.1.10") && p.auth == 1 &&
           p.port == 1883);
    assert(runtime_profile_validate(&p));
    before = p;
    for (size_t cut = 0; cut < strlen(valid); ++cut)
    {
        bool accepted = runtime_profile_decode(valid, cut, &p);
        /* A prefix ending inside the final topic can be another valid topic. */
        if (!accepted)
        {
            assert(!memcmp(&p, &before, sizeof(p)));
        }
        p = before;
    }
    const char *bad[] = {"",
                         "ROBOCFG1",
                         "ROBOCFG1 - - 0 - 0 - - - - -",
                         "ROBOCFG1 00 - 0 616263 1883 - - 61 62 63",
                         "ROBOCFG1 61 - 1 616263 1883 - - 61 62 63",
                         "ROBOCFG1 61 - 0 616263 65536 - - 61 62 63",
                         "ROBOCFG1 61 - 0 616263 1883 - - 61 61 63",
                         "ROBOCFG1 61 - 0 616263 1883 - - 6123 62 63",
                         "ROBOCFG1 61 - 0 616263 1883 - - 61 62 6",
                         "ROBOCFG1 61 - 0 3132372e302e302e31 1883 - - 61 62 63",
                         "ROBOCFG1 61 - 0 6c6f63616c686f7374 1883 - - 61 62 63",
                         "ROBOCFG1 61 - 0 616263 1883 - - 61 62 63 extra"};
    for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i)
    {
        assert(!runtime_profile_decode(bad[i], strlen(bad[i]), &p));
        assert(!memcmp(&p, &before, sizeof(p)));
    }
    char too_long[ROBOT_PROFILE_LINE_MAX + 1U];
    memset(too_long, 'x', sizeof(too_long));
    assert(!runtime_profile_decode(too_long, sizeof(too_long), &p));
    p = before;
    memset(p.host, 'x', sizeof(p.host));
    assert(!runtime_profile_validate(&p));
    printf("Runtime profile: bounded transactional parsing, invalid inputs and credential "
           "preservation passed; profile=%zu bytes.\n",
           sizeof(p));
}
