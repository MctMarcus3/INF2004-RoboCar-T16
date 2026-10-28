#include "runtime_profile.h"
#include <string.h>

static size_t bounded_length(const char *s, size_t capacity)
{
    size_t size = 0;
    while (size < capacity && s[size])
    {
        ++size;
    }
    return size;
}
static bool text_valid(const char *s, size_t capacity, bool required)
{
    size_t size = bounded_length(s, capacity);
    if (size == capacity || (required && !size))
    {
        return false;
    }
    for (size_t i = 0; i < size; ++i)
    {
        if ((unsigned char)s[i] < 32U || (unsigned char)s[i] == 127U)
        {
            return false;
        }
    }
    return true;
}
static bool topic_valid(const char *s, size_t capacity)
{
    return text_valid(s, capacity, true) && !strchr(s, '#') && !strchr(s, '+');
}
bool runtime_profile_validate(const RuntimeProfile *p)
{
    if (!p || !p->port || !text_valid(p->ssid, sizeof(p->ssid), true) ||
        !text_valid(p->wifi_password, sizeof(p->wifi_password), false) ||
        !text_valid(p->host, sizeof(p->host), true) ||
        !text_valid(p->user, sizeof(p->user), false) ||
        !text_valid(p->password, sizeof(p->password), false) ||
        !topic_valid(p->telemetry, sizeof(p->telemetry)) ||
        !topic_valid(p->heartbeat, sizeof(p->heartbeat)) ||
        !topic_valid(p->command, sizeof(p->command)) || !strcmp(p->telemetry, p->heartbeat) ||
        !strcmp(p->telemetry, p->command) || !strcmp(p->heartbeat, p->command))
    {
        return false;
    }
    size_t wifi_length = strlen(p->wifi_password);
    if (p->auth ? wifi_length < 8U || wifi_length > 63U : wifi_length != 0U)
    {
        return false;
    }
    if (!p->user[0] && p->password[0])
    {
        return false;
    }
    /* Loopback points at the Pico, never at the broker laptop. */
    if (!strcmp(p->host, "localhost") || !strncmp(p->host, "127.", 4) ||
        !strcmp(p->host, "0.0.0.0"))
    {
        return false;
    }
    for (const unsigned char *c = (const unsigned char *)p->host; *c; ++c)
    {
        if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') ||
              *c == '.' || *c == '-'))
        {
            return false;
        }
    }
    return true;
}
static int hex_digit(char c)
{
    if (c >= '0' && c <= '9')
    {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f')
    {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F')
    {
        return c - 'A' + 10;
    }
    return -1;
}
static bool unhex(char *out, size_t capacity, const char *in)
{
    size_t used = 0;
    if (!strcmp(in, "-"))
    {
        return true;
    }
    while (*in)
    {
        int hi = hex_digit(*in++);
        if (!*in)
        {
            return false;
        }
        int lo = hex_digit(*in++);
        if (hi < 0 || lo < 0 || used + 1U >= capacity || !(hi || lo))
        {
            return false;
        }
        out[used++] = (char)((hi << 4) | lo);
    }
    return true;
}
bool runtime_profile_decode(const char *line, size_t length, RuntimeProfile *out)
{
    char work[ROBOT_PROFILE_LINE_MAX];
    RuntimeProfile candidate;
    char *parts[11];
    unsigned count = 1;
    if (!line || !out || !length || length >= sizeof(work))
    {
        return false;
    }
    memset(&candidate, 0, sizeof(candidate));
    memcpy(work, line, length);
    work[length] = 0;
    parts[0] = work;
    for (size_t i = 0; i < length; ++i)
    {
        if (!work[i] || work[i] == '\r' || work[i] == '\n')
        {
            goto invalid;
        }
        if (work[i] == ' ')
        {
            if (count >= 11U || i + 1U == length || work[i + 1U] == ' ')
            {
                goto invalid;
            }
            work[i] = 0;
            parts[count++] = work + i + 1U;
        }
    }
    if (count != 11U || strcmp(parts[0], "ROBOCFG1") ||
        (strcmp(parts[3], "0") && strcmp(parts[3], "1")))
    {
        goto invalid;
    }
    unsigned port = 0;
    for (const char *p = parts[5]; *p; ++p)
    {
        if (*p < '0' || *p > '9')
        {
            goto invalid;
        }
        port = port * 10U + (unsigned)(*p - '0');
        if (port > 65535U)
        {
            goto invalid;
        }
    }
    candidate.auth = (unsigned)(parts[3][0] - '0');
    candidate.port = (uint16_t)port;
    if (!unhex(candidate.ssid, sizeof(candidate.ssid), parts[1]) ||
        !unhex(candidate.wifi_password, sizeof(candidate.wifi_password), parts[2]) ||
        !unhex(candidate.host, sizeof(candidate.host), parts[4]) ||
        !unhex(candidate.user, sizeof(candidate.user), parts[6]) ||
        !unhex(candidate.password, sizeof(candidate.password), parts[7]) ||
        !unhex(candidate.telemetry, sizeof(candidate.telemetry), parts[8]) ||
        !unhex(candidate.heartbeat, sizeof(candidate.heartbeat), parts[9]) ||
        !unhex(candidate.command, sizeof(candidate.command), parts[10]) ||
        !runtime_profile_validate(&candidate))
    {
        goto invalid;
    }
    *out = candidate;
    memset(work, 0, sizeof(work));
    memset(&candidate, 0, sizeof(candidate));
    return true;
invalid:
    memset(work, 0, sizeof(work));
    memset(&candidate, 0, sizeof(candidate));
    return false;
}
