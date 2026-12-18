/**
 * @file    tune.c
 * @brief   UART 터미널 명령 해석 (tune.h 참고). 메인 루프 전용.
 */
#include "tune.h"

#include <ctype.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "balance_app.h"
#include "log.h"

#define TUNE_LINE_MAX  48u

/* 값 하나를 가리키는 명령 표: 이름, 범위, bal_params_t 안의 위치 */
typedef struct {
    const char *name;
    float       min, max;
    size_t      offset;
    const char *unit;
} tune_item_t;

#define P_OFS(field)  offsetof(bal_params_t, field)

static const tune_item_t k_items[] = {
    { "kp",   0.0f,    2.0f,   P_OFS(g.kp),    "duty/deg" },
    { "kp2",  0.0f,    1.0f,   P_OFS(g.kp2),   "duty/deg^2" },
    { "ki",   0.0f,    20.0f,  P_OFS(g.ki),    "duty/(deg*s)" },
    { "kd",   0.0f,    0.2f,   P_OFS(g.kd),    "duty/(deg/s)" },
    { "kv",  -0.01f,   0.01f,  P_OFS(g.kv),    "duty/(count/s)" },   /* 부호 실험 허용 */
    { "kx",  -0.01f,   0.01f,  P_OFS(g.kx),    "duty/count" },
    { "t0",  -15.0f,   15.0f,  P_OFS(theta0),  "deg" },
    { "umax", 0.1f,    1.0f,   P_OFS(g.u_max), "duty" },
    { "kw",   0.0f,    0.01f,  P_OFS(kw),      "duty/count" },
    { "kwd",  0.0f,    0.01f,  P_OFS(kwd),     "duty/(count/s)" },
    { "gl",   0.3f,    1.5f,   P_OFS(gain_l),  "x" },
    { "gr",   0.3f,    1.5f,   P_OFS(gain_r),  "x" },
    { "imax", 0.0f,    1.0f,   P_OFS(g.i_max), "duty" },
};
#define ITEM_COUNT  (sizeof(k_items) / sizeof(k_items[0]))

static char     s_line[TUNE_LINE_MAX];
static uint32_t s_len;
static bool     s_overflow;

/* float printf 없이 소수 6자리까지 출력 (D-23) */
static void fmt_f(char *out, size_t n, float v)
{
    char sign = (v < 0.0f) ? '-' : ' ';
    float a = (v < 0.0f) ? -v : v;
    unsigned long ip = (unsigned long)a;
    unsigned long fp = (unsigned long)((a - (float)ip) * 1000000.0f + 0.5f);
    if (fp >= 1000000ul) {
        ip++;
        fp -= 1000000ul;
    }
    /* 뒤쪽 0 제거 */
    char frac[12];
    snprintf(frac, sizeof(frac), "%06lu", fp);
    for (int i = 5; i > 0 && frac[i] == '0'; i--) {
        frac[i] = '\0';
    }
    snprintf(out, n, "%s%lu.%s", (sign == '-') ? "-" : "", ip, frac);
}

static void print_help(void)
{
    Log_Printf("# CMD kp|kp2|ki|kd|kv|kx|t0|umax|imax|kw|kwd|gl|gr <value>, db 0|1, get, start, stop, mtest, help\r\n");
}

static void print_all(void)
{
    bal_params_t p;
    Bal_GetParams(&p);
    /* D-58: 한 줄에 다 넣지 않고 항목이 넘치면 줄을 나눈다. snprintf 반환값으로 남은 길이를 넘기지 않는다 */
    char   line[120];
    size_t n = 0u;
    for (uint32_t i = 0; i <= ITEM_COUNT; i++) {
        char item[32];
        if (i < ITEM_COUNT) {
            char v[20];
            fmt_f(v, sizeof(v), *(const float *)((const uint8_t *)&p + k_items[i].offset));
            snprintf(item, sizeof(item), " %s=%s", k_items[i].name, v);
        } else {
            snprintf(item, sizeof(item), " db=%d", p.use_db ? 1 : 0);
        }
        size_t len = strlen(item);
        if (n > 0u && n + len + 3u > sizeof(line)) {   /* +3: "\r\n\0" */
            Log_Printf("# GET%s\r\n", line);
            n = 0u;
        }
        memcpy(line + n, item, len + 1u);
        n += len;
    }
    if (n > 0u) {
        Log_Printf("# GET%s\r\n", line);
    }
    Bal_LogGains();
}

/* "[-+]123.456" 형식만 받는다. strtof는 코드가 17KB 늘어서 쓰지 않는다 (D-54) */
static bool parse_float(const char *s, float *out)
{
    float sign = 1.0f;
    if (*s == '-' || *s == '+') {
        sign = (*s == '-') ? -1.0f : 1.0f;
        s++;
    }
    float v = 0.0f;
    float scale = 1.0f;
    bool  digits = false;
    bool  dot = false;
    for (; *s != '\0' && *s != ' '; s++) {
        if (*s >= '0' && *s <= '9') {
            digits = true;
            if (dot) {
                scale *= 0.1f;
                v += (float)(*s - '0') * scale;
            } else {
                v = v * 10.0f + (float)(*s - '0');
            }
        } else if (*s == '.' && !dot) {
            dot = true;
        } else {
            return false;
        }
    }
    while (*s == ' ') {
        s++;
    }
    if (!digits || *s != '\0') {
        return false;
    }
    *out = sign * v;
    return true;
}

static void exec_line(char *line)
{
    /* 소문자로, 앞뒤 공백 정리 */
    for (char *p = line; *p; p++) {
        *p = (char)tolower((unsigned char)*p);
    }
    while (*line == ' ') {
        line++;
    }
    if (*line == '\0') {
        return;
    }
    char *arg = strchr(line, ' ');
    if (arg != NULL) {
        *arg++ = '\0';
        while (*arg == ' ') {
            arg++;
        }
    }

    if (strcmp(line, "help") == 0 || strcmp(line, "?") == 0) {
        print_help();
        return;
    }
    if (strcmp(line, "get") == 0) {
        print_all();
        return;
    }
    if (strcmp(line, "start") == 0) {
        Log_Printf(Bal_CmdStart() ? "# OK start (hold robot upright)\r\n"
                                  : "# ERR start: only in IDLE or FALLEN\r\n");
        return;
    }
    if (strcmp(line, "stop") == 0) {
        Bal_CmdStop();
        Log_Printf("# OK stop\r\n");
        return;
    }
    if (strcmp(line, "mtest") == 0) {
        Log_Printf(Bal_CmdMtest() ? "# OK mtest (wheels must be lifted)\r\n"
                                  : "# ERR mtest: only in IDLE\r\n");
        return;
    }
    if (strcmp(line, "db") == 0) {
        float v;
        if (arg == NULL || !parse_float(arg, &v) || (v != 0.0f && v != 1.0f)) {
            Log_Printf("# ERR usage: db 0|1\r\n");
            return;
        }
        bal_params_t p;
        Bal_GetParams(&p);
        p.use_db = (v != 0.0f);
        Bal_SetParams(&p);
        Log_Printf("# SET db=%d\r\n", p.use_db ? 1 : 0);
        return;
    }

    for (uint32_t i = 0; i < ITEM_COUNT; i++) {
        const tune_item_t *it = &k_items[i];
        if (strcmp(line, it->name) != 0) {
            continue;
        }
        float v;
        char  lo[20], hi[20];
        fmt_f(lo, sizeof(lo), it->min);
        fmt_f(hi, sizeof(hi), it->max);
        if (arg == NULL || !parse_float(arg, &v)) {
            Log_Printf("# ERR usage: %s <value>  (%s..%s %s)\r\n", it->name, lo, hi, it->unit);
            return;
        }
        if (v < it->min || v > it->max) {
            Log_Printf("# ERR %s out of range %s..%s\r\n", it->name, lo, hi);
            return;
        }
        bal_params_t p;
        Bal_GetParams(&p);
        *(float *)((uint8_t *)&p + it->offset) = v;
        Bal_SetParams(&p);
        char vs[20];
        fmt_f(vs, sizeof(vs), v);
        Log_Printf("# SET %s=%s %s\r\n", it->name, vs, it->unit);
        Bal_LogGains();
        return;
    }
    Log_Printf("# ERR unknown '%s' (type help)\r\n", line);
}

void Tune_Init(void)
{
    s_len = 0u;
    s_overflow = false;
    bool ok = Log_StartRx();
    Log_Printf("# INIT tune  %s (UART commands, type help)\r\n", ok ? "OK" : "FAIL");
}

void Tune_Task(uint32_t now_ms)
{
    (void)now_ms;
    char c;
    while (Log_ReadChar(&c)) {
        if (c == '\r' || c == '\n') {
            if (s_overflow) {
                Log_Printf("# ERR line too long\r\n");
            } else if (s_len > 0u) {
                s_line[s_len] = '\0';
                exec_line(s_line);
            }
            s_len = 0u;
            s_overflow = false;
        } else if (c == '\b' || c == 0x7F) {
            if (s_len > 0u) {
                s_len--;
            }
        } else if (s_len < TUNE_LINE_MAX - 1u) {
            s_line[s_len++] = c;
        } else {
            s_overflow = true;
        }
    }
}
