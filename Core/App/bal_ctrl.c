/**
 * @file    bal_ctrl.c
 * @brief   PID + 속도·위치 피드백 + 데드밴드 보상 (bal_ctrl.h 참고).
 */
#include "bal_ctrl.h"
#include <stdbool.h>

static float clampf(float v, float lim)
{
    if (v > lim) {
        return lim;
    }
    if (v < -lim) {
        return -lim;
    }
    return v;
}

void BalCtrl_Reset(bal_ctrl_state_t *s)
{
    s->integ = 0.0f;
    s->u_p = s->u_i = s->u_d = s->u_v = s->u_x = 0.0f;
}

float BalCtrl_Compute(const bal_gain_t *g, bal_ctrl_state_t *s,
                      float err_deg, float rate_dps, float wheel_cps, float wheel_pos, float dt_s)
{
    float abs_e = (err_deg >= 0.0f) ? err_deg : -err_deg;
    s->u_p = g->kp * err_deg + g->kp2 * err_deg * abs_e;
    s->u_d = g->kd * rate_dps;
    s->u_v = g->kv * wheel_cps;
    s->u_x = g->kx * wheel_pos;
    float u_rest = s->u_p + s->u_d + s->u_v + s->u_x;

    if (g->ki <= 0.0f) {
        s->integ = 0.0f;
        s->u_i   = 0.0f;
    } else {
        /* 1) 조건부 적분: 새 적분값으로 계산한 출력이 포화되고, 오차가 포화 방향과 같으면 적분을 멈춘다 */
        float integ_new = s->integ + err_deg * dt_s;
        float u_try = u_rest + g->ki * integ_new;
        bool  sat_same_dir = (u_try > g->u_max && err_deg > 0.0f) || (u_try < -g->u_max && err_deg < 0.0f);
        if (!sat_same_dir) {
            s->integ = integ_new;
        }
        /* 2) 적분항 크기 제한 */
        float lim = g->i_max / g->ki;
        s->integ = clampf(s->integ, lim);
        s->u_i = g->ki * s->integ;
    }
    return clampf(u_rest + s->u_i, g->u_max);
}

float BalCtrl_Deadband(float u, float db_fwd, float db_rev, float u_min, float ramp_u)
{
    float a = (u >= 0.0f) ? u : -u;
    if (a < u_min) {
        return 0.0f;
    }
    float db = (u > 0.0f) ? db_fwd : db_rev;
    float k  = (ramp_u > 0.0f && a < ramp_u) ? (a / ramp_u) : 1.0f;
    float d  = db * k + (1.0f - db) * a;
    return (u > 0.0f) ? d : -d;
}

void BalCtrl_Split(float u, float w, float u_max, float *ul, float *ur)
{
    /* D-58 균형 우선: 좌우 보정량은 균형 출력이 쓰고 남은 여유(u_max − |u|) 안에서만 쓴다.
     * 평균(= u)은 절대 깎지 않는다. 포화 근처에서는 회전 보정이 양보한다. */
    float au   = (u >= 0.0f) ? u : -u;
    float room = u_max - au;
    if (room < 0.0f) {
        room = 0.0f;
    }
    w = clampf(w, room);
    *ul = clampf(u - w, u_max);
    *ur = clampf(u + w, u_max);
}