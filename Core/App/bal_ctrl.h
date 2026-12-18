/**
 * @file    bal_ctrl.h
 * @brief   밸런싱 제어 계산 (HAL 없음, 순수 계산).
 *
 * u = KP·e + KP2·e·|e| + KI·∫e dt + KD·rate + KV·v + KX·x
 *   KP2: 비선형 P (D-55). 작은 각도는 부드럽게, 큰 각도는 제곱으로 빠르게 세진다.
 *   e    = pitch − θ0 [deg]          rate = 피치 각속도 [deg/s]
 *   v    = 바퀴 평균 속도 [count/s]   x    = 바퀴 평균 위치 [count] (RUN 시작 시 0)
 * 부호: 앞으로 기울면(e +) 바퀴를 앞으로(u +). 앞으로 달려가거나(v +) 앞으로 밀려나 있으면(x +)
 * 바퀴를 더 앞으로 보내 차체를 뒤로 기울게 만든다 -> 그다음 각도 루프가 감속시킨다. 그래서 KV, KX도 +.
 *
 * 적분 와인드업 방지 (D-54):
 *   1) 출력이 포화돼 있고 오차가 같은 방향이면 적분하지 않는다 (조건부 적분)
 *   2) |KI·∫e| ≤ i_max
 *   3) BalCtrl_Reset: RUN 시작·넘어짐 때 0. KI가 0이면 적분값도 0으로 유지
 */
#ifndef BAL_CTRL_H
#define BAL_CTRL_H

typedef struct {
    float kp;      /* [duty/deg] */
    float kp2;     /* [duty/deg^2] 비선형 P (D-55) */
    float ki;      /* [duty/(deg·s)] */
    float kd;      /* [duty/(deg/s)] */
    float kv;      /* [duty/(count/s)] */
    float kx;      /* [duty/count] */
    float u_max;   /* 출력 한계 (보상 전) */
    float i_max;   /* 적분항 한계 [duty] */
} bal_gain_t;

typedef struct {
    float integ;   /* ∫e dt [deg·s] */
    float u_p, u_i, u_d, u_v, u_x;   /* 항별 기여 (로그용) */
} bal_ctrl_state_t;

void  BalCtrl_Reset(bal_ctrl_state_t *s);

/** 제어 출력 u (±u_max로 자름). dt_s: 제어 주기. */
float BalCtrl_Compute(const bal_gain_t *g, bal_ctrl_state_t *s,
                      float err_deg, float rate_dps, float wheel_cps, float wheel_pos, float dt_s);

/**
 * 데드밴드 보상 (D-40, D-55): duty = sign(u)·(DBeff + (1−DB)·|u|),  DBeff = DB·min(1, |u|/ramp_u).
 * |u|가 ramp_u보다 작으면 깔아 주는 값도 비례해서 줄인다 -> 0 근처에서 듀티가 0 ↔ DB로 튀지 않는다.
 * |u| ≥ ramp_u에서는 원래 식과 같다. ramp_u ≤ 0이면 항상 DB 전부 (이전 동작).
 * db_fwd / db_rev: 그 바퀴의 방향별 듀티 (0..1). |u| < u_min이면 0.
 */
float BalCtrl_Deadband(float u, float db_fwd, float db_rev, float u_min, float ramp_u);

/**
 * 좌우 분배 (D-57): 왼쪽 = u − w, 오른쪽 = u + w. 평균(앞뒤 힘)은 u 그대로, 차이만 바꾼다.
 * w > 0 = 왼쪽이 앞서 있음 -> 왼쪽을 늦추고 오른쪽을 올린다.
 * |w|는 u_max − |u| 이내로 줄인다: 균형(평균)이 우선, 포화 근처에서는 회전 보정이 양보한다 (D-58, D-57 대체).
 */
void  BalCtrl_Split(float u, float w, float u_max, float *ul, float *ur);

#endif /* BAL_CTRL_H */
