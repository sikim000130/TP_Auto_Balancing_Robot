/**
 * @file    balance_app.c
 * @brief   밸런싱 상태 머신 (balance_app.h 참고).
 *
 * 데이터 흐름
 *   TIM5 ISR (200Hz): Imu_Read -> 가속도 피치·각속도 -> 상보 필터 -> 상태 머신 -> PD -> 데드밴드 -> Motor_SetDuty
 *                     결과를 스냅샷에 쓴다 (seqlock: 홀수 = 쓰는 중).
 *   메인 루프       : 버튼 -> 요청 플래그(s_req), 스냅샷 읽어 로그·LED, FAULT면 Imu_Recover.
 * 상태는 ISR만 바꾼다. 메인 루프는 요청만 넣는다 (경쟁 조건 방지).
 */
#include "balance_app.h"

#include <string.h>

#include "main.h"
#include "attitude.h"
#include "bal_ctrl.h"
#include "imu.h"
#include "encoder.h"
#include "motor.h"
#include "btn.h"
#include "led.h"
#include "log.h"

typedef enum {
    ST_IDLE = 0,
    ST_READY,
    ST_RUN,
    ST_FALLEN,
    ST_FAULT,
    ST_MTEST,
    ST_COUNT
} bal_state_t;

static const char *const k_state_name[ST_COUNT] = {
    "IDLE", "READY", "RUN", "FALLEN", "FAULT", "MTEST"
};

/* 상태가 바뀐 이유 (로그용) */
typedef enum {
    WHY_BOOT = 0, WHY_BTN, WHY_UPRIGHT, WHY_TILT, WHY_IMU_FAIL, WHY_RECOVERED, WHY_MTEST_DONE, WHY_NO_HW,
    WHY_COUNT
} bal_why_t;

static const char *const k_why_name[WHY_COUNT] = {
    "boot", "button", "upright 1s", "tilt > fall limit", "IMU read fail", "IMU recovered",
    "motor test done", "IMU/motor not ready"
};

/* 메인 -> ISR 요청 */
typedef enum {
    REQ_NONE = 0,
    REQ_START,      /* IDLE/FALLEN -> READY */
    REQ_STOP,       /* 무엇이든 -> IDLE */
    REQ_MTEST,      /* IDLE -> MTEST */
    REQ_RECOVERED,  /* FAULT -> IDLE (메인 루프가 Imu_Recover 성공) */
} bal_req_t;

/* 모터 점검 단계 */
#define MTEST_STEPS  4
static const motor_id_t k_mt_motor[MTEST_STEPS] = { MOTOR_LEFT, MOTOR_LEFT, MOTOR_RIGHT, MOTOR_RIGHT };
static const enc_id_t   k_mt_enc[MTEST_STEPS]   = { ENC_LEFT,   ENC_LEFT,   ENC_RIGHT,   ENC_RIGHT };
static const float      k_mt_sign[MTEST_STEPS]  = { +1.0f, -1.0f, +1.0f, -1.0f };
static const char *const k_mt_name[MTEST_STEPS] = { "L fwd", "L rev", "R fwd", "R rev" };

/* ISR -> 메인 스냅샷 */
typedef struct {
    uint32_t tick;
    uint8_t  state;
    uint8_t  why;
    int16_t  ax, ay, az;          /* 원시 가속도 (축 판별용) */
    float    acc_deg;             /* 가속도 피치 */
    float    pitch;               /* 필터 피치 */
    float    rate;                /* 피치 각속도 */
    float    u;                   /* 제어 출력 (보상 전) */
    float    u_i;                 /* 그중 적분항 */
    float    duty_l, duty_r;      /* 모터에 넣은 듀티 */
    int32_t  enc_l, enc_r;
    uint32_t imu_fail_total;
    int32_t  mt_delta[MTEST_STEPS];
    /* 제어 주기 실측 (DWT, 직전 1초 창) */
    uint32_t per_min_cyc, per_max_cyc, exec_max_cyc, exec_sum_cyc, win_n;
} bal_snap_t;

static volatile uint32_t s_seq;
static bal_snap_t        s_snap;

static volatile uint8_t  s_req;

/* ---------- ISR 전용 상태 ---------- */
static bool       s_enabled;          /* IMU와 모터가 모두 준비됐을 때만 제어 */
static att_t      s_att;
/* 튜닝 파라미터: 메인 루프가 짧은 임계 구역에서 통째로 바꾸고(Bal_SetParams), ISR은 읽기만 한다 (D-54) */
static bal_params_t     s_par;
static bal_ctrl_state_t s_cs;
static float            s_w;          /* 좌우 보정량 (D-57) */
/* D-58 바퀴 속도 이동평균 (KV, KWD용). 5ms에 1count = 200cps 계단값을 줄인다 */
#define VEL_AVG_N  4u
static float            s_vbuf[2][VEL_AVG_N];
static uint8_t          s_vidx;
static float            s_vl_f, s_vr_f;
static bool             s_imu_fresh;  /* 이번 틱 IMU 읽기 성공 (D-58) */
static uint8_t    s_state = ST_IDLE;
static uint8_t    s_why   = WHY_BOOT;
static uint32_t   s_tick;
static uint32_t   s_hold_ticks;       /* READY 직립 유지 시간 */
static uint8_t    s_imu_fail;         /* 연속 실패 */
static uint32_t   s_imu_fail_total;
static imu_raw_t  s_raw;
static float      s_acc_deg, s_rate, s_u, s_duty_l, s_duty_r;
static int32_t    s_mt_delta[MTEST_STEPS];
static uint8_t    s_mt_step;
static uint32_t   s_mt_ticks;
static int32_t    s_mt_start;

/* ---------- 고속 기록 (D-56): ISR이 BAL_REC_DIV 틱마다 한 줄을 링에 넣고, 메인 루프가 빠짐없이 출력 ---------- */
typedef struct {
    uint32_t tick;
    int16_t  pitch_cdeg, acc_cdeg, rate_ddps;
    int16_t  u_pm, up_pm, ud_pm, ui_pm;
    int16_t  dl_pm, dr_pm;
    int16_t  vl_cps, vr_cps;
    int16_t  w_pm;
    int32_t  enc_l, enc_r;
    uint8_t  state;
} bal_rec_t;

#define REC_RING  64u                     /* 100Hz면 0.64초분. 메인이 50ms마다 비움 */
static bal_rec_t         s_rec[REC_RING];
static volatile uint32_t s_rec_head;      /* ISR만 씀 */
static volatile uint32_t s_rec_tail;      /* 메인만 씀 */
static volatile uint32_t s_rec_drop;
static uint8_t           s_rec_prev_state = ST_IDLE;

static int16_t to_i16(float v, float scale)
{
    float s = v * scale;
    s = (s >= 0.0f) ? s + 0.5f : s - 0.5f;
    if (s > 32767.0f) {
        s = 32767.0f;
    } else if (s < -32768.0f) {
        s = -32768.0f;
    }
    return (int16_t)s;
}

/* RUN 중, 그리고 RUN에서 빠져나온 첫 틱(넘어진 순간)을 기록한다 */
static void rec_push(void)
{
    bool in_run = (s_state == ST_RUN);
    bool leaving = (s_rec_prev_state == ST_RUN && !in_run);
    s_rec_prev_state = s_state;
    if (!leaving && !(in_run && (s_tick % BAL_REC_DIV) == 0u)) {
        return;
    }
    uint32_t head = s_rec_head;
    uint32_t next = (head + 1u) % REC_RING;
    if (next == s_rec_tail) {
        s_rec_drop++;
        return;
    }
    bal_rec_t *r = &s_rec[head];
    r->tick       = s_tick;
    r->pitch_cdeg = to_i16(s_att.pitch_deg, 100.0f);
    r->acc_cdeg   = to_i16(s_acc_deg, 100.0f);
    r->rate_ddps  = to_i16(s_rate, 10.0f);
    r->u_pm       = to_i16(s_u, 1000.0f);
    r->up_pm      = to_i16(s_cs.u_p, 1000.0f);
    r->ud_pm      = to_i16(s_cs.u_d, 1000.0f);
    r->ui_pm      = to_i16(s_cs.u_i, 1000.0f);
    r->dl_pm      = to_i16(s_duty_l, 1000.0f);
    r->dr_pm      = to_i16(s_duty_r, 1000.0f);
    r->vl_cps     = to_i16(Encoder_GetSpeed(ENC_LEFT), 1.0f);
    r->vr_cps     = to_i16(Encoder_GetSpeed(ENC_RIGHT), 1.0f);
    r->w_pm       = to_i16(s_w, 1000.0f);
    r->enc_l      = Encoder_GetCount(ENC_LEFT);
    r->enc_r      = Encoder_GetCount(ENC_RIGHT);
    r->state      = s_state;
    __DMB();
    s_rec_head = next;
}

/* DWT 주기 측정 */
static uint32_t s_last_cyc;
static uint32_t s_w_min = UINT32_MAX, s_w_max, s_w_exec_max, s_w_exec_sum, s_w_n;
static uint32_t s_p_min, s_p_max, s_p_exec_max, s_p_exec_sum, s_p_n;   /* 발행된 값 */

#define MS_TO_TICKS(ms)  (((ms) * CTRL_HZ) / 1000u)

/* ---------- 메인 루프 전용 ---------- */
static uint8_t  s_seen_state = 0xFFu;
static uint32_t s_btn_down_ms;
static bool     s_btn_was_down;
static bool     s_btn_long_fired;
static uint32_t s_led_phase;
static uint32_t s_recover_last_ms;

/* ======================= ISR 쪽 ======================= */

static void set_state(uint8_t st, uint8_t why)
{
    s_state = st;
    s_why   = why;
}

static void motors_off(void)
{
    Motor_SetDuty(MOTOR_LEFT, 0.0f);
    Motor_SetDuty(MOTOR_RIGHT, 0.0f);
    s_duty_l = 0.0f;
    s_duty_r = 0.0f;
    s_u      = 0.0f;
    s_w      = 0.0f;
}

static void handle_request(void)
{
    uint8_t r = s_req;
    if (r == REQ_NONE) {
        return;
    }
    s_req = REQ_NONE;

    switch (r) {
    case REQ_START:
        if (s_state == ST_IDLE || s_state == ST_FALLEN) {
            s_hold_ticks = 0u;
            set_state(ST_READY, WHY_BTN);
        }
        break;
    case REQ_STOP:
        if (s_state != ST_FAULT) {
            motors_off();
            set_state(ST_IDLE, WHY_BTN);
        }
        break;
    case REQ_MTEST:
        if (s_state == ST_IDLE) {
            memset(s_mt_delta, 0, sizeof(s_mt_delta));
            s_mt_step  = 0u;
            s_mt_ticks = 0u;
            s_mt_start = Encoder_GetCount(k_mt_enc[0]);
            set_state(ST_MTEST, WHY_BTN);
        }
        break;
    case REQ_RECOVERED:
        if (s_state == ST_FAULT) {
            s_imu_fail = 0u;
            Att_Reset(&s_att);
            set_state(ST_IDLE, WHY_RECOVERED);
        }
        break;
    default:
        break;
    }
}

/* 모터 점검: 단계마다 STEP 동안 구동, GAP 동안 정지. 구동 구간의 엔코더 변화량을 기록 */
static void run_mtest(void)
{
    const uint32_t step_t = MS_TO_TICKS(MTEST_STEP_MS);
    const uint32_t gap_t  = MS_TO_TICKS(MTEST_GAP_MS);
    uint8_t i = s_mt_step;

    if (s_mt_ticks == 0u) {
        s_mt_start = Encoder_GetCount(k_mt_enc[i]);
    }
    s_mt_ticks++;

    if (s_mt_ticks <= step_t) {
        float d = k_mt_sign[i] * MTEST_DUTY;
        Motor_SetDuty(k_mt_motor[i], d);
        if (k_mt_motor[i] == MOTOR_LEFT) {
            s_duty_l = d;
        } else {
            s_duty_r = d;
        }
        if (s_mt_ticks == step_t) {
            s_mt_delta[i] = Encoder_GetCount(k_mt_enc[i]) - s_mt_start;
        }
    } else {
        motors_off();
        if (s_mt_ticks >= step_t + gap_t) {
            s_mt_ticks = 0u;
            s_mt_step++;
            if (s_mt_step >= MTEST_STEPS) {
                set_state(ST_IDLE, WHY_MTEST_DONE);
            }
        }
    }
}

static void control_run(float err)
{
    float vl = Encoder_GetSpeed(ENC_LEFT);    /* 원시값: KICK 판정용 (빠른 반응) */
    float vr = Encoder_GetSpeed(ENC_RIGHT);
    float x  = 0.5f * (float)(Encoder_GetCount(ENC_LEFT) + Encoder_GetCount(ENC_RIGHT));  /* RUN 시작 위치 기준 */
    /* D-58: IMU 읽기 실패 틱은 dt = 0으로 넘겨 적분을 멈춘다 (직전 각도로 P·D만 계산) */
    float dt = s_imu_fresh ? CTRL_DT_S : 0.0f;
    s_u = BalCtrl_Compute(&s_par.g, &s_cs, err, s_rate, 0.5f * (s_vl_f + s_vr_f), x, dt);

    /* D-57 좌우 보정: w > 0 = 왼쪽이 앞섬. 위치 차이(RUN 시작 기준)와 속도 차이 */
    float dpos = (float)(Encoder_GetCount(ENC_LEFT) - Encoder_GetCount(ENC_RIGHT));
    s_w = s_par.kw * dpos + s_par.kwd * (s_vl_f - s_vr_f);
    float ul, ur;
    BalCtrl_Split(s_u, s_w, s_par.g.u_max, &ul, &ur);
    /* 정적 보정: 같은 듀티에서 오른쪽이 30% 빠름 (TS-07 MTEST) -> 바퀴별 배율 */
    ul *= s_par.gain_l;
    ur *= s_par.gain_r;

    if (s_par.use_db) {
        /* D-55: KICK(출발 듀티)은 바퀴가 멈춰 있고 |u|가 충분히 클 때만. 서 있을 때 32%로 툭툭 치는 떨림 방지 */
        float aul = (ul >= 0.0f) ? ul : -ul;
        float aur = (ur >= 0.0f) ? ur : -ur;
        bool  kick_l = (aul >= BAL_KICK_MIN_U) && (vl < BAL_KICK_SPEED_CPS) && (vl > -BAL_KICK_SPEED_CPS);
        bool  kick_r = (aur >= BAL_KICK_MIN_U) && (vr < BAL_KICK_SPEED_CPS) && (vr > -BAL_KICK_SPEED_CPS);
        s_duty_l = BalCtrl_Deadband(ul,
                                    (kick_l ? BAL_KICK_L_FWD_PCT : BAL_DB_L_FWD_PCT) / 100.0f,
                                    (kick_l ? BAL_KICK_L_REV_PCT : BAL_DB_L_REV_PCT) / 100.0f,
                                    BAL_U_MIN, BAL_DB_RAMP_U);
        s_duty_r = BalCtrl_Deadband(ur,
                                    (kick_r ? BAL_KICK_R_FWD_PCT : BAL_DB_R_FWD_PCT) / 100.0f,
                                    (kick_r ? BAL_KICK_R_REV_PCT : BAL_DB_R_REV_PCT) / 100.0f,
                                    BAL_U_MIN, BAL_DB_RAMP_U);
    } else {
        s_duty_l = ul;
        s_duty_r = ur;
    }
    Motor_SetDuty(MOTOR_LEFT, s_duty_l);
    Motor_SetDuty(MOTOR_RIGHT, s_duty_r);
}

static void publish(void)
{
    s_seq++;            /* 홀수: 쓰는 중 */
    __DMB();
    s_snap.tick   = s_tick;
    s_snap.state  = s_state;
    s_snap.why    = s_why;
    s_snap.ax     = s_raw.ax;
    s_snap.ay     = s_raw.ay;
    s_snap.az     = s_raw.az;
    s_snap.acc_deg = s_acc_deg;
    s_snap.pitch  = s_att.pitch_deg;
    s_snap.rate   = s_rate;
    s_snap.u      = s_u;
    s_snap.u_i    = s_cs.u_i;
    s_snap.duty_l = s_duty_l;
    s_snap.duty_r = s_duty_r;
    s_snap.enc_l  = Encoder_GetCount(ENC_LEFT);
    s_snap.enc_r  = Encoder_GetCount(ENC_RIGHT);
    s_snap.imu_fail_total = s_imu_fail_total;
    memcpy(s_snap.mt_delta, s_mt_delta, sizeof(s_mt_delta));
    s_snap.per_min_cyc  = s_p_min;
    s_snap.per_max_cyc  = s_p_max;
    s_snap.exec_max_cyc = s_p_exec_max;
    s_snap.exec_sum_cyc = s_p_exec_sum;
    s_snap.win_n        = s_p_n;
    __DMB();
    s_seq++;            /* 짝수: 완료 */
}

static void timing_window(uint32_t t0, bool have_period)
{
    if (have_period) {
        uint32_t per = t0 - s_last_cyc;
        if (per < s_w_min) {
            s_w_min = per;
        }
        if (per > s_w_max) {
            s_w_max = per;
        }
    }
    s_last_cyc = t0;
}

void Bal_ControlIsr(void)
{
    uint32_t t0 = DWT->CYCCNT;
    timing_window(t0, s_tick > 0u);
    s_tick++;

    Encoder_Update(s_tick * (1000u / CTRL_HZ));
    /* D-58 속도 이동평균 (4샘플 = 20ms, 지연 약 7.5ms) */
    s_vbuf[0][s_vidx] = Encoder_GetSpeed(ENC_LEFT);
    s_vbuf[1][s_vidx] = Encoder_GetSpeed(ENC_RIGHT);
    s_vidx = (uint8_t)((s_vidx + 1u) % VEL_AVG_N);
    s_vl_f = 0.0f;
    s_vr_f = 0.0f;
    for (uint32_t k = 0; k < VEL_AVG_N; k++) {
        s_vl_f += s_vbuf[0][k];
        s_vr_f += s_vbuf[1][k];
    }
    s_vl_f /= (float)VEL_AVG_N;
    s_vr_f /= (float)VEL_AVG_N;
    handle_request();
    s_imu_fresh = false;

    if (!s_enabled) {
        if (s_state != ST_FAULT) {
            set_state(ST_FAULT, WHY_NO_HW);
        }
    } else if (s_state != ST_FAULT) {
        /* FAULT 중에는 I2C1을 건드리지 않는다 (메인 루프가 복구 중, D-46) */
        if (Imu_Read(&s_raw)) {
            s_imu_fail = 0u;
            s_imu_fresh = true;
            s_acc_deg = Imu_PitchAccelDeg(&s_raw);
            s_rate    = Imu_PitchRateDps(&s_raw);
            (void)Att_Update(&s_att, s_acc_deg, s_rate);
        } else {
            s_imu_fail++;
            s_imu_fail_total++;
            if (s_imu_fail >= IMU_FAIL_LIMIT) {
                motors_off();
                set_state(ST_FAULT, WHY_IMU_FAIL);
            }
        }
    }

    float err = s_att.pitch_deg - s_par.theta0;
    float abs_err = (err >= 0.0f) ? err : -err;

    switch (s_state) {
    case ST_READY:
        motors_off();
        /* D-58: 각도 ±2°와 각속도 10°/s 미만을 함께 1초 유지해야 출발. IMU 읽기 실패 틱이 끼면 처음부터 */
        if (s_imu_fresh && abs_err < BAL_START_WINDOW_DEG &&
            s_rate < BAL_START_RATE_DPS && s_rate > -BAL_START_RATE_DPS) {
            if (++s_hold_ticks >= MS_TO_TICKS(BAL_START_HOLD_MS)) {
                Encoder_Reset(ENC_LEFT);
                Encoder_Reset(ENC_RIGHT);   /* 위치 피드백(KX) 기준점 */
                BalCtrl_Reset(&s_cs);       /* 적분값 0에서 시작 (와인드업 방지 3) */
                set_state(ST_RUN, WHY_UPRIGHT);
            }
        } else {
            s_hold_ticks = 0u;
        }
        break;
    case ST_RUN:
        if (abs_err > BAL_FALL_DEG) {
            motors_off();
            set_state(ST_FALLEN, WHY_TILT);
        } else {
            control_run(err);
        }
        break;
    case ST_MTEST:
        run_mtest();
        break;
    case ST_IDLE:
    case ST_FALLEN:
    case ST_FAULT:
    default:
        motors_off();
        break;
    }

    /* 실행 시간과 1초 창 발행 */
    uint32_t exec = DWT->CYCCNT - t0;
    if (exec > s_w_exec_max) {
        s_w_exec_max = exec;
    }
    s_w_exec_sum += exec;
    if (++s_w_n >= CTRL_HZ) {
        s_p_min = s_w_min;
        s_p_max = s_w_max;
        s_p_exec_max = s_w_exec_max;
        s_p_exec_sum = s_w_exec_sum;
        s_p_n = s_w_n;
        s_w_min = UINT32_MAX;
        s_w_max = 0u;
        s_w_exec_max = 0u;
        s_w_exec_sum = 0u;
        s_w_n = 0u;
    }

    rec_push();
    publish();
}

/* ======================= 메인 루프 쪽 ======================= */

static void read_snap(bal_snap_t *out)
{
    uint32_t a, b;
    do {
        a = s_seq;
        __DMB();
        memcpy(out, &s_snap, sizeof(*out));
        __DMB();
        b = s_seq;
    } while ((a & 1u) || a != b);
}

/* float 없이 고정소수점 출력: v를 10^dec 배 정수로 */
static long fx(float v, float scale)
{
    float s = v * scale;
    return (long)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}

static const char *grav_axis(const bal_snap_t *s)
{
    int32_t x = s->ax, y = s->ay, z = s->az;
    int32_t ax = x < 0 ? -x : x, ay = y < 0 ? -y : y, az = z < 0 ? -z : z;
    if (ax >= ay && ax >= az) {
        return x >= 0 ? "+X" : "-X";
    }
    if (ay >= az) {
        return y >= 0 ? "+Y" : "-Y";
    }
    return z >= 0 ? "+Z" : "-Z";
}

void Bal_Init(const app_hw_status_t *hw)
{
    /* DWT 사이클 카운터 (주기 실측) */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    Att_Init(&s_att, ATT_TAU_S, CTRL_DT_S);
    BalCtrl_Reset(&s_cs);
    s_par.g.kp    = BAL_KP;
    s_par.g.kp2   = BAL_KP2;
    s_par.g.ki    = BAL_KI;
    s_par.g.kd    = BAL_KD;
    s_par.g.kv    = BAL_KV;
    s_par.g.kx    = BAL_KX;
    s_par.g.u_max = BAL_U_MAX;
    s_par.g.i_max = BAL_I_MAX;
    s_par.theta0  = BAL_THETA0_DEG;
    s_par.use_db  = (BAL_USE_DEADBAND != 0);
    s_par.kw      = BAL_KW;
    s_par.kwd     = BAL_KWD;
    s_par.gain_l  = BAL_GAIN_L;
    s_par.gain_r  = BAL_GAIN_R;

    s_enabled = hw->imu && hw->motor && hw->enc;
    s_state   = s_enabled ? ST_IDLE : ST_FAULT;
    s_why     = s_enabled ? WHY_BOOT : WHY_NO_HW;

    Bal_LogGains();
    Log_Printf("# DEADBAND HOLD L+%d L-%d R+%d R-%d / KICK L+%d L-%d R+%d R-%d %% (KICK below %ld cps and |u|>=%ld%%), ramp |u|<%ld%%\r\n",
               BAL_DB_L_FWD_PCT, BAL_DB_L_REV_PCT, BAL_DB_R_FWD_PCT, BAL_DB_R_REV_PCT,
               BAL_KICK_L_FWD_PCT, BAL_KICK_L_REV_PCT, BAL_KICK_R_FWD_PCT, BAL_KICK_R_REV_PCT,
               fx(BAL_KICK_SPEED_CPS, 1.0f), fx(BAL_KICK_MIN_U, 100.0f), fx(BAL_DB_RAMP_U, 100.0f));
    Log_Printf("# IMU mount %s (stand robot upright: # ATT g= must match up)\r\n", Imu_MountName());
    Log_Printf("# LIMIT start<%ld/10deg rate<%lddps for %lums, fall>%ld/10deg, imu_fail=%u, tau=%ld/100s\r\n",
               fx(BAL_START_WINDOW_DEG, 10.0f), fx(BAL_START_RATE_DPS, 1.0f), (unsigned long)BAL_START_HOLD_MS,
               fx(BAL_FALL_DEG, 10.0f), (unsigned)IMU_FAIL_LIMIT, fx(ATT_TAU_S, 100.0f));
    Log_Printf("# BUTTON (BTN1 PC10 or B1): short=start/stop, hold %lums in IDLE=motor test (lift wheels!)\r\n",
               (unsigned long)BTN_LONG_MS);
    if (!s_enabled) {
        Log_Printf("# BAL disabled: imu=%d motor=%d enc=%d\r\n", hw->imu, hw->motor, hw->enc);
    }
}

/* ---------- 튜닝 파라미터 (D-54) ---------- */
void Bal_GetParams(bal_params_t *out)
{
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    *out = s_par;
    __set_PRIMASK(pm);
}

void Bal_SetParams(const bal_params_t *in)
{
    /* 수십 바이트 복사라 1µs 미만. ISR이 KP는 새 값, KD는 옛 값으로 계산하는 일을 막는다 */
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    s_par = *in;
    __set_PRIMASK(pm);
}

void Bal_LogGains(void)
{
    bal_params_t p;
    Bal_GetParams(&p);
    /* 값 = 정수 / 스케일. 예: KP=2500/10000 -> 0.25 */
    Log_Printf("# GAIN t0=%ld/100deg KP=%ld/10000 KP2=%ld/10000 KI=%ld/10000 KD=%ld/100000 KV=%ld/10^7 KX=%ld/10^7 "
               "umax=%ld%% imax=%ld%% db=%s\r\n",
               fx(p.theta0, 100.0f), fx(p.g.kp, 10000.0f), fx(p.g.kp2, 10000.0f), fx(p.g.ki, 10000.0f), fx(p.g.kd, 100000.0f),
               fx(p.g.kv, 1.0e7f), fx(p.g.kx, 1.0e7f), fx(p.g.u_max, 100.0f), fx(p.g.i_max, 100.0f),
               p.use_db ? "ON" : "OFF");
    Log_Printf("# YAW gl=%ld/100 gr=%ld/100 KW=%ld/10^7 KWD=%ld/10^7\r\n",
               fx(p.gain_l, 100.0f), fx(p.gain_r, 100.0f), fx(p.kw, 1.0e7f), fx(p.kwd, 1.0e7f));
}

static void on_short_press(uint8_t st)
{
    switch (st) {
    case ST_IDLE:
    case ST_FALLEN:
        s_req = REQ_START;
        break;
    case ST_READY:
    case ST_RUN:
    case ST_MTEST:
        s_req = REQ_STOP;
        break;
    default:
        break;   /* FAULT: 복구는 자동 */
    }
}

static uint8_t cur_state(void)
{
    bal_snap_t s;
    read_snap(&s);
    return s.state;
}

bool Bal_CmdStart(void)
{
    uint8_t st = cur_state();
    if (st == ST_IDLE || st == ST_FALLEN) {
        s_req = REQ_START;
        return true;
    }
    return false;
}

void Bal_CmdStop(void)
{
    s_req = REQ_STOP;
}

bool Bal_CmdMtest(void)
{
    if (cur_state() == ST_IDLE) {
        s_req = REQ_MTEST;
        return true;
    }
    return false;
}

void Bal_TaskButton(uint32_t now_ms)
{
    /* BTN1(외부)과 B1(보드)을 같은 버튼으로 취급 */
    bool down = Btn_IsDown(BTN_1) || Btn_IsDown(BTN_B1);
    (void)Btn_Pressed(BTN_1);   /* 엣지 플래그는 쓰지 않으므로 비운다 */
    (void)Btn_Pressed(BTN_B1);

    bal_snap_t s;
    read_snap(&s);

    if (down && !s_btn_was_down) {
        s_btn_down_ms    = now_ms;
        s_btn_long_fired = false;
    } else if (down && !s_btn_long_fired && (now_ms - s_btn_down_ms) >= BTN_LONG_MS) {
        s_btn_long_fired = true;
        if (s.state == ST_IDLE) {
            s_req = REQ_MTEST;
        }
    } else if (!down && s_btn_was_down && !s_btn_long_fired) {
        on_short_press(s.state);   /* 짧게 누름은 뗄 때 처리 (길게 누름과 구분) */
    }
    s_btn_was_down = down;

    /* FAULT 복구 (D-36): 메인 루프에서만, 0.5초 간격으로 재시도 */
    if (s.state == ST_FAULT && s.why == WHY_IMU_FAIL && (now_ms - s_recover_last_ms) >= 500u) {
        s_recover_last_ms = now_ms;
        bool ok = Imu_Recover();
        Log_Printf("# IMU recover %s (bus=%d fix_count=%lu)\r\n", ok ? "OK" : "FAIL",
                   (int)Imu_GetLastBusResult(), (unsigned long)Imu_GetBusFixCount());
        if (ok) {
            s_req = REQ_RECOVERED;
        }
    }
}

void Bal_TaskLog(uint32_t now_ms)
{
    static uint32_t last_att_ms;
    bal_snap_t s;
    read_snap(&s);

    /* 상태 변화 */
    if (s.state != s_seen_state) {
        Log_Printf("# STATE %s -> %s (%s) t=%lu\r\n",
                   s_seen_state < ST_COUNT ? k_state_name[s_seen_state] : "-",
                   k_state_name[s.state], k_why_name[s.why], (unsigned long)now_ms);
        if (s.state == ST_RUN) {
            Log_Printf("# CSV tick5ms,pitch_cdeg,acc_cdeg,rate_ddps,u_pm,up_pm,ud_pm,ui_pm,"
                       "duty_l_pm,duty_r_pm,vl_cps,vr_cps,enc_l,enc_r,st,w_pm\r\n");
        }
        if (s_seen_state == ST_MTEST && s.why == WHY_MTEST_DONE) {
            for (int i = 0; i < MTEST_STEPS; i++) {
                int32_t d = s.mt_delta[i];
                bool dir_ok = (k_mt_sign[i] > 0.0f) ? (d >= MTEST_MIN_COUNTS) : (d <= -MTEST_MIN_COUNTS);
                Log_Printf("# MTEST %s duty=%+ld%% enc_delta=%+ld -> %s\r\n", k_mt_name[i],
                           fx(k_mt_sign[i] * MTEST_DUTY, 100.0f), (long)d,
                           dir_ok ? "PASS" : ((d > -MTEST_MIN_COUNTS && d < MTEST_MIN_COUNTS)
                                              ? "FAIL (not turning)" : "FAIL (wrong sign)"));
            }
        }
        s_seen_state = s.state;
    }

    /* 고속 기록 비우기 (D-56): ISR이 남긴 줄을 빠짐없이 출력 */
    while (s_rec_tail != s_rec_head) {
        uint32_t tail = s_rec_tail;
        __DMB();
        const bal_rec_t *r = &s_rec[tail];
        Log_Printf("%lu,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%ld,%ld,%u,%d\r\n",
                   (unsigned long)r->tick, r->pitch_cdeg, r->acc_cdeg, r->rate_ddps,
                   r->u_pm, r->up_pm, r->ud_pm, r->ui_pm, r->dl_pm, r->dr_pm,
                   r->vl_cps, r->vr_cps, (long)r->enc_l, (long)r->enc_r, (unsigned)r->state, r->w_pm);
        s_rec_tail = (tail + 1u) % REC_RING;
    }

    if (s.state == ST_RUN) {
        /* RUN 중에는 위 CSV만 */
    } else if ((now_ms - last_att_ms) >= PERIOD_ATT_LOG_MS) {
        last_att_ms = now_ms;
        /* 축 판별용: 원시 가속도, 중력이 실린 축, 가속도 피치, 필터 피치, 각속도 */
        Log_Printf("# ATT %s acc=%d,%d,%d g=%s pitch_acc=%ld pitch=%ld rate=%ld (cdeg,cdeg,ddps) enc=%ld,%ld\r\n",
                   k_state_name[s.state], s.ax, s.ay, s.az, grav_axis(&s),
                   fx(s.acc_deg, 100.0f), fx(s.pitch, 100.0f), fx(s.rate, 10.0f),
                   (long)s.enc_l, (long)s.enc_r);
    }
}

void Bal_TaskStat(uint32_t now_ms)
{
    static uint32_t prev_tick;
    bal_snap_t s;
    read_snap(&s);
    uint32_t cyc_per_us = SystemCoreClock / 1000000u;
    uint32_t avg_exec = s.win_n ? (s.exec_sum_cyc / s.win_n) : 0u;
    Log_Printf("# STAT t=%lu st=%s ticks/s=%lu period_us=%lu..%lu exec_us avg=%lu max=%lu imu_fail=%lu log_drop=%lu rec_drop=%lu\r\n",
               (unsigned long)now_ms, k_state_name[s.state], (unsigned long)(s.tick - prev_tick),
               (unsigned long)(s.per_min_cyc / cyc_per_us), (unsigned long)(s.per_max_cyc / cyc_per_us),
               (unsigned long)(avg_exec / cyc_per_us), (unsigned long)(s.exec_max_cyc / cyc_per_us),
               (unsigned long)s.imu_fail_total, (unsigned long)Log_GetDropped(),
               (unsigned long)s_rec_drop);
    prev_tick = s.tick;
}

/* LD2 패턴 (50ms 단위): IDLE 1Hz, READY 4Hz, RUN 켜짐, MTEST 2Hz, FALLEN/FAULT 10Hz
 * LED_STATUS(PB5) = RUN, LED_WARN(PB4) = FALLEN/FAULT (연결돼 있으면) */
void Bal_TaskLed(uint32_t now_ms)
{
    (void)now_ms;
    bal_snap_t s;
    read_snap(&s);
    s_led_phase++;
    bool on;
    switch (s.state) {
    case ST_IDLE:  on = (s_led_phase % 20u) < 10u; break;
    case ST_READY: on = (s_led_phase % 5u)  < 2u;  break;
    case ST_RUN:   on = true;                      break;
    case ST_MTEST: on = (s_led_phase % 10u) < 5u;  break;
    default:       on = (s_led_phase % 2u)  == 0u; break;
    }
    Led_Set(LED_BOARD, on);
    Led_Set(LED_STATUS, s.state == ST_RUN);
    Led_Set(LED_WARN, s.state == ST_FALLEN || s.state == ST_FAULT);
}
