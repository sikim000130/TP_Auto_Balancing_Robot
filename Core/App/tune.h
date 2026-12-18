/**
 * @file    tune.h
 * @brief   UART 터미널 명령으로 실행 중 게인 변경 (D-54).
 *
 * 한 줄에 명령 하나, Enter(CR 또는 LF)로 실행. 대소문자 구분 없음.
 *   kp 0.3 | ki 0.5 | kd 0.01 | kv 0.0001 | kx 0.00005 | t0 0.8 | umax 1 | imax 0.3 | db 0/1
 *   get   현재 값 출력        help  명령 목록
 *   start / stop / mtest      버튼과 같은 동작
 * 바뀐 값은 전원을 끄면 사라진다. 정해지면 app_config.h에 옮겨 적는다.
 */
#ifndef TUNE_H
#define TUNE_H

#include <stdint.h>

void Tune_Init(void);
/** 메인 루프에서 주기적으로 호출. 받은 글자를 모아 한 줄이 되면 실행한다. */
void Tune_Task(uint32_t now_ms);

#endif /* TUNE_H */
