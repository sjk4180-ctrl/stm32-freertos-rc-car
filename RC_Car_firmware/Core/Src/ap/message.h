/*
 * message.h
 *
 *  Created on: 2026. 11. 12.
 *      Author: kccistc
 *
 *  태스크끼리 주고받는 메시지 정의 (자율 모드 + 수동 모드 공용)
 */

#ifndef SRC_AP_MESSAGE_H_
#define SRC_AP_MESSAGE_H_

#include "cmsis_os.h"

/* ---------------- 큐 / 뮤텍스 (freertos.c에서 생성) ---------------- */
extern osMessageQId btnQueHandle;          /* ButtonTask   -> ManualTask (모드 관리)  */
extern osMessageQId commQueueHandle;       /* CommTask     -> ManualTask              */
extern osMessageQId distQueHandle;         /* DistanceTask -> DirectionTask           */
extern osMessageQId directionQueueHandle;  /* 자율/수동 -> MotorTask : 바퀴 속도 명령 (길이 1) */
extern osMutexId    lcdMutexHandle;

/* ---------------- 버튼 / 통신 ---------------- */
typedef enum {BTN_NO, BTN_RUN_STOP, BTN_LEFT, BTN_RIGHT, BTN_MODE} btn_status_t;
typedef enum {COMM_NO, COMM_RUN, COMM_STOP, COMM_SPEED, COMM_BACK, COMM_LEFT, COMM_RIGHT} comm_status_t;

/* ---------------- 거리 ---------------- */
typedef struct{
	uint16_t d_left;
	uint16_t d_front;
	uint16_t d_right;
}distance_data;

/* ---------------- 자율 모드 방향 (LCD 표시와 속도표용) ---------------- */
typedef enum{
	FAST_FORWARD,SLOW_FORWARD,RIGHT,LEFT,SLIGHT_RIGHT,SLIGHT_LEFT,BACKWARD,U_TURN,STOP
}direction_status_t;

/* ---------------- 수동 모드 상태 ---------------- */
typedef enum {MAN_STOP, MAN_RUN, MAN_BACK, MAN_LEFT, MAN_RIGHT} manual_state_t;

/* ---------------- 모터 명령 ----------------
 * directionQueue에는 "좌우 바퀴 속도"를 uint32 하나로 묶어서 보낸다.
 * 속도: -999 ~ +999 (+전진, -후진). MotorTask는 이 값대로 바퀴만 돌린다. */
#define MOTOR_CMD(l, r)     ((uint32_t)(uint16_t)(int16_t)(l) | ((uint32_t)(uint16_t)(int16_t)(r) << 16))
#define MOTOR_CMD_LEFT(c)   ((int16_t)(uint16_t)((c) & 0xFFFFu))
#define MOTOR_CMD_RIGHT(c)  ((int16_t)(uint16_t)((c) >> 16))

/* ---------------- 모드 + LCD 표시용 공유 상태 ----------------
 * mode, running   : ManualTask(모드 관리)만 씀
 * dir, d_*        : DirectionTask만 씀
 * manual_*        : ManualTask만 씀
 * LcdTask는 읽기만 한다 */
typedef enum {MODE_AUTO = 0, MODE_MANUAL} car_mode_t;

typedef struct{
	volatile uint8_t  mode;          /* car_mode_t */
	volatile uint8_t  running;       /* 자율 모드에서 주행 중이면 1 */
	volatile uint8_t  dir;           /* 자율 모드에서 마지막으로 보낸 direction_status_t */
	volatile uint8_t  manual_state;  /* manual_state_t */
	volatile int16_t  manual_speed;  /* 수동 모드 속도 (0~1000) */
	volatile uint16_t d_left;        /* 필터 거친 거리 (cm) */
	volatile uint16_t d_front;
	volatile uint16_t d_right;
}car_status_t;

extern car_status_t car_status;

#endif /* SRC_AP_MESSAGE_H_ */
