/*
 * motor_control_task.c
 *
 *  Created on: 2026. 11. 12.
 *      Author: kccistc
 *
 *  directionQueue로 받은 "좌우 바퀴 속도"대로 모터만 돌린다.
 *  어느 모드가 보냈는지는 신경 쓰지 않음 (자율: DirectionTask, 수동: ManualTask)
 *  모터 핀을 건드리는 곳은 이 파일 하나뿐이어야 한다.
 */
#include "motor_control_task.h"
#include "../../../driver/dc_motor/dc_motor.h"
#include "../../message.h"
#include "cmsis_os.h"

extern TIM_HandleTypeDef htim3;

static motor_t motor_l, motor_r;

static void motor_set_wheel(motor_t *m, int16_t speed)
{
	if (speed >  999) speed =  999;
	if (speed < -999) speed = -999;

	if (speed >= 0) {   /* 전진: GPIO1=L, GPIO2=H */
		HAL_GPIO_WritePin(m->GPIO1, m->GPIO1_Pin, GPIO_PIN_RESET);
		HAL_GPIO_WritePin(m->GPIO2, m->GPIO2_Pin, GPIO_PIN_SET);
	} else {            /* 후진 */
		HAL_GPIO_WritePin(m->GPIO1, m->GPIO1_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(m->GPIO2, m->GPIO2_Pin, GPIO_PIN_RESET);
		speed = -speed;
	}
	__HAL_TIM_SET_COMPARE(m->htim, m->Ch, (uint32_t)speed);
}

void motor_control_task_init(void)
{
	motor_init(&motor_r, &htim3, TIM_CHANNEL_1, GPIOB, GPIO_PIN_6, GPIOA, GPIO_PIN_7);
	motor_init(&motor_l, &htim3, TIM_CHANNEL_3, GPIOA, GPIO_PIN_5, GPIOA, GPIO_PIN_6);

	/* 정지 상태로 PWM 한 번만 시작 */
	motor_set_wheel(&motor_l, 0);
	motor_set_wheel(&motor_r, 0);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
}

void motor_control_task(void)
{
	static uint8_t  has_cmd = 0;
	static uint32_t last_cmd = 0;
	uint32_t cmd;

	if (xQueueReceive(directionQueueHandle, &cmd, 0) != pdTRUE) return;   /* 새 명령 없음 */
	if (has_cmd && cmd == last_cmd) return;                               /* 바뀐 게 없음 */

	motor_set_wheel(&motor_l, MOTOR_CMD_LEFT(cmd));
	motor_set_wheel(&motor_r, MOTOR_CMD_RIGHT(cmd));

	last_cmd = cmd;
	has_cmd = 1;
}
