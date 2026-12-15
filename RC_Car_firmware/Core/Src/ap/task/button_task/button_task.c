/*
 * button_task.c
 *
 *  Created on: 2026. 11. 12.
 *      Author: kccistc
 *
 *  버튼은 btnQue로 알리기만 한다. 모드 처리는 ManualTask, 표시는 LcdTask 담당
 */

#include "button_task.h"
#include "cmsis_os.h"
#include "../../../driver/button/button.h"
#include "../../message.h"

static button_t btn_mode, btn_run_stop, btn_left, btn_right;

void button_task_init(void)
{
	button_init(&btn_mode,     GPIOC, GPIO_PIN_0);    /* 모드 전환 (자율 <-> 수동) */
	button_init(&btn_run_stop, GPIOC, GPIO_PIN_13);   /* 출발/정지: 보드 파란 버튼 B1 */
	button_init(&btn_left,     GPIOC, GPIO_PIN_1);
	button_init(&btn_right,    GPIOC, GPIO_PIN_2);
}

void button_task(void)
{
	if (button_getState(&btn_mode) == ACT_RELEASE) {
		osMessagePut(btnQueHandle, BTN_MODE, 10);
	}
	else if (button_getState(&btn_run_stop) == ACT_RELEASE) {
		osMessagePut(btnQueHandle, BTN_RUN_STOP, 10);
	}
	else if (button_getState(&btn_left) == ACT_RELEASE) {
		osMessagePut(btnQueHandle, BTN_LEFT, 10);
	}
	else if (button_getState(&btn_right) == ACT_RELEASE) {
		osMessagePut(btnQueHandle, BTN_RIGHT, 10);
	}
}
