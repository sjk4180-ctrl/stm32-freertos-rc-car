/*
 * dist_sensor_task.c
 *
 *  Created on: 2026. 11. 13.
 *      Author: kccistc
 */

#include "dist_sensor_task.h"
#include "../../../driver/HCSR04/HCSR04.h"
#include "cmsis_os.h"
#include "../../message.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

#define DIST_FAIL_CM  400

static hcsr04_t s_forward,s_right,s_left;


distance_data d;

extern TIM_HandleTypeDef htim2;

void dist_sensor_task_init(void)
{
	HCSR04_init(&s_left, GPIOC, GPIO_PIN_4, GPIOA, GPIO_PIN_10, &htim2);
	HCSR04_init(&s_forward, GPIOB, GPIO_PIN_1, GPIOA, GPIO_PIN_8, &htim2);
	HCSR04_init(&s_right, GPIOB, GPIO_PIN_2, GPIOA, GPIO_PIN_9, &htim2);
}

static uint16_t measure_dist(hcsr04_t *s)
{
	uint32_t us;
	hcsr04_status_t st = HCSR04_start(s);
	if (st != HCSR04_OK) return DIST_FAIL_CM;

	do {
		osDelay(1);
		st = HCSR04_getResult(s, &us);
	} while (st == HCSR04_IN_PROGRESS);

	if (st != HCSR04_OK) return DIST_FAIL_CM;
	return us * 17 / 1000;
}

void dist_sensor_task(void)
{
	d.d_front = measure_dist(&s_forward);
	osDelay(10);
	d.d_left = measure_dist(&s_left);
	osDelay(10);
	d.d_right = measure_dist(&s_right);
	osDelay(10);
	xQueueSend(distQueHandle, &d, 0);

	static uint32_t last_print_ms = 0;
	if (HAL_GetTick() - last_print_ms >= 500) {
		last_print_ms = HAL_GetTick();

		char buf[40];
		snprintf(buf, sizeof(buf), "F:%3u  L:%3u  R:%3u\r\n",
		         (unsigned)d.d_front, (unsigned)d.d_left, (unsigned)d.d_right);
		HAL_UART_Transmit(&huart2, (uint8_t *)buf, strlen(buf), 10);
	}
}

void dist_sensor_echoISR(uint16_t pin)
{
	switch (pin) {
	case GPIO_PIN_8:  HCSR04_echoISR(&s_forward); break;   /* 정면 Echo  = PA8  */
	case GPIO_PIN_10: HCSR04_echoISR(&s_left);    break;   /* 왼쪽 Echo  = PA10 */
	case GPIO_PIN_9:  HCSR04_echoISR(&s_right);   break;   /* 오른쪽 Echo = PA9 */
	default: break;
	}
}


