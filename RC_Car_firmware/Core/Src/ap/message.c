/*
 * message.c
 *
 *  Created on: 2026. 11. 12.
 *      Author: kccistc
 */

#include "message.h"

/* 모드 + LCD 표시용 공유 상태. 전원을 켜면 자율 모드, 정지 상태 */
car_status_t car_status = {
	.mode = MODE_AUTO,
	.running = 0,
	.dir = STOP,
	.manual_state = MAN_STOP,
	.manual_speed = 450,
};
