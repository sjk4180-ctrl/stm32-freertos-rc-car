/*
 * direction_control.h
 *
 *  거리 센서 3개(정면, 좌 45도, 우 45도) 값을 받아서
 *  주행 방향(direction_status_t)을 결정해 directionQueue로 보낸다.
 */

#ifndef SRC_AP_TASK_DIRECTION_CONTROL_DIRECTION_CONTROL_H_
#define SRC_AP_TASK_DIRECTION_CONTROL_DIRECTION_CONTROL_H_

void direction_control_init(void);
void direction_control_task(void);   /* 태스크 for(;;) 안에서 계속 호출 */

#endif /* SRC_AP_TASK_DIRECTION_CONTROL_DIRECTION_CONTROL_H_ */
