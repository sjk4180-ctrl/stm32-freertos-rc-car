/*
 * manual_task.h
 *
 *  수동 조종(버튼 / 블루투스 / PC) + 자율/수동 모드 전환 담당
 */

#ifndef SRC_AP_TASK_MANUAL_TASK_MANUAL_TASK_H_
#define SRC_AP_TASK_MANUAL_TASK_MANUAL_TASK_H_

void manual_task_init(void);
void manual_task(void);   /* 태스크 for(;;) 안에서 10ms마다 호출 */

#endif /* SRC_AP_TASK_MANUAL_TASK_MANUAL_TASK_H_ */
