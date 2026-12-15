/*
 * lcd_task.h
 *
 *  주행 상태와 거리 값을 LCD(16x2)에 표시한다.
 *  반드시 다른 태스크보다 낮은 우선순위로 돌릴 것.
 */

#ifndef SRC_AP_TASK_LCD_TASK_LCD_TASK_H_
#define SRC_AP_TASK_LCD_TASK_LCD_TASK_H_

void lcd_task_init(void);
void lcd_task(void);   /* 태스크 for(;;) 안에서 계속 호출 (안에서 250ms 쉼) */

#endif /* SRC_AP_TASK_LCD_TASK_LCD_TASK_H_ */
