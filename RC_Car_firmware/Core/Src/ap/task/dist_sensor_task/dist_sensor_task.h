/*
 * dist_sensor_task.h
 *
 *  Created on: 2026. 11. 13.
 *      Author: kccistc
 */

#ifndef SRC_AP_TASK_DIST_SENSOR_TASK_DIST_SENSOR_TASK_H_
#define SRC_AP_TASK_DIST_SENSOR_TASK_DIST_SENSOR_TASK_H_

#include <stdint.h>

void dist_sensor_task_init(void);
void dist_sensor_task(void);
void dist_sensor_echoISR(uint16_t pin);

#endif /* SRC_AP_TASK_DIST_SENSOR_TASK_DIST_SENSOR_TASK_H_ */
