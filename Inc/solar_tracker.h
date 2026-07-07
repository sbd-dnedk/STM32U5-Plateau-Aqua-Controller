#ifndef __SOLAR_TRACKER_H__
#define __SOLAR_TRACKER_H__

#include "main.h"

#define TRACK_STEP          8
#define TRACK_INTERVAL_MS   20
#define INERTIA_STEPS       3
#define SERVO_HOME_ANGLE    90

void SolarTracker_Init(void);
void SolarTracker_Update(void);
void SolarTracker_SetManualAngle(int16_t angle);  /* 手动设置舵机角度, 进入手动模式, 追光暂停 */

#endif /* __SOLAR_TRACKER_H__ */