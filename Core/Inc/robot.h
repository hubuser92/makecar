#ifndef INC_ROBOT_H_
#define INC_ROBOT_H_

#include "main.h"
#include <stdbool.h>

typedef enum {
    MODE_MANUAL,
    MODE_AUTONOMOUS,
    MODE_HDA,
    MODE_PUPPY           // 댕댕이 모드 추가
} DriveMode_t;

typedef enum {
    LANE_CHANGE_LEFT,
    LANE_CHANGE_RIGHT
} LaneChangeDir_t;

typedef enum {
    SPEED_SLOTH = 45,
    SPEED_COMFORT = 60,
    SPEED_STANDARD = 75,
    SPEED_RAPID = 85,
    SPEED_MADMAX = 100
} SpeedLevel_t;

void Robot_Init(void);
void Robot_SetMode(DriveMode_t mode);
DriveMode_t Robot_GetMode(void);
void Robot_SetSpeedLevel(SpeedLevel_t level);
int Robot_GetCurrentSpeed(void);
void Robot_RequestLaneChange(LaneChangeDir_t dir);
void Robot_TestTurn(int dir); // 1:Left 90, 2:Right 90
void Robot_Handle(void);

#endif /* INC_ROBOT_H_ */
