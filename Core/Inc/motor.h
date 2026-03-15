#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

// 모터 속도 설정 (0 ~ 100)
void Motor_Forward(int speed);
void Motor_Backward(int speed);
void Motor_TurnLeft(int speed);
void Motor_TurnRight(int speed);
void Motor_Stop(void);
int Motor_GetState(void);
void Motor_SetSpeed(int left, int right); // 좌우 속도 개별 제어

// 내부 제어 함수
void Motor_Left_Control(int speed, int direction);
void Motor_Right_Control(int speed, int direction);

#endif /* __MOTOR_H */
