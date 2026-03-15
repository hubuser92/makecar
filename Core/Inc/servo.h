#ifndef INC_SERVO_H_
#define INC_SERVO_H_

#include "main.h"

// MG996R 서보 모터 물리적 최대 범위 설정 (5방향)
#define SERVO_RIGHT_END   500   // 0도
#define SERVO_RIGHT_MID   1000  // 45도
#define SERVO_CENTER      1500  // 90도 (정면)
#define SERVO_LEFT_MID    2000  // 135도
#define SERVO_LEFT_END    2500  // 180도

void Servo_Init(void);
void Servo_SetAngle(uint16_t target);
void Servo_Handle(void); // 논-블로킹 부드러운 이동 처리

#endif /* INC_SERVO_H_ */
