#ifndef INC_ULTRASONIC_H_
#define INC_ULTRASONIC_H_

#include "main.h"

void Ultrasonic_Init(void);
void Ultrasonic_Trigger(void);
uint8_t Ultrasonic_GetDistance(void);
void Ultrasonic_FlushFilter(void); // 필터 초기화 함수 추가

#endif /* INC_ULTRASONIC_H_ */
