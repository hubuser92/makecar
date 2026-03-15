/*
 * led.h
 *
 *  Created on: 2026. 2. 6.
 *      Author: betaboy
 */

#ifndef INC_LED_H_
#define INC_LED_H_

#include "stm32f4xx_hal.h"

#define SER_PIN       GPIO_PIN_13
#define SRCLK_PIN     GPIO_PIN_14
#define RCLK_PIN      GPIO_PIN_15
#define GPIO_PORT     GPIOB

// --- 내부 동작 모드 정의 ---
typedef enum {
    MODE_NONE,
    MODE_UP,
    MODE_DOWN,
    MODE_OFF,
    MODE_EYE_SCAN, // 댕댕이 탐색용
    MODE_HEARTBEAT, // 댕댕이 추적용
    MODE_SPARKLE    // 댕댕이 기쁨용
} LedMode_t;


// 초기화
void LED_Init(void);

// 엘리베이터 및 댕댕이용 애니메이션 함수들
void ledUp(void);   
void ledDown(void); 
void ledOff(void);  
void ledEyeScan(void);  // 추가
void ledHeartbeat(void); // 추가
void ledSparkle(void);   // 추가

#endif /* INC_LED_H_ */
