#ifndef __BLUETOOTH_H
#define __BLUETOOTH_H

#include "main.h"
#include <stdbool.h>

// LED 제어 모드 정의
typedef enum {
    BT_LED_OFF,
    BT_LED_LEFT,
    BT_LED_RIGHT
} BT_LedMode_t;

void Bluetooth_Init(UART_HandleTypeDef *huart);
void Bluetooth_HandleCommand(uint8_t cmd);
BT_LedMode_t Bluetooth_GetLedMode(void);
void Bluetooth_SetLedMode(BT_LedMode_t mode); // LED 모드 강제 설정 기능 추가
bool Bluetooth_GetDebugMode(void); // 디버그 모드 상태 확인

#endif /* __BLUETOOTH_H */
