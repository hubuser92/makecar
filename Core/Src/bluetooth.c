#include "led.h"
#include "bluetooth.h"
#include "motor.h"
#include "servo.h"
#include "robot.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

extern UART_HandleTypeDef huart1;

static UART_HandleTypeDef *bt_huart;
static uint8_t rxData;
static BT_LedMode_t current_led_mode = BT_LED_OFF;
static bool debug_mode = false;

static char dde_buf[4] = {0,};
static int dde_idx = 0;

void Bluetooth_Init(UART_HandleTypeDef *huart) {
    bt_huart = huart;
    HAL_UART_Receive_IT(bt_huart, &rxData, 1);
}

BT_LedMode_t Bluetooth_GetLedMode(void) { return current_led_mode; }
void Bluetooth_SetLedMode(BT_LedMode_t mode) { current_led_mode = mode; }
bool Bluetooth_GetDebugMode(void) { return debug_mode; }

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == bt_huart->Instance) {
        if (rxData == 'D' || rxData == 'E') {
            dde_buf[dde_idx++] = rxData;
            if (dde_idx >= 3) {
                if (strncmp(dde_buf, "DDE", 3) == 0) {
                    Robot_SetMode(MODE_PUPPY);
                    HAL_UART_Transmit(&huart1, (uint8_t*)"[Mode] Puppy ON! Woof!\r\n", 24, 10);
                }
                dde_idx = 0;
                memset(dde_buf, 0, 4);
            }
        } else { dde_idx = 0; memset(dde_buf, 0, 4); }

        Bluetooth_HandleCommand(rxData);
        HAL_UART_Receive_IT(bt_huart, &rxData, 1);
    }
}

void Bluetooth_HandleCommand(uint8_t cmd) {
    DriveMode_t mode = Robot_GetMode();

    switch (cmd) {
        case 'F': if(mode == MODE_MANUAL) Motor_Forward(0); break; 
        case 'B': if(mode == MODE_MANUAL) Motor_Backward(0); break;
        case 'L': if(mode == MODE_MANUAL) Motor_TurnLeft(0); break;
        case 'R': if(mode == MODE_MANUAL) Motor_TurnRight(0); break;
        case 'S': if(mode == MODE_MANUAL) Motor_Stop(); break;

        case 'A': Robot_SetMode(MODE_AUTONOMOUS); HAL_UART_Transmit(&huart1, (uint8_t*)"[Mode] Autonomous\r\n", 19, 10); break;
        case 'T': Robot_SetMode(MODE_HDA); HAL_UART_Transmit(&huart1, (uint8_t*)"[Mode] HDA\r\n", 12, 10); break;
        case 'P': Robot_SetMode(MODE_MANUAL); HAL_UART_Transmit(&huart1, (uint8_t*)"[Mode] Manual RC\r\n", 18, 10); break;

        case '0': Robot_SetSpeedLevel(SPEED_SLOTH); HAL_UART_Transmit(&huart1, (uint8_t*)"[FSD] Sloth (45%)\r\n", 19, 10); break;
        case '1': Robot_SetSpeedLevel(SPEED_COMFORT); HAL_UART_Transmit(&huart1, (uint8_t*)"[FSD] Comfort (60%)\r\n", 21, 10); break;
        case '2': Robot_SetSpeedLevel(SPEED_STANDARD); HAL_UART_Transmit(&huart1, (uint8_t*)"[FSD] Standard (75%)\r\n", 22, 10); break;
        case '3': Robot_SetSpeedLevel(SPEED_RAPID); HAL_UART_Transmit(&huart1, (uint8_t*)"[FSD] Rapid (85%)\r\n", 19, 10); break;
        case '4': Robot_SetSpeedLevel(SPEED_MADMAX); HAL_UART_Transmit(&huart1, (uint8_t*)"[FSD] MAD MAX (100%)\r\n", 22, 10); break;
        case '5': Robot_TestTurn(1); break; // 좌측 90도 턴 테스트
        case '6': Robot_TestTurn(2); break; // 우측 90도 턴 테스트

        case 'Q': if (mode == MODE_HDA) Robot_RequestLaneChange(LANE_CHANGE_LEFT); else current_led_mode = BT_LED_LEFT; break;
        case 'C': if (mode == MODE_HDA) Robot_RequestLaneChange(LANE_CHANGE_RIGHT); else current_led_mode = BT_LED_RIGHT; break;
        case 'X': current_led_mode = BT_LED_OFF; break;
        case 'D': debug_mode = !debug_mode; break;
        case '7': Servo_SetAngle(SERVO_LEFT_END); break;  
        case '8': Servo_SetAngle(SERVO_CENTER); break;    
        case '9': Servo_SetAngle(SERVO_RIGHT_END); break; 
        default: break;
    }
}
