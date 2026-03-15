#include "motor.h"
#include "tim.h"
#include "robot.h"

static int motor_state = 0; 

// --- 실측 데이터 기반 정밀 보정 설정 ---
#define RIGHT_TRIM_BASE  14

void Motor_Left_Control(int speed, int direction) {
    if (speed > 100) speed = 100;
    int pwm_val = (speed < 0 ? 0 : speed) * 10; 
    if (direction == 1) { 
        HAL_GPIO_WritePin(MOTOR_LEFT_IN1_GPIO_Port, MOTOR_LEFT_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_LEFT_IN2_GPIO_Port, MOTOR_LEFT_IN2_Pin, GPIO_PIN_SET);
    } else if (direction == -1) { 
        HAL_GPIO_WritePin(MOTOR_LEFT_IN1_GPIO_Port, MOTOR_LEFT_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_LEFT_IN2_GPIO_Port, MOTOR_LEFT_IN2_Pin, GPIO_PIN_RESET);
    } else { 
        HAL_GPIO_WritePin(MOTOR_LEFT_IN1_GPIO_Port, MOTOR_LEFT_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_LEFT_IN2_GPIO_Port, MOTOR_LEFT_IN2_Pin, GPIO_PIN_RESET);
    }
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pwm_val);
}

void Motor_Right_Control(int speed, int direction) {
    if (speed > 100) speed = 100;
    int pwm_val = (speed < 0 ? 0 : speed) * 10; 
    if (direction == 1) { 
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_GPIO_Port, MOTOR_RIGHT_IN2_Pin, GPIO_PIN_SET);
    } else if (direction == -1) { 
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_GPIO_Port, MOTOR_RIGHT_IN2_Pin, GPIO_PIN_RESET);
    } else { 
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_GPIO_Port, MOTOR_RIGHT_IN2_Pin, GPIO_PIN_RESET);
    }
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pwm_val);
}

void Motor_SetSpeed(int left, int right) {
    uint32_t pri = __get_PRIMASK();
    __disable_irq();
    Motor_Left_Control((left >= 0) ? left : -left, (left > 0) ? 1 : (left < 0 ? -1 : 0));
    Motor_Right_Control((right >= 0) ? right : -right, (right > 0) ? 1 : (right < 0 ? -1 : 0));
    __set_PRIMASK(pri);
}

void Motor_Forward(int speed) {
    motor_state = 1;
    int s = (speed == 0) ? Robot_GetCurrentSpeed() : speed;
    
    int l_val = s;
    int r_val = s + RIGHT_TRIM_BASE;

    // [최종 실측 데이터 기반 정밀 보정]
    if (s >= 100) { // Madmax: 우측 8cm 이탈 대응 -> 왼쪽 4% 대폭 감쇄
        l_val = s - 4;
    } 
    else if (s >= 85) { // Rapid: 우측 3cm 이탈 대응 -> 왼쪽 2% 감쇄
        l_val = s - 2;
    }
    else if (s >= 75) { // Standard: 왼쪽 3cm 이탈 대응 -> 오른쪽 Trim 2 낮춤
        r_val = s + (RIGHT_TRIM_BASE - 2);
    }
    else if (s >= 60) { // Comfort: 왼쪽 3cm 이탈 대응 -> 오른쪽 Trim 2 낮춤
        r_val = s + (RIGHT_TRIM_BASE - 2);
    }
    else { // Sloth (45): 왼쪽 5cm 이탈 대응 -> 오른쪽 Trim 4 대폭 낮춤
        r_val = s + (RIGHT_TRIM_BASE - 4);
    }
    
    Motor_SetSpeed(l_val, r_val);
}

void Motor_Backward(int speed) {
    motor_state = -1;
    int s = (speed == 0) ? Robot_GetCurrentSpeed() : speed;
    int l_val = s - 2;
    int r_val = s + RIGHT_TRIM_BASE;
    Motor_SetSpeed(-l_val, -r_val);
}

void Motor_TurnLeft(int speed) {
    motor_state = 2;
    int s = (speed == 0) ? Robot_GetCurrentSpeed() : speed;
    if (s < 60) s = 60;
    Motor_SetSpeed(-s, s + RIGHT_TRIM_BASE);
}

void Motor_TurnRight(int speed) {
    motor_state = 3;
    int s = (speed == 0) ? Robot_GetCurrentSpeed() : speed;
    if (s < 60) s = 60;
    Motor_SetSpeed(s, -(s + RIGHT_TRIM_BASE));
}

void Motor_Stop(void) {
    motor_state = 0;
    Motor_SetSpeed(0, 0);
}

int Motor_GetState(void) { return motor_state; }
