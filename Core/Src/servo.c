#include "servo.h"
#include "tim.h"

extern TIM_HandleTypeDef htim4; // CubeMX에서 생성된 핸들러 사용

static uint16_t currentPosition = SERVO_CENTER; // 초기 위치: 정면
static uint16_t targetPosition  = SERVO_CENTER;
static uint32_t prevTime = 0;

/**
  * @brief 서보 모터 초기화 및 PWM 시작
  */
void Servo_Init(void) {
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, currentPosition);
}

/**
  * @brief 서보 모터 목표 각도 설정 (0~180도에 해당)
  */
void Servo_SetAngle(uint16_t target) {
    targetPosition = target;
}

/**
  * @brief 서보 모터를 부드럽게(논-블로킹) 이동시키기 위해 main 루프에서 계속 호출
  */
void Servo_Handle(void) {
    uint32_t now = HAL_GetTick();
    
    // 5ms마다 실행
    if (now - prevTime < 5) return;
    prevTime = now;

    // 이동 단위를 100에서 2000으로 상향 (사실상 즉시 이동 명령)
    if (currentPosition < targetPosition) {
        currentPosition += 2000; 
        if (currentPosition > targetPosition) currentPosition = targetPosition;
    } 
    else if (currentPosition > targetPosition) {
        currentPosition -= 2000;
        if (currentPosition < targetPosition) currentPosition = targetPosition;
    }

    // PWM 값 반영
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, currentPosition);
}
