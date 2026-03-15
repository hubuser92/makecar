#include "ultrasonic.h"
#include "tim.h"
#include "delay.h"
#include "gpio.h"
#include "motor.h"

#ifndef TRIG_Pin
#define TRIG_Pin GPIO_PIN_5
#define TRIG_GPIO_Port GPIOA
#endif

extern TIM_HandleTypeDef htim3;

static uint16_t IC_Value1 = 0;
static uint16_t IC_Value2 = 0;
static uint16_t echoTime = 0;
static uint16_t captureFlag = 0;
static volatile uint8_t distance = 250;

static uint8_t last_valid_distance = 250;
static int stop_confirm_count = 0; 

void Ultrasonic_Init(void) {
    HAL_TIM_Base_Start(&htim11);
    HAL_TIM_IC_Start_IT(&htim3, TIM_CHANNEL_1);
}

void Ultrasonic_Trigger(void) {
    captureFlag = 0;
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_CAPTUREPOLARITY(&htim3, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
    __HAL_TIM_ENABLE_IT(&htim3, TIM_IT_CC1);

    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    delay_us(2);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    delay_us(10);
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
}

uint8_t Ultrasonic_GetDistance(void) {
    // [핵심 수정] 타임아웃(에코 무응답) 처리 로직 개선
    // 센서에 너무 가까우면 에코를 놓쳐서 타이머가 계속 돌아감.
    if (captureFlag == 1 && __HAL_TIM_GET_COUNTER(&htim3) > 35000) {
        // 직전까지 20cm 이내였다가 갑자기 타임아웃이 났다면, 
        // 멀어진 게 아니라 너무 가까워져서 못 읽는 것(Dead-zone)으로 판단
        if (last_valid_distance < 20) {
            distance = 0; // 초접근 상태로 강제 할당
        } else {
            distance = 250; // 진짜 오픈된 공간
        }
        captureFlag = 0;
        __HAL_TIM_DISABLE_IT(&htim3, TIM_IT_CC1);
    }
    return distance;
}

void Ultrasonic_FlushFilter(void) {
    distance = 250;
    last_valid_distance = 250;
    captureFlag = 0;
    stop_confirm_count = 0;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_1) {
        if (captureFlag == 0) {
            IC_Value1 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            captureFlag = 1;
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_FALLING);
        } 
        else if (captureFlag == 1) {
            IC_Value2 = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            
            if (IC_Value2 > IC_Value1) echoTime = IC_Value2 - IC_Value1;
            else                      echoTime = (0xFFFF - IC_Value1) + IC_Value2;

            uint8_t raw = (uint8_t)(echoTime / 58);
            
            // 2cm 이하나 에러 값 처리
            if (raw == 0 || raw > 250) {
                // 측정 실패 시에도 이전 값이 위험 거리였다면 0cm 유지
                if (last_valid_distance < 20) distance = 0;
                else                          distance = 250;
            } else {
                // 노이즈 필터링
                if (last_valid_distance < 100 && raw > 200) {
                    distance = last_valid_distance;
                } else {
                    distance = raw;
                    last_valid_distance = raw;
                }
            }

            // 하드웨어 레벨 안전 정지 (10cm)
            if (distance < 10) {
                stop_confirm_count++;
                if (stop_confirm_count >= 2) {
                    if (Motor_GetState() == 1) Motor_Stop();
                }
            } else {
                stop_confirm_count = 0;
            }

            captureFlag = 0;
            __HAL_TIM_SET_CAPTUREPOLARITY(htim, TIM_CHANNEL_1, TIM_INPUTCHANNELPOLARITY_RISING);
            __HAL_TIM_DISABLE_IT(htim, TIM_IT_CC1);
        }
    }
}
