/*
 * led.c
 *
 *  Created on: 2026. 2. 6.
 *      Author: betaboy
 */

#include "led.h"
#include "delay.h"

// --- 정적 변수 (상태 저장) ---
static LedMode_t last_mode = MODE_NONE; // 마지막으로 실행된 모드 기억
static uint32_t last_tick = 0;          // 시간 기록
static uint8_t step_index = 0;          // 진행 단계 (0~7)
static uint8_t current_pattern = 0;     // 현재 LED 모양
static int direction = 1;

extern void dataOut(uint8_t data);

// --- 하드웨어 제어 (Private) ---
void dataOut(uint8_t data)
{
  for(int i = 7; i >= 0; i--)
  {
    if(data & (1 << i)) HAL_GPIO_WritePin(GPIO_PORT, SER_PIN, GPIO_PIN_SET);
    else                HAL_GPIO_WritePin(GPIO_PORT, SER_PIN, GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIO_PORT, SRCLK_PIN, GPIO_PIN_SET);
    // delay_us(1); // 하드웨어 사양에 따라 조정 필요할 수 있으나 생략 가능
    HAL_GPIO_WritePin(GPIO_PORT, SRCLK_PIN, GPIO_PIN_RESET);
  }
  HAL_GPIO_WritePin(GPIO_PORT, RCLK_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIO_PORT, RCLK_PIN, GPIO_PIN_RESET);
}

// --- 공통 초기화 로직 (모드가 바뀔 때 호출) ---
static void ResetAnimation(LedMode_t new_mode)
{
    last_mode = new_mode;
    step_index = 0;
    current_pattern = 0;
    last_tick = HAL_GetTick();
    dataOut(0x00); // 일단 끔
}

// --- 공개 함수 ---

void LED_Init(void)
{
    ResetAnimation(MODE_OFF);
}

void ledLeft(void)
{
    // 1. 모드 전환 감지
    if (last_mode != MODE_UP)
    {
        ResetAnimation(MODE_UP);
    }

    // 2. 시간 체크 (80ms)
    uint32_t now = HAL_GetTick();
    if ((now - last_tick) < 80) return;

    // 3. 로직 실행
    last_tick = now;

    current_pattern |= (1 << step_index); // 아래에서 위로 쌓기
    dataOut(current_pattern);
    step_index++;

    // 4. 반복 초기화
    if (step_index >= 8)
    {
        step_index = 0;
        current_pattern = 0;
    }
}

void ledRight(void)
{
    // 1. 모드 전환 감지
    if (last_mode != MODE_DOWN)
    {
        ResetAnimation(MODE_DOWN);
    }

    // 2. 시간 체크
    uint32_t now = HAL_GetTick();
    if ((now - last_tick) < 80) return;

    // 3. 로직 실행
    last_tick = now;

    current_pattern |= (0x80 >> step_index); // 위에서 아래로 쌓기
    dataOut(current_pattern);
    step_index++;

    // 4. 반복 초기화
    if (step_index >= 8)
    {
        step_index = 0;
        current_pattern = 0;
    }
}

void ledOff(void)
{
    if (last_mode != MODE_OFF)
    {
        dataOut(0x00);
        last_mode = MODE_OFF;
    }
}

// 1. 눈동자 회전 (비글 호기심)
void ledEyeScan(void) {
    uint32_t now = HAL_GetTick();
    if (now - last_tick < 60) return;
    last_tick = now;
    if (last_mode != MODE_EYE_SCAN) { 
        current_pattern = 0x01; 
        direction = 1; 
        last_mode = MODE_EYE_SCAN; 
    }
    dataOut(current_pattern);
    if (direction) { 
        current_pattern <<= 1; 
        if (current_pattern == 0x80) direction = 0; 
    } else { 
        current_pattern >>= 1; 
        if (current_pattern == 0x01) direction = 1; 
    }
}

// 2. 심장 박동 (추적 집중)
void ledHeartbeat(void) {
    uint32_t now = HAL_GetTick();
    if (now - last_tick < 150) return;
    last_tick = now;
    if (last_mode != MODE_HEARTBEAT) { 
        current_pattern = 0x18; 
        last_mode = MODE_HEARTBEAT; 
    }
    if (current_pattern == 0x18) current_pattern = 0x3C;
    else if (current_pattern == 0x3C) current_pattern = 0xFF;
    else current_pattern = 0x18;
    dataOut(current_pattern);
}

// 3. 비글 광란의 파티 (매우 기쁨)
void ledSparkle(void) {
    uint32_t now = HAL_GetTick();
    if (now - last_tick < 50) return; 
    last_tick = now;
    if (last_mode != MODE_SPARKLE) { 
        step_index = 0; 
        last_mode = MODE_SPARKLE; 
    }
    
    static const uint8_t beagle_party[] = {0xAA, 0x55, 0xCC, 0x33, 0xF0, 0x0F, 0xFF, 0x00};
    dataOut(beagle_party[step_index++ % 8]);
}

void ledUp(void) { ledLeft(); }
void ledDown(void) { ledRight(); }
