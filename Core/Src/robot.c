#include "robot.h"
#include "motor.h"
#include "ultrasonic.h"
#include "servo.h"
#include "bluetooth.h"
#include "led.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static volatile DriveMode_t current_mode = MODE_MANUAL;
static int current_speed = SPEED_STANDARD;
static uint32_t robot_timer = 0;
static uint32_t state_timeout_timer = 0;

typedef enum {
    STATE_FORWARD, STATE_STOP, STATE_BACKWARD,
    STATE_SCAN_START, STATE_SCAN_WAIT, STATE_SCAN_READ, STATE_CHOOSE_DIRECTION, STATE_TURN,
    STATE_HDA_CHECK_SIDE_WAIT, STATE_HDA_CHECK_SIDE_READ, STATE_HDA_LANE_STEP1, STATE_HDA_LANE_STEP2, STATE_HDA_LANE_STEP3,
    STATE_TEST_FORWARD, STATE_TEST_STOP, STATE_TEST_TURN
} RobotState_t;

typedef enum { PUPPY_IDLE, PUPPY_PATROL, PUPPY_OBSERVE, PUPPY_INTERACT, PUPPY_AVOID, PUPPY_EXIT } PuppyState_t;

static RobotState_t robot_state = STATE_FORWARD;
static PuppyState_t puppy_state = PUPPY_IDLE;

static uint8_t scan_results[5]; 
static int scan_idx = 0;
static int multi_sample_count = 0;
static const uint16_t scan_angles[5] = {SERVO_RIGHT_END, SERVO_RIGHT_MID, SERVO_CENTER, SERVO_LEFT_MID, SERVO_LEFT_END};

static uint32_t turn_duration = 0;
static LaneChangeDir_t target_lane_dir;
static int forward_detect_count = 0;
static int current_turn_dir = 0;

// [댕댕이 독립 변수]
static int dde_step = 0;
static uint32_t dde_action_timer = 0;
static uint32_t dde_mood_timer = 0;
static uint32_t dde_mood_duration = 5000;
static int dde_scan_idx = 0; 
static uint32_t dde_led_timer = 0;
static int dde_patrol_style = 0;
static uint8_t dde_prev_dist = 0;

extern UART_HandleTypeDef huart1;

#define CHECK_MODE() if(current_mode == MODE_MANUAL && robot_state != STATE_TEST_FORWARD && robot_state != STATE_TEST_STOP && robot_state != STATE_TEST_TURN) return

static void DDE_Log(const char* msg) {
    HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 100);
}

void Robot_Init(void) { current_mode = MODE_MANUAL; }

void Robot_SetMode(DriveMode_t mode) {
    if (mode == MODE_MANUAL) {
        current_mode = MODE_MANUAL; Motor_Stop(); Servo_SetAngle(SERVO_CENTER); robot_state = STATE_FORWARD;
    } else {
        current_mode = mode; Servo_SetAngle(SERVO_CENTER); robot_timer = HAL_GetTick(); state_timeout_timer = HAL_GetTick(); forward_detect_count = 0;
        robot_state = STATE_FORWARD;
        if (mode == MODE_PUPPY) { puppy_state = PUPPY_PATROL; dde_scan_idx = 1; dde_patrol_style = 0; DDE_Log("[DDE] Mode ON!\r\n"); }
    }
}

DriveMode_t Robot_GetMode(void) { return current_mode; }
void Robot_SetSpeedLevel(SpeedLevel_t level) { current_speed = (int)level; }
int Robot_GetCurrentSpeed(void) { return current_speed; }

void Robot_RequestLaneChange(LaneChangeDir_t dir) {
    if (current_mode != MODE_HDA) return; 
    target_lane_dir = dir; robot_state = STATE_HDA_CHECK_SIDE_WAIT; robot_timer = HAL_GetTick(); state_timeout_timer = HAL_GetTick();
    if (dir == LANE_CHANGE_LEFT) Servo_SetAngle(SERVO_LEFT_END); else Servo_SetAngle(SERVO_RIGHT_END);
}

// [공통 튜닝값 정의 - 단순화 및 통합]
#define TURN_90_LEFT   678
#define TURN_90_RIGHT  688
#define TURN_U_TURN    1450

void Robot_TestTurn(int dir) {
    current_turn_dir = dir; 
    robot_timer = HAL_GetTick();
    state_timeout_timer = HAL_GetTick();
    robot_state = STATE_TEST_FORWARD;
    DDE_Log("[Test] 90-Deg Sync Start\r\n");
}

static void Safe_Motor_Cmd(void (*func)(int), int arg) { if (current_mode != MODE_MANUAL) func(arg); }
static void Safe_Motor_SetSpeed(int l, int r) { if (current_mode != MODE_MANUAL) Motor_SetSpeed(l, r); }

void Robot_Handle(void) {
    if (robot_state != STATE_TEST_FORWARD && robot_state != STATE_TEST_STOP && robot_state != STATE_TEST_TURN) { CHECK_MODE(); }
    uint32_t now = HAL_GetTick();

    if (robot_state != STATE_FORWARD && robot_state != STATE_TEST_FORWARD && (now - state_timeout_timer > 10000)) {
        robot_state = STATE_FORWARD; state_timeout_timer = now; Motor_Stop(); Servo_SetAngle(SERVO_CENTER);
    }

    // --- 테스트 모드 시퀀스 ---
    if (robot_state == STATE_TEST_FORWARD) {
        Motor_Forward(current_speed);
        if (now - robot_timer > 450) { Motor_Stop(); robot_timer = now; robot_state = STATE_TEST_STOP; }
        return;
    }
    if (robot_state == STATE_TEST_STOP) {
        if (now - robot_timer > 150) { 
            robot_timer = now;
            if (current_turn_dir == 1) { turn_duration = TURN_90_LEFT; Motor_TurnLeft(65); }
            else { turn_duration = TURN_90_RIGHT; Motor_TurnRight(65); }
            robot_state = STATE_TEST_TURN;
        }
        return;
    }
    if (robot_state == STATE_TEST_TURN) {
        if (now - robot_timer > turn_duration) { Motor_Stop(); DDE_Log("[Test] Complete\r\n"); robot_timer = now; robot_state = STATE_FORWARD; if (current_mode == MODE_MANUAL) Motor_Stop(); }
        if (current_turn_dir == 1) ledLeft(); else if (current_turn_dir == 2) ledRight();
        return;
    }

    // --- 댕댕이 모드 로직 (생략) ---
    if (current_mode == MODE_PUPPY) {
        uint32_t scan_wait = (dde_scan_idx == 0 || dde_scan_idx == 3) ? 800 : 500;
        if (now - robot_timer >= scan_wait) { 
            static const uint16_t dde_angles[] = {SERVO_RIGHT_END, SERVO_CENTER, SERVO_LEFT_MID, SERVO_CENTER};
            dde_scan_idx = (dde_scan_idx + 1) % 4;
            Servo_SetAngle(dde_angles[dde_scan_idx]); Ultrasonic_Trigger(); robot_timer = now; 
            if (now % 2500 < 50) dde_patrol_style = now % 3; 
        }
        uint8_t dist = Ultrasonic_GetDistance();
        switch (puppy_state) {
            case PUPPY_PATROL:
                if (now - dde_led_timer > 150) { ledEyeScan(); dde_led_timer = now; }
                if (dist > 0 && dist < 50) { Motor_Stop(); Servo_SetAngle(SERVO_CENTER); dde_prev_dist = dist; dde_action_timer = now; puppy_state = PUPPY_OBSERVE; DDE_Log("[DDE] Object Spotted!\r\n"); }
                else {
                    if (dde_patrol_style == 1)      Motor_SetSpeed(50, 30);
                    else if (dde_patrol_style == 2) { if ((now / 1200) % 2) Motor_SetSpeed(50, 35); else Motor_SetSpeed(35, 50); }
                    else Motor_Forward(45);
                }
                break;
            case PUPPY_OBSERVE:
                ledHeartbeat();
                if (now - dde_action_timer > 600) {
                    if (abs(dist - dde_prev_dist) > 2 || dist > 35) { DDE_Log("[DDE] MASTER FOUND!\r\n"); puppy_state = PUPPY_INTERACT; dde_mood_timer = now; dde_mood_duration = 5000 + (now % 4000); dde_action_timer = now; dde_step = 0; }
                    else { DDE_Log("[DDE] Just a wall. Avoid.\r\n"); puppy_state = PUPPY_AVOID; dde_action_timer = now; }
                }
                break;
            case PUPPY_INTERACT:
                if (now - dde_led_timer > 150) { ledSparkle(); dde_led_timer = now; }
                if (now - dde_mood_timer > dde_mood_duration) { DDE_Log("[DDE] Interaction End.\r\n"); puppy_state = PUPPY_EXIT; dde_action_timer = now; }
                else {
                    if (dist > 45) Motor_Forward(35); else if (dist < 28) Motor_Backward(35); else Motor_Stop();
                    if (now - dde_action_timer > 750) {
                        dde_step = (dde_step + 1) % 12;
                        switch(dde_step) { case 0: Servo_SetAngle(SERVO_LEFT_END); break; case 1: Servo_SetAngle(SERVO_RIGHT_END); break; case 2: Motor_SetSpeed(50, -50); break; case 3: Motor_Stop(); break; case 4: Motor_SetSpeed(-50, 50); break; case 5: Motor_Stop(); break; case 6: Servo_SetAngle(SERVO_LEFT_MID); Motor_SetSpeed(40, -10); break; case 7: Motor_SetSpeed(-10, 40); break; case 8: Motor_Stop(); break; case 9: Servo_SetAngle(SERVO_CENTER); break; case 10: Motor_SetSpeed(40, 40); HAL_Delay(80); Motor_Stop(); break; case 11: Motor_Stop(); break; }
                        dde_action_timer = now;
                    }
                }
                break;
            case PUPPY_AVOID: Motor_SetSpeed(55, -20); if (now - dde_action_timer > 1200) { Motor_Stop(); puppy_state = PUPPY_PATROL; } break;
            case PUPPY_EXIT: if (now - dde_action_timer < 600) { Motor_Backward(40); } else if (now - dde_action_timer < 1400) { Motor_TurnRight(55); } else { DDE_Log("[DDE] Resuming Patrol.\r\n"); Motor_Stop(); puppy_state = PUPPY_PATROL; } break;
            default: puppy_state = PUPPY_PATROL; break;
        }
        return;
    }

    // --- 자율주행/HDA 방향지시등 ---
    if (current_mode == MODE_AUTONOMOUS || current_mode == MODE_HDA) {
        if (robot_state == STATE_TURN) { if (current_turn_dir == 1) ledLeft(); else if (current_turn_dir == 2) ledRight(); }
        else if (robot_state >= STATE_HDA_CHECK_SIDE_WAIT && robot_state <= STATE_HDA_LANE_STEP3) { if (target_lane_dir == LANE_CHANGE_LEFT) ledLeft(); else ledRight(); }
        else { ledOff(); }
    }

    if (robot_state == STATE_FORWARD) {
        if (now - robot_timer >= 50) { Ultrasonic_Trigger(); robot_timer = now; }
        uint8_t d = Ultrasonic_GetDistance();
        if (d > 0 && d < 18) { forward_detect_count++; if (forward_detect_count >= 15) { Motor_Stop(); robot_state = STATE_STOP; robot_timer = now; state_timeout_timer = now; forward_detect_count = 0; return; } }
        else { forward_detect_count = 0; Safe_Motor_Cmd(Motor_Forward, current_speed); }
    }

    switch (robot_state) {
        case STATE_FORWARD: break;
        case STATE_STOP:
            if (now - robot_timer > 100) {
                if (current_mode == MODE_HDA) { if (Ultrasonic_GetDistance() > 25) { robot_state = STATE_FORWARD; } Ultrasonic_Trigger(); robot_timer = now; }
                else { Motor_Backward(current_speed); robot_timer = now; robot_state = STATE_BACKWARD; state_timeout_timer = now; }
            }
            break;
        case STATE_BACKWARD:
            if (now - robot_timer > 150) { Motor_Stop(); scan_idx = 0; robot_state = STATE_SCAN_START; robot_timer = now; }
            break;
        case STATE_SCAN_START:
            Servo_SetAngle(scan_angles[scan_idx]); Ultrasonic_FlushFilter(); multi_sample_count = 0; robot_timer = now; robot_state = STATE_SCAN_WAIT; state_timeout_timer = now;
            break;
        case STATE_SCAN_WAIT:
            uint32_t wait = (scan_idx == 0) ? 900 : 550; 
            if (now - robot_timer > wait) { Ultrasonic_Trigger(); robot_timer = now; robot_state = STATE_SCAN_READ; }
            break;
        case STATE_SCAN_READ:
            if (now - robot_timer > 120) { 
                multi_sample_count++;
                if (multi_sample_count < 2) { Ultrasonic_Trigger(); robot_timer = now; }
                else {
                    scan_results[scan_idx] = Ultrasonic_GetDistance();
                    scan_idx++;
                    if (scan_idx < 5) robot_state = STATE_SCAN_START;
                    else              robot_state = STATE_CHOOSE_DIRECTION;
                    robot_timer = now; state_timeout_timer = now;
                }
            }
            break;
        case STATE_CHOOSE_DIRECTION: {
            Servo_SetAngle(SERVO_CENTER);
            uint8_t r90 = scan_results[0]; uint8_t r45 = scan_results[1]; uint8_t f00 = scan_results[2]; uint8_t l45 = scan_results[3]; uint8_t l90 = scan_results[4];
            int pwr = 65; char auto_log[60];
            // [개선] 사선 보정 감도 대폭 하향 (지그재그 방지)
            // 1. 벽이 아주 가까이 있고(30cm), 2. 사선 거리가 정면보다 압도적으로(25cm) 멀 때만 수행
            bool is_skewed_left = (l45 < f00 && f00 < r45 && l45 < 30 && (r45 - l45) > 25);
            bool is_skewed_right = (r45 < f00 && f00 < l45 && r45 < 30 && (l45 - r45) > 25);

            if (r90 >= 25 && r90 > l90 + 10) { 
                turn_duration = TURN_90_RIGHT; current_turn_dir = 2; sprintf(auto_log, "[Auto] 90-Deg Right. (%dms)\r\n", turn_duration); 
            } else if (l90 >= 25 && l90 > r90 + 10) {
                turn_duration = TURN_90_LEFT; current_turn_dir = 1; sprintf(auto_log, "[Auto] 90-Deg Left. (%dms)\r\n", turn_duration); 
            } else if (is_skewed_left) { 
                turn_duration = 160; current_turn_dir = 2; sprintf(auto_log, "[Auto] Skew Correction R. (%dms)\r\n", turn_duration); 
            } else if (is_skewed_right) { 
                turn_duration = 160; current_turn_dir = 1; sprintf(auto_log, "[Auto] Skew Correction L. (%dms)\r\n", turn_duration); 
            } 
            // 90도 턴 가중치 유지를 위해 아래 else if 들은 유지
            else if (r90 >= l90) { 
                turn_duration = TURN_90_RIGHT; current_turn_dir = 2; sprintf(auto_log, "[Auto] Forced Right. (%dms)\r\n", turn_duration); 
            } else { 
                turn_duration = TURN_90_LEFT; current_turn_dir = 1; sprintf(auto_log, "[Auto] Forced Left. (%dms)\r\n", turn_duration); 
            }
            
            if (r90 < 15 && l90 < 15 && f00 < 15) { turn_duration = TURN_U_TURN; current_turn_dir = 2; sprintf(auto_log, "[Auto] U-TURN! (%dms)\r\n", turn_duration); }

            DDE_Log(auto_log);
            if (current_turn_dir == 1) Motor_TurnLeft(pwr); else Motor_TurnRight(pwr);
            robot_timer = now; state_timeout_timer = now; robot_state = STATE_TURN;
            break;
        }
        case STATE_TURN:
            if (now - robot_timer > turn_duration) { Motor_Stop(); current_turn_dir = 0; HAL_Delay(100); Ultrasonic_FlushFilter(); robot_timer = now; robot_state = STATE_FORWARD; state_timeout_timer = now; }
            break;
        case STATE_HDA_CHECK_SIDE_WAIT:
            if (now - robot_timer > 600) { Ultrasonic_Trigger(); robot_timer = now; robot_state = STATE_HDA_CHECK_SIDE_READ; }
            break;
        case STATE_HDA_CHECK_SIDE_READ:
            if (now - robot_timer > 80) { 
                uint8_t side_dist = Ultrasonic_GetDistance();
                if (side_dist > 15 || side_dist == 0) { 
                    robot_state = STATE_HDA_LANE_STEP1; state_timeout_timer = now;
                    if (target_lane_dir == LANE_CHANGE_LEFT) Motor_SetSpeed(20, current_speed); else Motor_SetSpeed(current_speed, 20);
                } else { robot_state = STATE_FORWARD; }
                robot_timer = now;
            }
            break;
        case STATE_HDA_LANE_STEP1: {
            float t_sc = 75.0f / (float)current_speed;
            if (now - robot_timer > (uint32_t)(450 * t_sc)) { 
                if (target_lane_dir == LANE_CHANGE_LEFT) Motor_SetSpeed(current_speed/2, current_speed); else Motor_SetSpeed(current_speed, current_speed/2);
                robot_state = STATE_HDA_LANE_STEP2; robot_timer = now; state_timeout_timer = now;
            }
            break;
        }
        case STATE_HDA_LANE_STEP2: {
            float t_sc = 75.0f / (float)current_speed;
            if (now - robot_timer > (uint32_t)(1100 * t_sc)) { 
                if (target_lane_dir == LANE_CHANGE_LEFT) Motor_SetSpeed(current_speed, 20); else Motor_SetSpeed(20, current_speed);
                robot_state = STATE_HDA_LANE_STEP3; robot_timer = now; state_timeout_timer = now;
            }
            break;
        }
        case STATE_HDA_LANE_STEP3: {
            float t_sc = 75.0f / (float)current_speed;
            // [최종 조정] 우측 차선 변경 후 회복력 10% 추가 상향 (900 -> 1000ms)
            uint32_t s3_w = (target_lane_dir == LANE_CHANGE_RIGHT) ? 1000 : 350;
            if (current_speed >= 80) {
                if (target_lane_dir == LANE_CHANGE_RIGHT) Motor_SetSpeed(-50, current_speed);
                else Motor_SetSpeed(current_speed, 0);
            }
            if (now - robot_timer > (uint32_t)(s3_w * t_sc)) {
                Servo_SetAngle(SERVO_CENTER); Motor_Forward(0);
                forward_detect_count = 0; robot_timer = now; robot_state = STATE_FORWARD; state_timeout_timer = now;
            }
            break;
        }
    }
}
