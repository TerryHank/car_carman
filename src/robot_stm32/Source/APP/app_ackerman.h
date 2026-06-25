#ifndef __APP_ACKERMAN_H__
#define __APP_ACKERMAN_H__

#include "stdint.h"

// ===== 泰瑞的阿克曼车参数 =====
// 轮距（短边）：215mm
// 轴距（长边）：360mm
// 轮子直径：106mm，周长 = 106 * π ≈ 333.0mm
#define AKM_WIDTH                      (215.0f)    // 毫米（原默认: 191.10f）
#define AKM_LENGTH                     (360.0f)    // 毫米（原默认: 235.37f）

// 阿克曼小车轮子转一整圈的位移，单位为MM
#define AKM_CIRCLE_MM                  (333.0f)    // 106 * 3.1416（原默认: 215.2f）

// 舵机ID和初始化角度
#define AKM_ANGLE_ID                   (PWMServo_ID_S1)
#define AKM_ANGLE_INIT                 (90)
#define AKM_ANGLE_LIMIT                (45)


// 阿克曼小车电机最高速度
#define AKM_MOTOR_MAX_SPEED            (2000)


int16_t Ackerman_Get_Steer_Angle(void);
void Ackerman_Steering(int16_t angle);
void Ackerman_Steering_with_car(int16_t angle);
void Ackerman_Ctrl(int16_t V_x, int16_t V_y, int16_t V_z, uint8_t adjust);
void Ackerman_State(uint8_t state, uint16_t speed, uint8_t adjust);
uint16_t Ackerman_Get_Default_Angle(void);
void Ackerman_Set_Default_Angle(uint16_t angle, uint8_t forever);

void Ackerman_Send_Default_Angle(void);

void Ackerman_Yaw_Calc(float yaw);

#endif /* __APP_ACKERMAN_H__ */
