#ifndef __APP_FOURWHEEL_H__
#define __APP_FOURWHEEL_H__

#include "stdint.h"


// ===== 自定义四轮车参数（泰瑞的车）=====
// 轴径（短边/轮距）: 215mm
// 轮径（长边/轴距）: 360mm
// 轮子直径: 106mm，周长 = 106 * π ≈ 333.0mm
#define ROBOT_WIDTH                    (215.0f)
#define ROBOT_LENGTH                   (360.0f)

// 四轮车底盘电机间距之和的一半 = (215 + 360) / 2
#define FOURWHEEL_APB                  (287.5f)  // 原默认: 164.555f

// 四轮小车轮子转一整圈的位移，单位为MM = 106 * 3.1416
#define FOURWHEEL_CIRCLE_MM            (333.0f)  // 原默认: 215.2f


void Fourwheel_Ctrl(int16_t V_x, int16_t V_y, int16_t V_z, uint8_t adjust);
void Fourwheel_State(uint8_t state, uint16_t speed, uint8_t adjust);
void Fourwheel_Yaw_Calc(float yaw);

#endif /*__APP_FOURWHEEL_H__*/
